"""Read one enrolled Bluetooth HID from Linux evdev without an external runtime dependency."""

import fcntl
import glob
import os
import re
import struct
import time
from dataclasses import dataclass, field

from openpilot.sunnypilot.system.controllers.profiles import BUTTONS, PROFILES, default_buttons

_EVENT = struct.Struct("@llHHi")  # struct input_event on AGNOS (arm64)
_EV_SYN, _EV_KEY, _EV_ABS = 0, 1, 3
_SYN_DROPPED = 3
_BUS_BLUETOOTH = 5
_MAX_AGE = 0.25
_DEBOUNCE = 0.06


@dataclass(frozen=True)
class Press:
  raw: str
  button: str
  stamp: float | None = field(default=None, compare=False)


def _get(fd: int, nr: int, size: int) -> bytes:
  # Linux _IOC(_IOC_READ, 'E', nr, size) for EVIOCG*.
  return fcntl.ioctl(fd, 0x80004500 | size << 16 | nr, bytes(size))


def _matches(fd: int, address: str) -> bool:
  if struct.unpack("HHHH", _get(fd, 0x02, 8))[0] != _BUS_BLUETOOTH:
    return False
  if _get(fd, 0x08, 64).split(b"\0", 1)[0].upper() != address.encode("ascii"):
    return False
  # Ignore auxiliary sensor, touchpad and consumer-control interfaces.
  capabilities = int.from_bytes(_get(fd, 0x20 + _EV_KEY, 96), "little")
  return any(capabilities >> code & 1 for code in (30, 34, *range(0x120, 0x140)))


def _open(address: str) -> int | None:
  for path in sorted(glob.glob("/dev/input/event*")):
    try:
      fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    except OSError:
      continue
    try:
      if _matches(fd, address):
        fcntl.ioctl(fd, 0x40044590, 1)  # EVIOCGRAB, including keyboard-mode events
        fcntl.ioctl(fd, 0x400445a0, struct.pack("i", time.CLOCK_MONOTONIC))  # EVIOCSCLOCKID
        return fd
    except OSError:
      pass
    os.close(fd)
  return None


class ControllerInput:
  def __init__(self):
    self._fd: int | None = None
    self._identity = ("", "")
    self._retry_at = 0.0
    self._axes: dict[int, tuple[int, int]] = {}
    self._held: set[str] = set()
    self._last: dict[str, float] = {}
    self._pending: list[Press] = []
    self._pending_since = 0.0
    self._mapping: dict[str, str] = {}
    self._armed = False

  @property
  def connected(self) -> bool:
    return self._fd is not None

  def held(self, raw: str) -> bool:
    return self.connected and raw in self._held

  def close(self) -> None:
    if self._fd is not None:
      os.close(self._fd)  # releases EVIOCGRAB
      self._fd = None
    self._held.clear()
    self._last.clear()
    self._pending.clear()
    self._axes.clear()
    self._armed = False

  def _direction(self, code: int, value: int) -> int:
    lo, hi = self._axes[code]
    fraction = (value - lo) / (hi - lo)
    if fraction >= 0.8:
      return 1
    if code not in (2, 5) and fraction <= 0.2:
      return -1
    return 0

  def _neutral(self, fd: int, profile: str) -> bool:
    if any(_get(fd, 0x18, 96)):  # EVIOCGKEY
      return False
    axes = int.from_bytes(_get(fd, 0x20 + _EV_ABS, 8), "little")
    codes = (0, 1, 16, 17) if profile == "zero2" else (2, 5, 16, 17) if profile in ("xbox", "ps4", "ps5") else (16, 17)
    for code in codes:
      if axes >> code & 1:
        value, low, high, *_ = struct.unpack("6i", _get(fd, 0x40 + code, 24))
        if high <= low:
          return False
        self._axes[code] = (low, high)
        if self._direction(code, value):
          return False
    return True

  def _edge(self, raw: str, down: bool, stamp: float) -> None:
    if not down:
      self._held.discard(raw)
    elif raw not in self._held:
      self._held.add(raw)
      if stamp - self._last.get(raw, -1.0) >= _DEBOUNCE:
        self._last[raw] = stamp
        if not self._pending:
          self._pending_since = stamp
        self._pending.append(Press(raw, self._mapping.get(raw, ""), stamp))

  def poll(self, address: str, profile: str, learned: dict[str, str] | None = None) -> list[Press]:
    """Call at 10 Hz or faster. Only return fresh down edges from complete reports."""
    now = time.monotonic()
    address = address.upper()
    if not re.fullmatch(r"(?:[0-9A-F]{2}:){5}[0-9A-F]{2}", address) or profile not in PROFILES:
      self.close()
      return []
    if self._pending and now - self._pending_since > _MAX_AGE:
      self.close()
      return []
    mapping = default_buttons(profile)
    if learned:
      mapping = {raw: name for raw, name in mapping.items() if name not in learned.values()}
      mapping.update({raw: name for raw, name in learned.items() if name in BUTTONS})
    if self._identity != (address, profile) or self._mapping != mapping:
      self.close()
      self._identity, self._mapping, self._retry_at = (address, profile), mapping, 0.0
    if self._fd is None:
      if now < self._retry_at:
        return []
      self._retry_at = now + 1.0
      self._fd = _open(address)
      if self._fd is None:
        return []
    try:
      # Drain buffered reports before sampling state, including devices that report
      # more frequently than poll(). Bound work for a faulty or noisy peripheral.
      for _ in range(4):
        try:
          data = os.read(self._fd, _EVENT.size * 128)
        except BlockingIOError:
          if not self._armed:
            self._armed = self._neutral(self._fd, profile)
          return []
        if not data or len(data) % _EVENT.size:
          self.close()
          return []
        if self._armed:
          return self._decode(data, time.monotonic())
      return []
    except OSError:
      self.close()
      return []

  def _decode(self, data: bytes, now: float) -> list[Press]:
    presses = []
    for seconds, micros, kind, code, value in _EVENT.iter_unpack(data):
      stamp = seconds + micros * 1e-6
      if not 0 <= now - stamp <= _MAX_AGE or (kind == _EV_SYN and code == _SYN_DROPPED):
        self.close()
        return []
      if kind == _EV_SYN and code == 0:
        presses.extend(self._pending)
        self._pending.clear()
      elif kind == _EV_KEY and value in (0, 1):
        self._edge(f"key:{code}", bool(value), stamp)
      elif kind == _EV_ABS and code in self._axes:
        direction = self._direction(code, value)
        for sign in (-1, 1):
          self._edge(f"axis:{code}:{sign}", direction == sign, stamp)
    return presses
