"""Local controller actions and short-lived Pre-AP requests."""
import time

from openpilot.sunnypilot.system.controllers.input import ControllerInput
from openpilot.sunnypilot.system.controllers.profiles import PROFILES, zero2_switch_keys

ACTIONS = {
  "": "Unassigned", "bookmark": "Bookmark drive", "rainbow": "Toggle rainbow path", "signals": "Toggle turn signal display",
  "cruise_up": "Cruise speed +1", "cruise_down": "Cruise speed -1",
  "signal_left": "Request left signal", "signal_right": "Request right signal", "signal_cancel": "Cancel signal request",
}
_CRUISE_STEPS = {"cruise_up": 1, "cruise_down": -1}
_DIRECTIONS = {"signal_left": "left", "signal_right": "right", "signal_cancel": "cancel"}
_VISUALS = {"rainbow": "RainbowMode", "signals": "ShowTurnSignals"}


def _dict(value):
  return value if isinstance(value, dict) else {}


class Controller:
  def __init__(self, params, reader, volatile):
    self.params = params
    self.reader = reader
    self.volatile = volatile
    self.last_signal_id = 0
    self.signal = None
    self.context = None
    self.last_action = 0.
    self.last_cruise = 0.
    self.cruise_pending = False

  def _clear_cruise(self):
    if self.cruise_pending:
      self.volatile.remove("ControllerCruise")
      self.cruise_pending = False

  def _clear_signal(self):
    if self.signal is not None:
      self.signal = None
      self.volatile.remove("ControllerSignal")

  def close(self):
    self.context = None
    self.reader.close()
    self._clear_signal()
    self._clear_cruise()

  def _update_signal(self, now: float, direction: str | None):
    previous = self.signal
    if previous is not None:
      age = now - previous["started"]
      # A second tap during the request always cancels, even when a slow poll also broke the heartbeat.
      if direction and previous["direction"] != "cancel" and age < 10.0:
        direction = "cancel"
      if not 0 <= now - previous["time"] <= 0.25 or age >= (0.25 if previous["direction"] == "cancel" else 10.0):
        self._clear_signal()
        previous = None
    if direction:
      if previous and previous["direction"] == "cancel":
        return  # keep the cancellation visible across at least one model frame
      self.last_signal_id = max(self.last_signal_id + 1, time.monotonic_ns())
      self.signal = {"id": self.last_signal_id, "started": now, "direction": direction, "time": now}
    elif previous and now - previous["time"] >= 0.1 and previous["direction"] != "cancel":
      self.signal = {**previous, "time": now}
    else:
      return
    self.volatile.put("ControllerSignal", self.signal, block=True)

  def step(self, now: float):
    if now - self.last_cruise >= 0.15:
      self._clear_cruise()
    p = self.params
    config = _dict(p.get("ControllerConfig"))
    address = config.get("address")
    status = _dict(p.get("ControllerPairStatus"))
    connected = status.get("connected")
    devices = _dict(p.get("ControllerDevices"))
    parked = p.get("IsOffroad")
    if (not p.get_bool("ControllersEnabled") or not isinstance(address, str) or
        address not in devices or not isinstance(connected, list) or address not in connected or
        not isinstance(parked, bool)):
      self.close()
      return

    entry = _dict(_dict(config.get("profiles")).get(address))
    profile = entry.get("profile")
    learned = entry.get("learned", {})
    if (not isinstance(profile, str) or profile not in PROFILES or not isinstance(learned, dict) or
        not all(isinstance(value, str) for value in learned.values())):
      self.close()
      return
    until = _dict(p.get("ControllerTest")).get("until", 0)
    testing = isinstance(until, int | float) and now < until
    context = (address, devices[address], entry, parked, testing)
    if self.context != context:
      self.close()
      self.context = context

    if profile == "zero2" and devices.get(address) == "Pro Controller":
      learned = zero2_switch_keys(learned)
    presses = self.reader.poll(address, profile, learned)
    if not self.reader.connected:
      self._clear_signal()
      self._clear_cruise()
      return
    press = presses[0] if len({edge.button for edge in presses}) == 1 else None
    if parked and press is not None:
      p.put("ControllerPress", {"raw": press.raw, "button": press.button, "time": now, "address": address})
      return

    if parked or testing or p.get("IsOffroad") is not False or not p.get_bool("ControllersEnabled"):
      self._clear_signal()
      self._clear_cruise()
      return
    bindings = _dict(entry.get("bindings"))
    action = bindings.get(press.button) if press and press.button else None
    direction = _DIRECTIONS.get(action) if isinstance(action, str) else None
    # Two down edges in one poll must not arm or switch direction. Ignore unrelated chords.
    if len(presses) > 1 and any(bindings.get(edge.button) in tuple(_DIRECTIONS) for edge in presses if edge.button):
      direction = "cancel"
    self._update_signal(now, direction)
    if direction or not isinstance(action, str) or action not in ACTIONS or not action:
      return
    if action in _CRUISE_STEPS:
      # Only one fresh down edge. No alias pairs, chords, repeats or heartbeat.
      stamp = presses[0].stamp if len(presses) == 1 else None
      if type(stamp) is float and 0 <= now - stamp <= 0.15 and stamp - self.last_cruise >= 0.5:
        self.last_cruise = stamp
        self.cruise_pending = True
        self.volatile.put("ControllerCruise", {"time": stamp, "step": _CRUISE_STEPS[action]}, block=True)
      return
    if now - self.last_action < 0.5:
      return
    self.last_action = now
    if action == "bookmark":
      p.put("ControllerBookmark", {"time": now})
    elif action in _VISUALS:
      key = _VISUALS[action]
      p.put_bool(key, not p.get_bool(key))


def main():
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  reader = ControllerInput()
  volatile = Params("/dev/shm/params")
  volatile.remove("ControllerSignal")
  volatile.remove("ControllerCruise")
  controller = Controller(Params(), reader, volatile)
  try:
    while True:
      try:
        controller.step(time.monotonic())
        time.sleep(0.05)
      except Exception:
        controller.close()
        cloudlog.exception("Controller input unavailable")
        time.sleep(2.)
  finally:
    controller.close()
