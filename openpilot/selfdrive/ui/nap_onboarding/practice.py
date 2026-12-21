"""Read-only practice in Park. Never send buttons or engagement requests."""
from collections.abc import Callable
from enum import Enum, auto
from time import monotonic_ns

from opendbc.car.crc import CRC8J1850, mk_crc8_fun
from opendbc.car.tesla.preap.engagement import PEDAL_DOUBLE_PULL_MAX_MS, PEDAL_HOLD_MS, PEDAL_STALK_MAX_GAP_MS
from opendbc.car.tesla.values import CANBUS, CruiseButtons as Lever
from openpilot.cereal import messaging

STALK_CRC = mk_crc8_fun(CRC8J1850, init_crc=0, xor_out=0xff)
DOUBLE_NS = PEDAL_DOUBLE_PULL_MAX_MS * 1_000_000
HOLD_NS = PEDAL_HOLD_MS * 1_000_000
GAP_NS = PEDAL_STALK_MAX_GAP_MS * 1_000_000


class Exercise(Enum):
  PULL = auto()
  RESUME = auto()
  HOLD = auto()
  SPEED = auto()
  BRAKE = auto()
  CANCEL = auto()


class Practice:
  def __init__(self, exercise: Exercise, complete: Callable[[], None] | None = None, *, adjust: Callable[[int], None] | None = None):
    self.exercise = exercise
    self.complete = complete
    self.adjust = adjust
    self.done = False
    self.suspend()

  def suspend(self) -> None:
    # Drop the subscription and partial gestures; inputs during a pause don't count.
    self._socket = None
    self._brake_released = False
    self._reset()

  def _reset(self) -> None:
    self._previous = None
    self._counter = None
    self._last_ns = 0
    self._first = self._second = None
    self._detent = 0
    self.hint = ''

  def _finish(self) -> None:
    self.done = True
    self._socket = None
    self.hint = ''
    assert self.complete is not None
    self.complete()

  def update(self, brake_held: bool) -> None:
    if self.done:
      return
    if self.exercise == Exercise.BRAKE:
      if not brake_held:
        self._brake_released = True
        self.hint = 'Press the brake pedal.'
      elif self._brake_released:
        self._finish()
      else:
        self.hint = 'In Park, release the brake and press it again.'
      return

    # UIState conflates CAN batches. A pull and release can both occur between
    # renders, so preserve packet order and measure edges on the CAN clock.
    if self._socket is None:
      self._socket = messaging.sub_sock('can', conflate=False)
      self._start_ns = monotonic_ns()
    packets = messaging.drain_sock(self._socket)
    now = monotonic_ns()
    for packet in packets:
      t = packet.logMonoTime
      if not packet.valid or t < self._start_ns or not 0 <= now - t <= GAP_NS:
        self._reset()
        continue
      for frame in packet.can:
        if frame.src == CANBUS.party and frame.address == 0x45:
          self._stalk(t, frame.dat)
          if self.done:
            return
    if now - self._last_ns > GAP_NS:
      self._reset()
      self.hint = 'Waiting for the cruise stalk…'

  def _stalk(self, t: int, data: bytes) -> None:
    # STW_ACTN_RQ: SpdCtrlLvr_Stat and MC_STW_ACTN_RQ. Ignore TX echoes.
    if len(data) != 8 or STALK_CRC(data[:7]) != data[7]:
      self._reset()
      return
    counter = data[6] >> 4
    if self._counter is not None and (counter != (self._counter + 1) % 16 or not 0 < t - self._last_ns <= GAP_NS):
      self._reset()
    self._counter, self._last_ns = counter, t
    button = data[0] & 0x3f
    previous = self._previous
    if previous is None:
      if button == Lever.IDLE:
        self._previous = Lever.IDLE
        self.hint = ''
      else:
        self.hint = 'Release the stalk to begin.'
      return
    self._previous = button
    if self.exercise == Exercise.SPEED:
      self._speed(button, previous)
    elif self.exercise == Exercise.CANCEL:
      if previous == Lever.IDLE and button == Lever.CANCEL:
        self._finish()
    else:
      self._pull(t, button, previous)

  def _pull(self, t: int, button: int, previous: int) -> None:
    if button not in (Lever.MAIN, Lever.IDLE):
      self._reset()
      self.hint = 'Pull toward you, then release.'
      return
    if self._first is not None and self._second is None and t - self._first >= DOUBLE_NS:
      if self.exercise == Exercise.PULL and button == Lever.IDLE:
        self._finish()
        return
      if self.exercise != Exercise.PULL:
        self._first = None
        self.hint = 'Try again. Pull twice a little faster.'
    if button == Lever.MAIN and previous == Lever.IDLE:
      if self._first is None:
        self._first = t
        self.hint = 'Release the stalk.'
      elif self.exercise == Exercise.PULL:
        self._reset()
        self.hint = 'Just one pull. Try again.'
      else:
        self._second = t
    if self._second is None:
      if button == Lever.IDLE and previous == Lever.MAIN and self._first is not None:
        self.hint = 'One pull detected.' if self.exercise == Exercise.PULL else 'Pull again!'
      return
    held = t - self._second >= HOLD_NS
    want_hold = self.exercise == Exercise.HOLD
    if button == Lever.MAIN:
      self.hint = 'Keep holding…' if want_hold and not held else 'Release now.'
    elif held == want_hold:
      self._finish()
    else:
      self._first = self._second = None
      self.hint = 'Hold the second pull longer.' if want_hold else 'Release the second pull sooner.'

  def _speed(self, button: int, previous: int) -> None:
    # A deep press can traverse the light detent on both entry and return.
    if button == Lever.IDLE:
      self._detent = 0
      self.hint = ''
      return
    if button == previous:
      return
    if not (Lever.is_accel(button) or Lever.is_decel(button)):
      self._detent = 0
      return
    direction = 1 if Lever.is_accel(button) else -1
    deep = button in (Lever.RES_ACCEL_2ND, Lever.DECEL_2ND)
    steps = direction * (5 if deep else 1)
    if previous == Lever.IDLE or (deep and self._detent == direction):
      assert self.adjust is not None
      self.adjust(steps - self._detent)
      self._detent = steps
      self.hint = 'Release the stalk.'

  @property
  def released(self) -> bool:
    return self._previous == Lever.IDLE
