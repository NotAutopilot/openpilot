"""Pre-AP controller button presses, handled as taps of the turn signal lever."""
import math

from openpilot.common.hardware import AGNOS
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL

FRESH = 0.25  # seconds a press stays usable
ECHO_TIME = 1.5  # the body controller may return a last flash after a request ends
TURN_ANGLE = 45.0  # steering wheel degrees that count as turning
RETURN_ANGLE = 15.0  # and as straightened again
HOLD_TIME_MAX = 60.0  # seconds in motion without completing a turn


class ControllerSignalReader:
  def __init__(self, CP, params):
    self.memory = None
    if AGNOS and CP.carFingerprint == "TESLA_MODEL_S_PREAP" and params.get_bool("ControllersEnabled"):
      self.memory = Params("/dev/shm/params")

  def read(self, sm):
    if self.memory is None:
      return None
    try:
      data = self.memory.get("ControllerSignal")
      if isinstance(data, dict) and (not sm.all_alive(["carState", "carControl"]) or not sm.all_valid(["carState", "carControl"])):
        # Consume the press without accepting it when vehicle data recovers.
        return {"id": data.get("id")}
      return data
    except (ValueError, OSError):
      return None


class ControllerSignal:
  def __init__(self):
    self.side: str | None = None  # indicator held for a turn, never a lane change
    self.last_seq = 0
    self.ignore_lamp_until = -math.inf
    self._turning = False
    self._moving_time = 0.0

  def tap(self, data, now):
    """Return each fresh press once: left, right or cancel."""
    if not isinstance(data, dict) or type(data.get("id")) is not int or data["id"] <= self.last_seq:
      return None
    self.last_seq = data["id"]
    side, stamp = data.get("direction"), data.get("time")
    if side not in ("left", "right", "cancel") or type(stamp) not in (float, int) or not 0 <= now - stamp <= FRESH:
      return None
    return side

  def hold(self, side):
    self.side = side
    self._turning = False
    self._moving_time = 0.0

  def ended(self, now):
    self.side = None
    self.ignore_lamp_until = now + ECHO_TIME

  def turn_finished(self, cs):
    """The lever cancels itself as the wheel returns. Do the same for a held signal."""
    angle = cs.steeringAngleDeg if self.side == "left" else -cs.steeringAngleDeg
    self._turning |= angle > TURN_ANGLE
    if cs.vEgo > 1.0:
      self._moving_time += DT_MDL
    return (self._turning and angle < RETURN_ANGLE) or self._moving_time > HOLD_TIME_MAX
