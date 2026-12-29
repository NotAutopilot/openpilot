"""Discrete PreAP pedal MAX changes, accepted whenever a stalk detent would be. Never engages."""
import math

from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons


class ControllerCruise:
  def __init__(self, memory):
    self.memory = memory
    self.ready_since = None
    self.last_seen = -math.inf
    self.last_change = -math.inf
    self.last_poll = -math.inf

  def update(self, now, cs, state):
    e = state.engagement
    if (not cs.canValid or cs.gearShifter != structs.CarState.GearShifter.drive or not math.isfinite(cs.vEgo) or
        cs.brakePressed or state.real_brake_pressed or e.preap_brake_pressed_prev or cs.accFaulted or
        cs.doorOpen or cs.seatbeltUnlatched or cs.steeringDisengage or cs.buttonEvents or
        e.pedal_unavailable or e.pending_enable or (state.pedal_gesture_blocked and not e.enableLongControl) or
        state.speed_units not in ("KPH", "MPH") or state.cruise_buttons != CruiseButtons.IDLE or
        state.prev_cruise_buttons != CruiseButtons.IDLE or e._detent_from != CruiseButtons.IDLE):
      self.ready_since = None
      return
    if self.ready_since is None or now - self.last_poll > 0.15:
      self.ready_since = now
    if now - self.last_poll < 0.04:
      return
    self.last_poll = now
    try:
      data = self.memory.get("ControllerCruise")
    except (ValueError, OSError):
      self.ready_since = None
      return
    if not isinstance(data, dict):
      return
    stamp, step = data.get("time"), data.get("step")
    if type(stamp) is not float or not math.isfinite(stamp) or stamp <= self.last_seen:
      return
    self.last_seen = stamp
    if (type(step) is not int or step not in (-1, 1) or stamp <= self.ready_since or
        not 0 <= now - stamp <= 0.15 or stamp - self.last_change < 0.5):
      return
    # The engagement FSM publishes this target on the next CAN cycle.
    # Never synthesize a stalk event. Without a target, start from the current speed.
    unit = CV.MPH_TO_KPH if state.speed_units == "MPH" else 1.
    base = e.pedal_speed_kph if e.target_speed_initialized else e._capture_target_speed(cs.vEgo, state.speed_units)
    e._set_pedal_speed(base + step * unit)
    self.last_change = stamp
