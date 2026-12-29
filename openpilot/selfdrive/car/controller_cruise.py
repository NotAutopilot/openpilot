"""Discrete PreAP pedal MAX changes, accepted whenever a stalk detent would be. Never engages."""
import math

from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons

FRESH = 0.25  # seconds


class ControllerCruise:
  def __init__(self, memory):
    self.memory = memory
    self.ready_since = None
    self.last_seen = -math.inf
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
    steps = data.get("steps") if isinstance(data, dict) else None
    for entry in steps if isinstance(steps, list) else ():
      if not isinstance(entry, dict):
        continue
      stamp, since, step = entry.get("time"), entry.get("since"), entry.get("step")
      if type(stamp) is not float or type(since) is not float or not since <= stamp or stamp <= self.last_seen:
        continue
      if stamp > now:
        break  # written after this update began
      self.last_seen = stamp
      # A hold must also have started after the last interruption.
      if type(step) is not int or step not in (-5, -1, 1, 5) or since <= self.ready_since or now - stamp > FRESH:
        continue
      # The engagement FSM publishes this target on the next CAN cycle.
      # Never synthesize a stalk event. Without a target, start from the current speed.
      unit = CV.MPH_TO_KPH if state.speed_units == "MPH" else 1.
      base = e.pedal_speed_kph if e.target_speed_initialized else e._capture_target_speed(cs.vEgo, state.speed_units)
      e._set_pedal_speed(base + step * unit)
