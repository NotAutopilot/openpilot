"""Discrete MAX changes for already active PreAP pedal cruise."""
import math

from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.preap.engagement import PEDAL_MAX_SPEED_KPH
from opendbc.car.tesla.values import CruiseButtons


class ControllerCruise:
  def __init__(self, memory):
    self.memory = memory
    self.ready_since = None
    self.last_seen = -math.inf
    self.last_change = -math.inf
    self.last_poll = -math.inf

  def update(self, now, sm, cs, state):
    cc = sm["carControl"]
    e = state.engagement
    if (not sm.all_checks(["carControl"]) or not cc.enabled or not cc.longActive or not cs.canValid or
        not cs.pedalLongActive or cs.pedalAuthorityFailed or cs.pedalMaxRegen or
        not cs.cruiseState.enabled or not cs.cruiseState.available or cs.cruiseState.standstill or cs.standstill or
        not math.isfinite(cs.vEgo) or cs.vEgo <= 0 or cs.gearShifter != structs.CarState.GearShifter.drive or
        cs.brakePressed or state.real_brake_pressed or e.preap_brake_pressed_prev or cs.gasPressed or cs.accFaulted or
        cs.doorOpen or cs.seatbeltUnlatched or cs.steeringDisengage or cs.buttonEvents or
        not e.cruiseEnabled or not e.enableLongControl or e.pedal_unavailable or e.pending_enable or
        not e.target_speed_initialized or not 0 < e.pedal_speed_kph <= PEDAL_MAX_SPEED_KPH or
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
    # Never synthesize a stalk event or initialize a missing target.
    unit = CV.MPH_TO_KPH if state.speed_units == "MPH" else 1.
    e._set_pedal_speed(e.pedal_speed_kph + step * unit)
    self.last_change = stamp
