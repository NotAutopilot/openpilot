import math
import os
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.tesla.preap.carstate import epas_torque_valid, get_preap_can_parsers, update_preap
from opendbc.car.tesla.preap.constants import HANDS_ON_DISENGAGE_LEVEL
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from opendbc.car.tesla.preap.nap_conf import nap_conf
from opendbc.car.tesla.preap.pedal_feedback import PedalFeedback
from opendbc.car.tesla.preap.sp.platform import preap_cooperative_steering
from opendbc.car.tesla.values import CANBUS, DBC, CruiseButtons

ButtonType = structs.CarState.ButtonEvent.Type

_MAP_MAX_AGE_S = 10.0  # UI_gpsVehicleSpeed ~1 Hz; 10 missed frames is stale.
_MAP_TYPE_UNKNOWN = 0
_MAP_TYPE_UNLIMITED = 30
_MAP_TYPE_SNA = 31
_COOP_MAX_AGE_NS = 100_000_000
_COOP_MAIN_RATE_LIMIT = 40.0  # deg/s


class _SteeringSensor:
  """A repeat invalidates the sample; a skipped counter does not."""

  def __init__(self):
    self.counter = -1.0
    self.timestamp = 0

  def observe(self, timestamp: int, counter: float, valid: bool) -> None:
    self.timestamp = timestamp if valid and counter != self.counter else 0
    self.counter = counter

  def fresh(self, now: int) -> bool:
    return self.timestamp > 0 and 0 <= now - self.timestamp <= _COOP_MAX_AGE_NS


def _tesla_map_speed_ms(cp_chassis) -> float:
  now = cp_chassis._last_update_nanos
  mpp_ts = cp_chassis.ts_nanos.get("UI_gpsVehicleSpeed", {}).get("UI_mppSpeedLimit", 0)
  mpp_age_s = (now - mpp_ts) * 1e-9
  if mpp_ts == 0 or not (0 <= mpp_age_s <= _MAP_MAX_AGE_S):
    return 0.0
  type_ts = cp_chassis.ts_nanos.get("UI_driverAssistMapData", {}).get("UI_mapSpeedLimit", 0)
  if type_ts != 0:
    type_age_s = (now - type_ts) * 1e-9
    if type_age_s < 0:
      return 0.0
    if type_age_s <= _MAP_MAX_AGE_S:
      map_type = int(cp_chassis.vl["UI_driverAssistMapData"]["UI_mapSpeedLimit"])
      if map_type in (_MAP_TYPE_UNKNOWN, _MAP_TYPE_UNLIMITED, _MAP_TYPE_SNA):
        return 0.0
  gps = cp_chassis.vl["UI_gpsVehicleSpeed"]
  mpp = float(gps["UI_mppSpeedLimit"])
  if mpp <= 0:
    return 0.0
  units_kph = int(gps["UI_mapSpeedLimitUnits"]) == 1
  return mpp * (CV.KPH_TO_MS if units_kph else CV.MPH_TO_MS)


# NAP update_preap writes ret.brake = 0. Sunnypilot grouped brake @5 under
# CarState.deprecated (comma #3338); Honda already writes ret.deprecated.brake.
# Forward that one name. Anything else must raise.
_DEPRECATED_CARSTATE_FIELDS = frozenset({"brake"})
_REAL_CAR_STATE = structs.CarState


class _DeprecatedCarStateForwarder:
  GearShifter = _REAL_CAR_STATE.GearShifter
  ButtonEvent = _REAL_CAR_STATE.ButtonEvent
  CruiseState = _REAL_CAR_STATE.CruiseState
  WheelSpeeds = _REAL_CAR_STATE.WheelSpeeds

  def __init__(self):
    object.__setattr__(self, "_inner", _REAL_CAR_STATE())

  def __getattr__(self, name):
    inner = object.__getattribute__(self, "_inner")
    if name in _DEPRECATED_CARSTATE_FIELDS:
      return getattr(inner.deprecated, name)
    return getattr(inner, name)

  def __setattr__(self, name, value):
    inner = object.__getattribute__(self, "_inner")
    if name in _DEPRECATED_CARSTATE_FIELDS:
      setattr(inner.deprecated, name, value)
      return
    setattr(inner, name, value)

  def unwrap(self):
    return object.__getattribute__(self, "_inner")


class PreAPCarState(CarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)

    CANBUS.powertrain = CANBUS.party
    CANBUS.autopilot_powertrain = CANBUS.autopilot_party

    self.can_define = CANDefine(DBC[CP.carFingerprint][Bus.party])
    self.can_define_party = CANDefine(DBC[CP.carFingerprint][Bus.party])
    self.can_define_pt = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.can_define_chassis = CANDefine(DBC[CP.carFingerprint][Bus.chassis])
    self.can_defines = {
      **self.can_define_party.dv,
      **self.can_define_pt.dv,
      **self.can_define_chassis.dv,
    }
    self.shifter_values = self.can_defines["DI_torque2"]["DI_gear"]

    self.autopark = False
    self.autopark_prev = False
    self.cruise_enabled_prev = False
    self.real_brake_pressed = True  # Inhibit pedal output until the first CAN update.
    self.hands_on_level = 0
    self.das_control = None
    self.cruise_buttons = 0
    self.prev_cruise_buttons = 0
    self.msg_stw_actn_req = None
    self.speed_units = "MPH"

    self.engagement = PreAPEngagement(
      double_pull_enabled=nap_conf.double_pull_enabled,
      double_pull_window_ms=nap_conf.double_pull_window_ms,
    )
    self.cruiseEnabled = False
    self.enableLongControl = False
    self.enableJustCC = False
    self.pedal_speed_kph = 0.0
    self.longCtrlEvent = None
    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False
    self.preap_cc_abort_needed = False

    self.pedal_gesture_blocked = False
    self._pedal_update_ns = 0
    self._pedal_sample_ns: dict[str, int] = {}
    self._coalesced_main = False
    self.pedal = PedalFeedback()
    self.pedal_interceptor_value = 0.0
    self.pedal_timeout = True
    self.pccEvent = None
    self.pedal_authority_requested = False
    self.pedal_authority_active = False
    self.pedal_authority_state = 0
    self.pedal_authority_action = 0
    self.pedal_command_counter = 0
    self.pedal_first_enabled_mono_time = 0
    self.vdas_limited_accel = 0.0
    self.pedal_command_di = 0.0

    self._prev_cruise_enabled = False
    self._prev_enable_long = False
    self._intent_sequence = 0
    self._intent_epoch = int.from_bytes(os.urandom(8), "little") or 1
    self._latched_lateral = structs.CarStateSP.PreapLateralIntent.none
    self._latched_longitudinal = structs.CarStateSP.PreapLongitudinalIntent.none
    self._orig_process_buttons = self.engagement.process_buttons
    self.engagement.process_buttons = self._process_buttons
    self._coop = preap_cooperative_steering(CP)
    self.coop_steering_valid = False
    self._coop_pull_blocked = self._coop
    if self._coop:
      self._coop_last_batch_ns = 0
      self._coop_feedback_valid = False
      self._coop_epas_takeover = False
      self._coop_epas = _SteeringSensor()
      self._coop_wheel = _SteeringSensor()

  def update_button_enable(self, buttonEvents):
    return False

  def _update_coop_guard(self, cp: CANParser) -> None:
    # An empty CAN update leaves the parser clock frozen. Do not authorize
    # steering from that snapshot or from a clock regression.
    now = cp._last_update_nanos
    valid = now > self._coop_last_batch_ns
    if self._coop_feedback_valid:
      # A late CAN batch cannot retroactively bridge a feedback outage.
      valid &= self._coop_epas.fresh(now) and self._coop_wheel.fresh(now)
    self._coop_last_batch_ns = max(now, self._coop_last_batch_ns)

    # Consume every sample, including same-timestamp frames. A later healthy
    # frame may restore sensor health, but cannot undo a takeover this tick.
    epas = cp.vl_all["EPAS_sysStatus"]
    takeover = False
    for stamp, counter, torque, hands, status, error, fault, angle in zip(
      cp.ts_nanos_all["EPAS_sysStatus"]["EPAS_sysStatusCounter"], epas["EPAS_sysStatusCounter"],
      epas["EPAS_torsionBarTorque"], epas["EPAS_handsOnLevel"], epas["EPAS_eacStatus"], epas["EPAS_eacErrorCode"],
      epas["EPAS_steeringFault"], epas["EPAS_internalSAS"], strict=True,
    ):
      # Track a driver's override separately from missing or faulty feedback.
      self._coop_epas_takeover = abs(torque) >= 3.0 or hands >= HANDS_ON_DISENGAGE_LEVEL or (status == 0 and error == 3)
      takeover |= self._coop_epas_takeover
      healthy = (epas_torque_valid(torque) and 0 <= hands <= 3 and not fault and -819.200012 <= angle <= 819
                 and status in (0, 1, 2) and not (status == 0 and error in (6, 7, 8, 9, 11)))
      self._coop_epas.observe(stamp, counter, healthy)
      valid &= self._coop_epas.fresh(now)

    wheel = cp.vl_all["STW_ANGLHP_STAT"]
    rapid = abs(cp.vl["STW_ANGLHP_STAT"]["StW_AnglHP_Spd"]) >= _COOP_MAIN_RATE_LIMIT
    for stamp, counter, rate, angle, status in zip(
      cp.ts_nanos_all["STW_ANGLHP_STAT"]["MC_STW_ANGLHP_STAT"], wheel["MC_STW_ANGLHP_STAT"],
      wheel["StW_AnglHP_Spd"], wheel["StW_AnglHP"], wheel["StW_AnglHP_Sens_Stat"], strict=True,
    ):
      # Raw 0x3fff is SNA for both high-precision signals.
      safe = status == 0 and -4096 <= rate < 4095.5 and -819.2 <= angle <= 819
      self._coop_wheel.observe(stamp, counter, safe)
      valid &= self._coop_wheel.fresh(now)
      rapid |= abs(rate) >= _COOP_MAIN_RATE_LIMIT

    self._coop_feedback_valid = valid and self._coop_epas.fresh(now) and self._coop_wheel.fresh(now)
    # Between EPAS frames keep the last override level, not the entire previous batch.
    self.coop_steering_valid = self._coop_feedback_valid and not (takeover or self._coop_epas_takeover)
    # Rapid steering blocks new pulls only; it is not itself a takeover.
    self._coop_pull_blocked = not self.coop_steering_valid or rapid

  def _process_buttons(self, cruise_buttons, prev_cruise_buttons, curr_time_ms,
                       v_ego, speed_units, use_pedal, pedal_long_allowed,
                       long_control_allowed, real_brake_pressed, di_cruise_state="OFF", *,
                       pedal_input_valid=True, stalk_sample_ns=None):
    if use_pedal and self.pedal_gesture_blocked:
      # Keep the lateral edge for the host's no-entry alert, never a pending
      # pedal gesture that can complete after the lockout ends.
      long_control_allowed = False
    if self._coop_pull_blocked:
      if cruise_buttons == CruiseButtons.MAIN and prev_cruise_buttons != CruiseButtons.MAIN:
        cruise_buttons = prev_cruise_buttons
      self.engagement.cancel_pending_pull()
      pedal_input_valid = False
    elif use_pedal and self._coalesced_main:
      self.engagement.drop_pedal_longitudinal()
    return self._orig_process_buttons(
      cruise_buttons, prev_cruise_buttons, curr_time_ms, v_ego, speed_units, use_pedal, pedal_long_allowed,
      long_control_allowed, real_brake_pressed, di_cruise_state, pedal_input_valid=pedal_input_valid, stalk_sample_ns=stalk_sample_ns)

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp_chassis = can_parsers[Bus.chassis]
    if self._coop:
      self._update_coop_guard(cp_chassis)
    cruise_before = bool(self.engagement.cruiseEnabled)
    structs.CarState = _DeprecatedCarStateForwarder
    try:
      ret = update_preap(self, can_parsers, coop_disengage=self._coop and not self.coop_steering_valid,
                         coop_fault=self._coop and not self._coop_feedback_valid)
    finally:
      structs.CarState = _REAL_CAR_STATE
    if isinstance(ret, _DeprecatedCarStateForwarder):
      ret = ret.unwrap()
    # Latch until apply: process_buttons clears its one-frame intents and
    # controls may not run on the same tick as the takeover.
    if not self.CP.openpilotLongitudinalControl and (ret.steeringDisengage or self._coop_pull_blocked):
      if cruise_before and ret.steeringDisengage:
        self.preap_cc_abort_needed = True
      elif not self.enableLongControl:
        # A rejected physical pull still reaches the DI, even when its
        # release is in this same batch.
        previous = self.prev_cruise_buttons
        for button in cp_chassis.vl_all["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"]:
          if button == CruiseButtons.MAIN and previous != CruiseButtons.MAIN:
            self.preap_cc_abort_needed = True
            break
          previous = button
    ret.brakePressed = bool(self.real_brake_pressed)
    ret.handsOnLevel = int(self.hands_on_level)
    ret_sp = structs.CarStateSP()
    ret_sp.speedLimit = _tesla_map_speed_ms(can_parsers[Bus.chassis])
    self._publish_mads_intent(ret_sp, ret)
    return ret, ret_sp

  def _fresh_driver_set_cruise(self, ret: "structs.CarState | None") -> bool:
    if ret is None:
      return False
    for be in getattr(ret, "buttonEvents", None) or []:
      if bool(getattr(be, "pressed", False)) and be.type == ButtonType.setCruise:
        return True
    return False

  def _publish_mads_intent(self, ret_sp: structs.CarStateSP, ret: "structs.CarState | None" = None) -> None:
    Lateral = structs.CarStateSP.PreapLateralIntent
    Longitudinal = structs.CarStateSP.PreapLongitudinalIntent

    cruise = bool(self.engagement.cruiseEnabled)
    enable_long = bool(self.engagement.enableLongControl)
    healthy = ret is None or not (ret.steeringDisengage or ret.steerFaultPermanent or ret.handsOnLevel >= HANDS_ON_DISENGAGE_LEVEL)
    if not cruise and self._prev_cruise_enabled:
      lateral = Lateral.forceDisable
    elif cruise and healthy and (not self._prev_cruise_enabled or self._fresh_driver_set_cruise(ret)):
      lateral = Lateral.mainCruiseRequest
    else:
      lateral = None

    if enable_long and not self._prev_enable_long:
      longitudinal = Longitudinal.enable
    elif not enable_long and self._prev_enable_long:
      longitudinal = Longitudinal.disable
    else:
      longitudinal = None

    if lateral is not None or longitudinal is not None:
      # New sequence identity per emission. Long-only does not keep a stale
      # mainCruiseRequest that would re-enable MADS after host disable.
      self._intent_sequence = (self._intent_sequence + 1) & 0xFFFFFFFF
      self._latched_lateral = lateral if lateral is not None else Lateral.none
      self._latched_longitudinal = longitudinal if longitudinal is not None else Longitudinal.none

    ret_sp.preapLateralIntent = self._latched_lateral
    ret_sp.preapLongitudinalIntent = self._latched_longitudinal
    ret_sp.preapIntentSequence = self._intent_sequence
    ret_sp.preapIntentEpoch = self._intent_epoch

    self._prev_cruise_enabled = cruise
    self._prev_enable_long = enable_long

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    return get_preap_can_parsers(CP, extra_chassis_messages=(
      ("UI_gpsVehicleSpeed", math.nan),
      ("UI_driverAssistMapData", math.nan),
    ))
