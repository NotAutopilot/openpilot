import copy
import math
import time

from opendbc.can import CANParser
from opendbc.can.parser import MAX_BAD_COUNTER
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import DBC, CANBUS, GEAR_MAP, STEER_THRESHOLD, CruiseButtons
from opendbc.car.tesla.preap.engagement import PEDAL_STALK_MAX_GAP_MS
from opendbc.car.tesla.preap.nap_conf import nap_conf, PEDAL_DI_PRESSED
from opendbc.car.tesla.preap.constants import HANDS_ON_DISENGAGE_LEVEL

# Pre-AP door signal names from GTW_carState
_DOORS = ("DOOR_STATE_FL", "DOOR_STATE_FR", "DOOR_STATE_RL", "DOOR_STATE_RR", "DOOR_STATE_FrontTrunk", "BOOT_STATE")
_SDM1_MAX_AGE_S = 1.0  # SDM1 is 10 Hz; unseen/stale is unknown/unlatched.
_DTR_SNA = 255
_DTR_STEP = 33
_PEDAL_MAX_GAP_NS = PEDAL_STALK_MAX_GAP_MS * 1_000_000
_PEDAL_INPUTS = (
  ("STW_ACTN_RQ", "SpdCtrlLvr_Stat"),
  ("ESP_B", "ESP_vehicleSpeed"),
  ("DI_torque2", "DI_brakePedal"),
  ("BrakeMessage", "driverBrakeStatus"),
)


def nap_stalk_follow_distance(dtr_dist: int) -> int:
  """Map STW DTR_Dist_Rq to CarState.napStalkFollowDistance: 0 unavailable, 1..7 setting."""
  if dtr_dist == _DTR_SNA:
    return 0
  return min((int(dtr_dist) // _DTR_STEP) + 1, 7)


def epas_torque_valid(torque: float) -> bool:
  # Raw 0, 4094 and 4095 are reserved, not driver input.
  return -20.5 < torque < 4094 * 0.01 - 20.5


def _epas_fault(status: float, error: float) -> bool:
  # EAC_FAULT or EAC_INHIBITED with angle/rate request or safety rejection.
  return status == 3 or (status == 0 and error in (6, 7, 8, 9))


def _sdm1_seatbelt_unlatched(cp_chassis):
  ts = cp_chassis.ts_nanos.get("SDM1", {}).get("SDM_bcklDrivStatus", 0)
  now = cp_chassis._last_update_nanos
  age_s = (now - ts) * 1e-9
  if ts == 0 or not (0 <= age_s <= _SDM1_MAX_AGE_S):
    return True
  return cp_chassis.vl["SDM1"]["SDM_bcklDrivStatus"] != 1


def _current_time_millis():
  return int(round(time.time() * 1000))


def _pedal_can_usable(can_parsers) -> bool:
  # CarInterface reads can_valid after this update. Reading it here as well
  # would advance the parser's invalid-frame counter twice.
  for cp in can_parsers.values():
    if cp.bus_timeout:
      return False
    for state in cp.message_states.values():
      if state.counter_fail >= MAX_BAD_COUNTER or not state.valid(cp._last_update_nanos, False):
        return False
  return True


def _coalesced_main_rise(cs, cp: CANParser) -> bool:
  # Multiple lever frames cannot authorize engagement, but a fresh pull
  # still requests lateral-only even if its release is in the same batch.
  buttons = cp.vl_all["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"]
  if len(buttons) < 2:
    return False
  previous = cs.prev_cruise_buttons
  timestamps = cp.ts_nanos_all["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"]
  for button, sample_ns in zip(buttons, timestamps, strict=True):
    if cs._pedal_update_ns < sample_ns <= cp._last_update_nanos:
      if button == CruiseButtons.MAIN and previous != CruiseButtons.MAIN:
        return True
      previous = button
  return False


def _pedal_samples_fresh(cs, cp: CANParser) -> bool:
  now = cp._last_update_nanos
  last_update = cs._pedal_update_ns
  cs._pedal_update_ns = max(last_update, now)

  # CANParser learns timeouts after startup. Bound each source independently
  # even on cached lever updates, and reject a gap on the first frame back.
  fresh = now >= last_update
  for message, signal in _PEDAL_INPUTS:
    previous = cs._pedal_sample_ns.get(message, 0)
    for sample in cp.ts_nanos_all[message][signal]:
      if sample <= last_update or sample > now or (previous and not 0 <= sample - previous <= _PEDAL_MAX_GAP_NS):
        fresh = False
      previous = max(previous, sample)
    cs._pedal_sample_ns[message] = previous
    # A reversed sample stays in the parser's cache until replaced.
    if not previous or cp.ts_nanos[message][signal] != previous or not 0 <= now - previous <= _PEDAL_MAX_GAP_NS:
      fresh = False

  return (
    # A batch containing multiple lever frames can hide a release.
    fresh and len(cp.ts_nanos_all["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"]) <= 1
    # On 0x155, byte 7 bits 0..1 must be 3, not the DBC's min/max.
    and cp.vl["ESP_B"]["ESP_vehicleSpeedQF"] == 3
    and all(qf == 3 for qf in cp.vl_all["ESP_B"]["ESP_vehicleSpeedQF"])
  )


def update_preap(cs, can_parsers, *, coop_disengage: bool = False, coop_fault: bool = False):
  cp_ap_party = can_parsers[Bus.ap_party]
  cp_pt = can_parsers[Bus.pt]
  cp_chassis = can_parsers[Bus.chassis]
  ret = structs.CarState()

  # Vehicle speed
  ret.vEgoRaw = cp_chassis.vl["ESP_B"]["ESP_vehicleSpeed"] * CV.KPH_TO_MS
  ret.vEgo, ret.aEgo = cs.update_speed_kf(ret.vEgoRaw)

  # Gas pedal — threshold avoids sticky overrides from DI_pedalPos noise
  ret.gasPressed = cp_pt.vl["DI_torque1"]["DI_pedalPos"] > PEDAL_DI_PRESSED

  # Brake pedal
  ret.brake = 0
  di_brake_pressed = cp_chassis.vl["DI_torque2"]["DI_brakePedal"] == 1
  brake_message_pressed = cp_chassis.vl["BrakeMessage"]["driverBrakeStatus"] == 2
  cs.real_brake_pressed = di_brake_pressed or brake_message_pressed
  ret.brakePressed = cs.real_brake_pressed

  # Steering wheel
  epas_status = cp_chassis.vl["EPAS_sysStatus"]
  cs.hands_on_level = epas_status["EPAS_handsOnLevel"]
  ret.steeringAngleDeg = -epas_status["EPAS_internalSAS"]
  steering_rate = cp_chassis.vl["STW_ANGLHP_STAT"]["StW_AnglHP_Spd"]
  ret.steeringRateDeg = -steering_rate
  ret.steeringTorque = -epas_status["EPAS_torsionBarTorque"]
  if coop_disengage:
    # Invalid samples must neither seed nor inherit a lane-change nudge.
    cs.steering_pressed_cnt = 0
    ret.steeringPressed = False
    if not epas_torque_valid(epas_status["EPAS_torsionBarTorque"]):
      ret.steeringTorque = 0.0
    if not -4096 <= steering_rate < 4095.5:
      ret.steeringRateDeg = 0.0
    if not -819.200012 <= epas_status["EPAS_internalSAS"] <= 819:
      ret.steeringAngleDeg = 0.0
  else:
    ret.steeringPressed = cs.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

  eac_status = cs.can_defines["EPAS_sysStatus"]["EPAS_eacStatus"].get(int(epas_status["EPAS_eacStatus"]), None)
  ret.steerFaultPermanent = eac_status == "EAC_FAULT"
  # EAC_INHIBITED is the normal Pre-AP idle state (no AP ECU), not a real fault.
  # Mapping it to steerFaultTemporary would deadlock: latActive stays False, so the EPS
  # never transitions to AVAILABLE/ACTIVE.
  ret.steerFaultTemporary = False

  hands_on = cs.hands_on_level >= HANDS_ON_DISENGAGE_LEVEL
  steering_fault = coop_fault or _epas_fault(epas_status["EPAS_eacStatus"], epas_status["EPAS_eacErrorCode"])
  # Neither recovery nor a simultaneous takeover can mask a fault in this batch.
  epas = cp_chassis.vl_all["EPAS_sysStatus"]
  if len(epas["EPAS_handsOnLevel"]) > 1:
    for hands, status, error in zip(epas["EPAS_handsOnLevel"], epas["EPAS_eacStatus"], epas["EPAS_eacErrorCode"], strict=True):
      hands_on |= hands >= HANDS_ON_DISENGAGE_LEVEL
      steering_fault |= _epas_fault(status, error)
  ret.steeringDisengage = coop_disengage or hands_on or steering_fault
  cs.engagement.handle_steering_disengage(ret.steeringDisengage)

  # Cruise state
  cruise_state = cs.can_defines["DI_state"]["DI_cruiseState"].get(int(cp_chassis.vl["DI_state"]["DI_cruiseState"]), None)
  cs.di_cruise_state = cruise_state or "OFF"
  speed_units = cs.can_defines["DI_state"]["DI_speedUnits"].get(int(cp_chassis.vl["DI_state"]["DI_speedUnits"]), None)

  ret.cruiseState.available = True

  if speed_units is not None:
    cs.speed_units = speed_units

  digital_speed = cp_chassis.vl["DI_state"]["DI_digitalSpeed"]
  if speed_units == "KPH":
    ret.vEgoCluster = digital_speed * CV.KPH_TO_MS
  elif speed_units == "MPH":
    ret.vEgoCluster = digital_speed * CV.MPH_TO_MS

  ret.cruiseState.standstill = False
  ret.standstill = cruise_state == "STANDSTILL"
  ret.accFaulted = cruise_state == "FAULT"

  # Gear
  ret.gearShifter = GEAR_MAP[cs.can_defines["DI_torque2"]["DI_gear"].get(int(cp_chassis.vl["DI_torque2"]["DI_gear"]), "DI_GEAR_INVALID")]

  # Doors
  ret.doorOpen = any((cs.can_defines["GTW_carState"][door].get(int(cp_chassis.vl["GTW_carState"][door]), "OPEN") == "OPEN") for door in _DOORS)

  # Blinkers
  ret.leftBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorLStatus"] == 1
  ret.rightBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorRStatus"] == 1

  # SDM1 (0x201) is optional: nan subscription must not poison can_valid.
  # HW1 polarity is status != 1. Unseen/stale/unknown is unlatched.
  ret.seatbeltUnlatched = _sdm1_seatbelt_unlatched(cp_chassis)

  # AEB/LKAS — Pre-AP has no DAS ECU
  ret.stockAeb = False
  ret.stockLkas = False

  # Buttons + engagement FSM
  cs.prev_cruise_buttons = cs.cruise_buttons
  cs.cruise_buttons = int(cp_chassis.vl["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"])
  cs.msg_stw_actn_req = copy.copy(cp_chassis.vl["STW_ACTN_RQ"])

  # Report the physical dial for diagnostics; personality sets the following gap.
  if cp_chassis.ts_nanos.get("STW_ACTN_RQ", {}).get("DTR_Dist_Rq", 0):
    ret.napStalkFollowDistance = nap_stalk_follow_distance(int(cp_chassis.vl["STW_ACTN_RQ"]["DTR_Dist_Rq"]))

  curr_time_ms = _current_time_millis()
  use_pedal = nap_conf.use_pedal
  pedal_factor = float(nap_conf.pedal_factor)
  pedal_transform_valid = math.isfinite(pedal_factor) and abs(pedal_factor) > 1e-6
  pedal_long_allowed = use_pedal and pedal_transform_valid
  long_control_allowed = (not use_pedal) or pedal_transform_valid

  button = cs.cruise_buttons
  brake = cs.real_brake_pressed
  button_time_ms = curr_time_ms
  stalk_sample_ns = None
  pedal_input_valid = True
  if use_pedal:
    button_time_ms = cp_chassis._last_update_nanos // 1_000_000
    stalk_sample_ns = cp_chassis.ts_nanos["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"]
    cs._coalesced_main = _coalesced_main_rise(cs, cp_chassis)
    fresh = _pedal_samples_fresh(cs, cp_chassis)

    # A later safe level in the same CAN batch must not hide an interruption.
    batch = cp_chassis.vl_all
    if CruiseButtons.CANCEL in batch["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"]:
      button = CruiseButtons.CANCEL
    brake = brake or 1 in batch["DI_torque2"]["DI_brakePedal"] or 2 in batch["BrakeMessage"]["driverBrakeStatus"]
    hard_fault = (
      steering_fault or not pedal_transform_valid or not _pedal_can_usable(can_parsers)
      or ret.accFaulted or 5 in batch["DI_state"]["DI_cruiseState"]
    )
    left_drive = ret.gearShifter != structs.CarState.GearShifter.drive or any(gear != 4 for gear in batch["DI_torque2"]["DI_gear"])
    if hard_fault or left_drive:
      cs.engagement.reset_pedal_speed()

    pedal_input_valid = (
      not hard_fault and not left_drive and fresh
      and not ret.seatbeltUnlatched and not ret.steeringDisengage
      and eac_status in ("EAC_INHIBITED", "EAC_AVAILABLE", "EAC_ACTIVE") and speed_units is not None
      and not any(cp_chassis.vl["GTW_carState"][door] or any(batch["GTW_carState"][door]) for door in _DOORS)
      and all(status == 1 for status in batch["SDM1"]["SDM_bcklDrivStatus"])
    )

  button_events = cs.engagement.process_buttons(
    button, cs.prev_cruise_buttons, button_time_ms,
    ret.vEgo, cs.speed_units, use_pedal, pedal_long_allowed,
    long_control_allowed, brake, cs.di_cruise_state,
    pedal_input_valid=pedal_input_valid, stalk_sample_ns=stalk_sample_ns)
  # Suppress brakePressed so generic brake-disengage path doesn't kill lateral
  ret.brakePressed = False
  ret.buttonEvents = button_events

  # The lamp stays latched while openpilot drives it. Publish the physical
  # lever level so modeld can reliably detect new taps from conflated carState.
  turn_lever = int(cp_chassis.vl["STW_ACTN_RQ"]["TurnIndLvr_Stat"])
  ret.turnSignalStalkState = 0 if turn_lever == 3 else turn_lever

  can_engage = cs.engagement.check_can_engage(ret.doorOpen, ret.gearShifter, ret.seatbeltUnlatched)
  ret.cruiseState.enabled = cs.engagement.cruiseEnabled and can_engage
  if use_pedal:
    speed = cs.engagement.pedal_speed_kph * CV.KPH_TO_MS if cs.engagement.target_speed_initialized else -1.0
    ret.cruiseState.speed = speed
    ret.cruiseState.speedCluster = speed
  elif speed_units is not None:
    ret.cruiseState.speed = max(ret.vEgoCluster, 1e-3)

  # Bridge engagement state for carcontroller
  cs.cruiseEnabled = cs.engagement.cruiseEnabled
  cs.enableLongControl = cs.engagement.enableLongControl
  cs.enableJustCC = cs.engagement.enableJustCC
  cs.pedal_speed_kph = cs.engagement.pedal_speed_kph
  cs.longCtrlEvent = cs.engagement.longCtrlEvent
  cs.preap_cc_cancel_needed = cs.engagement.preap_cc_cancel_needed
  cs.preap_cc_engage_needed = cs.engagement.preap_cc_engage_needed

  # Comma Pedal parsing
  gas_sensor = cp_ap_party.vl.get("GAS_SENSOR", {})
  cs.pedal.update(gas_sensor, curr_time_ms, pedal_factor)
  cs.pedal.update_torque(cp_pt.vl.get("DI_torque1", {}))

  cs.pedal_interceptor_value = cs.pedal.interceptor_value
  cs.pedal_timeout = cs.pedal.timeout

  if use_pedal:
    ret.gasPressed = cs.pedal.gas_pressed

  cs.das_control = None
  cs.cruise_enabled_prev = ret.cruiseState.enabled

  # Level state from the longitudinal controller: regen is near its limit and
  # sustained measured deceleration is not meeting the shaped request.
  ret.pedalMaxRegen = bool(getattr(cs, 'pedal_brake_required', False))
  ret.teslaCCEngaged = cs.pccEvent == "teslaCCEngaged"
  ret.teslaCCDisengaged = cs.pccEvent == "teslaCCDisengaged"
  ret.teslaCCNotArmed = (
    not use_pedal
    and cs.cruiseEnabled
    and cs.enableLongControl
    and cs.di_cruise_state not in ("STANDBY", "ENABLED")
  )
  ret.enableLongControl = bool(cs.engagement.enableLongControl)
  ret.pedalLongActive = bool(getattr(cs, 'pedal_authority_active', False)) and use_pedal
  ret.pedalAuthorityRequested = bool(getattr(cs, 'pedal_authority_requested', False))
  ret.pedalAuthorityState = int(getattr(cs, 'pedal_authority_state', 0)) & 0xFF
  ret.pedalAuthorityAction = int(getattr(cs, 'pedal_authority_action', 0)) & 0xFF
  ret.pedalCommandCounter = int(getattr(cs, 'pedal_command_counter', 0)) & 0xFF
  ret.pedalFeedbackState = int(cs.pedal.interceptor_state) & 0xFF
  ret.pedalFeedbackCounter = int(cs.pedal.idx) & 0xFF
  ret.pedalFirstEnabledMonoTime = max(0, int(getattr(cs, 'pedal_first_enabled_mono_time', 0)))
  ret.vdasLimitedAccel = float(getattr(cs, 'vdas_limited_accel', 0.0))
  ret.pedalCommandDi = float(getattr(cs, 'pedal_command_di', 0.0))
  ret.pedalAuthorityFailed = bool(cs.engagement.pedal_unavailable)

  return ret


def get_preap_can_parsers(CP, extra_chassis_messages=()):
  chassis_messages = [
    ("ESP_B", 0), ("BrakeMessage", 0), ("DI_state", 0), ("DI_torque2", 0),
    ("GTW_carState", 0), ("STW_ANGLHP_STAT", 0), ("EPAS_sysStatus", 0), ("STW_ACTN_RQ", 0),
    ("SDM1", math.nan),
    *extra_chassis_messages,
  ]
  pt_messages = [("DI_torque1", 0), ("ESP_B", 0)]
  party_messages = [("ESP_B", 0)]

  pedal_bus = 0 if nap_conf.pedal_can_zero else 2
  # math.nan frequency = don't invalidate CAN health if pedal is absent
  pedal_messages = [("GAS_SENSOR", math.nan)]

  return {
    Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], party_messages, CANBUS.party),
    Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], pedal_messages, pedal_bus),
    Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CANBUS.party),
    Bus.ap_pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CANBUS.party),
    Bus.chassis: CANParser(DBC[CP.carFingerprint][Bus.chassis], chassis_messages, CANBUS.party),
  }
