import numpy as np
import pytest

from openpilot.cereal import custom, log, messaging
from opendbc.car import structs
from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import (
  LongitudinalPlanner,
  _get_preap_follow_limit,
)
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import OffsetType, Policy

ButtonType = car.CarState.ButtonEvent.Type
SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
SET_CRUISE_BIT = 1 << int(ButtonType.setCruise)
DECEL_BIT = 1 << int(ButtonType.decelCruise)
ACCEL_BIT = 1 << int(ButtonType.accelCruise)
# Highway radius. A zero yaw plan makes vision curve speed divide by max_curve == 0.
# v^2/R at these fixtures stays under vision-turn and e2e curve-offset thresholds.
_GENTLE_CURVE_RADIUS_M = 2_000.0


class _FakeParams:
  def __init__(self, values=None):
    self._values = dict(values or {})

  def get_bool(self, key):
    return bool(self._values.get(key, False))


def make_preap_params():
  CP = structs.CarParams()
  CP.brand = "tesla"
  CP.carFingerprint = "TESLA_MODEL_S_PREAP"
  CP.openpilotLongitudinalControl = True
  CP.pcmCruise = False
  CP.steerRatio = 15.75
  CP.wheelbase = 2.959
  return CP, structs.CarParamsSP()


def make_planner_inputs(*, v_ego, v_cruise, pitch, throttle_probability):
  radar = messaging.new_message("radarState").radarState
  controls = messaging.new_message("controlsState").controlsState
  selfdrive = messaging.new_message("selfdriveState").selfdriveState
  car_state = messaging.new_message("carState").carState
  car_state_sp = messaging.new_message("carStateSP").carStateSP
  car_control = messaging.new_message("carControl").carControl
  vehicle_parameters = messaging.new_message("vehicleParameters").vehicleParameters
  gps_location = messaging.new_message("gpsLocation").gpsLocation
  live_map_data_sp = messaging.new_message("liveMapDataSP").liveMapDataSP
  model = messaging.new_message("modelV2").modelV2

  controls.longControlState = LongCtrlState.pid
  car_state.vEgo = v_ego
  car_state.vCruise = v_cruise * 3.6
  car_control.orientationNED = [0.0, pitch, 0.0]

  position = log.XYZTData.new_message()
  position.t = list(ModelConstants.T_IDXS)
  position.x = ((v_ego + 0.5) * np.array(ModelConstants.T_IDXS)).tolist()
  model.position = position
  velocity = log.XYZTData.new_message()
  velocity.x = ((v_ego + 0.5) * np.ones_like(ModelConstants.T_IDXS)).tolist()
  velocity.x[0] = v_ego
  model.velocity = velocity
  acceleration = log.XYZTData.new_message()
  acceleration.x = np.zeros_like(ModelConstants.T_IDXS).tolist()
  model.acceleration = acceleration
  model.action.desiredAcceleration = ACCEL_MAX
  model.meta.disengagePredictions.gasPressProbs = [throttle_probability] * 6

  return {
    "radarState": radar,
    "controlsState": controls,
    "selfdriveState": selfdrive,
    "carState": car_state,
    "carStateSP": car_state_sp,
    "carControl": car_control,
    "vehicleParameters": vehicle_parameters,
    "modelV2": model,
    "gpsLocation": gps_location,
    "liveMapDataSP": live_map_data_sp,
  }


def test_preap_cruise_ignores_model_throttle_suppression():
  CP, CP_SP = make_preap_params()
  planner = LongitudinalPlanner(CP, CP_SP, init_v=20.9)
  inputs = make_planner_inputs(
    v_ego=20.9,
    v_cruise=21.0,
    pitch=0.046,
    throttle_probability=0.15,
  )

  for _ in range(60):
    planner.update(inputs)

  assert planner.output_a_target > -0.05
  assert planner.allow_throttle
  assert planner._is_preap


@pytest.mark.parametrize(("brand", "fingerprint", "openpilot_longitudinal", "pcm_cruise"), [
  ("honda", "HONDA_CIVIC", True, False),
  ("tesla", "TESLA_MODEL_S_PREAP", False, True),
])
def test_non_vdas_modes_keep_model_throttle_suppression(
  brand, fingerprint, openpilot_longitudinal, pcm_cruise,
):
  CP, CP_SP = make_preap_params()
  CP.brand = brand
  CP.carFingerprint = fingerprint
  CP.openpilotLongitudinalControl = openpilot_longitudinal
  CP.pcmCruise = pcm_cruise
  planner = LongitudinalPlanner(CP, CP_SP, init_v=20.9)
  inputs = make_planner_inputs(
    v_ego=20.9,
    v_cruise=21.0,
    pitch=0.046,
    throttle_probability=0.15,
  )

  for _ in range(60):
    planner.update(inputs)

  assert not planner._is_preap
  assert not planner.allow_throttle


def test_e2e_accel_boost_lifts_passive_model_on_clear_road():
  CP, CP_SP = make_preap_params()
  v_ego = 15.0
  planner = LongitudinalPlanner(CP, CP_SP, init_v=v_ego, params=_FakeParams())
  inputs = make_planner_inputs(
    v_ego=v_ego,
    v_cruise=25.0,
    pitch=0.0,
    throttle_probability=1.0,
  )
  inputs["selfdriveState"].personality = log.LongitudinalPersonality.standard
  inputs["modelV2"].action.desiredAcceleration = 0.02
  inputs["modelV2"].position.t = list(ModelConstants.T_IDXS)
  inputs["modelV2"].position.x = ((v_ego + 3.0) * np.array(ModelConstants.T_IDXS)).tolist()

  for _ in range(40):
    planner.update(inputs)

  assert planner.output_a_target >= 0.14

  # When the model plan drops behind current speed, boost clears immediately and braking is preserved.
  inputs["modelV2"].position.x = ((v_ego - 1.0) * np.array(ModelConstants.T_IDXS)).tolist()
  for _ in range(15):
    planner.update(inputs)

  assert planner.accel_boost.bias_filter.x == 0.0
  assert planner.output_a_target == pytest.approx(0.02, abs=1e-6)

  inputs["modelV2"].action.desiredAcceleration = -0.8
  planner.update(inputs)
  assert planner.output_a_target == pytest.approx(-0.8, abs=1e-6)


def test_preap_adaptive_accel_ignores_vision_only_lead():
  CP, CP_SP = make_preap_params()
  v_ego = 10.0
  follow_limit = _get_preap_follow_limit(v_ego)
  assert follow_limit is not None and follow_limit < ACCEL_MAX

  def run_with_lead(*, radar: bool) -> LongitudinalPlanner:
    params = _FakeParams({"NAPAdaptiveAccel": True})
    planner = LongitudinalPlanner(CP, CP_SP, init_v=v_ego, params=params)
    inputs = make_planner_inputs(
      v_ego=v_ego,
      v_cruise=25.0,
      pitch=0.0,
      throttle_probability=1.0,
    )
    lead = inputs["radarState"].leadOne
    lead.present = True
    lead.radar = radar
    lead.dRel = 12.0
    lead.vLead = 12.0
    lead.aLeadK = 2.0
    lead.aLeadTau = 0.2
    for _ in range(30):
      planner.update(inputs)
    return planner

  radar_planner = run_with_lead(radar=True)
  vision_planner = run_with_lead(radar=False)

  assert radar_planner.output_a_target <= follow_limit + 1e-6
  assert vision_planner.output_a_target > follow_limit + 0.05


def _freeze_confirm_clock(monkeypatch) -> None:
  # A surviving release must still be inside the 0.5s confirm window when the prompt appears.
  import openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist as sla_mod
  monkeypatch.setattr(sla_mod.time, "monotonic", lambda: 1_000.0)


def _arm_speed_limit_assist(planner: LongitudinalPlanner) -> None:
  planner.sla.enabled = True
  planner.sla.is_metric = True
  planner.sla.update_params = lambda: None
  planner.resolver.policy = Policy.car_state_only
  planner.resolver.is_metric = True
  planner.resolver.offset_type = OffsetType.off
  planner.resolver.offset_value = 0
  planner.resolver.update_params = lambda: None
  planner.scc.vision.enabled = False
  planner.scc.map.enabled = False
  planner.scc.vision._update_params = lambda: None
  planner.scc.map.update_params = lambda: None


def _sla_planner(v_ego: float) -> LongitudinalPlanner:
  CP, CP_SP = make_preap_params()
  planner = LongitudinalPlanner(CP, CP_SP, init_v=v_ego, params=_FakeParams())
  _arm_speed_limit_assist(planner)
  return planner


def _speed_limit_inputs(*, v_ego: float, ceiling_kph: float, speed_limit_mps: float, long_on: bool):
  inputs = make_planner_inputs(
    v_ego=v_ego,
    v_cruise=ceiling_kph * CV.KPH_TO_MS,
    pitch=0.0,
    throttle_probability=1.0,
  )
  inputs["selfdriveState"].personality = log.LongitudinalPersonality.standard
  inputs["modelV2"].position.x = ((v_ego + 3.0) * np.array(ModelConstants.T_IDXS)).tolist()
  inputs["modelV2"].action.desiredAcceleration = ACCEL_MAX
  _apply_gentle_curve(inputs)
  _set_long(inputs, on=long_on, ceiling_kph=ceiling_kph, speed_limit_mps=speed_limit_mps)
  return inputs


def _apply_gentle_curve(inputs) -> None:
  curvature = 1.0 / _GENTLE_CURVE_RADIUS_M
  velocity = np.asarray(inputs["modelV2"].velocity.x, dtype=float)
  inputs["modelV2"].orientationRate.z = (curvature * velocity).tolist()
  inputs["controlsState"].curvature = curvature


def _set_long(inputs, *, on: bool, ceiling_kph: float, speed_limit_mps: float) -> None:
  inputs["carControl"].enabled = on
  inputs["carControl"].longActive = on
  inputs["controlsState"].longControlState = LongCtrlState.pid if on else LongCtrlState.off
  cruise_kph = ceiling_kph if on else 255.0
  inputs["carState"].vCruise = cruise_kph
  inputs["carState"].vCruiseCluster = cruise_kph
  inputs["carStateSP"].speedLimit = speed_limit_mps


def _step(planner: LongitudinalPlanner, inputs, toggle: int, long_active: bool) -> None:
  planner.sla.update_buttons(toggle, long_active=long_active)
  planner.update(inputs)


def _run_to_prompt(planner: LongitudinalPlanner, inputs, toggle: int) -> None:
  for _ in range(30):
    _step(planner, inputs, toggle, True)
    if planner.sla.is_active:
      break
  assert planner.sla.state == SpeedLimitAssistState.preActive
  assert not planner.sla.is_active


def test_preap_releases_while_long_off_do_not_confirm_on_reenable(monkeypatch):
  _freeze_confirm_clock(monkeypatch)
  v_ego = 20.0
  ceiling_kph = 108.0
  limit_mps = 15.0
  planner = _sla_planner(v_ego)
  inputs = _speed_limit_inputs(v_ego=v_ego, ceiling_kph=ceiling_kph, speed_limit_mps=limit_mps, long_on=False)
  # MAIN/setCruise plus both speed adjustments, all while longitudinal is off.
  off_toggle = SET_CRUISE_BIT | DECEL_BIT | ACCEL_BIT
  for _ in range(3):
    _step(planner, inputs, off_toggle, False)

  _set_long(inputs, on=True, ceiling_kph=ceiling_kph, speed_limit_mps=limit_mps)
  _run_to_prompt(planner, inputs, off_toggle)
  for _ in range(8):
    _step(planner, inputs, off_toggle, True)

  assert planner.sla.state == SpeedLimitAssistState.preActive
  assert planner.source == LongitudinalPlanSource.cruise
  assert planner.output_v_target == pytest.approx(ceiling_kph * CV.KPH_TO_MS)
  assert inputs["carState"].vCruise == ceiling_kph


def test_preap_engaging_setcruise_does_not_confirm_speed_limit(monkeypatch):
  _freeze_confirm_clock(monkeypatch)
  v_ego = 20.0
  ceiling_kph = 108.0
  limit_mps = 15.0
  planner = _sla_planner(v_ego)
  inputs = _speed_limit_inputs(v_ego=v_ego, ceiling_kph=ceiling_kph, speed_limit_mps=limit_mps, long_on=False)
  _step(planner, inputs, 0, False)

  # The release that re-enables long is already visible with long reported active, before the prompt exists.
  _set_long(inputs, on=True, ceiling_kph=ceiling_kph, speed_limit_mps=limit_mps)
  _run_to_prompt(planner, inputs, SET_CRUISE_BIT)
  for _ in range(8):
    _step(planner, inputs, SET_CRUISE_BIT, True)

  assert planner.sla.state == SpeedLimitAssistState.preActive
  assert not planner.sla.is_active
  assert planner.output_v_target == pytest.approx(ceiling_kph * CV.KPH_TO_MS)


def test_preap_held_main_release_does_not_accept_pending_lower_limit(monkeypatch):
  _freeze_confirm_clock(monkeypatch)
  v_ego = 20.0
  ceiling_kph = v_ego * CV.MS_TO_KPH
  limit_mps = 15.0
  planner = _sla_planner(v_ego)
  inputs = _speed_limit_inputs(v_ego=v_ego, ceiling_kph=ceiling_kph, speed_limit_mps=limit_mps, long_on=False)
  _step(planner, inputs, SET_CRUISE_BIT, False)  # first MAIN release

  # Longitudinal starts at 500 ms. Keep the second MAIN held until 1.2 s.
  _set_long(inputs, on=True, ceiling_kph=ceiling_kph, speed_limit_mps=limit_mps)
  for _ in range(round(0.7 / planner.dt)):
    _step(planner, inputs, SET_CRUISE_BIT, True)
  assert planner.sla.state == SpeedLimitAssistState.preActive

  _step(planner, inputs, 0, True)  # second MAIN release toggles setCruise back off
  assert planner.sla.state == SpeedLimitAssistState.preActive
  assert planner.source == LongitudinalPlanSource.cruise
  assert planner.output_v_target == pytest.approx(v_ego)

  _step(planner, inputs, DECEL_BIT, True)
  assert planner.sla.is_active
  assert planner.source == LongitudinalPlanSource.speedLimitAssist
  assert planner.output_v_target == pytest.approx(limit_mps)


def test_preap_fresh_minus_confirms_and_selects_lower_target():
  v_ego = 20.0
  ceiling_kph = 108.0
  limit_mps = 15.0
  ceiling_mps = ceiling_kph * CV.KPH_TO_MS

  confirmed = _sla_planner(v_ego)
  confirmed_inputs = _speed_limit_inputs(
    v_ego=v_ego, ceiling_kph=ceiling_kph, speed_limit_mps=limit_mps, long_on=True,
  )
  _run_to_prompt(confirmed, confirmed_inputs, 0)
  _step(confirmed, confirmed_inputs, DECEL_BIT, True)
  assert confirmed.sla.is_active
  for _ in range(40):
    _step(confirmed, confirmed_inputs, DECEL_BIT, True)

  assert confirmed.sla.is_active
  assert confirmed.source == LongitudinalPlanSource.speedLimitAssist
  assert confirmed.output_v_target == pytest.approx(limit_mps)
  assert confirmed.a_cruise < -0.2
  assert confirmed.output_a_target < -0.2
  assert confirmed_inputs["carState"].vCruise == ceiling_kph

  # Same road and model, no fresh accept: the plan keeps the manual ceiling and accelerates toward it.
  held = _sla_planner(v_ego)
  held_inputs = _speed_limit_inputs(
    v_ego=v_ego, ceiling_kph=ceiling_kph, speed_limit_mps=limit_mps, long_on=True,
  )
  for _ in range(50):
    _step(held, held_inputs, 0, True)
  assert held.sla.state == SpeedLimitAssistState.preActive
  assert held.source == LongitudinalPlanSource.cruise
  assert held.output_v_target == pytest.approx(ceiling_mps)
  assert held.a_cruise > 0.2
  assert held.output_a_target > 0.2


def test_preap_confirmed_limit_does_not_raise_manual_ceiling():
  v_ego = 20.0
  ceiling_kph = 54.0
  limit_mps = 25.0
  ceiling_mps = ceiling_kph * CV.KPH_TO_MS
  planner = _sla_planner(v_ego)
  inputs = _speed_limit_inputs(v_ego=v_ego, ceiling_kph=ceiling_kph, speed_limit_mps=limit_mps, long_on=True)
  _run_to_prompt(planner, inputs, 0)
  _step(planner, inputs, ACCEL_BIT, True)
  assert planner.sla.is_active
  for _ in range(40):
    _step(planner, inputs, ACCEL_BIT, True)

  assert planner.sla.is_active
  assert planner.source == LongitudinalPlanSource.cruise
  assert planner.output_v_target == pytest.approx(ceiling_mps)
  assert planner.output_v_target < limit_mps
  assert planner.a_cruise < -0.2
  assert planner.output_a_target < -0.2
  assert inputs["carState"].vCruise == ceiling_kph


@pytest.mark.parametrize("release", [DECEL_BIT, SET_CRUISE_BIT])
def test_non_preap_still_arms_confirm_from_release_while_long_off(release):
  CP, CP_SP = make_preap_params()
  CP.brand = "honda"
  CP.carFingerprint = "HONDA_CIVIC"
  planner = LongitudinalPlanner(CP, CP_SP, init_v=20.0, params=_FakeParams())
  assert not planner.sla._pedal_preap
  planner.sla.update_buttons(release, long_active=False)
  assert planner.sla._get_button_release(req_plus=False, req_minus=True)

