import numpy as np
import pytest

from openpilot.cereal import log, messaging
from opendbc.car import structs
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import (
  LongitudinalPlanner,
  _get_preap_follow_limit,
  get_max_accel,
)
from openpilot.selfdrive.modeld.constants import ModelConstants


class _FakeParams:
  def __init__(self, values=None):
    self._values = dict(values or {})

  def get(self, key, return_default=False):
    return self._values.get(key)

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
  live_parameters = messaging.new_message("liveParameters").liveParameters
  gps_location = messaging.new_message("gpsLocation").gpsLocation
  live_map_data_sp = messaging.new_message("liveMapDataSP").liveMapDataSP
  model = messaging.new_message("modelV2").modelV2

  controls.longControlState = LongCtrlState.pid
  car_state.vEgo = v_ego
  car_state.vCruise = v_cruise * 3.6
  car_control.orientationNED = [0.0, pitch, 0.0]

  position = log.XYZTData.new_message()
  position.x = ((v_ego + 0.5) * np.array(ModelConstants.T_IDXS)).tolist()
  model.position = position
  velocity = log.XYZTData.new_message()
  velocity.x = ((v_ego + 0.5) * np.ones_like(ModelConstants.T_IDXS)).tolist()
  velocity.x[0] = v_ego
  model.velocity = velocity
  acceleration = log.XYZTData.new_message()
  acceleration.x = np.zeros_like(ModelConstants.T_IDXS).tolist()
  model.acceleration = acceleration
  model.meta.disengagePredictions.gasPressProbs = [throttle_probability] * 6

  return {
    "radarState": radar,
    "controlsState": controls,
    "selfdriveState": selfdrive,
    "carState": car_state,
    "carStateSP": car_state_sp,
    "carControl": car_control,
    "liveParameters": live_parameters,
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
  assert planner.output_a_target < -0.5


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
  inputs["selfdriveState"].experimentalMode = True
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
  cruise_max = get_max_accel(v_ego)
  assert follow_limit is not None and follow_limit < cruise_max

  def run_with_lead(*, radar: bool) -> LongitudinalPlanner:
    params = _FakeParams({"NAPAdaptiveAccel": True, "NAPFollowDistance": 4})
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

  assert radar_planner.prev_accel_clip[1] == pytest.approx(follow_limit, abs=1e-4)
  assert radar_planner.output_a_target <= follow_limit + 1e-6
  assert vision_planner.prev_accel_clip[1] == pytest.approx(cruise_max, abs=1e-4)
  assert vision_planner.output_a_target > follow_limit + 0.05

