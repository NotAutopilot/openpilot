from types import SimpleNamespace
from typing import cast

import numpy as np
import pytest

from openpilot.cereal import log, messaging
from opendbc.car import structs
from opendbc.car.structs import car
from opendbc.car.tesla.preap import virtual_das
from opendbc.car.tesla.preap.constants import (
  PEDAL_LONG_K_BP,
  PEDAL_LONG_KI_V,
  PEDAL_LONG_KP_V,
  PEDAL_RAMP_RATE_DOWN,
  PEDAL_RAMP_RATE_UP,
)
from opendbc.car.tesla.preap.ff_table_default import (
  ACCEL_BP as FF_ACCEL_BP,
  DEFAULT_TABLE as FF_DEFAULT_TABLE,
  SPEED_BP as FF_SPEED_BP,
)
from opendbc.car.tesla.preap.nap_conf import PEDAL_DI_MIN
from opendbc.car.tesla.preap.virtual_das import GRAVITY, VirtualDAS, coast_di
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, RadarD
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib import longitudinal_planner
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  LongitudinalMpc,
  LongitudinalPlanSource,
  T_IDXS,
  get_safe_obstacle_distance,
  get_stopped_equivalence_factor,
  get_T_FOLLOW,
)
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.tests.test_following_distance import run_following_distance_simulation
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver
from openpilot.selfdrive.test.process_replay.process_replay import get_process_config


NAP_FOLLOW_SETTINGS = range(1, 8)
NAP_FOLLOW_TIMES_S = (0.7, 0.9, 1.1, 1.3, 1.5, 1.7, 1.9)
FOLLOW_TEST_SPEED_MPS = 25.0
STOP_DISTANCE_M = 6.0
FULL_LOOP_DT_S = 0.01
FULL_LOOP_PLANNER_DT_S = 0.05
FULL_LOOP_VDAS_DT_S = 0.02
FULL_LOOP_PLANT_DELAY_S = 0.40
FULL_LOOP_PLANT_TAU_S = 0.25
FULL_LOOP_MAX_PEDAL_DI = 50.0
_EMPIRICAL_SPEED_BP = np.asarray(FF_SPEED_BP, dtype=float)
_EMPIRICAL_SPEED_IDXS = np.arange(len(FF_SPEED_BP), dtype=float)
_EMPIRICAL_ACCEL_BP = np.asarray(FF_ACCEL_BP, dtype=float)
_EMPIRICAL_TABLE = np.asarray(FF_DEFAULT_TABLE, dtype=float)
FULL_LOOP_RECOVERY_END_S = 70.0
FULL_LOOP_UPHILL_RAMP_END_S = 72.0
FULL_LOOP_UPHILL_HOLD_END_S = 78.0
FULL_LOOP_CREST_RAMP_END_S = 80.0
FULL_LOOP_CREST_HOLD_END_S = 86.0
FULL_LOOP_ROLLING_RAMP_END_S = 88.0
FULL_LOOP_DURATION_S = 100.0
FULL_LOOP_UPHILL_PITCH_RAD = float(np.deg2rad(4.0))
FULL_LOOP_CREST_PITCH_RAD = float(np.deg2rad(-3.0))
FULL_LOOP_ROLLING_PITCH_RAD = float(np.deg2rad(2.0))
FULL_LOOP_GRADE_SETTLING_S = (
  FULL_LOOP_PLANT_DELAY_S + FULL_LOOP_PLANT_TAU_S + 3.0 * virtual_das.PITCH_HP_RC2
)


class _PlannerInputs(dict):
  logMonoTime = {"modelV2": 0}

  @staticmethod
  def all_checks(service_list=None):
    return True


class _CapturingPubMaster:
  def send(self, service, message):
    if service == "longitudinalPlanSP":
      return
    assert service == "longitudinalPlan"
    self.message = message


class _MutablePlannerParams:
  def __init__(self, nap_follow_dist, adaptive_accel=False):
    self.nap_follow_dist = nap_follow_dist
    self.adaptive_accel = adaptive_accel

  def __bool__(self):
    return False

  def get(self, key, return_default=False):
    assert return_default
    assert key == "NAPFollowDistance"
    return self.nap_follow_dist

  def get_bool(self, key):
    assert key == "NAPAdaptiveAccel"
    return self.adaptive_accel


class _ConstantAccelerationMpc:
  def __init__(self, speed_mps, acceleration_mps2):
    self.v_solution = speed_mps + acceleration_mps2 * T_IDXS
    self.a_solution = np.full(len(T_IDXS), acceleration_mps2)
    self.j_solution = np.zeros(len(T_IDXS) - 1)
    self.params = np.zeros((len(T_IDXS), 6))
    self.source = LongitudinalPlanSource.cruise
    self.crash_cnt = 0
    self.solve_time = 0.0
    self.captured_t_follow = None

  @staticmethod
  def set_weights(prev_accel_constraint, personality):
    pass

  @staticmethod
  def set_cur_state(speed_mps, acceleration_mps2):
    pass

  def update(self, model_v2, radar_state, personality=log.LongitudinalPersonality.standard, t_follow=None):
    self.captured_t_follow = t_follow
    self.params[:, 4] = t_follow


def _make_preap_params():
  params = structs.CarParams()
  params.brand = "tesla"
  params.carFingerprint = "TESLA_MODEL_S_PREAP"
  params.openpilotLongitudinalControl = True
  params.pcmCruise = False
  params.steerRatio = 15.75
  params.wheelbase = 2.959
  params.longitudinalTuning.kiBP = list(PEDAL_LONG_K_BP)
  params.longitudinalTuning.kiV = list(PEDAL_LONG_KI_V)
  try:
    params.longitudinalTuning.kf = 1.0
  except AttributeError:
    pass
  try:
    params.vEgoStarting = 0.1
  except AttributeError:
    pass
  return params


def _cp_sp():
  return structs.CarParamsSP()


def _make_planner_inputs(speed_mps):
  radar = messaging.new_message("radarState").radarState
  controls = messaging.new_message("controlsState").controlsState
  selfdrive = messaging.new_message("selfdriveState").selfdriveState
  car_state = messaging.new_message("carState").carState
  car_control = messaging.new_message("carControl").carControl
  vehicle_parameters = messaging.new_message("vehicleParameters").vehicleParameters
  car_state_sp = messaging.new_message("carStateSP").carStateSP
  live_map_data_sp = messaging.new_message("liveMapDataSP").liveMapDataSP
  gps_location = messaging.new_message("gpsLocation").gpsLocation
  model = messaging.new_message("modelV2").modelV2

  controls.longControlState = LongCtrlState.pid
  selfdrive.personality = log.LongitudinalPersonality.standard
  car_state.vEgo = speed_mps
  car_state.vCruise = speed_mps * 3.6
  car_control.orientationNED = [0.0, 0.0, 0.0]

  model.position.t = list(ModelConstants.T_IDXS)
  model.position.x = (speed_mps * np.array(ModelConstants.T_IDXS)).tolist()
  model.velocity.x = (speed_mps * np.ones_like(ModelConstants.T_IDXS)).tolist()
  model.acceleration.x = np.zeros_like(ModelConstants.T_IDXS).tolist()
  model.action.desiredAcceleration = longitudinal_planner.ACCEL_MAX
  model.meta.disengagePredictions.gasPressProbs = [1.0] * 6

  return _PlannerInputs({
    "radarState": radar,
    "controlsState": controls,
    "selfdriveState": selfdrive,
    "carState": car_state,
    "carControl": car_control,
    "vehicleParameters": vehicle_parameters,
    "modelV2": model,
    "carStateSP": car_state_sp,
    "liveMapDataSP": live_map_data_sp,
    "gpsLocation": gps_location,
  })


def _physical_lead_distance(v_ego, v_lead, t_follow, obstacle_ratio):
  safe_obstacle_distance = get_safe_obstacle_distance(v_ego, t_follow)
  lead_obstacle_distance = obstacle_ratio * safe_obstacle_distance
  return lead_obstacle_distance - get_stopped_equivalence_factor(max(v_lead, 0.0))


def _full_loop_pitch(elapsed_s):
  if elapsed_s < FULL_LOOP_RECOVERY_END_S:
    return 0.0
  if elapsed_s < FULL_LOOP_UPHILL_RAMP_END_S:
    return FULL_LOOP_UPHILL_PITCH_RAD * (
      (elapsed_s - FULL_LOOP_RECOVERY_END_S) /
      (FULL_LOOP_UPHILL_RAMP_END_S - FULL_LOOP_RECOVERY_END_S)
    )
  if elapsed_s < FULL_LOOP_UPHILL_HOLD_END_S:
    return FULL_LOOP_UPHILL_PITCH_RAD
  if elapsed_s < FULL_LOOP_CREST_RAMP_END_S:
    ramp_fraction = (
      (elapsed_s - FULL_LOOP_UPHILL_HOLD_END_S) /
      (FULL_LOOP_CREST_RAMP_END_S - FULL_LOOP_UPHILL_HOLD_END_S)
    )
    return FULL_LOOP_UPHILL_PITCH_RAD + ramp_fraction * (
      FULL_LOOP_CREST_PITCH_RAD - FULL_LOOP_UPHILL_PITCH_RAD
    )
  if elapsed_s < FULL_LOOP_CREST_HOLD_END_S:
    return FULL_LOOP_CREST_PITCH_RAD
  if elapsed_s < FULL_LOOP_ROLLING_RAMP_END_S:
    ramp_fraction = (
      (elapsed_s - FULL_LOOP_CREST_HOLD_END_S) /
      (FULL_LOOP_ROLLING_RAMP_END_S - FULL_LOOP_CREST_HOLD_END_S)
    )
    return FULL_LOOP_CREST_PITCH_RAD + ramp_fraction * (
      FULL_LOOP_ROLLING_PITCH_RAD - FULL_LOOP_CREST_PITCH_RAD
    )
  return FULL_LOOP_ROLLING_PITCH_RAD


def _empirical_plant_accel(pedal_di: float, v_ego: float) -> float:
  """Inverse of FF_DEFAULT_TABLE mapping (pedal_di, v_ego) -> flat-road net acceleration."""
  si = float(np.interp(v_ego, _EMPIRICAL_SPEED_BP, _EMPIRICAL_SPEED_IDXS))
  si_lo = int(si)
  sf = si - si_lo
  if sf == 0.0 or si_lo + 1 >= len(_EMPIRICAL_SPEED_BP):
    di_row = _EMPIRICAL_TABLE[si_lo]
  else:
    di_row = _EMPIRICAL_TABLE[si_lo] + sf * (_EMPIRICAL_TABLE[si_lo + 1] - _EMPIRICAL_TABLE[si_lo])
  return float(np.interp(pedal_di, di_row, _EMPIRICAL_ACCEL_BP))


def _run_full_closed_loop_following(
    monkeypatch,
    nap_follow_dist=7,
    grade_compensation_scale=1.0,
    dc_pitch_bias_rad=0.0,
):
  monkeypatch.setattr(
    virtual_das,
    "nap_conf",
    SimpleNamespace(get_pedal_profile_values=lambda: [FULL_LOOP_MAX_PEDAL_DI] * len(virtual_das.PEDAL_BP)),
  )

  speed_mps = FOLLOW_TEST_SPEED_MPS
  acceleration_mps2 = 0.0
  ego_distance_m = 0.0
  lead_distance_m = 20.0
  lead_speed_mps = FOLLOW_TEST_SPEED_MPS
  pedal_di = coast_di(speed_mps)
  planner_target_mps2 = 0.0
  vdas_target_mps2 = 0.0

  params = _MutablePlannerParams(nap_follow_dist=nap_follow_dist, adaptive_accel=True)
  car_params = _make_preap_params()
  car_params.longitudinalActuatorDelay = FULL_LOOP_PLANT_DELAY_S
  planner = LongitudinalPlanner(car_params, _cp_sp(), init_v=speed_mps, params=params)
  long_control = LongControl(car_params, _cp_sp())
  vdas = VirtualDAS(dt=FULL_LOOP_VDAS_DT_S)
  vdas.reset(measured_accel=acceleration_mps2, commanded_accel=0.0)
  if grade_compensation_scale != 1.0:
    grade_estimator_update = vdas.grade_estimator.update

    def scaled_grade_estimator_update(orientation_ned):
      return grade_compensation_scale * grade_estimator_update(orientation_ned)

    vdas.grade_estimator.update = scaled_grade_estimator_update

  delay_steps = round(FULL_LOOP_PLANT_DELAY_S / FULL_LOOP_DT_S)
  delayed_pedals_di = [pedal_di] * delay_steps
  plant_alpha = FULL_LOOP_DT_S / (FULL_LOOP_PLANT_TAU_S + FULL_LOOP_DT_S)
  planner_interval_steps = round(FULL_LOOP_PLANNER_DT_S / FULL_LOOP_DT_S)
  vdas_interval_steps = round(FULL_LOOP_VDAS_DT_S / FULL_LOOP_DT_S)
  samples = []
  pedal_samples = []

  for step in range(round(FULL_LOOP_DURATION_S / FULL_LOOP_DT_S)):
    elapsed_s = step * FULL_LOOP_DT_S
    pitch_rad = _full_loop_pitch(elapsed_s)
    observed_pitch_rad = pitch_rad + dc_pitch_bias_rad
    gap_m = lead_distance_m - ego_distance_m

    if step % planner_interval_steps == 0:
      inputs = _make_planner_inputs(float(speed_mps))
      inputs["carState"].aEgo = float(acceleration_mps2)
      inputs["carState"].vCruise = lead_speed_mps * 3.6
      inputs["carControl"].orientationNED = [0.0, observed_pitch_rad, 0.0]
      lead = inputs["radarState"].leadOne
      lead.present = True
      lead.radar = True
      lead.dRel = float(max(gap_m, 0.0))
      lead.vRel = float(lead_speed_mps - speed_mps)
      lead.vLead = lead_speed_mps
      lead.vLeadK = lead_speed_mps
      lead.aLeadK = 0.0
      lead.aLeadTau = 1.5
      lead.modelProb = 1.0
      planner.update(inputs)
      planner_target_mps2 = float(planner.output_a_target)

    state = car.CarState.new_message()
    state.vEgo = float(speed_mps)
    state.aEgo = float(acceleration_mps2)
    state.brakePressed = False
    state.cruiseState.standstill = False
    vdas_target_mps2 = float(long_control.update(
      active=True,
      CS=state,
      a_target=planner_target_mps2,
      should_stop=planner.output_should_stop,
      accel_limits=(-1.5, 0.8),
    ))

    if step % vdas_interval_steps == 0:
      pedal_di = vdas.update(
        vdas_target_mps2,
        v_ego=speed_mps,
        prev_pedal_di=pedal_di,
        a_ego=acceleration_mps2,
        freeze_integrator=False,
        orientation_ned=[0.0, observed_pitch_rad, 0.0],
      )
      pedal_samples.append(pedal_di)

    applied_pedal_di = delayed_pedals_di.pop(0)
    delayed_pedals_di.append(pedal_di)
    grade_acceleration_mps2 = GRAVITY * np.sin(pitch_rad)
    plant_target_mps2 = _empirical_plant_accel(applied_pedal_di, speed_mps) - grade_acceleration_mps2
    acceleration_mps2 += plant_alpha * (plant_target_mps2 - acceleration_mps2)
    speed_mps = max(0.0, speed_mps + acceleration_mps2 * FULL_LOOP_DT_S)
    ego_distance_m += speed_mps * FULL_LOOP_DT_S
    lead_distance_m += lead_speed_mps * FULL_LOOP_DT_S

    samples.append((
      elapsed_s,
      lead_distance_m - ego_distance_m,
      speed_mps,
      acceleration_mps2,
      planner_target_mps2,
      vdas_target_mps2,
      pitch_rad,
    ))

  return np.array(samples), np.array(pedal_samples)


@pytest.mark.parametrize(("lead_speed", "obstacle_ratio", "expected_strength"), [
  (30.0, 1.0, 1.0),
  (30.0, 1.2, 1.0),
  (30.0, 1.35, 0.5),
  (30.0, 1.5, 0.0),
  (20.0, 1.35, 0.5),
  (-5.0, 1.35, 0.5),
])
def test_preap_follow_cap_uses_obstacle_equivalent_distance(lead_speed, obstacle_ratio, expected_strength):
  speed_mps = 30.0
  t_follow = 1.9
  lead_distance = _physical_lead_distance(speed_mps, lead_speed, t_follow, obstacle_ratio)

  cap_strength = longitudinal_planner.get_preap_follow_cap_strength(
    speed_mps,
    lead_distance,
    lead_speed,
    t_follow,
  )

  assert cap_strength == pytest.approx(expected_strength)


def test_planner_adaptive_cap_changes_the_delivered_acceleration_for_unequal_speed_lead():
  speed_mps = 30.0
  lead_speed_mps = 35.0
  obstacle_ratio = 1.35
  t_follow = 1.9
  params = _MutablePlannerParams(nap_follow_dist=7, adaptive_accel=True)
  planner = LongitudinalPlanner(_make_preap_params(), _cp_sp(), init_v=speed_mps, params=params)
  fake_mpc = _ConstantAccelerationMpc(speed_mps, acceleration_mps2=2.0)
  planner.mpc = cast(LongitudinalMpc, fake_mpc)
  inputs = _make_planner_inputs(speed_mps)
  inputs["carState"].vCruise = (speed_mps + 10.0) * 3.6
  lead = inputs["radarState"].leadOne
  lead.present = True
  lead.radar = True
  lead.dRel = _physical_lead_distance(speed_mps, lead_speed_mps, t_follow, obstacle_ratio)
  lead.vLead = lead_speed_mps

  for _ in range(45):
    planner.update(inputs)

  open_road_limit = longitudinal_planner.ACCEL_MAX
  follow_limit = longitudinal_planner._get_preap_follow_limit(speed_mps)
  cap_strength = longitudinal_planner.get_preap_follow_cap_strength(
    speed_mps,
    lead.dRel,
    lead_speed_mps,
    t_follow,
  )
  expected_adaptive_limit = open_road_limit * (1.0 - cap_strength) + follow_limit * cap_strength

  assert cap_strength == pytest.approx(0.5)
  assert planner.mpc.captured_t_follow == t_follow
  assert planner.output_a_target == pytest.approx(expected_adaptive_limit)
  assert planner.output_a_target < open_road_limit


def test_planner_publishes_the_follow_policy_used_by_mpc():
  params = _MutablePlannerParams(nap_follow_dist=1)
  planner = LongitudinalPlanner(_make_preap_params(), _cp_sp(), init_v=FOLLOW_TEST_SPEED_MPS, params=params)
  inputs = _make_planner_inputs(FOLLOW_TEST_SPEED_MPS)
  publisher = _CapturingPubMaster()

  params.nap_follow_dist = 7
  planner._frame = 19
  planner.update(inputs)
  planner.publish(inputs, publisher)

  plan = publisher.message.longitudinalPlan
  assert plan.napFollowDistance == 7
  assert plan.tFollow == pytest.approx(1.9)
  assert planner.t_follow == 1.9
  assert np.all(planner.mpc.params[:, 4] == planner.t_follow)
  assert plan.tFollow == pytest.approx(planner.t_follow, abs=1e-6)


@pytest.mark.parametrize("nap_follow_dist", [-1, 0, 8])
def test_invalid_nap_follow_setting_publishes_zero_and_uses_personality(nap_follow_dist):
  params = _MutablePlannerParams(nap_follow_dist)
  planner = LongitudinalPlanner(_make_preap_params(), _cp_sp(), init_v=FOLLOW_TEST_SPEED_MPS, params=params)
  inputs = _make_planner_inputs(FOLLOW_TEST_SPEED_MPS)
  publisher = _CapturingPubMaster()

  planner.update(inputs)
  planner.publish(inputs, publisher)

  plan = publisher.message.longitudinalPlan
  assert plan.napFollowDistance == 0
  assert planner.t_follow == get_T_FOLLOW(log.LongitudinalPersonality.standard)
  assert np.all(planner.mpc.params[:, 4] == planner.t_follow)
  assert plan.tFollow == pytest.approx(planner.t_follow, abs=1e-6)


def test_non_preap_planner_publishes_zero_and_uses_personality():
  planner_params = _make_preap_params()
  planner_params.brand = "honda"
  planner_params.carFingerprint = "HONDA_CIVIC"
  planner = LongitudinalPlanner(planner_params, _cp_sp(), init_v=FOLLOW_TEST_SPEED_MPS)
  inputs = _make_planner_inputs(FOLLOW_TEST_SPEED_MPS)
  inputs["selfdriveState"].personality = log.LongitudinalPersonality.relaxed
  publisher = _CapturingPubMaster()

  planner.update(inputs)
  planner.publish(inputs, publisher)

  plan = publisher.message.longitudinalPlan
  assert plan.napFollowDistance == 0
  assert planner.t_follow == get_T_FOLLOW(log.LongitudinalPersonality.relaxed)
  assert np.all(planner.mpc.params[:, 4] == planner.t_follow)
  assert plan.tFollow == pytest.approx(planner.t_follow, abs=1e-6)


def test_process_replay_ignores_additive_follow_policy_telemetry():
  ignored_fields = get_process_config("plannerd").ignore

  assert "longitudinalPlan.napFollowDistance" in ignored_fields
  assert "longitudinalPlan.tFollow" in ignored_fields


def test_nap_follow_setting_map_and_physical_gaps_are_strictly_monotonic():
  actual_follow_times = [get_T_FOLLOW(nap_follow_dist=setting) for setting in NAP_FOLLOW_SETTINGS]
  physical_gaps = [t_follow * FOLLOW_TEST_SPEED_MPS + STOP_DISTANCE_M for t_follow in actual_follow_times]

  assert actual_follow_times == list(NAP_FOLLOW_TIMES_S)
  assert np.all(np.diff(physical_gaps) > 0.0)


def test_nap_follow_settings_control_monotonic_maneuver_gaps():
  steady_gaps = [
    run_following_distance_simulation(
      FOLLOW_TEST_SPEED_MPS,
      t_end=80.0,
      nap_follow_dist=nap_follow_dist,
    )
    for nap_follow_dist in NAP_FOLLOW_SETTINGS
  ]
  expected_gaps = [
    t_follow * FOLLOW_TEST_SPEED_MPS + STOP_DISTANCE_M
    for t_follow in NAP_FOLLOW_TIMES_S
  ]

  assert steady_gaps == pytest.approx(expected_gaps, abs=0.5)
  assert np.all(np.diff(steady_gaps) > 0.0)


def test_max_follow_setting_recovers_from_a_close_lead_without_closing_first():
  maneuver = Maneuver(
    "max follow recovery",
    duration=60.0,
    initial_speed=FOLLOW_TEST_SPEED_MPS,
    lead_relevancy=True,
    initial_distance_lead=20.0,
    speed_lead_values=[FOLLOW_TEST_SPEED_MPS],
    breakpoints=[0.0],
    e2e=False,
    nap_follow_dist=7,
  )

  valid, output = maneuver.evaluate()
  assert valid
  assert np.min(output[:, 6]) >= 19.5
  assert output[-1, 6] == pytest.approx(53.5, abs=0.5)
  assert output[-1, 3] == pytest.approx(FOLLOW_TEST_SPEED_MPS, abs=0.1)


def test_max_follow_full_closed_loop_recovers_gap_with_production_fallback(monkeypatch):
  samples, pedal_samples = _run_full_closed_loop_following(monkeypatch, nap_follow_dist=7)
  disabled_grade_samples, _ = _run_full_closed_loop_following(
    monkeypatch,
    nap_follow_dist=7,
    grade_compensation_scale=0.0,
  )
  elapsed_s, gaps_m, speeds_mps, accelerations_mps2, planner_targets_mps2, vdas_targets_mps2, _ = samples.T
  disabled_grade_speeds_mps = disabled_grade_samples[:, 2]
  disabled_grade_accels_mps2 = disabled_grade_samples[:, 3]
  desired_gap_m = get_T_FOLLOW(nap_follow_dist=7) * FOLLOW_TEST_SPEED_MPS + STOP_DISTANCE_M
  recovery_window = (elapsed_s >= FULL_LOOP_RECOVERY_END_S - 5.0) & (elapsed_s < FULL_LOOP_RECOVERY_END_S)
  grade_window = elapsed_s >= FULL_LOOP_RECOVERY_END_S
  settled_rolling_window = elapsed_s >= FULL_LOOP_ROLLING_RAMP_END_S + FULL_LOOP_GRADE_SETTLING_S
  final_speed_window = elapsed_s >= FULL_LOOP_DURATION_S - 2.0

  assert np.min(gaps_m) >= 19.5
  assert np.mean(gaps_m[recovery_window]) == pytest.approx(desired_gap_m, abs=2.0)
  assert np.mean(speeds_mps[recovery_window]) == pytest.approx(FOLLOW_TEST_SPEED_MPS, abs=0.2)
  assert gaps_m[-1] >= desired_gap_m - 2.0
  assert np.mean(speeds_mps[final_speed_window]) == pytest.approx(FOLLOW_TEST_SPEED_MPS, abs=0.6)
  assert np.max(speeds_mps[settled_rolling_window]) <= FOLLOW_TEST_SPEED_MPS + 0.1

  assert np.min(accelerations_mps2) >= -1.0
  assert np.max(accelerations_mps2) <= 0.85
  assert np.max(np.abs(np.diff(accelerations_mps2) / FULL_LOOP_DT_S)) <= 1.5
  assert np.max(np.diff(pedal_samples)) <= PEDAL_RAMP_RATE_UP + 1e-9
  assert np.min(np.diff(pedal_samples)) >= -PEDAL_RAMP_RATE_DOWN - 1e-9
  assert np.min(pedal_samples) >= PEDAL_DI_MIN
  assert np.max(pedal_samples) <= FULL_LOOP_MAX_PEDAL_DI
  assert np.max(np.abs(planner_targets_mps2 - vdas_targets_mps2)) <= 1e-9

  compensated_speed_error = np.trapezoid(
    np.abs(speeds_mps[grade_window] - FOLLOW_TEST_SPEED_MPS),
    elapsed_s[grade_window],
  )
  disabled_speed_error = np.trapezoid(
    np.abs(disabled_grade_speeds_mps[grade_window] - FOLLOW_TEST_SPEED_MPS),
    elapsed_s[grade_window],
  )
  assert np.max(np.abs(speeds_mps[grade_window] - FOLLOW_TEST_SPEED_MPS)) <= 1.75
  assert compensated_speed_error < disabled_speed_error
  assert np.max(np.abs(accelerations_mps2[grade_window])) < np.max(np.abs(disabled_grade_accels_mps2[grade_window]))


def test_plant_aligned_full_closed_loop_grade_compensation_holds_speed(monkeypatch):
  unbiased_samples, _ = _run_full_closed_loop_following(
    monkeypatch,
    nap_follow_dist=7,
  )
  biased_samples, _ = _run_full_closed_loop_following(
    monkeypatch,
    nap_follow_dist=7,
    dc_pitch_bias_rad=float(np.deg2rad(2.0)),
  )
  elapsed_s, gaps_m, speeds_mps, accelerations_mps2, _, vdas_targets_mps2, pitches_rad = biased_samples.T
  unbiased_speeds_mps = unbiased_samples[:, 2]
  desired_gap_m = get_T_FOLLOW(nap_follow_dist=7) * FOLLOW_TEST_SPEED_MPS + STOP_DISTANCE_M
  uphill_window = (
    (elapsed_s >= FULL_LOOP_UPHILL_RAMP_END_S + FULL_LOOP_GRADE_SETTLING_S)
    & (elapsed_s < FULL_LOOP_UPHILL_HOLD_END_S)
  )
  crest_window = (
    (elapsed_s >= FULL_LOOP_CREST_RAMP_END_S + FULL_LOOP_GRADE_SETTLING_S)
    & (elapsed_s < FULL_LOOP_CREST_HOLD_END_S)
  )
  rolling_window = elapsed_s >= FULL_LOOP_ROLLING_RAMP_END_S + FULL_LOOP_GRADE_SETTLING_S

  assert np.min(gaps_m) >= 19.5
  assert gaps_m[-1] >= desired_gap_m - 2.0
  assert np.max(np.abs(speeds_mps[elapsed_s >= FULL_LOOP_RECOVERY_END_S] - unbiased_speeds_mps[elapsed_s >= FULL_LOOP_RECOVERY_END_S])) <= 0.05
  for window, expected_pitch_rad, max_speed_dev in (
    (uphill_window, FULL_LOOP_UPHILL_PITCH_RAD, 1.75),
    (crest_window, FULL_LOOP_CREST_PITCH_RAD, 1.75),
    (rolling_window, FULL_LOOP_ROLLING_PITCH_RAD, 1.25),
  ):
    assert pitches_rad[window] == pytest.approx(np.full(np.count_nonzero(window), expected_pitch_rad))
    assert np.min(speeds_mps[window]) >= FOLLOW_TEST_SPEED_MPS - max_speed_dev
    assert np.max(speeds_mps[window]) <= FOLLOW_TEST_SPEED_MPS + max_speed_dev

  settled_rolling_tracking = elapsed_s >= FULL_LOOP_DURATION_S - 2.0
  assert np.mean(np.abs(
    accelerations_mps2[settled_rolling_tracking] - vdas_targets_mps2[settled_rolling_tracking]
  )) <= 0.12


def test_vision_only_noisy_lead_following_stays_bounded(monkeypatch):
  monkeypatch.setattr(
    virtual_das,
    "nap_conf",
    SimpleNamespace(get_pedal_profile_values=lambda: [FULL_LOOP_MAX_PEDAL_DI] * len(virtual_das.PEDAL_BP)),
  )

  rng = np.random.default_rng(20261207)
  duration_s = 60.0
  v_ego = 22.0
  v_lead = 22.0
  a_ego = 0.0
  ego_x = 0.0
  nap_follow_dist = 5
  lead_x = float(get_T_FOLLOW(nap_follow_dist=nap_follow_dist) * v_ego + STOP_DISTANCE_M)
  pedal_di = coast_di(v_ego)
  n_lead_pts = len(ModelConstants.LEAD_T_IDXS)

  car_params = _make_preap_params()
  car_params.longitudinalActuatorDelay = FULL_LOOP_PLANT_DELAY_S
  car_params_sp = _cp_sp()
  params = _MutablePlannerParams(nap_follow_dist=nap_follow_dist, adaptive_accel=True)
  planner = LongitudinalPlanner(car_params, car_params_sp, init_v=v_ego, params=params)
  long_control = LongControl(car_params, car_params_sp)
  vdas = VirtualDAS(dt=FULL_LOOP_VDAS_DT_S)
  vdas.reset(measured_accel=0.0, commanded_accel=0.0)

  services = ["modelV2", "carState", "radarTracks"]
  radard_sm = messaging.SubMaster(services, ignore_alive=services, ignore_avg_freq=services)
  radar_d = RadarD(car_params, car_params_sp)

  delay_steps = round(FULL_LOOP_PLANT_DELAY_S / FULL_LOOP_DT_S)
  delayed_pedals_di = [pedal_di] * delay_steps
  plant_alpha = FULL_LOOP_DT_S / (FULL_LOOP_PLANT_TAU_S + FULL_LOOP_DT_S)
  planner_interval_steps = round(FULL_LOOP_PLANNER_DT_S / FULL_LOOP_DT_S)
  vdas_interval_steps = round(FULL_LOOP_VDAS_DT_S / FULL_LOOP_DT_S)
  dc_pitch_bias_rad = float(np.deg2rad(1.5))

  planner_target_mps2 = 0.0
  a_targets = []
  a_egos = []
  d_rels = []
  lead_present_flags = []
  lead_radar_flags = []

  for step in range(round(duration_s / FULL_LOOP_DT_S)):
    elapsed_s = step * FULL_LOOP_DT_S
    true_pitch_rad = float(np.deg2rad(3.0) * np.sin(2.0 * np.pi * elapsed_s / 30.0))
    observed_pitch_rad = true_pitch_rad + dc_pitch_bias_rad
    true_gap_m = max(lead_x - ego_x, 0.5)

    if step % planner_interval_steps == 0:
      planner_frame = step // planner_interval_steps
      in_prob_drop = (planner_frame >= 40) and ((planner_frame % 80) < 4)
      vision_prob = 0.20 if in_prob_drop else 0.95
      noisy_d_rel = float(max(true_gap_m + float(rng.normal(0.0, 1.91)), 1.0))
      noisy_v_lead = float(max(v_lead + float(rng.normal(0.0, 0.72)), 0.0))
      noisy_a_lead = float(rng.normal(0.0, 0.33))

      model_msg = messaging.new_message("modelV2")
      model_msg.logMonoTime = int((elapsed_s + 1.0) * 1e9)
      model_msg.modelV2.position.t = list(ModelConstants.T_IDXS)
      model_msg.modelV2.position.x = (v_ego * np.array(ModelConstants.T_IDXS)).tolist()
      model_msg.modelV2.velocity.x = (v_ego * np.ones_like(ModelConstants.T_IDXS)).tolist()
      model_msg.modelV2.acceleration.x = np.zeros_like(ModelConstants.T_IDXS).tolist()
      model_msg.modelV2.action.desiredAcceleration = longitudinal_planner.ACCEL_MAX
      model_msg.modelV2.meta.disengagePredictions.gasPressProbs = [1.0] * 6
      leads = model_msg.modelV2.init("leadsV3", 2)
      leads[0].prob = vision_prob
      leads[0].x = [float(noisy_d_rel + RADAR_TO_CAMERA)] * n_lead_pts
      leads[0].xStd = [3.0] * n_lead_pts
      leads[0].y = [0.0] * n_lead_pts
      leads[0].yStd = [1.0] * n_lead_pts
      leads[0].v = [noisy_v_lead] * n_lead_pts
      leads[0].vStd = [2.0] * n_lead_pts
      leads[0].a = [noisy_a_lead] * n_lead_pts
      leads[1].prob = 0.0
      leads[1].x = [float(100.0 + RADAR_TO_CAMERA)] * n_lead_pts
      leads[1].xStd = [5.0] * n_lead_pts
      leads[1].y = [0.0] * n_lead_pts
      leads[1].yStd = [1.0] * n_lead_pts
      leads[1].v = [float(v_lead)] * n_lead_pts
      leads[1].vStd = [2.0] * n_lead_pts
      leads[1].a = [0.0] * n_lead_pts

      cs_msg = messaging.new_message("carState")
      cs_msg.logMonoTime = int((elapsed_s + 1.0) * 1e9)
      cs_msg.carState.vEgo = float(v_ego)
      cs_msg.carState.aEgo = float(a_ego)
      cs_msg.carState.vCruise = float((v_lead + 5.0) * 3.6)

      radard_sm.update_msgs(elapsed_s + 1.0, [model_msg.as_reader(), cs_msg.as_reader()])
      radar_d.update(radard_sm, radard_sm["radarTracks"])
      radar_state = radar_d.radar_state
      lead_present_flags.append(radar_state.leadOne.present)
      lead_radar_flags.append(radar_state.leadOne.radar)

      inputs = _make_planner_inputs(float(v_ego))
      inputs["radarState"] = radar_state
      inputs["modelV2"] = model_msg.modelV2
      inputs["carState"].aEgo = float(a_ego)
      inputs["carState"].vCruise = float((v_lead + 5.0) * 3.6)
      inputs["carControl"].orientationNED = [0.0, observed_pitch_rad, 0.0]
      planner.update(inputs)
      planner_target_mps2 = float(planner.output_a_target)

    state = car.CarState.new_message()
    state.vEgo = float(v_ego)
    state.aEgo = float(a_ego)
    state.brakePressed = False
    state.cruiseState.standstill = False
    vdas_target_mps2 = float(long_control.update(
      active=True,
      CS=state,
      a_target=planner_target_mps2,
      should_stop=planner.output_should_stop,
      accel_limits=(-1.5, 0.8),
    ))

    if step % vdas_interval_steps == 0:
      pedal_di = vdas.update(
        vdas_target_mps2,
        v_ego=v_ego,
        prev_pedal_di=pedal_di,
        a_ego=a_ego,
        freeze_integrator=False,
        orientation_ned=[0.0, observed_pitch_rad, 0.0],
      )

    applied_pedal_di = delayed_pedals_di.pop(0)
    delayed_pedals_di.append(pedal_di)
    plant_target_mps2 = _empirical_plant_accel(applied_pedal_di, v_ego) - GRAVITY * np.sin(true_pitch_rad)
    a_ego += plant_alpha * (plant_target_mps2 - a_ego)
    v_ego = max(0.0, v_ego + a_ego * FULL_LOOP_DT_S)
    ego_x += v_ego * FULL_LOOP_DT_S
    lead_x += v_lead * FULL_LOOP_DT_S

    if elapsed_s >= 5.0:
      a_targets.append(planner_target_mps2)
      a_egos.append(a_ego)
      d_rels.append(lead_x - ego_x)

  track_rmse = float(np.sqrt(np.mean((np.asarray(a_targets) - np.asarray(a_egos)) ** 2)))
  std_d_rel = float(np.std(d_rels))

  assert all(lead_present_flags)
  assert not any(lead_radar_flags)
  assert track_rmse < 0.22
  assert std_d_rel < 10.0


def test_long_mpc_uses_model_predicted_lead_traj():
  n_lead_pts = len(ModelConstants.LEAD_T_IDXS)

  def _solve(lead_a, model_prob=0.9):
    mpc = LongitudinalMpc()
    mpc.set_weights(prev_accel_constraint=False, personality=log.LongitudinalPersonality.standard)
    mpc.set_cur_state(20.0, 0.0)
    radar_state = messaging.new_message("radarState").radarState
    radar_state.leadOne.present = True
    radar_state.leadOne.radar = True
    radar_state.leadOne.dRel = 35.0
    radar_state.leadOne.vLead = 20.0
    radar_state.leadOne.aLeadK = 0.0
    radar_state.leadOne.aLeadTau = 1.5
    radar_state.leadOne.modelProb = model_prob

    model_v2 = None
    if lead_a is not None:
      model_v2 = messaging.new_message("modelV2").modelV2
      leads = model_v2.init("leadsV3", 2)
      leads[0].prob = model_prob
      leads[0].a = list(lead_a)

    mpc.update(model_v2, radar_state, t_follow=1.5)
    return mpc.solution_status, mpc.a_solution.copy(), mpc.params[:, 2].copy()

  status_radar, a_radar, obs_radar = _solve(None)
  status_brake, a_brake, obs_brake = _solve([0.0] + [-2.0] * (n_lead_pts - 1))
  status_accel, a_accel, obs_accel = _solve([0.0] + [1.5] * (n_lead_pts - 1))
  status_low_prob, a_low_prob, obs_low_prob = _solve([0.0] + [-2.0] * (n_lead_pts - 1), model_prob=0.2)

  assert status_radar == 0
  assert status_brake == 0
  assert status_accel == 0
  assert status_low_prob == 0

  assert obs_brake[-1] < obs_radar[-1] - 50.0
  assert obs_accel[-1] > obs_radar[-1] + 50.0
  assert a_brake[3] < a_radar[3] - 0.2
  assert a_accel[3] > a_radar[3] + 0.2
  assert np.allclose(a_low_prob, a_radar)
  assert np.allclose(obs_low_prob, obs_radar)
