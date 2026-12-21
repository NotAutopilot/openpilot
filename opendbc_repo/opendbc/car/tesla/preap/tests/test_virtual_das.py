"""Tests for VirtualDAS: feedforward table, GradeEstimator, and inner PI."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.tesla.preap.constants import (
  PEDAL_RAMP_RATE_DOWN,
  PEDAL_RAMP_RATE_UP,
  VDAS_ACCEL_PID_UNWIND,
  VDAS_EGO_JERK_MAX,
  VDAS_FUTURE_T_BP,
  VDAS_FUTURE_T_V,
)
from opendbc.car.tesla.preap.ff_table_default import (
  ACCEL_BP as FF_ACCEL_BP,
  DEFAULT_TABLE as FF_DEFAULT_TABLE,
  SPEED_BP as FF_SPEED_BP,
)
from opendbc.car.tesla.preap.nap_conf import (
  ACCEL_MAX,
  PEDAL_BP,
  PEDAL_DI_MIN,
  PEDAL_MAX_VALUES,
  REGEN_MAX,
)
from opendbc.car.tesla.preap.virtual_das import (
  MAX_PITCH_COMPENSATION,
  GradeEstimator,
  VirtualDAS,
  coast_di,
  feedforward_di,
)

_FF_SPEED_BP = np.asarray(FF_SPEED_BP, dtype=float)
_FF_SPEED_IDXS = np.arange(len(FF_SPEED_BP), dtype=float)
_FF_ACCEL_BP = np.asarray(FF_ACCEL_BP, dtype=float)
_FF_TABLE = np.asarray(FF_DEFAULT_TABLE, dtype=float)


def _empirical_plant_accel(pedal_di: float, v_ego: float) -> float:
  """Exact inverse of feedforward_di(a, v_ego) over DEFAULT_TABLE."""
  si = float(np.interp(v_ego, _FF_SPEED_BP, _FF_SPEED_IDXS))
  si_lo = int(si)
  sf = si - si_lo
  if sf == 0.0 or si_lo + 1 >= len(_FF_SPEED_BP):
    row = _FF_TABLE[si_lo]
  else:
    row = _FF_TABLE[si_lo] + sf * (_FF_TABLE[si_lo + 1] - _FF_TABLE[si_lo])
  return float(np.interp(pedal_di, row, _FF_ACCEL_BP))


def _simulate_empirical_plant(vdas: VirtualDAS, a_cmd: float, v_ego: float,
                              dt: float, n_steps: int,
                              plant_delay_s: float = 0.40,
                              plant_tau_s: float = 0.25,
                              road_load_mps2: float = 0.0) -> list[dict[str, float]]:
  """Simulate VirtualDAS on the empirical Model S inverse-table plant with lag."""
  pedal_di = coast_di(v_ego)
  delay_steps = round(plant_delay_s / dt)
  delay_buffer = [pedal_di] * delay_steps
  alpha = dt / (plant_tau_s + dt)
  a_actual = 0.0

  history = []
  for _ in range(n_steps):
    pedal_di = vdas.update(
      a_cmd, v_ego=v_ego, prev_pedal_di=pedal_di,
      a_ego=a_actual, freeze_integrator=False,
    )
    applied_di = delay_buffer.pop(0)
    delay_buffer.append(pedal_di)

    plant_target = _empirical_plant_accel(applied_di, v_ego) + road_load_mps2
    a_actual += alpha * (plant_target - a_actual)
    history.append({'pedal_di': pedal_di, 'a_actual': a_actual})
  return history


@pytest.fixture()
def mock_nap_conf(monkeypatch):
  mock_conf = SimpleNamespace(get_pedal_profile_values=lambda: PEDAL_MAX_VALUES)
  monkeypatch.setattr('opendbc.car.tesla.preap.virtual_das.nap_conf', mock_conf)
  return mock_conf


# --- Default Feedforward Table ---

class TestDefaultTable:

  def test_table_shape_and_breakpoints_strictly_increasing(self):
    assert len(FF_DEFAULT_TABLE) == len(FF_SPEED_BP)
    assert all(len(row) == len(FF_ACCEL_BP) for row in FF_DEFAULT_TABLE)
    assert all(b > a for a, b in zip(FF_SPEED_BP, FF_SPEED_BP[1:], strict=False))
    assert all(b > a for a, b in zip(FF_ACCEL_BP, FF_ACCEL_BP[1:], strict=False))
    assert 0.0 in FF_ACCEL_BP

  def test_table_rows_strictly_monotonic_and_within_physical_bounds(self):
    zero_idx = FF_ACCEL_BP.index(0.0)
    for speed, row in zip(FF_SPEED_BP, FF_DEFAULT_TABLE, strict=True):
      max_pedal = float(np.interp(speed, PEDAL_BP, PEDAL_MAX_VALUES))
      assert all(math.isfinite(val) for val in row)
      assert min(row) >= PEDAL_DI_MIN
      assert max(row) <= max_pedal
      assert all(right >= left for left, right in zip(row, row[1:], strict=False))
      assert all(right > left for left, right in zip(row[zero_idx:], row[zero_idx + 1:], strict=False))

  def test_zero_crossing_is_smooth_and_matches_coast_di(self):
    for speed in np.linspace(0.0, 40.0, 9):
      assert coast_di(float(speed)) == pytest.approx(feedforward_di(0.0, float(speed)))
      samples = [feedforward_di(float(a), float(speed)) for a in np.linspace(-0.5, 0.5, 41)]
      assert all(right > left for left, right in zip(samples, samples[1:], strict=False))

    # At driving speeds, slopes across a=0.0 are smooth without a discontinuous kink.
    eps = 0.05
    for speed in (5.0, 12.0, 20.0, 30.0, 40.0):
      c = feedforward_di(0.0, speed)
      slope_left = (c - feedforward_di(-eps, speed)) / eps
      slope_right = (feedforward_di(eps, speed) - c) / eps
      assert slope_left > 0.0 and slope_right > 0.0
      ratio = slope_right / slope_left
      assert 0.65 <= ratio <= 1.5, f"kink at speed={speed}: left={slope_left:.2f}, right={slope_right:.2f}"

  def test_feedforward_clamps_outside_grid_edges(self):
    assert feedforward_di(REGEN_MAX - 1.0, 20.0) == pytest.approx(feedforward_di(REGEN_MAX, 20.0))
    assert feedforward_di(ACCEL_MAX + 1.0, 20.0) == pytest.approx(feedforward_di(ACCEL_MAX, 20.0))
    assert feedforward_di(0.5, -5.0) == pytest.approx(feedforward_di(0.5, FF_SPEED_BP[0]))
    assert feedforward_di(0.5, 80.0) == pytest.approx(feedforward_di(0.5, FF_SPEED_BP[-1]))


# --- GradeEstimator (HP-only) ---

class TestGradeEstimator:

  def test_flat_road_zero_compensation(self):
    ge = GradeEstimator(dt=0.02)
    for _ in range(100):
      pitch_comp = ge.update([0.0, 0.0, 0.0])
    assert abs(pitch_comp) < 1e-9

  def test_constant_dc_pitch_bias_settles_near_zero(self):
    """A +2.0 deg constant DC pitch bias decays to < 0.02 m/s^2 within 5 s."""
    ge = GradeEstimator(dt=0.02)
    pitch = math.radians(2.0)
    for _ in range(round(5.0 / 0.02)):
      pitch_comp = ge.update([0.0, pitch, 0.0])
    assert abs(pitch_comp) < 0.02

  def test_hill_entry_ramp_produces_transient_kick(self):
    ge = GradeEstimator(dt=0.02)
    uphill_outputs = [
      ge.update([0.0, math.radians(5.0) * (step / 100.0), 0.0])
      for step in range(1, 101)
    ]
    assert max(uphill_outputs) > 0.1
    assert max(uphill_outputs) <= MAX_PITCH_COMPENSATION

    ge.reset()
    downhill_outputs = [
      ge.update([0.0, math.radians(-5.0) * (step / 100.0), 0.0])
      for step in range(1, 101)
    ]
    assert min(downhill_outputs) < -0.1
    assert min(downhill_outputs) >= -MAX_PITCH_COMPENSATION

  @pytest.mark.parametrize("pitch_deg", [30.0, -30.0])
  def test_extreme_pitch_step_is_clamped(self, pitch_deg):
    ge = GradeEstimator(dt=0.02)
    ge.update([0.0, 0.0, 0.0])
    outputs = [ge.update([0.0, math.radians(pitch_deg), 0.0]) for _ in range(50)]
    assert all(abs(val) <= MAX_PITCH_COMPENSATION + 1e-12 for val in outputs)
    assert math.copysign(1.0, outputs[5]) == math.copysign(1.0, pitch_deg)

  @pytest.mark.parametrize("invalid_orientation", [
    None,
    [],
    [0.0],
    [0.0, float('nan'), 0.0],
    [0.0, float('inf'), 0.0],
    [0.0, float('-inf'), 0.0],
  ])
  def test_missing_or_nonfinite_orientation_resets_cleanly(self, invalid_orientation):
    ge = GradeEstimator(dt=0.02)
    for _ in range(10):
      ge.update([0.0, math.radians(5.0), 0.0])
    assert abs(ge.pitch_hp.x) > 0.0

    assert ge.update(invalid_orientation) == 0.0
    assert ge.pitch_hp.x == 0.0
    assert ge.pitch_hp._f1.x == 0.0
    assert ge.pitch_hp._f2.x == 0.0

  def test_reset_clears_filter_state(self):
    ge = GradeEstimator(dt=0.02)
    for _ in range(10):
      ge.update([0.0, math.radians(5.0), 0.0])
    assert abs(ge.pitch_hp.x) > 0.0

    ge.reset()
    assert ge.pitch_hp.x == 0.0
    assert ge.update([0.0, 0.0, 0.0]) == 0.0


# --- VirtualDAS Core Behavior ---

class TestVirtualDAS:

  @pytest.fixture(autouse=True)
  def _fixtures(self, mock_nap_conf):
    pass

  @pytest.mark.parametrize("invalid_limits", [
    (REGEN_MAX - 0.1, ACCEL_MAX),
    (REGEN_MAX, ACCEL_MAX + 0.1),
    (0.5, 0.2),
    (float('nan'), 1.0),
    (0.0, float('inf')),
  ])
  def test_invalid_effort_limits_raise(self, invalid_limits):
    vdas = VirtualDAS(dt=0.02)
    with pytest.raises(ValueError, match="acceleration-effort limits"):
      vdas.update(0.0, v_ego=15.0, prev_pedal_di=0.0, accel_effort_limits=invalid_limits)

  @pytest.mark.parametrize("invalid_ramp", [
    -0.1,
    PEDAL_RAMP_RATE_UP + 0.1,
    float('nan'),
    float('inf'),
  ])
  def test_invalid_pedal_ramp_rate_raises(self, invalid_ramp):
    vdas = VirtualDAS(dt=0.02)
    with pytest.raises(ValueError, match="pedal ramp limit"):
      vdas.update(0.0, v_ego=15.0, prev_pedal_di=0.0, pedal_ramp_rate_up=invalid_ramp)

  def test_steady_state_zero_accel_matches_coast_di(self):
    vdas = VirtualDAS(dt=0.02)
    di = coast_di(15.0)
    for _ in range(200):
      di = vdas.update(0.0, v_ego=15.0, prev_pedal_di=di, a_ego=0.0)
    assert di == pytest.approx(coast_di(15.0), abs=1e-3)

  def test_steady_state_max_accel_and_max_regen_stay_within_bounds(self):
    vdas = VirtualDAS(dt=0.02)
    physical_max = float(np.interp(15.0, PEDAL_BP, PEDAL_MAX_VALUES))

    di = coast_di(15.0)
    for _ in range(200):
      di = vdas.update(ACCEL_MAX, v_ego=15.0, prev_pedal_di=di, a_ego=ACCEL_MAX)
    assert coast_di(15.0) < di <= physical_max

    vdas.reset(measured_accel=REGEN_MAX, commanded_accel=REGEN_MAX)
    di = coast_di(15.0)
    for _ in range(200):
      di = vdas.update(REGEN_MAX, v_ego=15.0, prev_pedal_di=di, a_ego=REGEN_MAX)
    assert di == pytest.approx(PEDAL_DI_MIN, abs=1e-6)

  def test_rate_limit_backstop_and_custom_ramp_limit(self):
    vdas = VirtualDAS(dt=0.02)
    prev = 0.0
    for _ in range(30):
      di = vdas.update(ACCEL_MAX, v_ego=15.0, prev_pedal_di=prev, a_ego=0.0)
      assert di - prev <= PEDAL_RAMP_RATE_UP + 1e-9
      assert prev - di <= PEDAL_RAMP_RATE_DOWN + 1e-9
      prev = di

    for _ in range(30):
      di = vdas.update(REGEN_MAX, v_ego=15.0, prev_pedal_di=prev, a_ego=0.0)
      assert prev - di <= PEDAL_RAMP_RATE_DOWN + 1e-9
      prev = di

    vdas.reset()
    di_limited = vdas.update(
      1.0, v_ego=15.0, prev_pedal_di=0.0,
      a_ego=0.0, freeze_integrator=True, pedal_ramp_rate_up=0.9,
    )
    assert di_limited == pytest.approx(0.9)
    assert vdas.pedal_ramp_limited_up

  def test_engage_effort_limits_bound_grade_compensation(self):
    vdas = VirtualDAS(dt=0.02)
    vdas.observe(0.0, [0.0, 0.0, 0.0])
    vdas.reset(measured_accel=0.0, commanded_accel=0.0, preserve_grade=True)

    di = vdas.update(
      0.0,
      v_ego=15.0,
      prev_pedal_di=coast_di(15.0),
      a_ego=0.0,
      freeze_integrator=True,
      orientation_ned=[0.0, math.radians(5.0), 0.0],
      accel_effort_limits=(0.0, 0.0),
    )
    assert di == pytest.approx(coast_di(15.0))
    assert vdas.last_a_cmd == pytest.approx(0.0)

  @pytest.mark.parametrize("measured_accel", [-0.176, 2.041])
  def test_reset_neutral_command_does_not_replay_measured_acceleration(self, measured_accel):
    vdas = VirtualDAS(dt=0.02)
    vdas.reset(measured_accel=measured_accel, commanded_accel=0.0)

    assert vdas.a_ego_filter.x == pytest.approx(measured_accel)
    assert vdas.prev_a_ego_filtered == pytest.approx(measured_accel)
    assert vdas.last_a_cmd == pytest.approx(0.0)
    assert vdas.inner_pid.i == 0.0

  def test_observe_and_preserved_reset_keep_filter_continuity_without_command_replay(self):
    vdas = VirtualDAS(dt=0.02)
    vdas.update(0.8, v_ego=15.0, prev_pedal_di=coast_di(15.0), a_ego=0.2)
    assert vdas.last_a_cmd == pytest.approx(0.8)

    # Observe updates filters and resets inner PID without mutating last_a_cmd.
    for step in range(1, 25):
      vdas.observe(0.35, [0.0, math.radians(4.0) * (step / 25.0), 0.0])
    assert vdas.last_a_cmd == pytest.approx(0.8)
    assert vdas.inner_pid.i == 0.0
    observed_a_filt = vdas.a_ego_filter.x
    observed_pitch_hp = vdas.grade_estimator.pitch_hp.x
    assert observed_a_filt > 0.25
    assert observed_pitch_hp > 0.0

    # Reset with preserve_grade=True keeps both filters continuous and zeroes last_a_cmd.
    vdas.reset(measured_accel=1.5, commanded_accel=0.0, preserve_grade=True)
    assert vdas.a_ego_filter.x == pytest.approx(observed_a_filt)
    assert vdas.prev_a_ego_filtered == pytest.approx(observed_a_filt)
    assert vdas.grade_estimator.pitch_hp.x == pytest.approx(observed_pitch_hp)
    assert vdas.last_a_cmd == pytest.approx(0.0)
    assert vdas.inner_pid.i == 0.0

  def test_engage_reset_starts_estimator_from_measured_acceleration(self, monkeypatch):
    from opendbc.car.tesla.preap.carcontroller import PreAPLongController
    from opendbc.car.tesla.preap.engagement import PreAPEngagement
    from opendbc.car.tesla.preap.teslacan import TeslaCANPreAP

    controller = PreAPLongController()
    measured_acceleration = 0.7
    cc = SimpleNamespace(
      actuators=SimpleNamespace(accel=0.0),
      longActive=False,
      orientationNED=[],
    )
    cs = SimpleNamespace(
      cruiseEnabled=True,
      enableLongControl=True,
      enableJustCC=False,
      engagement=PreAPEngagement(double_pull_enabled=False, double_pull_window_ms=750),
      real_brake_pressed=False,
      out=SimpleNamespace(vEgo=15.0, aEgo=measured_acceleration, gasPressed=False),
      pedal_interceptor_value=0.0,
      cruise_buttons=0,
      prev_cruise_buttons=0,
      pedal=SimpleNamespace(available=True, interceptor_state=0, idx=1, torque_level=0.0),
      pedal_timeout=False,
      preap_cc_cancel_needed=False,
    )
    controller_conf = SimpleNamespace(
      use_pedal=True,
      pedal_factor=1.0,
      pedal_zero_for_factor=lambda factor: 0.0,
    )
    monkeypatch.setattr('opendbc.car.tesla.preap.carcontroller.nap_conf', controller_conf)
    controller.update(cc, cs, frame=1, tesla_can=None, can_bus_party=0)

    assert controller.vdas.a_ego_filter.x == pytest.approx(0.0)

    cc.longActive = True
    controller.update(cc, cs, frame=2, tesla_can=TeslaCANPreAP({}), can_bus_party=0)

    assert controller.vdas.a_ego_filter.x == pytest.approx(measured_acceleration)
    assert controller.vdas.prev_a_ego_filtered == pytest.approx(measured_acceleration)
    assert controller.vdas.last_a_cmd == pytest.approx(0.0)

  def test_none_orientation_and_default_a_ego_graceful(self):
    vdas = VirtualDAS(dt=0.02)
    di = vdas.update(0.5, v_ego=15.0, prev_pedal_di=coast_di(15.0), orientation_ned=None)
    assert math.isfinite(di)

  def test_grade_does_not_alter_net_a_ego_filter(self):
    vdas = VirtualDAS(dt=0.02)
    di = coast_di(15.0)
    for _ in range(100):
      di = vdas.update(
        0.0, v_ego=15.0, prev_pedal_di=di,
        a_ego=0.5, orientation_ned=[0.0, math.radians(-3.0), 0.0],
      )
    assert vdas.a_ego_filter.x == pytest.approx(0.5, abs=0.01)


# --- Inner PI Tracking & Anti-Windup ---

class TestInnerPID:

  @pytest.fixture(autouse=True)
  def _fixtures(self, mock_nap_conf):
    pass

  def test_small_e2e_step_accelerates_without_deadband_stall(self):
    """A +0.10 m/s^2 step at 20 m/s reaches a_ego > +0.05 m/s^2 within 2 s."""
    vdas = VirtualDAS(dt=0.02)
    vdas.reset(measured_accel=0.0, commanded_accel=0.0)
    hist = _simulate_empirical_plant(vdas, a_cmd=0.10, v_ego=20.0, dt=0.02, n_steps=100)

    assert hist[-1]['a_actual'] > 0.05
    assert max(h['a_actual'] for h in hist) > 0.05

  def test_step_response_settles_on_empirical_plant(self):
    vdas = VirtualDAS(dt=0.02)
    vdas.reset(measured_accel=0.0, commanded_accel=0.0)
    hist = _simulate_empirical_plant(vdas, a_cmd=1.0, v_ego=15.0, dt=0.02, n_steps=200)

    assert abs(hist[-1]['a_actual'] - 1.0) < 0.15

  def test_cruise_hold_rejects_sustained_road_load(self):
    vdas = VirtualDAS(dt=0.02)
    vdas.reset(measured_accel=0.0, commanded_accel=0.0)
    hist = _simulate_empirical_plant(
      vdas, a_cmd=0.0, v_ego=30.0, dt=0.02, n_steps=600,
      road_load_mps2=-0.40,
    )
    steady = hist[-100:]
    # Steady residual matches the equilibrium between Ki and VDAS_ACCEL_PID_UNWIND (~0.06 m/s^2).
    assert max(abs(h['a_actual']) for h in steady) < 0.10

  def test_integrator_freeze_during_grace_and_accumulate_after(self):
    vdas = VirtualDAS(dt=0.02)
    di = coast_di(15.0)
    for _ in range(50):
      di = vdas.update(1.0, v_ego=15.0, prev_pedal_di=di, a_ego=0.0, freeze_integrator=True)
    assert abs(vdas.inner_pid.i) < 1e-9

    for _ in range(100):
      di = vdas.update(1.0, v_ego=15.0, prev_pedal_di=di, a_ego=0.0, freeze_integrator=False)
    assert vdas.inner_pid.i > 0.05

  def test_integrator_unwinds_toward_zero_at_zero_error(self):
    vdas = VirtualDAS(dt=0.02)
    vdas.reset(measured_accel=0.5, commanded_accel=0.5)
    vdas.inner_pid.i = 0.2

    vdas.update(0.5, v_ego=20.0, prev_pedal_di=feedforward_di(0.7, 20.0), a_ego=0.5)
    assert vdas.inner_pid.i == pytest.approx(0.2 - VDAS_ACCEL_PID_UNWIND)

  @pytest.mark.parametrize(("base_effort", "seeded_i", "expected_i"), [
    (ACCEL_MAX, 0.5, 0.0),
    (REGEN_MAX, -0.5, 0.0),
  ])
  def test_retained_integral_clipped_to_remaining_acceleration_authority(
      self, base_effort, seeded_i, expected_i):
    vdas = VirtualDAS(dt=0.02)
    di = feedforward_di(base_effort, 15.0)
    vdas.reset(measured_accel=base_effort, commanded_accel=base_effort)
    vdas.inner_pid.i = seeded_i

    vdas.update(base_effort, v_ego=15.0, prev_pedal_di=di, a_ego=base_effort, freeze_integrator=True)
    assert vdas.inner_pid.i == pytest.approx(expected_i)

  def test_physical_pedal_rail_saturation_freezes_integral_and_unwinds_on_reversal(self, monkeypatch):
    capped_max = 18.0
    monkeypatch.setattr(
      'opendbc.car.tesla.preap.virtual_das.nap_conf',
      SimpleNamespace(get_pedal_profile_values=lambda: [capped_max] * len(PEDAL_BP)),
    )
    vdas = VirtualDAS(dt=0.02)
    vdas.reset(measured_accel=0.0, commanded_accel=1.5)
    initial_i = 0.2
    vdas.inner_pid.i = initial_i

    # feedforward_di(1.5, 20.0) = 25.2 > capped_max (18.0): rail saturates, integral must not grow.
    for step in range(1, 21):
      di = vdas.update(1.5, v_ego=20.0, prev_pedal_di=capped_max, a_ego=0.0, freeze_integrator=False)
      assert di == pytest.approx(capped_max)
      assert vdas.inner_pid.i == pytest.approx(initial_i - step * VDAS_ACCEL_PID_UNWIND)

    # Reversing the error allows integral to unwind faster than bleed alone.
    i_before_reversal = vdas.inner_pid.i
    vdas.a_ego_filter.x = 2.0
    vdas.prev_a_ego_filtered = 2.0
    vdas.update(1.5, v_ego=20.0, prev_pedal_di=capped_max, a_ego=2.0, freeze_integrator=False)
    assert vdas.inner_pid.i < i_before_reversal - VDAS_ACCEL_PID_UNWIND

  @pytest.mark.parametrize((
    "a_cmd", "initial_i", "prev_di", "expected_di", "reversed_a_ego", "blocked_sign",
  ), [
    (1.0, 0.2, 0.0, PEDAL_RAMP_RATE_UP, 2.0, 1.0),
    (-1.0, -0.2, 30.0, 30.0 - PEDAL_RAMP_RATE_DOWN, -2.0, -1.0),
  ])
  def test_di_slew_backstop_freezes_integral_and_unwinds_on_reversal(
      self, a_cmd, initial_i, prev_di, expected_di, reversed_a_ego, blocked_sign):
    vdas = VirtualDAS(dt=0.02)
    vdas.reset(measured_accel=0.0, commanded_accel=a_cmd)
    vdas.inner_pid.i = initial_i

    di = vdas.update(a_cmd, v_ego=20.0, prev_pedal_di=prev_di, a_ego=0.0, freeze_integrator=False)
    expected_restored_i = initial_i - blocked_sign * VDAS_ACCEL_PID_UNWIND
    assert di == pytest.approx(expected_di)
    assert vdas.inner_pid.i == pytest.approx(expected_restored_i)
    assert vdas.pedal_ramp_limited_up == (blocked_sign > 0.0)

    # Error reversal unwinds the integral.
    vdas.a_ego_filter.x = reversed_a_ego
    vdas.prev_a_ego_filtered = reversed_a_ego
    vdas.update(a_cmd, v_ego=20.0, prev_pedal_di=prev_di, a_ego=reversed_a_ego, freeze_integrator=False)
    assert (vdas.inner_pid.i - expected_restored_i) * blocked_sign < -VDAS_ACCEL_PID_UNWIND

  def test_prediction_clamps_one_frame_acceleration_spike(self):
    vdas = VirtualDAS(dt=0.02)
    vdas.reset(measured_accel=0.0, commanded_accel=0.0)

    prev_di = feedforward_di(-0.6, 15.0)
    vdas.update(0.0, v_ego=15.0, prev_pedal_di=prev_di, a_ego=10.0, freeze_integrator=False)

    future_t = float(np.interp(15.0, VDAS_FUTURE_T_BP, VDAS_FUTURE_T_V))
    expected_future = vdas.a_ego_filter.x + VDAS_EGO_JERK_MAX * future_t
    expected_p = -expected_future * vdas.inner_pid.k_p
    expected_i = -expected_future * vdas.inner_pid.k_i * vdas.dt
    assert vdas.inner_pid.p == pytest.approx(expected_p)
    assert vdas.inner_pid.i == pytest.approx(expected_i)
