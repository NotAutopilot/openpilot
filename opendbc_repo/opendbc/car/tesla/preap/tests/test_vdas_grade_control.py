"""Closed-loop grade control and real-log hill replay tests for VirtualDAS."""

import math
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.tesla.preap import virtual_das
from opendbc.car.tesla.preap.ff_table_default import (
  ACCEL_BP as FF_ACCEL_BP,
  DEFAULT_TABLE as FF_DEFAULT_TABLE,
  SPEED_BP as FF_SPEED_BP,
)
from opendbc.car.tesla.preap.nap_conf import PEDAL_DI_MIN, PEDAL_MAX_VALUES
from opendbc.car.tesla.preap.virtual_das import GRAVITY, VirtualDAS, coast_di

CONTROL_DT_S = 0.02
MPS_TO_MPH = 2.2369362920544
LOG_PATH = Path("/home/jack/projects/personal/notautopilot/logs/2026-12-07/00000136--7630cc20b7--2/rlog.zst")

_FF_SPEED_BP = np.asarray(FF_SPEED_BP, dtype=float)
_FF_SPEED_IDXS = np.arange(len(FF_SPEED_BP), dtype=float)
_FF_ACCEL_BP = np.asarray(FF_ACCEL_BP, dtype=float)
_FF_TABLE = np.asarray(FF_DEFAULT_TABLE, dtype=float)


@dataclass(frozen=True)
class PlantSpec:
  delay_s: float = 0.40
  tau_s: float = 0.25
  gain_scale: float = 1.0


def _inverse_feedforward_accel(pedal_di: float, v_ego: float) -> float:
  """Empirical Model S plant: exact inverse of DEFAULT_TABLE(v_ego, a)."""
  si = float(np.interp(v_ego, _FF_SPEED_BP, _FF_SPEED_IDXS))
  si_lo = int(si)
  sf = si - si_lo
  if sf == 0.0 or si_lo + 1 >= len(_FF_SPEED_BP):
    row = _FF_TABLE[si_lo]
  else:
    row = _FF_TABLE[si_lo] + sf * (_FF_TABLE[si_lo + 1] - _FF_TABLE[si_lo])
  return float(np.interp(pedal_di, row, _FF_ACCEL_BP))


def _cruise_accel_cmd(v_target: float, v_sim: float, a_sim: float) -> float:
  """Damped outer cruise tracker approximating MPC set-speed tracking."""
  return float(np.clip(0.8 * (v_target - v_sim) - 0.15 * a_sim, -1.5, 0.9))


@pytest.fixture(autouse=True)
def _mock_nap_conf(monkeypatch):
  monkeypatch.setattr(
    virtual_das,
    "nap_conf",
    SimpleNamespace(get_pedal_profile_values=lambda: PEDAL_MAX_VALUES),
  )


def test_closed_loop_steep_uphill_with_dc_pitch_bias_bounds_overshoot():
  """+7.8 deg uphill with +1.8 deg DC livePose bias keeps overshoot < +1.5 mph and recovers within 4 s."""
  v_target = 20.0
  dc_bias_rad = math.radians(1.8)
  hill_peak_rad = math.radians(7.8)
  plant = PlantSpec()
  alpha = CONTROL_DT_S / (plant.tau_s + CONTROL_DT_S)

  def hill_pitch_rad(t: float) -> float:
    if t < 6.0:
      return 0.0
    if t < 9.0:
      return hill_peak_rad * (t - 6.0) / 3.0
    if t < 11.0:
      return hill_peak_rad
    if t < 14.0:
      return hill_peak_rad * (1.0 - (t - 11.0) / 3.0)
    return 0.0

  vdas = VirtualDAS(dt=CONTROL_DT_S)
  pedal_di = coast_di(v_target)
  vdas.reset(measured_accel=0.0, commanded_accel=0.0)
  delay_buf = [pedal_di] * round(plant.delay_s / CONTROL_DT_S)
  v_sim = v_target
  a_sim = 0.0

  pre_hill_err_mps = 0.0
  peak_overshoot_mph = -999.0
  post_crest_errs_mph = []

  for step in range(round(22.0 / CONTROL_DT_S)):
    t = (step + 1) * CONTROL_DT_S
    true_pitch = hill_pitch_rad(t)
    sensed_pitch = true_pitch + dc_bias_rad
    a_cmd = _cruise_accel_cmd(v_target, v_sim, a_sim)

    pedal_di = vdas.update(
      a_cmd, v_ego=v_sim, prev_pedal_di=pedal_di,
      a_ego=a_sim, freeze_integrator=False,
      orientation_ned=[0.0, sensed_pitch, 0.0],
    )
    applied_di = delay_buf.pop(0)
    delay_buf.append(pedal_di)
    plant_accel = _inverse_feedforward_accel(applied_di, v_sim) - math.sin(true_pitch) * GRAVITY
    a_sim += alpha * (plant_accel - a_sim)
    v_sim += a_sim * CONTROL_DT_S

    err_mph = (v_sim - v_target) * MPS_TO_MPH
    if 5.5 <= t < 6.0:
      pre_hill_err_mps = max(pre_hill_err_mps, abs(v_sim - v_target))
    if t >= 6.0:
      peak_overshoot_mph = max(peak_overshoot_mph, err_mph)
    if t >= 18.0:  # >= 4.0 s after hill crest at t=14.0 s
      post_crest_errs_mph.append(abs(err_mph))

  assert pre_hill_err_mps < 0.1
  assert peak_overshoot_mph < 1.5, f"uphill/crest overshoot reached +{peak_overshoot_mph:.2f} mph"
  assert max(post_crest_errs_mph) < 0.6, f"did not recover within 4 s: max |err|={max(post_crest_errs_mph):.2f} mph"
  assert post_crest_errs_mph[-1] < 0.25


def test_dc_pitch_bias_alone_induces_negligible_steady_drift():
  """Constant +2.5 deg livePose pitch bias on flat road leaves steady a_ego near 0."""
  v_ego = 25.0
  plant = PlantSpec()
  alpha = CONTROL_DT_S / (plant.tau_s + CONTROL_DT_S)
  vdas = VirtualDAS(dt=CONTROL_DT_S)
  pedal_di = coast_di(v_ego)
  vdas.reset(measured_accel=0.0, commanded_accel=0.0)
  delay_buf = [pedal_di] * round(plant.delay_s / CONTROL_DT_S)
  a_sim = 0.0
  orient = [0.0, math.radians(2.5), 0.0]

  steady_accels = []
  for step in range(round(10.0 / CONTROL_DT_S)):
    pedal_di = vdas.update(
      0.0, v_ego=v_ego, prev_pedal_di=pedal_di,
      a_ego=a_sim, freeze_integrator=False,
      orientation_ned=orient,
    )
    applied_di = delay_buf.pop(0)
    delay_buf.append(pedal_di)
    plant_accel = _inverse_feedforward_accel(applied_di, v_ego)
    a_sim += alpha * (plant_accel - a_sim)
    if (step + 1) * CONTROL_DT_S >= 8.0:
      steady_accels.append(a_sim)

  assert max(abs(a) for a in steady_accels) < 0.02
  assert abs(pedal_di - coast_di(v_ego)) < 0.3


@pytest.mark.parametrize("hill_deg", [5.0, -5.0])
@pytest.mark.parametrize("plant", [
  PlantSpec(delay_s=0.30, tau_s=0.20, gain_scale=0.90),
  PlantSpec(delay_s=0.40, tau_s=0.25, gain_scale=1.00),
  PlantSpec(delay_s=0.50, tau_s=0.35, gain_scale=1.10),
])
def test_grade_hold_survives_plant_uncertainty_and_pitch_bias(hill_deg, plant):
  """Closed-loop grade step stays bounded across delay, lag, and gain uncertainty."""
  v_target = 20.0
  dc_bias_rad = math.radians(1.5)
  hill_rad = math.radians(hill_deg)
  alpha = CONTROL_DT_S / (plant.tau_s + CONTROL_DT_S)

  vdas = VirtualDAS(dt=CONTROL_DT_S)
  pedal_di = coast_di(v_target)
  vdas.reset(measured_accel=0.0, commanded_accel=0.0)
  delay_buf = [pedal_di] * round(plant.delay_s / CONTROL_DT_S)
  v_sim = v_target
  a_sim = 0.0

  peak_overshoot_mph = -999.0
  steady_accels = []
  steady_pedals = []

  for step in range(round(18.0 / CONTROL_DT_S)):
    t = (step + 1) * CONTROL_DT_S
    if t < 4.0:
      true_pitch = 0.0
    elif t < 6.0:
      true_pitch = hill_rad * (t - 4.0) / 2.0
    else:
      true_pitch = hill_rad

    a_cmd = _cruise_accel_cmd(v_target, v_sim, a_sim)
    pedal_di = vdas.update(
      a_cmd, v_ego=v_sim, prev_pedal_di=pedal_di,
      a_ego=a_sim, freeze_integrator=False,
      orientation_ned=[0.0, true_pitch + dc_bias_rad, 0.0],
    )
    applied_di = delay_buf.pop(0)
    delay_buf.append(pedal_di)
    plant_accel = _inverse_feedforward_accel(applied_di, v_sim) * plant.gain_scale - math.sin(true_pitch) * GRAVITY
    a_sim += alpha * (plant_accel - a_sim)
    v_sim += a_sim * CONTROL_DT_S

    if t >= 4.0:
      peak_overshoot_mph = max(peak_overshoot_mph, (v_sim - v_target) * MPS_TO_MPH)
    if t >= 15.0:
      steady_accels.append(a_sim)
      steady_pedals.append(pedal_di)

  assert peak_overshoot_mph < 1.5
  assert max(abs(a) for a in steady_accels) < 0.15
  assert min(steady_pedals) > PEDAL_DI_MIN
  assert max(steady_pedals) < max(PEDAL_MAX_VALUES)


@pytest.mark.skipif(not LOG_PATH.exists(), reason="local 2026-12-07 log absent")
def test_real_log_replay_segment2_hill_eliminates_overshoot():
  """Replay 00000136--2 hill (route t=131-138 s, seg t=11-18 s) through VirtualDAS."""
  from openpilot.tools.lib.logreader import LogReader

  cc_rows = []
  cs_rows = []
  llk_rows = []
  for msg in LogReader(str(LOG_PATH)):
    which = msg.which()
    t = msg.logMonoTime * 1e-9
    if which == "carControl":
      cc = msg.carControl
      cc_rows.append((t, float(cc.actuators.accel), list(cc.orientationNED)))
    elif which == "carState":
      cs = msg.carState
      cs_rows.append((t, float(cs.vEgo), float(cs.aEgo), float(cs.vCruise)))
    elif which in ("liveLocationKalman", "liveLocationKalmanDEPRECATED"):
      llk = getattr(msg, which)
      if len(llk.calibratedOrientationNED.value) >= 2:
        llk_rows.append((t, float(llk.calibratedOrientationNED.value[1])))

  assert cc_rows and cs_rows and llk_rows
  t0 = min(cc_rows[0][0], cs_rows[0][0])
  cc_ts = np.array([r[0] - t0 for r in cc_rows])
  llk_ts = np.array([r[0] - t0 for r in llk_rows])

  v_cruise_mps = cs_rows[0][3] / 3.6
  v_init = cs_rows[0][1]
  plant = PlantSpec()
  alpha = CONTROL_DT_S / (plant.tau_s + CONTROL_DT_S)
  t_grid = np.arange(0.0, 24.0, CONTROL_DT_S)

  def replay(use_recorded_acmd: bool) -> tuple[float, float]:
    vdas = VirtualDAS(dt=CONTROL_DT_S)
    v_sim = v_init if use_recorded_acmd else v_cruise_mps
    pedal_di = coast_di(v_sim)
    vdas.reset(measured_accel=0.0, commanded_accel=0.0)
    delay_buf = [pedal_di] * round(plant.delay_s / CONTROL_DT_S)
    a_sim = 0.0
    peak_di_hill = -999.0
    peak_overshoot_mph = -999.0

    for t_rel in t_grid:
      idx_cc = max(0, min(int(np.searchsorted(cc_ts, t_rel, side="right")) - 1, len(cc_rows) - 1))
      idx_llk = max(0, min(int(np.searchsorted(llk_ts, t_rel, side="right")) - 1, len(llk_rows) - 1))
      a_cmd_rec, orient = cc_rows[idx_cc][1], cc_rows[idx_cc][2]
      true_grade = math.sin(llk_rows[idx_llk][1]) * GRAVITY

      a_cmd = a_cmd_rec if use_recorded_acmd else _cruise_accel_cmd(v_cruise_mps, v_sim, a_sim)
      pedal_di = vdas.update(
        a_cmd, v_ego=v_sim, prev_pedal_di=pedal_di,
        a_ego=a_sim, freeze_integrator=False,
        orientation_ned=orient,
      )
      applied_di = delay_buf.pop(0)
      delay_buf.append(pedal_di)
      plant_accel = _inverse_feedforward_accel(applied_di, v_sim) - true_grade
      a_sim += alpha * (plant_accel - a_sim)
      v_sim += a_sim * CONTROL_DT_S

      # Route t=131-138 s corresponds to segment-2 relative t=11.0-18.0 s.
      if 11.0 <= t_rel <= 18.0:
        peak_di_hill = max(peak_di_hill, pedal_di)
        peak_overshoot_mph = max(peak_overshoot_mph, (v_sim - v_cruise_mps) * MPS_TO_MPH)

    return peak_di_hill, peak_overshoot_mph

  recorded_peak_di, recorded_overshoot_mph = replay(use_recorded_acmd=True)
  assert recorded_peak_di <= 25.5, f"recorded-aTarget hill peak DI {recorded_peak_di:.2f} > 25.5"
  assert recorded_overshoot_mph < 1.5, f"recorded-aTarget hill overshoot {recorded_overshoot_mph:+.2f} mph"

  cl_peak_di, cl_overshoot_mph = replay(use_recorded_acmd=False)
  assert cl_peak_di <= 25.5, f"closed-loop hill peak DI {cl_peak_di:.2f} > 25.5"
  assert cl_overshoot_mph < 1.5, f"closed-loop hill overshoot {cl_overshoot_mph:+.2f} mph"
