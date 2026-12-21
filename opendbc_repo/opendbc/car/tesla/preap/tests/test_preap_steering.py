import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.tesla.preap.carcontroller import apply_preap_steer_angle_limits
from opendbc.car.tesla.preap.constants import (
  PREAP_MAX_ANGLE_RATE_DOWN,
  PREAP_MAX_ANGLE_RATE_UP,
  PREAP_MAX_STEER_ERROR_DEG,
)
from opendbc.car.structs import CarParams
from opendbc.car.tesla.values import CAR, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py


def _preap_vm() -> VehicleModel:
  cp = interfaces[CAR.TESLA_MODEL_S_PREAP].get_non_essential_params(CAR.TESLA_MODEL_S_PREAP)
  return VehicleModel(cp)


def test_preap_specs_and_vm_use_steer_ratio_14():
  specs = CAR.TESLA_MODEL_S_PREAP.config.specs
  assert specs.steerRatio == 14.0
  assert specs.wheelbase == pytest.approx(2.960)

  vm = _preap_vm()
  assert vm.sR == 14.0
  assert vm.l == pytest.approx(2.960)
  assert calc_slip_factor(vm) == pytest.approx(-0.0005666, abs=1e-6)

  # Model 3/Y/X shared CarControllerParams rate limit remains untouched.
  assert CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE == 5


def test_lat_inactive_tracks_clipped_steering_angle():
  vm = _preap_vm()
  assert apply_preap_steer_angle_limits(120.0, 50.0, 10.0, 12.5, False, CarControllerParams, vm) == 12.5
  assert apply_preap_steer_angle_limits(-120.0, -50.0, 10.0, 400.0, False, CarControllerParams, vm) == 360.0
  assert apply_preap_steer_angle_limits(120.0, 50.0, 10.0, -400.0, False, CarControllerParams, vm) == -360.0


def test_measured_wheel_clip_bounds_command_within_20_deg():
  vm = _preap_vm()
  for steering_angle, request, expected in (
    (0.0, 80.0, PREAP_MAX_STEER_ERROR_DEG),
    (0.0, -80.0, -PREAP_MAX_STEER_ERROR_DEG),
    (45.0, 120.0, 45.0 + PREAP_MAX_STEER_ERROR_DEG),
    (-45.0, -120.0, -45.0 - PREAP_MAX_STEER_ERROR_DEG),
    (60.0, 0.0, 60.0 - PREAP_MAX_STEER_ERROR_DEG),
    (-60.0, 0.0, -60.0 + PREAP_MAX_STEER_ERROR_DEG),
  ):
    angle = steering_angle
    for _ in range(10):
      angle = apply_preap_steer_angle_limits(
        request, angle, 2.0, steering_angle, True, CarControllerParams, vm
      )
    assert angle == pytest.approx(expected)


def test_measured_wheel_clip_does_not_bypass_rate_limit():
  vm = _preap_vm()
  # Command starts 50 deg ahead of measured wheel; clipping to +20 deg before
  # rate-limiting must still step down at most max_delta_down (never jump 30 deg).
  out_low = apply_preap_steer_angle_limits(60.0, 50.0, 2.0, 0.0, True, CarControllerParams, vm)
  assert out_low == pytest.approx(50.0 - PREAP_MAX_ANGLE_RATE_DOWN)

  v_fast = 20.0
  max_delta = get_max_angle_delta_vm(v_fast, vm, CarControllerParams)
  out_fast = apply_preap_steer_angle_limits(25.0, 10.0, v_fast, -30.0, True, CarControllerParams, vm)
  assert out_fast == pytest.approx(10.0 - max_delta)


def test_vm_lateral_accel_and_360_bounds_enforced_last():
  vm = _preap_vm()

  # Highway speed: even when the measured wheel is outside VM max_angle, output stays <= max_angle.
  v_hwy = 30.0
  max_angle = get_max_angle_vm(v_hwy, vm, CarControllerParams)
  out_pos = apply_preap_steer_angle_limits(
    max_angle + 15.0, max_angle + 10.0, v_hwy, max_angle + 10.0, True, CarControllerParams, vm
  )
  out_neg = apply_preap_steer_angle_limits(
    -max_angle - 15.0, -max_angle - 10.0, v_hwy, -max_angle - 10.0, True, CarControllerParams, vm
  )
  assert out_pos == pytest.approx(max_angle)
  assert out_neg == pytest.approx(-max_angle)

  # Low speed: absolute EPAS ±360 deg limit still caps the output.
  out_360 = apply_preap_steer_angle_limits(375.0, 358.0, 1.0, 358.0, True, CarControllerParams, vm)
  out_neg_360 = apply_preap_steer_angle_limits(-375.0, -358.0, 1.0, -358.0, True, CarControllerParams, vm)
  assert out_360 == 360.0
  assert out_neg_360 == -360.0


def test_asymmetric_low_speed_turn_in_unwind_and_vm_transition():
  vm = _preap_vm()

  # Low speed (1 m/s, 3 m/s): turn-in capped at 7.5 deg/frame, unwind at 8.5 deg/frame.
  for speed in (0.0, 1.0, 3.0):
    assert get_max_angle_delta_vm(max(speed, 1.0), vm, CarControllerParams) > PREAP_MAX_ANGLE_RATE_DOWN

    # Turn-in away from zero
    assert apply_preap_steer_angle_limits(30.0, 0.0, speed, 15.0, True, CarControllerParams, vm) == pytest.approx(
      PREAP_MAX_ANGLE_RATE_UP
    )
    assert apply_preap_steer_angle_limits(-30.0, 0.0, speed, -15.0, True, CarControllerParams, vm) == pytest.approx(
      -PREAP_MAX_ANGLE_RATE_UP
    )
    assert apply_preap_steer_angle_limits(40.0, 10.0, speed, 20.0, True, CarControllerParams, vm) == pytest.approx(
      10.0 + PREAP_MAX_ANGLE_RATE_UP
    )
    assert apply_preap_steer_angle_limits(-40.0, -10.0, speed, -20.0, True, CarControllerParams, vm) == pytest.approx(
      -10.0 - PREAP_MAX_ANGLE_RATE_UP
    )

    # Unwind toward zero
    assert apply_preap_steer_angle_limits(0.0, 40.0, speed, 20.0, True, CarControllerParams, vm) == pytest.approx(
      40.0 - PREAP_MAX_ANGLE_RATE_DOWN
    )
    assert apply_preap_steer_angle_limits(0.0, -40.0, speed, -20.0, True, CarControllerParams, vm) == pytest.approx(
      -40.0 + PREAP_MAX_ANGLE_RATE_DOWN
    )

    # Zero crossing: bounded by max_delta_down overall and -max_delta_up/+max_delta_up past zero.
    assert apply_preap_steer_angle_limits(-30.0, 3.0, speed, -15.0, True, CarControllerParams, vm) == pytest.approx(
      3.0 - PREAP_MAX_ANGLE_RATE_DOWN
    )
    assert apply_preap_steer_angle_limits(30.0, -3.0, speed, 15.0, True, CarControllerParams, vm) == pytest.approx(
      -3.0 + PREAP_MAX_ANGLE_RATE_DOWN
    )
    assert apply_preap_steer_angle_limits(-30.0, 0.5, speed, -15.0, True, CarControllerParams, vm) == pytest.approx(
      -PREAP_MAX_ANGLE_RATE_UP
    )
    assert apply_preap_steer_angle_limits(30.0, -0.5, speed, 15.0, True, CarControllerParams, vm) == pytest.approx(
      PREAP_MAX_ANGLE_RATE_UP
    )

  # Mid-to-high speed: VM lateral-jerk curve takes over smoothly above ~4.8 m/s.
  for speed in (5.0, 10.0, 25.0):
    vm_delta = get_max_angle_delta_vm(speed, vm, CarControllerParams)
    vm_max = get_max_angle_vm(speed, vm, CarControllerParams)
    assert vm_delta < PREAP_MAX_ANGLE_RATE_UP
    assert apply_preap_steer_angle_limits(30.0, 0.0, speed, 15.0, True, CarControllerParams, vm) == pytest.approx(
      vm_delta
    )
    start_angle = min(15.0, vm_max - 1.0)
    assert apply_preap_steer_angle_limits(
      0.0, start_angle, speed, 0.0, True, CarControllerParams, vm
    ) == pytest.approx(start_angle - vm_delta)
  # At 5 m/s (~11 mph), VM allows > 6.5 deg/frame — strictly faster than the legacy 5 deg/frame cap.
  assert get_max_angle_delta_vm(5.0, vm, CarControllerParams) > 6.5


def test_engage_mid_turn_anchors_to_measured_wheel():
  # 0000013e segment 7: lateral went active ~100 ms before panda allowed
  # steering, at 8 m/s with the wheel near -63 deg. The limiter walked
  # ~7 deg off the wheel and the first allowed frame latched the rate check.
  vm = _preap_vm()
  v_ego = 8.0
  vm_delta = get_max_angle_delta_vm(v_ego, vm, CarControllerParams)
  assert vm_delta < 4.0

  measured = -62.8
  request = measured - PREAP_MAX_STEER_ERROR_DEG
  last = measured
  for step in range(6):
    measured = -62.8 + step * 0.4
    last = apply_preap_steer_angle_limits(
      request, last, v_ego, measured, False, CarControllerParams, vm,
      panda_angle_synced=False,
    )
    assert last == pytest.approx(measured)

  drifted = measured - 7.2
  first = apply_preap_steer_angle_limits(
    request, drifted, v_ego, measured, True, CarControllerParams, vm,
    panda_angle_synced=False,
  )
  assert abs(first - measured) <= vm_delta + 1e-9

  second = apply_preap_steer_angle_limits(
    request, first, v_ego, measured, True, CarControllerParams, vm,
    panda_angle_synced=True,
  )
  assert abs(second - first) <= vm_delta + 1e-9
  assert abs(second - measured) > abs(first - measured)

  # Same anchor on a right-hand wheel. A drifted positive command must
  # step from the measured angle, not from the drifted one.
  measured_r = 62.8
  request_r = measured_r + PREAP_MAX_STEER_ERROR_DEG
  first_r = apply_preap_steer_angle_limits(
    request_r, measured_r + 7.2, v_ego, measured_r, True, CarControllerParams, vm,
    panda_angle_synced=False,
  )
  assert abs(first_r - measured_r) <= vm_delta + 1e-9


def _fix_epas_checksum(msg):
  addr, data, bus = msg
  data = bytearray(data)
  chk = (addr & 0xFF) + ((addr >> 8) & 0xFF)
  for i in range(len(data)):
    if i != 7:
      chk += data[i]
  data[7] = chk & 0xFF
  return addr, bytes(data), bus


def _fix_das_checksum(msg):
  addr, data, bus = msg
  data = bytearray(data)
  chk = (addr & 0xFF) + ((addr >> 8) & 0xFF)
  for i in range(len(data)):
    if i != 3:
      chk += data[i]
  data[3] = chk & 0xFF
  return addr, bytes(data), bus


def test_closed_loop_libsafety_accepts_all_preap_steer_commands():
  vm = _preap_vm()
  packer = CANPackerSafety("tesla_preap")
  safety = libsafety_py.libsafety
  dt_us = int(1e6 / 50)

  for speed in (0.0, 1.0, 3.0, 5.0, 8.0, 15.0, 25.0, 35.0):
    safety.set_safety_hooks(CarParams.SafetyModel.teslaPreap, 0)
    safety.init_tests()
    safety.set_controls_allowed(True)

    # Fill the 6-slot vehicle_speed ring buffer so vehicle_speed.min matches speed.
    speed_msg = packer.make_can_msg_safety("ESP_B", 0, {"ESP_vehicleSpeed": speed * 3.6})
    for _ in range(10):
      assert safety.safety_rx_hook(speed_msg)

    t_us = 0
    epas_cnt = 0
    das_cnt = 0

    def send_epas(meas_angle: float) -> None:
      nonlocal epas_cnt
      msg = packer.make_can_msg_safety("EPAS_sysStatus", 0, {
        "EPAS_internalSAS": meas_angle,
        "EPAS_handsOnLevel": 0,
        "EPAS_eacStatus": 2,
        "EPAS_eacErrorCode": 0,
        "EPAS_sysStatusCounter": epas_cnt % 16,
      }, fix_checksum=_fix_epas_checksum)
      epas_cnt += 1
      assert safety.safety_rx_hook(msg)

    def send_cmd(cmd_angle: float, enabled: bool = True) -> bool:
      nonlocal t_us, das_cnt
      safety.set_timer(t_us)
      t_us += dt_us
      msg = packer.make_can_msg_safety("DAS_steeringControl", 0, {
        "DAS_steeringAngleRequest": cmd_angle,
        "DAS_steeringControlType": 1 if enabled else 0,
        "DAS_steeringControlCounter": das_cnt % 16,
      }, fix_checksum=_fix_das_checksum)
      das_cnt += 1
      return safety.safety_tx_hook(msg)

    # Seed neutral state.
    send_epas(0.0)
    assert send_cmd(0.0, enabled=True)

    # Sequence: hard turn-in, hold, lock-to-lock reversal across zero, lagging wheel recovery.
    apply_last = 0.0
    meas_angle = 0.0
    targets = (
      [360.0] * 60
      + [-360.0] * 120
      + [0.0] * 60
      + [180.0] * 40
    )
    for idx, target in enumerate(targets):
      # Simulate a lagging wheel (and briefly stalled wheel during reversal)
      if 100 <= idx < 115:
        meas_angle = meas_angle  # temporarily stuck wheel >20 deg behind
      else:
        meas_angle += 0.35 * (apply_last - meas_angle)

      send_epas(meas_angle)
      apply_last = apply_preap_steer_angle_limits(
        target, apply_last, speed, meas_angle, True, CarControllerParams, vm
      )
      assert send_cmd(apply_last, enabled=True), (
        f"libsafety rejected angle={apply_last:.2f} at speed={speed} m/s step={idx}"
      )


def test_engage_mid_turn_libsafety_accepts_anchored_command():
  # The 7 deg walk from 0000013e--7 is outside the VM window at 8 m/s.
  # Anchoring the first enabled command to the measured wheel is accepted,
  # and the following synced steps stay accepted.
  vm = _preap_vm()
  packer = CANPackerSafety("tesla_preap")
  safety = libsafety_py.libsafety
  speed = 8.0
  measured = -62.8
  request = measured - PREAP_MAX_STEER_ERROR_DEG
  vm_delta = get_max_angle_delta_vm(speed, vm, CarControllerParams)
  dt_us = int(1e6 / 50)

  def setup() -> None:
    safety.set_safety_hooks(CarParams.SafetyModel.teslaPreap, 0)
    safety.init_tests()
    safety.set_controls_allowed(False)
    safety.set_controls_allowed_lateral(False)
    speed_msg = packer.make_can_msg_safety("ESP_B", 0, {"ESP_vehicleSpeed": speed * 3.6})
    for _ in range(10):
      assert safety.safety_rx_hook(speed_msg)

  t_us = 0
  epas_cnt = 0
  das_cnt = 0

  def send_epas(meas_angle: float) -> None:
    nonlocal epas_cnt
    msg = packer.make_can_msg_safety("EPAS_sysStatus", 0, {
      "EPAS_internalSAS": meas_angle,
      "EPAS_handsOnLevel": 0,
      "EPAS_eacStatus": 2,
      "EPAS_eacErrorCode": 0,
      "EPAS_sysStatusCounter": epas_cnt % 16,
    }, fix_checksum=_fix_epas_checksum)
    epas_cnt += 1
    assert safety.safety_rx_hook(msg)

  def send_cmd(cmd_angle: float, enabled: bool) -> bool:
    nonlocal t_us, das_cnt
    safety.set_timer(t_us)
    t_us += dt_us
    msg = packer.make_can_msg_safety("DAS_steeringControl", 0, {
      "DAS_steeringAngleRequest": cmd_angle,
      "DAS_steeringControlType": 1 if enabled else 0,
      "DAS_steeringControlCounter": das_cnt % 16,
    }, fix_checksum=_fix_das_checksum)
    das_cnt += 1
    return safety.safety_tx_hook(msg)

  setup()
  send_epas(measured)
  assert send_cmd(measured, enabled=False)

  safety.set_controls_allowed(True)
  safety.set_controls_allowed_lateral(True)
  send_epas(measured)
  assert not send_cmd(measured - 7.2, enabled=True)

  setup()
  last = measured
  for _ in range(6):
    send_epas(measured)
    last = apply_preap_steer_angle_limits(
      request, last, speed, measured, False, CarControllerParams, vm,
      panda_angle_synced=False,
    )
    assert send_cmd(last, enabled=False)

  safety.set_controls_allowed(True)
  safety.set_controls_allowed_lateral(True)
  send_epas(measured)
  last = apply_preap_steer_angle_limits(
    request, measured - 7.2, speed, measured, True, CarControllerParams, vm,
    panda_angle_synced=False,
  )
  assert abs(last - measured) <= vm_delta + 1e-9
  assert send_cmd(last, enabled=True)

  for _ in range(8):
    send_epas(measured)
    last = apply_preap_steer_angle_limits(
      request, last, speed, measured, True, CarControllerParams, vm,
      panda_angle_synced=True,
    )
    assert send_cmd(last, enabled=True)
