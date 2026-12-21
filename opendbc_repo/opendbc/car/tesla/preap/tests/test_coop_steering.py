import math

import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.tesla.preap.coop_steering import CooperativeSteering
from opendbc.car.tesla.values import CAR, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


@pytest.fixture(scope="module")
def vm() -> VehicleModel:
  return VehicleModel(interfaces[CAR.TESLA_MODEL_S_PREAP].get_non_essential_params(CAR.TESLA_MODEL_S_PREAP))


class Driver:
  def __init__(self, vm, speed=10.0, wheel=0.0):
    self.vm = vm
    self.coop = CooperativeSteering()
    self.state = structs.CarState(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=wheel)
    self.angle = 0.0

  def tick(self, torque, request=0.0, lane=0):
    self.state.steeringTorque = torque
    self.angle = self.coop.update(request, self.angle, self.state, lane, self.vm)
    return self.angle


def test_entry_ramps_upstream_before_blending_opposing_torque(vm):
  assisted, neutral = Driver(vm, 4.0, -100), Driver(vm, 4.0, -100)
  # The model still ramps during torque confirmation. An opposing request
  # can slow that ramp once confirmed even with a distant model target.
  for _ in range(5):
    assert assisted.tick(-1.5, 30) == pytest.approx(neutral.tick(0, 30))
  assert assisted.angle == pytest.approx(-98.2)
  for _ in range(15):
    assert assisted.tick(-1.5, 30) < neutral.tick(0, 30)
    assert assisted.angle - assisted.coop.applied_offset == pytest.approx(neutral.angle)


@pytest.mark.parametrize('speed', [0.0, 5.0, 12.0, 30.0])
def test_torque_moves_past_wheel_and_respects_speed_limits(vm, speed):
  left, right = Driver(vm, speed), Driver(vm, speed)
  max_step = min(5.0, get_max_angle_delta_vm(max(speed, 1.0), vm, CarControllerParams))
  max_angle = min(360.0, get_max_angle_vm(max(speed, 1.0), vm, CarControllerParams))
  for _ in range(100):
    prev = left.angle
    angle = left.tick(2.5)
    assert right.tick(-2.5) == pytest.approx(-angle)
    assert 0 <= angle - prev <= max_step + 1e-6
    assert angle <= min(max_angle, 20.0)
  expected = math.degrees(vm.get_steer_from_curvature(1.75 / max(1, speed)**2, speed, 0))
  assert angle == pytest.approx(min(expected, 20.0), abs=0.005)
  assert angle > 2.0
  assert left.tick(0.0) < angle
  for _ in range(45):
    prev = left.angle
    assert 0.0 <= left.tick(0.0) <= prev
  assert left.angle < 0.02


def test_torque_target_stops_growing_at_full_effort_and_reverses(vm):
  driver = Driver(vm, 20)
  for torque in (-0.75, -0.6, 0, 0.6, 0.75):
    assert driver.tick(torque) == 0.0
  for _ in range(5):
    assert driver.tick(0.76) == 0.0
  assert 0 < driver.tick(0.76) < 0.03
  gain = math.degrees(vm.get_steer_from_curvature(1 / 20**2, 20, 0))
  for torque in (1.5, 2.5, 2.99, -2.5):
    for _ in range(160):
      driver.tick(torque)
    assert driver.angle == pytest.approx(gain * math.copysign(min(abs(torque) - 0.75, 1.75), torque), abs=0.001)


@pytest.mark.parametrize('sign', [-1, 1])
def test_repeated_epas_torque_reversals_do_not_build_offset(vm, sign):
  driver = Driver(vm, 5)
  for _ in range(50):
    driver.tick(0)
  # Each 25 Hz EPAS sample drives two 50 Hz angle commands.
  for _ in range(25):
    for torque in (2.1 * sign, 1.6 * sign, -1.8 * sign, -2.4 * sign, 0.3):
      assert driver.tick(torque) == 0.0
      assert driver.tick(torque) == 0.0
  for _ in range(40):
    driver.tick(1.75 * sign)
  assert driver.angle * sign > 7
  # At 5 m/s the final limit is 5° per send. Cancel the old target
  # without jumping across neutral or waiting to confirm the reversal.
  for _ in range(5):
    previous = driver.angle * sign
    assert driver.tick(-1.75 * sign) * sign == pytest.approx(max(0.0, previous - 5.0))
  assert driver.tick(-1.75 * sign) * sign < 0


@pytest.mark.parametrize('sign', [-1, 1])
def test_sustained_push_leads_the_wheel_past_the_old_plateau(vm, sign):
  # Route 17c: the model held -2.8° while the driver moved past the old
  # 14° cooperative limit. A full push must still assist, not pull back.
  driver = Driver(vm, 0, -2.8 * sign)
  for _ in range(50):
    driver.tick(0, -2.8 * sign)
  for i in range(50):
    driver.state.steeringAngleDeg = sign * min(-2.8 + i * 0.5, 13.5)
    angle = driver.tick(2.0 * sign, -2.8 * sign)
    if i >= 32:
      assert 0 < (angle - driver.state.steeringAngleDeg) * sign <= 20.0
  assert driver.coop.applied_offset * sign > 30.0

  # Once the push stops the extra travel must not persist or change sign.
  for _ in range(20):
    previous = driver.angle * sign
    assert -2.8 <= driver.tick(0, -2.8 * sign) * sign < previous
  assert abs(driver.coop.applied_offset) < 1.5


def test_brief_inputs_do_not_accumulate_across_release_or_reset(vm):
  driver = Driver(vm)
  for _ in range(4):
    assert driver.tick(2) == 0.0
  assert driver.tick(0.75) == 0.0
  for _ in range(5):
    assert driver.tick(2) == 0.0
  driver.coop.reset()
  assert driver.tick(2) == 0.0


def test_same_direction_model_motion_is_not_added_twice(vm):
  driver = Driver(vm, 5)
  for _ in range(50):
    driver.tick(0)
  for _ in range(5):
    assert driver.tick(1.5) == 0.0
  assert driver.tick(1.5, 0.5) == pytest.approx(1.875)
  assert driver.coop.applied_offset == pytest.approx(1.375)


@pytest.mark.parametrize('sign', [-1, 1])
def test_opposing_input_is_not_hidden_behind_the_measured_wheel_clip(vm, sign):
  driver = Driver(vm, 3)
  for _ in range(70):
    driver.tick(0, 120 * sign)
  assert driver.angle * sign == 20.0
  for _ in range(5):
    assert driver.tick(-1.5 * sign, 120 * sign) * sign == 20.0
  assert driver.tick(-1.5 * sign, 120 * sign) * sign == pytest.approx(18.125)
  # As the wheel catches up to the model, the earlier correction must not
  # grow out of a previously unreachable part of the model request.
  for _ in range(20):
    driver.state.steeringAngleDeg += 3 * sign
    driver.tick(0, 120 * sign)
    assert abs(driver.coop.applied_offset) <= 1.875 + 1e-5


def test_measured_wheel_clip_does_not_store_unreachable_assistance(vm):
  driver = Driver(vm, 3)
  for _ in range(150):
    driver.tick(2.5, 10.0)
  assert driver.angle == 20.0
  driver.state.steeringAngleDeg = 20.0
  assert 10.0 < driver.tick(0.0, 10.0) < 20.0
  driver.coop.reset()
  driver.state.steeringAngleDeg = -10.0
  assert driver.tick(0.0, -10.0) == -10.0
  assert driver.coop.applied_offset == 0.0


@pytest.mark.parametrize('lane', [-1, 1])
def test_lane_change_suppresses_held_nudge_but_preserves_countersteering(vm, lane):
  driver = Driver(vm)
  for _ in range(20):
    assert driver.tick(lane, lane=lane) == 0.0
  assert driver.tick(0.6 * lane) == 0.0
  assert driver.tick(lane) == 0.0
  assert driver.tick(0.0) == 0.0
  for _ in range(5):
    assert driver.tick(lane) == 0.0
  assert lane * driver.tick(lane) > 0.0
  for _ in range(20):
    driver.tick(lane, lane=lane)
  assert driver.angle == 0.0
  for _ in range(5):
    assert driver.tick(-lane, lane=lane) == 0.0
  assert lane * driver.tick(-lane, lane=lane) < 0.0
  driver.coop.reset()
  for _ in range(5):
    assert driver.tick(lane) == 0.0
  assert driver.tick(lane) * lane > 0.0
