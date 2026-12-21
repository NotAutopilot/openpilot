"""Pre-AP adaptation of dzid26 and hiimisaac's virtual torsion bar (sunnypilot/opendbc#588).

Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.
See LICENSE.md for licensing terms.
"""
import math

from opendbc.car import DT_CTRL, rate_limit, structs
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.tesla.preap.carcontroller import apply_preap_steer_angle_limits
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


DT = DT_CTRL * CarControllerParams.STEER_STEP
LIMITS = CarControllerParams.ANGLE_LIMITS
ENTRY_ACCEL = 300.0  # deg/s²
DEADZONE_NM = 0.75
CONFIRM_FRAMES = round(0.10 / DT)
NUDGE_RELEASE_NM = 0.5
TORQUE_RANGE = 2.5 - DEADZONE_NM
MAX_LAT_ACCEL = 1.75  # m/s² at full effort; original 1 m/s² per Nm above the firmer deadzone
MAX_GAIN = 32.0  # deg/Nm; 2 Nm of sustained torque spans the 40° wheel-relative window
DELTA_PER_NM = 125.0 * DT  # deg/frame/Nm
RETURN_FRACTION = 0.15  # retain the damped tune's low-speed release at 50 Hz


def _bound(value: float, limit: float) -> float:
  return min(limit, max(-limit, value))


class CooperativeSteering:
  """Blend signed driver torque with the model at 50 Hz, downstream of takeover checks."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self._delta = 0.0
    self._offset = 0.0
    self._nudge = 0
    self._direction = 0
    self._held_frames = 0
    self.applied_offset = 0.0

  def _update_offset(self, torque: float, speed: float, lane: int, upstream_step: float, VM: VehicleModel) -> None:
    # A held lane-change nudge is not another steering request. Opposing torque still works.
    nudge = lane or self._nudge
    self._nudge = nudge if nudge * torque > NUDGE_RELEASE_NM else 0
    if self._nudge or lane * self._offset > 0.0:
      self._offset = 0.0
    # Rack feedback can alternate every 80-100 ms. Require sustained effort
    # before adding assistance, never before unwinding it or checking takeover.
    effort = 0.0 if self._nudge else torque - _bound(torque, DEADZONE_NM)
    direction = (effort > 0) - (effort < 0)
    if direction != self._direction:
      self._direction = direction
      self._held_frames = 0
      # Countersteering cancels the old request immediately. The final
      # angle limiter still slews back from the last transmitted command.
      if direction * self._offset < 0.0:
        self._offset = 0.0
    if direction and self._held_frames < CONFIRM_FRAMES:
      self._held_frames += 1
      effort = 0.0
    if effort == 0.0 and self._offset == 0.0:
      return

    curvature = MAX_LAT_ACCEL / max(1.0, speed)**2
    full_angle = math.degrees(VM.get_steer_from_curvature(curvature, speed, 0.0))
    gain = min(full_angle / TORQUE_RANGE, MAX_GAIN)
    target = _bound(effort, TORQUE_RANGE) * gain

    # More low-speed travel must not slow the return when effort falls.
    response = min(DELTA_PER_NM / gain, 1.0)
    if abs(target) < abs(self._offset):
      step = (target - self._offset) * max(response, RETURN_FRACTION)
    else:
      step = (target - self._offset) * response
      # Don't add assistance twice if the model is already turning that way.
      if step * upstream_step > 0.0:
        step -= _bound(upstream_step, abs(step))
    self._offset += step

  def update(self, request: float, last_sent: float, state: structs.CarState, lane: int, VM: VehicleModel) -> float:
    wheel = state.steeringAngleDeg
    speed = state.vEgoRaw
    if self._delta == 0.0:
      # Panda anchors the first enabled packet to the current wheel, not the last disabled packet.
      last_sent = _bound(wheel, LIMITS.STEER_ANGLE_MAX)
      self._upstream = self._ramped = self._baseline = last_sent

    # Keep a separate model trajectory. Feeding the driver's offset back into
    # this limiter would accumulate the same torque on every steering send.
    self._upstream = apply_steer_angle_limits_vm(request, self._upstream, speed, wheel, True, CarControllerParams, VM)
    self._delta = min(self._delta + ENTRY_ACCEL * DT**2, LIMITS.MAX_ANGLE_RATE)
    self._ramped = rate_limit(self._upstream, self._ramped, -self._delta, self._delta)

    # Pre-AP also clips the target to the measured wheel. Blend against the
    # reachable no-torque command, not an upstream angle far beyond that clip:
    # otherwise an invisible offset can surface after the driver releases.
    previous = self._baseline
    neutral = rate_limit(self._ramped, previous, -self._delta, self._delta)
    self._baseline = apply_preap_steer_angle_limits(neutral, previous, speed, wheel, True, CarControllerParams, VM)
    self._update_offset(state.steeringTorque, state.vEgo, lane, self._baseline - previous, VM)
    if self._offset == 0.0 and previous == last_sent:
      self.applied_offset = 0.0
      return self._baseline

    # Final resume ramp starts at the transmitted angle so a clipped command
    # cannot keep advancing unseen while the driver releases the wheel.
    target = self._baseline + self._offset
    combined = rate_limit(target, last_sent, -self._delta, self._delta)
    angle = apply_preap_steer_angle_limits(combined, last_sent, speed, wheel, True, CarControllerParams, VM)
    error = target - angle
    if error * self._offset > 0.0:
      self._offset -= _bound(error, abs(self._offset))

    # controlsd subtracts only the driver contribution when testing for saturation.
    self.applied_offset = angle - self._baseline
    return angle
