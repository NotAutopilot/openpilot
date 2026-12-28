from types import SimpleNamespace
from typing import Any, cast

import pytest

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AUTO_LANE_CHANGE_TIMER, AutoLaneChangeMode


LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection


def _car_state(*, left=True, right=False, lever=0):
  return SimpleNamespace(
    vEgo=30.0,
    leftBlinker=left,
    rightBlinker=right,
    turnSignalStalkState=lever,
    leftBlindspot=False,
    rightBlindspot=False,
    steeringPressed=False,
    steeringTorque=0.0,
    brakePressed=False,
  )


def _helper(cooperative=False):
  CP = structs.CarParams()
  CP.carFingerprint = "TESLA_MODEL_S_PREAP"
  CP.safetyConfigs = [{"safetyModel": "teslaPreap", "safetyParam": 128 if cooperative else 0}]
  helper = DesireHelper(CP)
  cast(Any, helper.alc).update_params = lambda: None
  helper.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
  cast(Any, helper.lane_turn_controller).update_params = lambda: None
  return helper


@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("cooperative", [True, False])
def test_nudge_still_needs_clear_lane_and_countersteering_cancels_queue(direction, cooperative):
  helper = _helper(cooperative)
  lever = 1 if direction == 1 else 2
  cs = _car_state(left=direction == 1, right=direction == -1, lever=lever)
  helper.update(cs, True, 1.0)
  cs.turnSignalStalkState = 0
  cs.steeringPressed = True
  cs.steeringTorque = direction * 1.2
  cs.leftBlindspot = cs.rightBlindspot = True
  helper.update(cs, True, 1.0)
  assert helper.lane_change_state == LaneChangeState.preLaneChange
  cs.turnSignalStalkState = lever
  cs.leftBlindspot = cs.rightBlindspot = False
  helper.update(cs, True, 1.0)
  assert helper.lane_change_state == LaneChangeState.preLaneChange
  cs.steeringPressed = False
  cs.steeringTorque = 0.0
  helper.update(cs, True, 1.0)
  cs.steeringPressed = True
  cs.steeringTorque = direction * 1.2
  helper.update(cs, True, 1.0)
  assert helper.lane_change_state == LaneChangeState.laneChangeStarting
  assert helper.queued_changes == 2
  cs.steeringTorque *= -1
  helper.update(cs, True, 1.0)
  if cooperative:
    assert helper.lane_change_state == LaneChangeState.off
    assert helper.queued_changes == 0
    assert helper.desire == log.Desire.none
    helper.update(cs, True, 1.0)
    assert helper.lane_change_state == LaneChangeState.off
  else:
    assert helper.lane_change_state == LaneChangeState.laneChangeStarting


@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("cooperative", [True, False])
@pytest.mark.parametrize("debounced", [True, False])
def test_each_arm_requires_release_and_new_directional_nudge(direction, cooperative, debounced):
  helper = _helper(cooperative)
  lever = 1 if direction == 1 else 2
  cs = _car_state(left=direction == 1, right=direction == -1, lever=lever)
  cs.steeringPressed = debounced
  cs.steeringTorque = direction * 1.2
  helper.update(cs, True, 1.0)
  cs.turnSignalStalkState = 0
  cs.steeringPressed = True
  helper.update(cs, True, 1.0)
  assert helper.lane_change_state == LaneChangeState.preLaneChange

  cs.turnSignalStalkState = lever
  cs.steeringPressed = False
  cs.steeringTorque = 0.0
  helper.update(cs, True, 1.0)
  assert helper.queued_changes == 2
  cs.turnSignalStalkState = 0
  cs.steeringPressed = True
  cs.steeringTorque = direction * 1.2
  helper.update(cs, True, 1.0)
  assert helper.lane_change_state == LaneChangeState.laneChangeStarting
  for _ in range(45):
    helper.update(cs, True, 0.0)
  assert helper.queued_changes == 1
  assert helper.lane_change_state == LaneChangeState.preLaneChange
  cs.steeringPressed = False
  cs.steeringTorque = 0.0
  helper.update(cs, True, 1.0)
  cs.steeringPressed = True
  cs.steeringTorque = direction * 1.2
  helper.update(cs, True, 1.0)
  assert helper.lane_change_state == LaneChangeState.laneChangeStarting


def test_opposite_physical_tap_cancels_armed_lane_change():
  helper = _helper()
  helper.update(_car_state(lever=1), True, 1.0)
  assert helper.lane_change_state == LaneChangeState.preLaneChange
  assert helper.lane_change_direction == LaneChangeDirection.left

  helper.update(_car_state(lever=0), True, 1.0)
  helper.update(_car_state(lever=2), True, 1.0)
  assert helper.lane_change_state == LaneChangeState.off
  assert helper.lane_change_direction == LaneChangeDirection.none


def test_held_opposite_lever_does_not_rearm():
  helper = _helper()
  helper.update(_car_state(lever=1), True, 1.0)
  helper.update(_car_state(lever=2), True, 1.0)
  helper.update(_car_state(lever=2), True, 1.0)
  assert helper.lane_change_state == LaneChangeState.off


class _Drive:
  """The lamp follows the lever, then stays lit while a lane change is active."""

  def __init__(self, mode, direction=1):
    self.helper = _helper()
    self.helper.alc.lane_change_set_timer = mode
    self.direction = direction
    self.edge = False
    self.brake = False
    self.nudge = False

  def step(self, lever=False, opposite=False, n=1, prob=0.0):
    for _ in range(n):
      left = self.direction == 1
      lamp = lever or self.helper.lane_change_state != LaneChangeState.off
      cs = _car_state(left=lamp and left, right=lamp and not left)
      cs.turnSignalStalkState = (1 if left != opposite else 2) if lever or opposite else 0
      cs.brakePressed = self.brake
      cs.steeringPressed = self.nudge
      cs.steeringTorque = 1.2 * self.direction if self.nudge else 0.0
      self.helper.update(cs, True, prob, self.edge and left, self.edge and not left)
    return self.helper.lane_change_state

  def seconds_until(self, state, limit=10.0):
    for i in range(int(limit / DT_MDL)):
      if self.helper.lane_change_state == state:
        return i * DT_MDL
      self.step()
    raise AssertionError(f"never reached {state}")


@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("mode", [m for m in AUTO_LANE_CHANGE_TIMER if m > AutoLaneChangeMode.NUDGE])
def test_timer_starts_one_change_then_releases_signal(mode, direction):
  drive = _Drive(mode, direction)
  assert drive.step(lever=True) == LaneChangeState.preLaneChange
  assert drive.seconds_until(LaneChangeState.laneChangeStarting) == pytest.approx(AUTO_LANE_CHANGE_TIMER[mode], abs=2.1 * DT_MDL)
  assert drive.helper.lane_change_direction == (LaneChangeDirection.left if direction == 1 else LaneChangeDirection.right)
  drive.seconds_until(LaneChangeState.off)
  assert drive.step(n=100) == LaneChangeState.off


def test_off_never_arms():
  drive = _Drive(AutoLaneChangeMode.OFF)
  drive.nudge = True
  for _ in range(20):
    assert drive.step(lever=True) == LaneChangeState.off


def test_nudge_mode_never_starts_without_nudge():
  drive = _Drive(AutoLaneChangeMode.NUDGE)
  drive.step(lever=True)
  for _ in range(200):
    assert drive.step() != LaneChangeState.laneChangeStarting
  assert drive.helper.lane_change_state == LaneChangeState.off


@pytest.mark.parametrize("block", ["edge", "brake"])
def test_edge_and_brake_hold_timer_but_allow_nudge(block):
  drive = _Drive(AutoLaneChangeMode.ONE_SECOND)
  setattr(drive, block, True)
  drive.step(lever=True)
  assert drive.step(n=60) == LaneChangeState.preLaneChange
  drive.nudge = True
  assert drive.step() == LaneChangeState.laneChangeStarting


def test_opposite_tap_cancels_timer():
  drive = _Drive(AutoLaneChangeMode.THREE_SECONDS)
  drive.step(lever=True)
  drive.step(n=20)
  assert drive.step(opposite=True) == LaneChangeState.off
  assert drive.step(n=100) == LaneChangeState.off


def test_queued_change_waits_for_nudge():
  drive = _Drive(AutoLaneChangeMode.ONE_SECOND)
  drive.step(lever=True)
  drive.step()
  drive.step(lever=True)
  drive.seconds_until(LaneChangeState.laneChangeStarting)
  drive.seconds_until(LaneChangeState.preLaneChange)
  assert drive.step(n=100) == LaneChangeState.preLaneChange
  drive.nudge = True
  assert drive.step() == LaneChangeState.laneChangeStarting


def test_timer_restarts_for_next_signal():
  drive = _Drive(AutoLaneChangeMode.TWO_SECONDS)
  for _ in range(2):
    drive.step(lever=True)
    assert drive.seconds_until(LaneChangeState.laneChangeStarting) == pytest.approx(2.0, abs=2.1 * DT_MDL)
    drive.seconds_until(LaneChangeState.off)
    drive.step(n=5)
