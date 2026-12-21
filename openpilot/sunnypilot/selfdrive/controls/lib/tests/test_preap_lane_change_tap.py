from types import SimpleNamespace
from typing import Any, cast

import pytest

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode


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
