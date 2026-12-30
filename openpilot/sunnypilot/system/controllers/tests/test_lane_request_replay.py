"""Shadow evaluation only. Controller samples never enter the driving state machine."""
import pytest

from opendbc.car import structs
from openpilot.selfdrive.controls.lib.desire_helper import AutoLaneChangeMode, DesireHelper, LaneChangeDirection, LaneChangeState
from openpilot.sunnypilot.system.controllers.actions import ACTIONS


class ShadowRequest:
  """Count fresh confirmations that coincide with a driver-authorized transition."""
  def __init__(self):
    self.last_sample = -1.
    self.released = False

  def frame(self, helper, cs, *, now, button=None, stamp=None, connected=True, active=True):
    previous = helper.lane_change_state
    queued = helper.queued_changes
    helper.update(cs, lateral_active=active, lane_change_prob=0.)
    if not connected or not active:
      self.released = False
      self.last_sample = now
      return False
    fresh = stamp is not None and self.last_sample < stamp <= now and now - stamp <= 0.25
    if fresh:
      self.last_sample = stamp
    edge = self.released and button is not None
    self.released = button is None
    if not (edge and fresh and previous == LaneChangeState.preLaneChange and queued == 1 and helper.queued_changes == 1):
      return False
    if helper.lane_change_state != LaneChangeState.laneChangeStarting or cs.leftBlinker == cs.rightBlinker:
      return False
    direction = LaneChangeDirection.left if cs.leftBlinker else LaneChangeDirection.right
    return button == direction == helper.lane_change_direction and cs.steeringPressed


def armed(left=True):
  cp = structs.CarParams()
  cp.carFingerprint = "TESLA_MODEL_S_PREAP"
  helper = DesireHelper(cp)
  cs = structs.CarState()
  cs.vEgo = 24.
  cs.leftBlinker, cs.rightBlinker = left, not left
  cs.turnSignalStalkState = 1 if left else 2
  shadow = ShadowRequest()
  assert not shadow.frame(helper, cs, now=0.)
  assert helper.lane_change_state == LaneChangeState.preLaneChange
  cs.turnSignalStalkState = 0
  return helper, cs, shadow


@pytest.mark.parametrize("left", [True, False])
def test_manual_confirmation(left):
  helper, cs, shadow = armed(left)
  cs.steeringPressed = True
  cs.steeringTorque = 1. if left else -1.
  direction = LaneChangeDirection.left if left else LaneChangeDirection.right
  assert shadow.frame(helper, cs, now=1., button=direction, stamp=0.95)
  assert helper.lane_change_state == LaneChangeState.laneChangeStarting
  assert not shadow.frame(helper, cs, now=1.05, button=direction, stamp=1.05)
  assert helper.queued_changes == 1


@pytest.mark.parametrize("case", ["repeat", "disconnect", "stale", "future", "wrong", "lamp_off", "hazards", "duplicate"])
def test_invalid_confirmation_does_not_interfere_with_driver(case):
  helper, cs, shadow = armed()
  button = LaneChangeDirection.left
  if case in ("repeat", "duplicate", "disconnect"):
    assert not shadow.frame(helper, cs, now=0.8, button=button, stamp=0.8, connected=case != "disconnect")
    if case == "duplicate":
      assert not shadow.frame(helper, cs, now=0.85)
  cs.leftBlinker = case != "lamp_off"
  cs.rightBlinker = case == "hazards"
  cs.steeringPressed, cs.steeringTorque = True, 1.
  stamp = {"stale": 0.5, "future": 1.1, "duplicate": 0.8}.get(case, 1.)
  assert not shadow.frame(helper, cs, now=1., button=LaneChangeDirection.right if case == "wrong" else button, stamp=stamp)
  assert helper.lane_change_state == LaneChangeState.laneChangeStarting


@pytest.mark.parametrize("case", ["blocked", "slow", "inactive", "no_torque", "opposite"])
def test_controller_cannot_override_driver_checks(case):
  helper, cs, shadow = armed()
  cs.steeringPressed = case != "no_torque"
  cs.steeringTorque = -1. if case == "opposite" else float(cs.steeringPressed)
  cs.leftBlindspot = case == "blocked"
  if case == "slow":
    cs.vEgo = 1.
  assert not shadow.frame(helper, cs, now=1., button=LaneChangeDirection.left, stamp=1., active=case != "inactive")
  assert helper.lane_change_state in (LaneChangeState.preLaneChange, LaneChangeState.off)


def test_only_stalk_taps_can_queue_changes():
  helper, cs, shadow = armed()
  for i in range(1, 7):
    assert not shadow.frame(helper, cs, now=i / 20, button=LaneChangeDirection.left if i % 2 else None, stamp=i / 20)
    assert helper.queued_changes == 1
  cs.turnSignalStalkState = 1
  assert not shadow.frame(helper, cs, now=0.35)
  assert helper.queued_changes == 2
  cs.steeringPressed, cs.steeringTorque = True, 1.
  assert not shadow.frame(helper, cs, now=0.4, button=LaneChangeDirection.left, stamp=0.4)
  assert helper.lane_change_state == LaneChangeState.laneChangeStarting


def test_auto_lane_change_has_no_controller_confirmation():
  helper = DesireHelper()
  cs = structs.CarState()
  cs.vEgo, cs.leftBlinker = 24., True
  shadow = ShadowRequest()
  helper.alc.param_read_counter = 1
  helper.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGELESS
  assert not shadow.frame(helper, cs, now=0.)
  assert not shadow.frame(helper, cs, now=0.05)
  assert not shadow.frame(helper, cs, now=0.10, button=LaneChangeDirection.left, stamp=0.10)
  assert helper.lane_change_state == LaneChangeState.laneChangeStarting


def test_live_bindings_include_signals_and_cruise_steps_without_steering():
  assert set(ACTIONS) == {
    "cruise_up", "cruise_down", "signal_left", "signal_right", "signal_cancel", "personality", "bookmark", "dark",
    "signals", "rainbow", "radar", "torque_bar", "road_name", "developer",
  }
