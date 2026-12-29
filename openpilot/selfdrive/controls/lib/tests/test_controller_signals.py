"""Pre-AP controller presses observed at model cadence, with the indicator following the request."""
import pytest

from opendbc.car import structs
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeDirection, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AUTO_LANE_CHANGE_TIMER, AutoLaneChangeMode

TurnDirection = custom.ModelDataV2SP.TurnDirection
TIMED = [m for m in AUTO_LANE_CHANGE_TIMER if m > AutoLaneChangeMode.NUDGE]


class Drive:
  def __init__(self, mode=AutoLaneChangeMode.NUDGE, speed=24., fingerprint="TESLA_MODEL_S_PREAP"):
    cp = structs.CarParams()
    cp.carFingerprint = fingerprint
    self.helper = DesireHelper(cp)
    self.helper.alc.update_params = lambda: None
    self.helper.alc.lane_change_set_timer = mode
    self.helper.lane_turn_controller.update_params = lambda: None
    self.helper.lane_turn_controller.enabled = True
    self.helper.lane_turn_controller.lane_turn_value = 8.5
    self.cs = structs.CarState()
    self.cs.vEgo = speed
    self.active = True
    self.lamp = True
    self.now = 100.
    self.request = None

  @property
  def state(self):
    return self.helper.lane_change_state

  def step(self, button=None, n=1, prob=0.):
    for _ in range(n):
      self.now += DT_MDL
      if button:
        self.request = {"id": int(self.now * 1e9), "direction": button, "time": self.now}
      self.helper.update(self.cs, self.active, prob, controller_signal=self.request, now=self.now)
      button = None
      # controlsd drives the lamp from the lane change or the signal request
      left = right = False
      if self.state != LaneChangeState.off:
        left = self.helper.lane_change_direction == LaneChangeDirection.left
        right = not left
      elif self.helper.signal_request != TurnDirection.none:
        left = self.helper.signal_request == TurnDirection.turnLeft
        right = not left
      lever = self.cs.turnSignalStalkState
      self.cs.leftBlinker = lever == 1 or (self.lamp and left)
      self.cs.rightBlinker = lever == 2 or (self.lamp and right)
    return self.state

  def nudge(self, torque):
    self.cs.steeringPressed = bool(torque)
    self.cs.steeringTorque = torque


@pytest.mark.parametrize("side,torque", [("left", 2.), ("right", -2.)])
def test_nudge_setting_signals_at_once_and_waits_for_the_wheel(side, torque):
  drive = Drive()
  assert drive.step(side) == LaneChangeState.preLaneChange
  assert drive.helper.lane_change_direction == getattr(LaneChangeDirection, side)
  assert drive.step(n=60) == LaneChangeState.preLaneChange
  drive.nudge(-torque)
  assert drive.step() == LaneChangeState.preLaneChange
  drive.nudge(0.)
  drive.step()
  drive.nudge(torque)
  assert drive.step() == LaneChangeState.laneChangeStarting
  assert drive.helper.desire == (log.Desire.laneChangeLeft if side == "left" else log.Desire.laneChangeRight)


def test_nudge_setting_expires_without_a_nudge():
  drive = Drive()
  drive.step("left")
  assert drive.step(n=150) == LaneChangeState.off
  assert drive.step(n=100) == LaneChangeState.off


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("mode", TIMED)
def test_controller_matches_stalk_timing(mode, side):
  def ticks(use_stalk):
    drive = Drive(mode)
    if use_stalk:
      drive.cs.turnSignalStalkState = 1 if side == "left" else 2
      drive.cs.leftBlinker, drive.cs.rightBlinker = side == "left", side == "right"
    drive.step(None if use_stalk else side)
    drive.cs.turnSignalStalkState = 0
    for i in range(200):
      if drive.state == LaneChangeState.laneChangeStarting:
        return i
      drive.step()
    raise AssertionError("never started")

  assert ticks(False) == ticks(True)
  assert ticks(False) * DT_MDL == pytest.approx(AUTO_LANE_CHANGE_TIMER[mode], abs=2.1 * DT_MDL)


def test_timed_change_runs_once():
  drive = Drive(AutoLaneChangeMode.ONE_SECOND)
  drive.step("left")
  states = {drive.step() for _ in range(300)}
  assert LaneChangeState.laneChangeFinishing in states and drive.state == LaneChangeState.off
  assert {drive.step() for _ in range(200)} == {LaneChangeState.off}


def test_never_moves_before_the_indicator_is_lit():
  drive = Drive(AutoLaneChangeMode.NUDGELESS)
  drive.lamp = False
  drive.step("left")
  states = {drive.step() for _ in range(100)}
  assert LaneChangeState.laneChangeStarting not in states and drive.state == LaneChangeState.off


@pytest.mark.parametrize("button", ["right", "cancel"])
@pytest.mark.parametrize("when", [2, 30])
def test_opposite_or_cancel_withdraws_even_after_the_change_starts(button, when):
  drive = Drive(AutoLaneChangeMode.ONE_SECOND)
  drive.step("left")
  drive.step(n=when)
  assert drive.step(button) == LaneChangeState.off
  # the lamp can return one last flash
  drive.cs.leftBlinker = True
  assert {drive.step() for _ in range(60)} == {LaneChangeState.off}


def test_same_direction_press_queues_like_the_stalk():
  drive = Drive()
  drive.step("left")
  drive.step(n=3)
  drive.step("left")
  assert drive.helper.queued_changes == 2 and drive.state == LaneChangeState.preLaneChange


@pytest.mark.parametrize("mode", [AutoLaneChangeMode.NUDGE, AutoLaneChangeMode.NUDGELESS])
@pytest.mark.parametrize("side,desire", [("left", log.Desire.turnLeft), ("right", log.Desire.turnRight)])
def test_signal_while_stopped_gives_a_turn_desire_until_the_turn_ends(mode, side, desire):
  drive = Drive(mode, speed=0.)
  sign = 1 if side == "left" else -1
  request = TurnDirection.turnLeft if side == "left" else TurnDirection.turnRight
  drive.step(side)
  assert drive.step(n=2400) == LaneChangeState.off  # two minutes at a red light
  assert drive.helper.signal_request == request and drive.helper.lane_turn_direction == request
  assert desire in {(drive.step(), drive.helper.desire)[1] for _ in range(3)}
  drive.cs.vEgo = 5.
  drive.cs.steeringAngleDeg = 200. * sign
  drive.step(n=60)
  assert drive.helper.signal_request == request
  drive.cs.steeringAngleDeg = 5. * sign
  drive.step(n=2)
  assert drive.helper.signal_request == TurnDirection.none
  assert drive.helper.lane_turn_direction == TurnDirection.none


@pytest.mark.parametrize("end", ["cancel", "opposite", "lever", "inactive"])
def test_held_signal_ends(end):
  drive = Drive(speed=0.)
  drive.step("left")
  drive.step(n=5)
  if end == "lever":
    drive.cs.turnSignalStalkState = 2
  elif end == "inactive":
    drive.active = False
  drive.step({"cancel": "cancel", "opposite": "right"}.get(end))
  assert drive.helper.signal_request == TurnDirection.none


def test_held_signal_never_becomes_a_lane_change_when_accelerating():
  drive = Drive(AutoLaneChangeMode.NUDGELESS, speed=8.)
  drive.step("left")
  drive.cs.vEgo = 20.
  assert {drive.step() for _ in range(1300)} == {LaneChangeState.off}
  assert drive.helper.signal_request == TurnDirection.none


def test_wrong_way_echo_is_not_a_turn():
  drive = Drive(speed=0.)
  drive.step("left")
  drive.step(n=3)
  drive.step("right")
  drive.step("right")
  drive.cs.leftBlinker, drive.cs.rightBlinker = True, False
  drive.step()
  assert drive.helper.signal_request == TurnDirection.turnRight
  assert drive.helper.lane_turn_direction == TurnDirection.none


def test_slowing_while_armed_keeps_the_signal_for_the_turn():
  drive = Drive()
  drive.step("right")
  drive.step(n=5)
  drive.cs.vEgo = 7.
  assert drive.step() == LaneChangeState.off
  assert drive.helper.signal_request == TurnDirection.turnRight


def test_lane_change_off_only_signals():
  drive = Drive(AutoLaneChangeMode.OFF)
  assert drive.step("left") == LaneChangeState.off
  assert drive.helper.signal_request == TurnDirection.turnLeft
  drive.nudge(2.)
  assert {drive.step() for _ in range(50)} == {LaneChangeState.off}


@pytest.mark.parametrize("cause", ["inactive", "stale", "hazards", "lever"])
def test_rejected_press_is_not_deferred(cause):
  drive = Drive(AutoLaneChangeMode.NUDGELESS)
  drive.active = cause != "inactive"
  if cause == "hazards":
    drive.cs.leftBlinker = drive.cs.rightBlinker = True
  if cause == "lever":
    drive.cs.turnSignalStalkState = 2
  if cause == "stale":
    drive.request = {"id": 1, "direction": "left", "time": 99.}
  drive.step(None if cause == "stale" else "left")
  drive.active = True
  drive.cs.turnSignalStalkState = 0
  drive.cs.leftBlinker = drive.cs.rightBlinker = False
  drive.step(n=50)
  assert drive.helper.lane_change_direction != LaneChangeDirection.left


@pytest.mark.parametrize("field,value", [("time", float("nan")), ("time", 200.), ("direction", "invalid"), ("id", None)])
def test_invalid_press(field, value):
  drive = Drive(AutoLaneChangeMode.NUDGELESS)
  drive.request = {"id": 1, "direction": "left", "time": 100.05, field: value}
  assert drive.step(n=20) == LaneChangeState.off


def test_non_preap_ignores_controller():
  drive = Drive(AutoLaneChangeMode.NUDGELESS, fingerprint="OTHER")
  assert drive.step("left") == LaneChangeState.off
  assert drive.helper.signal_request == TurnDirection.none
