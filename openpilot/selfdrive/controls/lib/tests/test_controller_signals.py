"""Pre-AP controller requests observed at model cadence, including lamp feedback."""

import pytest

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeDirection, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode


class Drive:
  def __init__(self, fingerprint="TESLA_MODEL_S_PREAP"):
    cp = structs.CarParams()
    cp.carFingerprint = fingerprint
    self.helper = DesireHelper(cp)
    self.cs = structs.CarState()
    self.cs.vEgo = 24.
    self.active = True
    self.request = None

  def step(self, tick, button=None, *, heartbeat=True):
    now = 100. + tick / 20
    if button is not None:
      self.request = {"id": int(now * 1e9), "direction": button, "started": now, "time": now}
    if heartbeat and self.request is not None:
      self.request["time"] = now
    signal = self.request.copy() if isinstance(self.request, dict) else self.request
    self.helper.update(self.cs, self.active, 0., controller_signal=signal, now=now)

  def assert_off(self):
    assert self.helper.lane_change_state == LaneChangeState.off
    assert self.helper.lane_change_direction == LaneChangeDirection.none
    assert self.helper.queued_changes == 0
    assert self.helper.desire == log.Desire.none

  def arm(self, side="left"):
    self.step(0, side)
    for tick in range(1, 40):
      self.step(tick)
      self.assert_off()
    self.step(40)
    assert self.helper.lane_change_state == LaneChangeState.preLaneChange
    assert self.helper.lane_change_direction == getattr(LaneChangeDirection, side)
    assert self.helper.queued_changes == 1
    assert self.helper.desire == log.Desire.none

  def nudge(self, torque):
    self.cs.steeringPressed = bool(torque)
    self.cs.steeringTorque = torque


@pytest.mark.parametrize("side", ["left", "right"])
def test_signal_after_two_seconds_then_fresh_driver_confirmation(side):
  drive = Drive()
  drive.arm(side)
  drive.cs.leftBlinker = side == "left"
  drive.cs.rightBlinker = side == "right"
  for tick in range(41, 61):
    drive.step(tick)
    assert drive.helper.lane_change_state == LaneChangeState.preLaneChange
    assert drive.helper.queued_changes == 1
    assert drive.helper.desire == log.Desire.none
  drive.nudge(2. if side == "left" else -2.)
  drive.step(61)
  assert drive.helper.lane_change_state == LaneChangeState.laneChangeStarting
  assert drive.helper.desire == (log.Desire.laneChangeLeft if side == "left" else log.Desire.laneChangeRight)
  # Losing the accessory after the driver's nudge cannot undo an ongoing maneuver.
  drive.request = None
  drive.step(62)
  assert drive.helper.lane_change_state == LaneChangeState.laneChangeStarting


@pytest.mark.parametrize("button", ["left", "right", "cancel"])
@pytest.mark.parametrize("when", [2, 40, 44])
def test_second_press_cancels_without_reversing_or_queueing(button, when):
  drive = Drive()
  drive.step(0, "left")
  for tick in range(1, when):
    drive.cs.leftBlinker = tick > 40
    drive.step(tick)
  drive.step(when, button)
  drive.assert_off()
  for tick in range(when + 1, when + 51):
    # A final blink can arrive after the outgoing indicator request clears.
    drive.cs.leftBlinker = when > 40 and tick in (when + 1, when + 4)
    drive.step(tick)
    drive.assert_off()


@pytest.mark.parametrize("when", [15, 43])
@pytest.mark.parametrize("cause", ["disconnect", "inactive", "brake", "slow", "stale"])
def test_interruption_does_not_resume_on_same_heartbeat(when, cause):
  drive = Drive()
  drive.step(0, "left")
  for tick in range(1, when):
    drive.cs.leftBlinker = tick > 40
    drive.step(tick)
  saved = drive.request.copy()
  if cause == "disconnect":
    drive.request = None
  elif cause == "inactive":
    drive.active = False
  elif cause == "brake":
    drive.cs.brakePressed = True
  elif cause == "slow":
    drive.cs.vEgo = 3.
  elif cause == "stale":
    drive.request["time"] -= 0.3
  drive.step(when, heartbeat=False)
  drive.assert_off()
  drive.active = True
  drive.cs.brakePressed = drive.cs.leftBlinker = False
  drive.cs.vEgo = 24.
  drive.request = saved
  for tick in range(when + 1, when + 51):
    drive.step(tick)
    drive.assert_off()


@pytest.mark.parametrize("field,value", [
  ("started", 99.), ("started", 101.), ("started", float("nan")), ("time", 99.), ("time", 101.),
  ("time", float("inf")), ("direction", "invalid"), ("id", None),
])
def test_invalid_press_cannot_begin_countdown(field, value):
  drive = Drive()
  drive.request = {"id": 100000000000, "direction": "left", "started": 100., "time": 100.}
  drive.request[field] = value
  drive.step(0, heartbeat=False)
  for tick in range(1, 51):
    drive.step(tick)
    drive.assert_off()


def test_nudge_before_lamp_feedback_does_not_carry_over():
  drive = Drive()
  drive.arm()
  drive.nudge(2.)
  drive.step(41)
  assert drive.helper.desire == log.Desire.none
  drive.cs.leftBlinker = True
  drive.step(42)
  assert drive.helper.desire == log.Desire.none
  drive.nudge(0.)
  drive.step(43)
  drive.nudge(2.)
  drive.step(44)
  assert drive.helper.lane_change_state == LaneChangeState.laneChangeStarting


@pytest.mark.parametrize("block", ["blindspot", "wrong_direction"])
def test_blocked_nudge_is_not_deferred_consent(block):
  drive = Drive()
  drive.arm()
  drive.cs.leftBlinker = True
  drive.step(41)
  drive.cs.leftBlindspot = block == "blindspot"
  drive.nudge(2. if block == "blindspot" else -2.)
  drive.step(42)
  assert drive.helper.desire == log.Desire.none
  drive.cs.leftBlindspot = False
  drive.nudge(2.)
  drive.step(43)
  assert drive.helper.desire == log.Desire.none


def test_manual_stalk_takes_priority_and_retains_normal_queue_logic():
  drive = Drive()
  drive.step(0, "left")
  drive.cs.rightBlinker = True
  drive.cs.turnSignalStalkState = 2
  drive.step(1)
  assert drive.helper.lane_change_direction == LaneChangeDirection.right
  drive.cs.turnSignalStalkState = 0
  drive.step(2, "cancel")
  assert drive.helper.lane_change_state == LaneChangeState.preLaneChange
  assert drive.helper.queued_changes == 1
  drive.cs.turnSignalStalkState = 2
  drive.step(3)
  assert drive.helper.queued_changes == 2


def test_non_preap_ignores_controller():
  drive = Drive("OTHER")
  drive.step(0, "left")
  for tick in range(1, 51):
    drive.step(tick)
    drive.assert_off()


def test_signal_fails_closed_without_lamp_feedback():
  drive = Drive()
  drive.arm()
  for tick in range(41, 62):
    drive.step(tick)
    assert drive.helper.desire == log.Desire.none
  drive.assert_off()


def test_long_model_gap_cannot_jump_to_signal_even_with_new_heartbeat():
  drive = Drive()
  drive.step(0, "left")
  drive.step(40)
  drive.assert_off()
  for tick in range(41, 91):
    drive.step(tick)
    drive.assert_off()


def test_blindspot_withdraws_pending_request():
  drive = Drive()
  drive.arm()
  drive.cs.leftBlinker = True
  drive.step(41)
  drive.cs.leftBlindspot = True
  drive.step(42)
  drive.assert_off()


def test_no_driver_nudge_expires_without_auto_lane_change():
  drive = Drive()
  drive.arm()
  drive.cs.leftBlinker = True
  for tick in range(41, 190):
    drive.step(tick)
    assert drive.helper.desire == log.Desire.none
  drive.assert_off()


@pytest.mark.parametrize("cause", ["brake", "inactive", "low_speed", "blindspot"])
def test_ineligible_press_cannot_become_valid_on_next_frame(cause):
  drive = Drive()
  drive.cs.brakePressed = cause == "brake"
  drive.active = cause != "inactive"
  drive.cs.vEgo = 5. if cause == "low_speed" else 24.
  drive.cs.leftBlindspot = cause == "blindspot"
  drive.step(0, "left")
  drive.cs.brakePressed = drive.cs.leftBlindspot = False
  drive.active = True
  drive.cs.vEgo = 24.
  for tick in range(1, 51):
    drive.step(tick)
    drive.assert_off()


def test_lost_feedback_blocks_late_nudge():
  drive = Drive()
  drive.arm()
  drive.cs.leftBlinker = True
  drive.step(41)
  drive.cs.leftBlinker = False
  for tick in range(42, 63):
    drive.step(tick)
  drive.nudge(2.)
  drive.step(63)
  drive.assert_off()


def test_opposite_stalk_with_delayed_lamp():
  drive = Drive()
  drive.arm()
  drive.cs.leftBlinker = True
  drive.cs.turnSignalStalkState = 2
  drive.step(41)
  drive.assert_off()
  drive.cs.leftBlinker = False
  drive.cs.rightBlinker = True
  drive.step(42)
  assert drive.helper.lane_change_direction == LaneChangeDirection.right


def _set_mode(drive, mode):
  drive.helper.alc.update_params = lambda: None
  drive.helper.alc.lane_change_set_timer = mode


@pytest.mark.parametrize("mode", [AutoLaneChangeMode.NUDGELESS, AutoLaneChangeMode.THREE_SECONDS])
def test_auto_timer_never_starts_a_controller_request(mode):
  drive = Drive()
  _set_mode(drive, mode)
  drive.arm()
  drive.cs.leftBlinker = True
  for tick in range(41, 170):
    drive.step(tick)
    assert drive.helper.lane_change_state == LaneChangeState.preLaneChange
  drive.nudge(2.)
  drive.step(170)
  assert drive.helper.lane_change_state == LaneChangeState.laneChangeStarting


def test_off_rejects_controller_request():
  drive = Drive()
  _set_mode(drive, AutoLaneChangeMode.OFF)
  drive.step(0, "left")
  for tick in range(1, 60):
    drive.step(tick)
    drive.assert_off()
    assert drive.helper.controller.request is None


def test_auto_timer_still_applies_to_stalk():
  drive = Drive()
  _set_mode(drive, AutoLaneChangeMode.NUDGELESS)
  drive.cs.leftBlinker = True
  drive.cs.turnSignalStalkState = 1
  for tick in range(5):
    drive.step(tick)
  assert drive.helper.lane_change_state == LaneChangeState.laneChangeStarting
