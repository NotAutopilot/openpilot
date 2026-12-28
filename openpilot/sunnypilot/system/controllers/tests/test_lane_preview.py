from dataclasses import replace

import pytest

from openpilot.sunnypilot.system.controllers.preview.lane import ARM_SECONDS, MIN_SPEED_MPS, LaneFrame, LanePreview

LEFT = LaneFrame(now=0., speed_mps=MIN_SPEED_MPS, indicator="left", blindspot=False)


@pytest.mark.parametrize(("button", "direction", "torque"), [("L", "left", 1.5), ("R", "right", -1.5)])
def test_one_confirmation_per_signal(button, direction, torque):
  lane = LanePreview()
  frame = replace(LEFT, indicator=direction)
  assert lane.step(frame, button) == f"pending {direction}"
  assert lane.step(replace(frame, now=.1, driver_torque=torque)) == f"confirmed {direction}"
  assert lane.pending is None
  assert lane.step(replace(frame, now=.2), button) == "blocked: reset indicator"
  assert lane.step(replace(frame, now=.3, indicator=None)) == "idle"
  assert lane.step(replace(frame, now=.4), button) == f"pending {direction}"


@pytest.mark.parametrize("change", [
  {"indicator": None}, {"indicator": "right"}, {"indicator": "hazards"}, {"blindspot": True}, {"blindspot": None},
  {"speed_mps": MIN_SPEED_MPS - .01}, {"speed_mps": float("nan")}, {"connected": False}, {"active": False},
  {"driver_torque": -2.}, {"driver_torque": float("nan")}, {"now": float("inf")}, {"now": 0.},
])
def test_loss_of_eligibility_discards_request(change):
  lane = LanePreview()
  assert lane.step(LEFT, "L") == "pending left"
  frame = replace(LEFT, now=.1, driver_torque=2.)
  assert lane.step(replace(frame, **change)).startswith("blocked:")
  assert lane.pending is None
  assert lane.step(replace(frame, now=.2)) == "idle"


@pytest.mark.parametrize("button", ["B", "R"])
def test_cancel_and_opposite_press_drop_pending(button):
  lane = LanePreview()
  lane.step(LEFT, "L")
  assert lane.step(replace(LEFT, now=.1, driver_torque=2.), button) == "cancelled"
  assert lane.step(replace(LEFT, now=.2, driver_torque=2.)) == "idle"


def test_repeats_cannot_extend_window_or_queue():
  lane = LanePreview()
  lane.step(LEFT, "L")
  assert lane.step(replace(LEFT, now=ARM_SECONDS - .01, driver_torque=1.), "L") == "pending left"
  assert lane.step(replace(LEFT, now=ARM_SECONDS, driver_torque=2.), "L") == "expired"
  assert lane.step(replace(LEFT, now=ARM_SECONDS + 1), "L") == "blocked: reset indicator"


def test_existing_torque_and_default_unknown_clearance():
  lane = LanePreview()
  assert lane.step(replace(LEFT, driver_torque=2.), "L") == "blocked: steering already applied"
  assert lane.pending is None
  lane = LanePreview()
  assert lane.step(LaneFrame(0., 20., "left"), "L") == "blocked: clearance unknown"
  assert lane.pending is None
