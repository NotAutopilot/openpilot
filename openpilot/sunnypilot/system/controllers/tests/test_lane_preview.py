from dataclasses import replace

import pytest

from openpilot.sunnypilot.system.controllers.preview.lane import ARM_SECONDS, DELAY_SECONDS, MIN_SPEED_MPS, LaneFrame, LanePreview

CLEAR = LaneFrame(now=0., speed_mps=MIN_SPEED_MPS, blindspot=False)


@pytest.mark.parametrize(("button", "direction", "torque"), [("L", "left", 1.5), ("R", "right", -1.5)])
def test_delayed_signal_followed_by_fresh_nudge(button, direction, torque):
  lane = LanePreview()
  assert lane.step(CLEAR, button) == f"pending {direction}"
  assert lane.step(replace(CLEAR, now=1.999)) == f"pending {direction}"
  assert lane.signal is None
  assert lane.step(replace(CLEAR, now=2.)) == f"signaling {direction}"
  assert lane.signal == direction
  assert lane.step(replace(CLEAR, now=2.1, driver_torque=torque)) == f"confirmed {direction}"
  assert lane.pending is None and lane.signal is None


@pytest.mark.parametrize("change", [
  {"indicator": "left"}, {"indicator": "right"}, {"indicator": "hazards"}, {"blindspot": True}, {"blindspot": None},
  {"speed_mps": MIN_SPEED_MPS - .01}, {"speed_mps": float("nan")}, {"connected": False}, {"active": False},
  {"driver_torque": -2.}, {"driver_torque": float("nan")}, {"now": float("inf")}, {"now": 0.},
])
def test_loss_of_eligibility_discards_request(change):
  lane = LanePreview()
  assert lane.step(CLEAR, "L") == "pending left"
  frame = replace(CLEAR, now=2., driver_torque=2.)
  assert lane.step(replace(frame, **change)).startswith("blocked:")
  assert lane.pending is None and lane.signal is None
  assert lane.step(replace(frame, now=2.2)) == "idle"


@pytest.mark.parametrize("button", ["B", "L", "R"])
@pytest.mark.parametrize("elapsed", [.1, 2., 3.])
def test_cancel_before_at_and_after_delay(button, elapsed):
  lane = LanePreview()
  lane.step(CLEAR, "L")
  if elapsed > DELAY_SECONDS:
    lane.step(replace(CLEAR, now=DELAY_SECONDS))
    assert lane.signal == "left"
  assert lane.step(replace(CLEAR, now=elapsed, driver_torque=2.), button) == "cancelled"
  assert lane.signal is None and lane.pending is None
  assert lane.step(replace(CLEAR, now=elapsed + 1, driver_torque=2.)) == "idle"


def test_expiry_and_no_held_nudge():
  lane = LanePreview()
  assert lane.step(replace(CLEAR, driver_torque=2.), "L") == "blocked: steering already applied"
  assert lane.step(replace(CLEAR, now=1.), "L") == "pending left"
  for t in (2.9, 3., 3.1):
    lane.step(replace(CLEAR, now=t, driver_torque=2.))
    assert lane.pending == "left"
  assert lane.step(replace(CLEAR, now=1 + DELAY_SECONDS + ARM_SECONDS, driver_torque=2.)) == "expired"
  assert lane.signal is None
  assert lane.step(LaneFrame(12., 20.), "L") == "blocked: clearance unknown"


@pytest.mark.parametrize("button", ["L", "R", "B", ""])
def test_nudgeless_preview_can_cancel_until_confirmation(button):
  lane = LanePreview(nudgeless=True)
  lane.step(CLEAR, "R")
  assert lane.step(replace(CLEAR, now=1.99)) == "pending right"
  assert lane.step(replace(CLEAR, now=2.1)) == "signaling right"
  assert lane.step(replace(CLEAR, now=4.)) == "signaling right"
  assert lane.step(replace(CLEAR, now=4.1), button) == ("cancelled" if button else "simulated change right")
  assert lane.step(replace(CLEAR, now=5.)) == "idle"


def test_nudgeless_preview_rechecks_clearance_and_resets_on_mode_change():
  from openpilot.sunnypilot.system.controllers.preview import DrivingPreview
  demo = DrivingPreview(metric=True)
  demo.update(0., True, "L")
  demo.update(1., True, control="nudgeless")
  assert demo.lane.nudgeless and demo.lane.pending is None
  demo.update(2., True, "L")
  demo.update(4., True)
  assert demo.message == "Signaling left • Change in 2.0 s"
  demo.update(6., True, control="blindspot")
  assert demo.message == "Blocked: blind spot"
  assert demo.lane.pending is None
