from dataclasses import replace

import pytest

from openpilot.sunnypilot.system.controllers.preview.lane import ARM_SECONDS, MIN_SPEED_MPS, LaneFrame, LanePreview

CLEAR = LaneFrame(now=0., speed_mps=MIN_SPEED_MPS, blindspot=False)


@pytest.mark.parametrize(("button", "direction", "torque"), [("L", "left", 1.5), ("R", "right", -1.5)])
def test_immediate_signal_then_nudge(button, direction, torque):
  lane = LanePreview()
  assert lane.step(CLEAR, button) == f"signaling {direction}"
  assert lane.signal == direction
  assert lane.step(replace(CLEAR, now=5.)) == f"signaling {direction}"
  assert lane.step(replace(CLEAR, now=5.1, driver_torque=torque)) == f"confirmed {direction}"
  assert lane.signal is None


def test_timer_needs_no_nudge():
  lane = LanePreview(delay=3.)
  lane.step(CLEAR, "R")
  assert lane.step(replace(CLEAR, now=2.9)) == "signaling right"
  assert lane.remaining(2.) == 1.
  assert lane.step(replace(CLEAR, now=3.)) == "simulated change right"


def test_blindspot_holds_the_change():
  lane = LanePreview(delay=1.)
  lane.step(CLEAR, "L")
  assert lane.step(replace(CLEAR, now=2., blindspot=True)) == "waiting left"
  assert lane.step(replace(CLEAR, now=2.1)) == "simulated change left"


def test_stopped_only_signals():
  lane = LanePreview(delay=1.)
  lane.step(replace(CLEAR, speed_mps=0.), "L")
  assert lane.step(replace(CLEAR, now=30., speed_mps=0.)) == "signaling left"


@pytest.mark.parametrize("change", [
  {"indicator": "left"}, {"speed_mps": float("nan")}, {"connected": False}, {"active": False},
  {"driver_torque": float("nan")}, {"now": float("inf")}, {"now": 0.},
])
def test_invalid_frame_discards_request(change):
  lane = LanePreview()
  lane.step(CLEAR, "L")
  assert lane.step(replace(replace(CLEAR, now=1.), **change)).startswith("blocked:")
  assert lane.signal is None


def test_cancel_and_expiry():
  lane = LanePreview()
  for i, button in enumerate(("B", "R")):
    lane.step(replace(CLEAR, now=i + .1), "L")
    assert lane.step(replace(CLEAR, now=i + .2), "L") == "signaling left"
    assert lane.step(replace(CLEAR, now=i + .3), button) == "cancelled"
  lane.step(replace(CLEAR, now=10.), "L")
  assert lane.step(replace(CLEAR, now=10. + ARM_SECONDS)) == "expired"
