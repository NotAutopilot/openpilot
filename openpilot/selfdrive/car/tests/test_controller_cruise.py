from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from openpilot.selfdrive.car.controller_cruise import ControllerCruise


@pytest.fixture
def drive():
  e = PreAPEngagement(True, 400)
  e._set_pedal_speed(80.)
  e.enableLongControl = e.cruiseEnabled = True
  state = SimpleNamespace(engagement=e, speed_units="KPH", real_brake_pressed=False, cruise_buttons=0, prev_cruise_buttons=0,
                          pedal_gesture_blocked=False)
  cs = structs.CarState()
  cs.canValid = cs.cruiseState.enabled = cs.cruiseState.available = True
  cs.pedalLongActive = True
  cs.gearShifter = structs.CarState.GearShifter.drive
  cs.vEgo = 22.
  memory = {}
  controller = ControllerCruise(memory)

  def tick(now):
    controller.update(now, cs, state)
    return e.pedal_speed_kph

  tick(10.)
  memory["ControllerCruise"] = {"time": 10.05, "step": 1}
  return tick, state, e, cs, memory["ControllerCruise"]


@pytest.mark.parametrize("units,step,expected", [("KPH", 1, 81.), ("KPH", -1, 79.), ("MPH", 1, 81.609344), ("MPH", -1, 78.390656)])
def test_single_step(drive, units, step, expected):
  tick, state, _, _, request = drive
  state.speed_units, request["step"] = units, step
  assert tick(10.06) == pytest.approx(expected)
  assert tick(10.12) == pytest.approx(expected)
  request["time"] = 10.16
  assert tick(10.18) == pytest.approx(expected)


@pytest.mark.parametrize("obj,key,value", [
  (1, "real_brake_pressed", True), (1, "cruise_buttons", 1), (1, "speed_units", ""),
  (2, "pedal_unavailable", True), (2, "pending_enable", True), (2, "preap_brake_pressed_prev", True), (2, "_detent_from", None),
  (3, "canValid", False), (3, "brakePressed", True), (3, "doorOpen", True), (3, "seatbeltUnlatched", True),
  (3, "steeringDisengage", True), (3, "accFaulted", True), (3, "gearShifter", structs.CarState.GearShifter.park),
])
def test_rejected_press_never_deferred(drive, obj, key, value):
  tick = drive[0]
  old = getattr(drive[obj], key)
  setattr(drive[obj], key, value)
  assert tick(10.06) == 80.
  setattr(drive[obj], key, old)
  assert tick(10.11) == 80.


@pytest.mark.parametrize("field,value", [("time", 9.), ("time", 11.), ("time", float("nan")), ("step", True), ("step", 2)])
def test_bad_packet(drive, field, value):
  drive[4][field] = value
  assert drive[0](10.06) == 80.


@pytest.mark.parametrize("engaged", [True, False])
def test_adjusts_while_stopped_without_engaging(drive, engaged):
  tick, _, e, cs, _ = drive
  cs.vEgo, cs.standstill, cs.gasPressed = 0., True, True
  e.enableLongControl = e.cruiseEnabled = cs.cruiseState.enabled = cs.pedalLongActive = engaged
  assert tick(10.06) == 81.
  assert e.enableLongControl == e.cruiseEnabled == engaged


def test_host_no_entry_blocks_only_inactive_cruise(drive):
  tick, state, e, _, request = drive
  state.pedal_gesture_blocked = True
  assert tick(10.06) == 81.
  e.enableLongControl = False
  tick(10.6)
  request["time"] = 10.65
  assert tick(10.66) == 81.


def test_missing_target_starts_from_current_speed_like_the_stalk(drive):
  tick, _, e, cs, _ = drive
  e.reset_pedal_speed()
  e._detent_from = 0
  cs.vEgo = 20.
  assert tick(10.06) == 73.
  assert e.target_speed_initialized and not e.enableLongControl


def test_existing_limit(drive):
  drive[2]._set_pedal_speed(145.)
  assert drive[0](10.06) == 145.
