from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from openpilot.selfdrive.car.controller_cruise import ControllerCruise


class Streams(dict):
  valid = True

  def all_checks(self, services):
    return self.valid


@pytest.fixture
def drive():
  e = PreAPEngagement(True, 400)
  e._set_pedal_speed(80.)
  e.enableLongControl = e.cruiseEnabled = True
  state = SimpleNamespace(engagement=e, speed_units="KPH", real_brake_pressed=False, cruise_buttons=0, prev_cruise_buttons=0)
  cs = structs.CarState()
  cs.canValid = cs.cruiseState.enabled = cs.cruiseState.available = True
  cs.pedalLongActive = True
  cs.gearShifter = structs.CarState.GearShifter.drive
  cs.vEgo = 22.
  sm = Streams(carControl=SimpleNamespace(enabled=True, longActive=True))
  memory = {}
  controller = ControllerCruise(memory)

  def tick(now):
    controller.update(now, sm, cs, state)
    return e.pedal_speed_kph

  tick(10.)
  memory["ControllerCruise"] = {"time": 10.05, "step": 1}
  return tick, state, e, cs, sm, memory["ControllerCruise"]


@pytest.mark.parametrize("units,step,expected", [("KPH", 1, 81.), ("KPH", -1, 79.), ("MPH", 1, 81.609344), ("MPH", -1, 78.390656)])
def test_single_step(drive, units, step, expected):
  tick, state, _, _, _, request = drive
  state.speed_units, request["step"] = units, step
  assert tick(10.06) == pytest.approx(expected)
  assert tick(10.12) == pytest.approx(expected)
  request["time"] = 10.16
  assert tick(10.18) == pytest.approx(expected)


@pytest.mark.parametrize("obj,key,value", [
  (3, "pedalLongActive", False), (3, "pedalAuthorityFailed", True), (3, "pedalMaxRegen", True),
  (1, "real_brake_pressed", True), (1, "cruise_buttons", 1), (1, "speed_units", ""),
  (2, "enableLongControl", False), (2, "target_speed_initialized", False), (2, "preap_brake_pressed_prev", True),
  (2, "pedal_unavailable", True), (2, "_detent_from", None), (3, "gasPressed", True), (3, "canValid", False),
  (3, "standstill", True), (3, "brakePressed", True), (4, "valid", False),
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
  drive[5][field] = value
  assert drive[0](10.06) == 80.


def test_no_engage_or_resume(drive):
  tick, _, _, _, sm, _ = drive
  sm["carControl"].longActive = False
  assert tick(10.06) == 80.
  assert not sm["carControl"].longActive
  sm["carControl"].longActive = True
  assert tick(10.11) == 80.


def test_existing_limit(drive):
  drive[2]._set_pedal_speed(145.)
  assert drive[0](10.06) == 145.
