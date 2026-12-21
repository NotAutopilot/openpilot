from types import SimpleNamespace

import pytest

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.selfdrive.ui.nap_onboarding import vehicle
from openpilot.selfdrive.ui.nap_onboarding.vehicle import read_vehicle

Gear = structs.CarState.GearShifter


class _Messages(dict):
  def __init__(self):
    super().__init__(
      deviceState=log.DeviceState.new_message(started=True, startedMonoTime=10_000_000_000),
      pandaStates=[log.PandaState.new_message(pandaType="uno", ignitionCan=True)],
      carParams=structs.CarParams.new_message(carFingerprint="TESLA_MODEL_S_PREAP", passive=True),
      carState=structs.CarState.new_message(canValid=True, gearShifter="park", standstill=False),
      can=[object()], selfdriveState=None, selfdriveStateSP=None,
    )
    self.seen = dict.fromkeys(self, True)
    self.alive = dict.fromkeys(self, True)
    self.valid = dict.fromkeys(self, True)
    self.recv_time = dict.fromkeys(self, 50.0)
    self.recv_time["carParams"] = 12.0
    self.logMonoTime = {"carParams": 12_000_000_000}


@pytest.fixture
def ui(monkeypatch):
  monkeypatch.setattr(vehicle, "monotonic", lambda: 50.0)
  return SimpleNamespace(sm=_Messages(), started=True, engaged=False)


def assert_blocked(ui):
  state = read_vehicle(ui)
  assert state.reason and state.gear == Gear.unknown
  assert not state.parked and not state.neutral and not state.brake_held


@pytest.mark.parametrize("source", ["can", "fixed"])
def test_passive_park_without_cruise_standstill(ui, source):
  ui.sm["carParams"].fingerprintSource = source
  state = read_vehicle(ui)
  assert state.parked and state.gear == Gear.park
  assert not state.reason and not state.neutral and not state.brake_held


@pytest.mark.parametrize("brake", [True, False])
def test_neutral_reports_physical_brake_but_never_park(ui, brake):
  cs = ui.sm["carState"]
  cs.gearShifter = "neutral"
  cs.brakePressed = brake
  state = read_vehicle(ui)
  assert state.neutral and state.gear == Gear.neutral and state.brake_held is brake
  assert not state.parked and state.reason


@pytest.mark.parametrize("gear", ["unknown", "drive", "reverse"])
def test_stationary_brake_and_cruise_standstill_do_not_prove_park(ui, gear):
  cs = ui.sm["carState"]
  cs.gearShifter, cs.brakePressed, cs.standstill = gear, True, True
  assert_blocked(ui)


@pytest.mark.parametrize("service", ["deviceState", "pandaStates", "carParams", "carState", "can", "selfdriveState", "selfdriveStateSP"])
@pytest.mark.parametrize("failed", ["seen", "alive", "valid", "recv_time"])
def test_stale_or_invalid_data_cancels_park(ui, service, failed):
  getattr(ui.sm, failed)[service] = -20.0 if failed == "recv_time" else False
  assert_blocked(ui)


@pytest.mark.parametrize('service', ['carParams', 'pandaStates', 'can', 'selfdriveState', 'selfdriveStateSP'])
def test_park_is_enough_for_opening_but_not_acceptance(ui, service):
  ui.sm.seen[service] = False
  assert vehicle.read_position(ui).parked
  assert_blocked(ui)


@pytest.mark.parametrize('gear', ['neutral', 'drive', 'reverse', 'unknown'])
def test_only_park_admits_setup_with_ignition_on(ui, gear):
  ui.sm['carState'].gearShifter = gear
  assert not vehicle.read_position(ui).parked


def test_no_can_frames_is_not_a_live_vehicle(ui):
  ui.sm["can"] = []
  assert_blocked(ui)


def test_previous_drive_and_wrong_vehicle_rejected_even_with_park(ui):
  ui.sm["deviceState"].startedMonoTime = 49_000_000_000
  assert_blocked(ui)
  ui.sm.logMonoTime["carParams"] = 50_000_000_000
  ui.sm["carParams"].carFingerprint = "TESLA_MODEL_3"
  assert_blocked(ui)


def test_ignition_and_disengagement_required(ui):
  ui.started = False
  assert_blocked(ui)
  ui.started = True
  ui.sm["pandaStates"][0].ignitionCan = False
  assert_blocked(ui)
  ui.sm["pandaStates"][0].ignitionLine = True
  ui.engaged = True
  assert_blocked(ui)


@pytest.mark.parametrize(("field", "value"), [
  ("canValid", False), ("canTimeout", True), ("vEgoRaw", 0.01), ("vEgo", -1.0), ("vEgo", float("nan")),
])
def test_invalid_can_or_motion_rejects_even_park(ui, field, value):
  setattr(ui.sm["carState"], field, value)
  assert_blocked(ui)


def test_steering_version_and_no_fault_do_not_verify_patch(ui):
  fw = ui.sm["carParams"].init("carFw", 1)[0]
  fw.ecu, fw.address, fw.fwVersion = "eps", 0x730, b"EPAS"
  assert "can't verify" in read_vehicle(ui).epas
  ui.sm["carState"].steerFaultPermanent = True
  assert "fault" in read_vehicle(ui).epas
  assert_blocked(ui)
