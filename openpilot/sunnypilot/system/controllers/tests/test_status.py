import pytest

from openpilot.sunnypilot.system.controllers.status import controller_indicator

PAD, OTHER = "00:11:22:33:44:55", "00:11:22:33:44:66"


class FakeParams(dict):
  get_bool = dict.get


@pytest.mark.parametrize("change,expected", [
  ({}, "connected"),
  ({"ControllersEnabled": False}, "hidden"),
  ({"ControllerDevices": {}}, "hidden"),
  ({"ControllerDevices": None}, "hidden"),
  ({"ControllerConfig": None}, "hidden"),
  ({"ControllerConfig": {}}, "hidden"),
  ({"ControllerPairStatus": None}, "waiting"),
  ({"ControllerPairStatus": {"connected": 3}}, "waiting"),
  ({"ControllerPairStatus": {"connected": []}}, "waiting"),
  ({"ControllerPairStatus": {"connected": [OTHER]}}, "waiting"),  # Only the selected controller's buttons work.
])
def test_indicator(change, expected):
  params = FakeParams(ControllersEnabled=True, ControllerConfig={"address": PAD}, ControllerDevices={PAD: "Zero 2", OTHER: "Xbox"},
                      ControllerPairStatus={"connected": [PAD]}) | change
  assert controller_indicator(FakeParams(params)) == expected
