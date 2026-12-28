from unittest.mock import Mock

import pytest

from openpilot.sunnypilot.system.controllers.actions import Controller
from openpilot.sunnypilot.system.controllers.input import Press

MAC = "22:33:44:55:66:77"


@pytest.fixture
def setup():
  data = {"ControllerDevices": {MAC: "Gamepad"}, "ControllerPairStatus": {"connected": [MAC]},
          "ControllersEnabled": True, "IsOffroad": False,
          "ControllerConfig": {"address": MAC, "profiles": {MAC: {"profile": "xbox", "bindings": {"A": "bookmark", "LT": "signals"}}}}}
  params = Mock(get=data.get, get_bool=lambda k: bool(data.get(k)), put=data.__setitem__, put_bool=data.__setitem__)
  return data, Controller(params, Mock(poll=Mock(return_value=[Press("key:304", "A")])))


@pytest.mark.parametrize("key,value", [
  ("ControllerDevices", {}), ("ControllersEnabled", False), ("ControllerPairStatus", {"connected": 3}),
  ("ControllerPairStatus", {"connected": []}), ("ControllerConfig", {}), ("IsOffroad", None),
])
def test_fail_closed(setup, key, value):
  data, controller = setup
  data[key] = value
  controller.step(12.)
  controller.reader.close.assert_called()
  controller.reader.poll.assert_not_called()


def test_learning_never_dispatches(setup):
  data, controller = setup
  data["IsOffroad"] = True
  controller.step(10.)
  assert data["ControllerPress"] == {"time": 10., "raw": "key:304", "button": "A", "address": MAC}
  data.update(IsOffroad=False, ControllerTest={"until": 30.})
  controller.step(11.)
  assert "ControllerBookmark" not in data
  controller.step(31.)
  assert data["ControllerBookmark"] == {"time": 31.}
  assert controller.reader.close.call_count == 3


def test_aliases_cooldown_and_chords(setup):
  data, controller = setup
  controller.reader.poll.return_value = [Press("axis:2:1", "LT"), Press("key:312", "LT")]
  controller.step(10.)
  assert data["ShowTurnSignals"]
  controller.step(10.1)
  assert data["ShowTurnSignals"]
  controller.reader.poll.return_value.append(Press("key:304", "A"))
  controller.step(11.)
  assert data["ShowTurnSignals"] and "ControllerBookmark" not in data


def test_unknown_binding_cannot_write_params(setup):
  data, controller = setup
  data["ControllerConfig"]["profiles"][MAC]["bindings"]["A"] = "DoReboot"
  controller.step(10.)
  assert "DoReboot" not in data and "ControllerBookmark" not in data


def test_preview_duplicate_and_disconnect():
  from openpilot.sunnypilot.system.controllers.preview import DrivingPreview
  demo = DrivingPreview(metric=True)
  demo.update(1., True, "UP")
  demo.update(1., True, "UP")
  demo.update(float("nan"), True, "DOWN")
  assert demo.speed == "81 km/h"
  demo.update(2., True, control="left")
  demo.update(3., True, "L")
  assert demo.lane.pending == "left"
  demo.update(4., False, "DOWN")
  assert demo.lane.pending is None and demo.signal is None and demo.speed == "81 km/h"
