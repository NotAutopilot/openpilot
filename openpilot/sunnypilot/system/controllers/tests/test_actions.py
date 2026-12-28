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
  return data, Controller(params, Mock(connected=True, poll=Mock(return_value=[Press("key:304", "A")])), Mock())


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
  demo.update(3., True, "L")
  assert demo.lane.pending == "left"
  demo.update(4., False, "DOWN")
  assert demo.lane.pending is None and demo.signal is None and demo.speed == "81 km/h"


@pytest.fixture
def signals(setup):
  data, controller = setup
  data["ControllerConfig"]["profiles"][MAC]["bindings"].update(L="signal_left", R="signal_right", B="signal_cancel")
  shared = {}
  controller.volatile.put.side_effect = lambda k, v, block: shared.update({k: v})
  controller.volatile.remove.side_effect = shared.pop

  def step(now, *buttons):
    controller.reader.poll.return_value = [Press("key:310", button) for button in buttons]
    controller.step(now)
    return shared.get("ControllerSignal")

  return step


@pytest.mark.parametrize("button", ["L", "R", "B"])
def test_second_tap_cancels_inside_cooldown(setup, signals, button):
  data, controller = setup
  signals(10., "A")
  first = signals(10.05, "L")
  assert first["direction"] == "left"
  assert signals(10.10) == first
  cancel = signals(10.15, button)
  assert cancel["id"] != first["id"] and cancel["direction"] == "cancel"
  assert signals(10.45) is None
  assert "ControllerSignal" not in data
  assert controller.volatile.put.call_count == 2


def test_request_lifetime_and_freshness(signals):
  first = signals(10., "R")
  assert first["direction"] == "right" and first["started"] == first["time"] == 10.
  for tick in range(1, 80):
    now = 10. + tick / 8
    assert signals(now) == {**first, "time": now}
  assert signals(20.) is None
  assert signals(21., "L")["direction"] == "left"
  assert signals(21.3) is None
  assert signals(21.35) is None


def test_multi_press_and_post_window_cancel(signals):
  assert signals(10., "L", "R")["direction"] == "cancel"
  assert signals(11., "L", "L")["direction"] == "cancel"
  first = signals(12., "L")
  for tick in range(1, 18):
    signals(12. + tick / 8)
  following = signals(14.25, "R")
  assert following["direction"] == "cancel"
  assert signals(16., "R")["direction"] == "right"
  assert following["id"] != first["id"] and following["started"] == 14.25


@pytest.mark.parametrize("case", ["disabled", "disconnected", "reader", "profile", "test", "parked", "forgotten"])
def test_signal_invalidated_on_context_loss(setup, signals, case):
  data, controller = setup
  assert signals(10., "R")["direction"] == "right"
  if case == "disabled":
    data["ControllersEnabled"] = False
  elif case == "disconnected":
    data["ControllerPairStatus"]["connected"] = []
  elif case == "reader":
    controller.reader.connected = False
  elif case == "profile":
    data["ControllerConfig"] = {"address": MAC, "profiles": {MAC: {"profile": "generic"}}}
  elif case == "test":
    data["ControllerTest"] = {"until": 12.}
  elif case == "parked":
    data["IsOffroad"] = True
  else:
    data["ControllerDevices"] = {}
  assert signals(10.05) is None
  assert signals(10.15, "L") is None
  controller.volatile.remove.assert_called_once_with("ControllerSignal")


def test_late_poll_and_third_tap_cannot_replace_cancel(signals):
  left = signals(10., "L")
  cancel = signals(10.4, "R")
  assert cancel["direction"] == "cancel" and cancel["id"] > left["id"]
  assert signals(10.5, "R") == cancel
  assert signals(10.7) is None
