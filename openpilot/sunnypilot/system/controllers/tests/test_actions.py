from unittest.mock import Mock

import pytest

from openpilot.sunnypilot.system.controllers import actions
from openpilot.sunnypilot.system.controllers.actions import ACTIONS, Controller
from openpilot.sunnypilot.system.controllers.input import Press

MAC = "22:33:44:55:66:77"


@pytest.fixture
def setup():
  data = {"ControllerDevices": {MAC: "Gamepad"}, "ControllerPairStatus": {"connected": [MAC]},
          "ControllersEnabled": True, "IsOffroad": False,
          "ControllerConfig": {"address": MAC, "profiles": {MAC: {"profile": "xbox", "bindings": {"A": "bookmark", "LT": "signals"}}}}}
  params = Mock(get=lambda k, **_: data.get(k), get_bool=lambda k: bool(data.get(k)), put=data.__setitem__, put_bool=data.__setitem__)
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


@pytest.mark.parametrize("action,key,values", [
  ("dark", "OnroadDarkMode", [True, False]), ("radar", "NAPRadarHud", [True, False]),
  ("torque_bar", "TorqueBar", [True, False]), ("road_name", "RoadNameToggle", [True, False]),
  ("personality", "LongitudinalPersonality", [0, 2, 1, 0]), ("developer", "DevUIInfo", [1, 2, 3, 0]),
])
def test_setting_actions(setup, action, key, values):
  data, controller = setup
  if key in ("LongitudinalPersonality", "DevUIInfo"):
    data[key] = 1 if action == "personality" else 0
  data["ControllerConfig"]["profiles"][MAC]["bindings"]["A"] = action
  for i, value in enumerate(values):
    controller.step(10. + i)
    assert data[key] == value


def test_every_action_is_handled():
  handled = actions._CRUISE_STEPS.keys() | actions._DIRECTIONS.keys() | actions._TOGGLES.keys() | actions._CYCLES.keys() | {"bookmark"}
  assert handled == ACTIONS.keys()
  from openpilot.common.params import Params
  for key in (*actions._TOGGLES.values(), *(param for param, _, _ in actions._CYCLES.values())):
    Params().get(key)  # raises on an unknown key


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


def test_each_press_is_published_once_then_removed(setup, signals):
  data, controller = setup
  first = signals(10., "L")
  assert first["direction"] == "left" and first["time"] == 10.
  assert signals(10.05) == first
  second = signals(10.1, "R")
  assert second["direction"] == "right" and second["id"] > first["id"]
  assert signals(10.15, "B")["direction"] == "cancel"
  assert signals(10.45) is None
  assert "ControllerSignal" not in data
  assert controller.volatile.put.call_count == 3


def test_ambiguous_presses_cancel(signals):
  assert signals(10., "L", "R")["direction"] == "cancel"
  assert signals(11., "L", "L")["direction"] == "cancel"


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


@pytest.fixture
def cruise(setup):
  data, controller = setup
  data["ControllerConfig"]["profiles"][MAC]["bindings"].update(UP="cruise_up", DOWN="cruise_down")

  def step(now, *buttons):
    controller.reader.poll.return_value = [Press("axis:1:-1", button, now) for button in buttons]
    controller.step(now)

  return step


def sent(controller):
  return [(round(e["time"], 3), e["step"]) for e in controller.volatile.put.call_args.args[1]["steps"]]


def test_every_rapid_press_is_sent(setup, cruise):
  data, controller = setup
  controller.reader.held.return_value = False
  cruise(10., "UP")
  cruise(10.05)
  cruise(10.1, "UP")
  cruise(10.2, "DOWN")
  assert sent(controller) == [(10., 1), (10.1, 1), (10.2, -1)]
  cruise(10.5)
  controller.volatile.remove.assert_called_once_with("ControllerCruise")
  assert "ControllerCruise" not in data


def test_presses_between_polls_are_all_counted(setup, cruise):
  _, controller = setup
  controller.reader.poll.return_value = [Press("axis:0:-1", "UP", 10.), Press("axis:0:-1", "UP", 10.07), Press("key:9", "UP", 10.07)]
  controller.step(10.05)
  assert sent(controller) == [(10., 1), (10.07, 1)]


@pytest.mark.parametrize("button,sign", [("UP", 1), ("DOWN", -1)])
def test_hold_switches_to_five_with_a_limit(setup, cruise, button, sign):
  _, controller = setup
  controller.reader.held.return_value = True
  cruise(10., button)
  steps = []
  controller.volatile.put.side_effect = lambda k, v, block: steps.append((round(v["steps"][-1]["time"], 2), v["steps"][-1]["step"]))
  for tick in range(1, 400):
    cruise(10. + tick / 20)
  assert steps == [(12. + i / 2, 5 * sign) for i in range(5)]


@pytest.mark.parametrize("end", ["release", "other_button", "disconnect"])
def test_hold_ends(setup, cruise, end):
  data, controller = setup
  controller.reader.held.return_value = True
  cruise(10., "UP")
  if end == "release":
    controller.reader.held.return_value = False
  elif end == "disconnect":
    data["ControllerPairStatus"]["connected"] = []
  cruise(11., *(["A"] if end == "other_button" else []))
  controller.reader.held.return_value = True
  data["ControllerPairStatus"]["connected"] = [MAC]
  for tick in range(100):
    cruise(11.1 + tick / 20)
  assert controller.volatile.put.call_count == 1


def test_cruise_rejects_chords(setup, cruise):
  _, controller = setup
  cruise(11., "UP", "DOWN")
  cruise(12., "UP", "A")
  controller.volatile.put.assert_not_called()


def test_onroad_test_mode_reports_the_button_without_acting(setup, cruise):
  data, controller = setup
  data["ControllerTest"] = {"until": 30.}
  cruise(10., "UP")
  assert data["ControllerPress"]["button"] == "UP"
  controller.volatile.put.assert_not_called()


@pytest.mark.parametrize("case", ["parked", "testing", "disabled", "disconnected", "reader", "config"])
def test_cruise_cleared_on_context_loss(setup, cruise, case):
  data, controller = setup
  cruise(10., "UP")
  if case == "parked":
    data["IsOffroad"] = True
  elif case == "testing":
    data["ControllerTest"] = {"until": 30.}
  elif case == "disabled":
    data["ControllersEnabled"] = False
  elif case == "disconnected":
    data["ControllerPairStatus"]["connected"] = []
  elif case == "reader":
    controller.reader.connected = False
  else:
    data["ControllerConfig"] = {"address": MAC, "profiles": {MAC: {"profile": "generic"}}}
  cruise(10.05)
  controller.volatile.remove.assert_called_once_with("ControllerCruise")
  cruise(11., "DOWN")
  assert controller.volatile.put.call_count == 1


@pytest.mark.parametrize("stamp", [None, 9.7, 11., float("nan"), float("inf")])
def test_cruise_requires_fresh_edge_stamp(setup, cruise, stamp):
  _, controller = setup
  controller.reader.poll.return_value = [Press("axis:1:-1", "UP", stamp)]
  controller.step(10.)
  controller.volatile.put.assert_not_called()
