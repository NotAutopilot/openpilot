import time
from copy import deepcopy
from types import SimpleNamespace

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot import controllers as ui
from openpilot.system.ui.lib.application import MousePos

PAD = "00:11:22:33:44:55"


class FakeParams(dict):
  def put(self, key, value, block=False):
    self[key] = deepcopy(value)

  put_bool = put
  get_bool = dict.get
  remove = dict.pop


def layout(mocker):
  params = FakeParams(ControllersEnabled=True, ControllerDevices={PAD: "Zero 2"})
  mocker.patch.object(ui, "ui_state", SimpleNamespace(params=params, ignition=False, started=False))
  mocker.patch.object(ui.ControllersLayout, "_text")
  for name in ("draw_line_ex", "begin_scissor_mode", "end_scissor_mode"):
    mocker.patch.object(rl, name)
  mocker.patch.object(rl, "draw_rectangle_rec")
  mocker.patch.object(rl, "draw_rectangle_rounded")
  widget = ui.ControllersLayout()
  widget.set_rect(rl.Rectangle(0, 0, 536, 240))
  return widget


def draw(widget):
  widget.next_poll = 0
  widget._update_state()
  widget._render(widget.rect)
  for rect, _ in widget.targets.values():
    assert 0 <= rect.x < rect.x + rect.width <= widget.rect.width
    assert 0 <= rect.y < rect.y + rect.height <= widget.rect.height


def tap(widget, key):
  draw(widget)
  if key not in widget.targets:
    widget.scroll.set_offset(0.)
    widget.reveal = key.removeprefix("row-")
    draw(widget)
  rect, _ = widget.targets[key]
  pos = MousePos(rect.x + rect.width / 2, rect.y + rect.height / 2)
  widget._handle_mouse_press(pos)
  widget._handle_mouse_release(pos)


def press(widget, button, raw="key:1"):
  widget.params["ControllerPress"] = {"raw": raw, "button": button, "time": time.monotonic(), "address": PAD}
  draw(widget)


def saved(widget):
  return widget.params["ControllerConfig"]["profiles"][PAD]


class TestControllersUI(OpenpilotTestCase):
  def test_profiles_and_assignments(self, layout):
    for size in [(536, 240), (2160, 1080)]:
      for profile in ui.PROFILES:
        with self.subTest(size=size, profile=profile):
          layout._goto("home")
          layout.params["ControllerConfig"] = {}
          self.check_profile(layout, size, profile)

  def check_profile(self, layout, size, profile):
    layout.set_rect(rl.Rectangle(0, 0, *size))
    tap(layout, "row-" + PAD)
    tap(layout, "row-" + profile)
    config = layout.params["ControllerConfig"]
    assert config["address"] == PAD and config["profiles"][PAD]["profile"] == profile
    assert layout.page == "setup" and not layout.bindings
    tap(layout, "back")
    for button in ui.ZERO2_BUTTONS if profile == "zero2" else ui.BUTTONS:
      tap(layout, "key-" + button)
      assert layout.button == button and layout.page == "pick"

    tap(layout, "key-L")
    for action in ui.ACTIONS:
      tap(layout, "row-" + action)
      assert saved(layout)["bindings"] == {"L": action}
    tap(layout, "row-")
    assert not saved(layout)["bindings"]
    tap(layout, "done")
    assert layout.page == "map"

  def test_list_shows_every_button_and_scrolls(self, layout):
    names = list(ui.ACTIONS)[:len(ui.ZERO2_BUTTONS)]
    bindings = dict(zip(ui.ZERO2_BUTTONS, names, strict=True))
    layout.params["ControllerConfig"] = {"profiles": {PAD: {"profile": "zero2", "bindings": bindings, "learned": {}}}}
    tap(layout, "row-" + PAD)
    draw(layout)
    last = "row-" + names[-1]
    assert "row-" + names[0] in layout.targets and last not in layout.targets
    layout.scroll.set_offset(-10000)
    draw(layout)
    layout.scroll.set_offset(-(len(names) * 45 - 5 - 164))
    draw(layout)
    assert last in layout.targets and "row-" + names[0] not in layout.targets
    tap(layout, last)
    assert layout.page == "pick" and layout.bindings[layout.button] == names[-1]
    # The current choice is in view when the list opens.
    draw(layout)
    assert last in layout.targets

  def test_quick_setup_replaces_buttons_and_keeps_fixes(self, layout):
    layout.params["ControllerConfig"] = {"profiles": {PAD: {"profile": "zero2", "bindings": {"L": "rainbow"}, "learned": {"key:309": "R"}}}}
    tap(layout, "row-" + PAD)
    tap(layout, "setup")
    assert layout.bindings == {"L": "rainbow"}
    tap(layout, "back")
    assert saved(layout)["bindings"] == {"L": "rainbow"}
    tap(layout, "setup")
    tap(layout, "apply")
    assert saved(layout) == {"profile": "zero2", "bindings": ui.SUGGESTED, "learned": {"key:309": "R"}}
    assert set(ui.SUGGESTED.values()) <= ui.ACTIONS.keys()

  def test_press_fix_try_and_clear(self, layout):
    tap(layout, "row-" + PAD)
    tap(layout, "row-zero2")
    tap(layout, "back")
    press(layout, "X")
    assert layout.page == "pick" and layout.button == "X"
    tap(layout, "back")
    tap(layout, "more")
    tap(layout, "row-fix")
    press(layout, "Y")
    assert layout.page == "fix" and not layout.testing
    tap(layout, "key-L")
    event = {"raw": "key:222", "button": "B", "time": time.monotonic(), "address": "other"}
    layout.params["ControllerPress"] = event
    draw(layout)
    assert not layout.learned
    event["address"] = PAD
    event["time"] = layout.last_press - 0.1
    draw(layout)
    assert not layout.learned
    event["time"] = time.monotonic()
    draw(layout)
    assert layout.learned == {"key:222": "L"} and layout.page == "map"
    assert "ControllerTest" not in layout.params
    tap(layout, "more")
    tap(layout, "row-try")
    assert "ControllerTest" in layout.params
    before = deepcopy(layout.params["ControllerConfig"])
    press(layout, "B")
    assert layout.button == "B" and set(layout.targets) == {"back", "stop"}
    assert layout.params["ControllerConfig"] == before
    layout.until = time.monotonic() - 1
    draw(layout)
    assert "ControllerTest" not in layout.params
    tap(layout, "more")
    tap(layout, "row-reset")
    tap(layout, "confirm")
    assert saved(layout) == {"profile": "zero2", "bindings": {}, "learned": {}}

  def test_pairing_and_ignition(self, layout, mocker):
    params = layout.params
    params["ControllerDevices"] = {}
    tap(layout, "row-pair")
    assert params["ControllerPairRequest"]["action"] == "scan"
    assert 54 < params["ControllerPairRequest"]["expires_at"] - time.monotonic() <= 55
    params["ControllerPairStatus"] = {"state": "scanning", "devices": {PAD: "Zero 2"}}
    tap(layout, "row-" + PAD)
    request = params["ControllerPairRequest"]
    assert request["action"] == "pair" and request["address"] == PAD
    assert 4 < request["expires_at"] - time.monotonic() <= 5
    params["ControllerPairStatus"] = {"state": "confirming"}
    draw(layout)
    assert set(layout.targets) == {"back"}
    assert any(call.args[0] == ui.tr("Press A on the controller") for call in layout._text.call_args_list)
    mocker.patch.object(ui.gui_app, "get_active_widget", return_value=layout)
    pop = mocker.patch.object(ui.gui_app, "pop_widget", side_effect=layout.hide_event)
    ui.ui_state.ignition = True
    draw(layout)
    pop.assert_called_once()
    assert params["ControllerPairRequest"]["action"] == "cancel"
    assert layout.page == "home"

  def test_forgotten_device_cannot_be_reactivated(self, layout):
    tap(layout, "row-" + PAD)
    tap(layout, "row-zero2")
    layout.params["ControllerDevices"] = {}
    layout.params["ControllerConfig"] = {}
    layout._assign("bookmark")
    assert not layout.params["ControllerConfig"]
    assert layout.page == "home"

  def test_onroad_assignments_without_parked_pages(self, layout, mocker):
    ui.ui_state.started = ui.ui_state.ignition = True
    mocker.patch.object(ui, "device", SimpleNamespace(interactive_timeout=10))
    mocker.patch.object(ui.gui_app, "get_active_widget", return_value=layout)
    pop = mocker.patch.object(ui.gui_app, "pop_widget", side_effect=layout.hide_event)
    layout.show_event()
    draw(layout)
    assert set(layout.targets) == {"back", "row-" + PAD}
    tap(layout, "row-" + PAD)
    tap(layout, "row-zero2")
    tap(layout, "back")
    tap(layout, "key-L")
    tap(layout, "row-bookmark")
    assert saved(layout)["bindings"] == {"L": "bookmark"}
    tap(layout, "done")
    tap(layout, "more")
    draw(layout)
    assert "row-try" in layout.targets and not {"row-pair", "row-forget"} & set(layout.targets)
    layout._goto("scan")
    draw(layout)
    assert layout.page == "home"
    # The road view returns once the driver stops using the page, but not during a button test.
    layout.address, layout.testing, layout.until = PAD, "test", time.monotonic() + 20
    layout.page = "map"
    layout.last_touch -= 11
    draw(layout)
    pop.assert_not_called()
    layout.testing = ""
    draw(layout)
    pop.assert_called_once()
