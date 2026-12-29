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
  mocker.patch.object(rl, "draw_line_ex")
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
  rect, _ = widget.targets[key]
  pos = MousePos(rect.x + rect.width / 2, rect.y + rect.height / 2)
  widget._handle_mouse_press(pos)
  widget._handle_mouse_release(pos)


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
    draw(layout)
    if "row-" + profile not in layout.targets:
      tap(layout, ui.tr("Next"))
    tap(layout, "row-" + profile)
    config = layout.params["ControllerConfig"]
    assert config["address"] == PAD and config["profiles"][PAD]["profile"] == profile
    draw(layout)
    for button in ui.ZERO2_BUTTONS if profile == "zero2" else ui.BUTTONS:
      tap(layout, "key-" + button)
      assert layout.button == button

    tap(layout, "key-L")
    tap(layout, "assign")
    action = next(key for key in ui.ACTIONS if key)
    tap(layout, "row-" + action)
    assert layout.params["ControllerConfig"]["profiles"][PAD]["bindings"] == {"L": action}
    tap(layout, "assign")
    tap(layout, "row-")
    assert not layout.params["ControllerConfig"]["profiles"][PAD]["bindings"]

  def test_learn_test_and_reset(self, layout):
    tap(layout, "row-" + PAD)
    tap(layout, "row-zero2")
    tap(layout, "key-L")
    tap(layout, "learn")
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
    assert layout.learned == {"key:222": "L"}
    assert "ControllerTest" not in layout.params
    tap(layout, "test")
    event["time"] = time.monotonic()
    draw(layout)
    assert layout.button == "B" and set(layout.targets) == {"back", "stop"}
    layout.until = time.monotonic() - 1
    draw(layout)
    assert "ControllerTest" not in layout.params
    tap(layout, "options")
    tap(layout, "row-reset")
    tap(layout, "confirm")
    assert layout.params["ControllerConfig"]["profiles"][PAD] == {"profile": "zero2", "bindings": {}, "learned": {}}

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

  def test_parked_preview_isolated_from_live_actions(self, layout, mocker):
    params = layout.params
    params["ControllerDevices"][PAD] = "Pro Controller"
    params["ControllerPairStatus"] = {"connected": [PAD]}
    tap(layout, "row-" + PAD)
    tap(layout, "row-zero2")
    assert layout.bindings == {"Y": "bookmark", "X": "signals", "SELECT": "rainbow"}
    tap(layout, "options")
    tap(layout, "row-preview")
    before = deepcopy(params)

    def press(button):
      params["ControllerPress"] = {"button": button, "time": time.monotonic(), "address": PAD}
      draw(layout)

    press("UP")
    draw(layout)
    assert layout.preview.speed == "51 mph"
    press("LEFT")
    assert layout.preview.cruise.gap_seconds == 1.25
    now = time.monotonic()
    mocker.patch.object(ui, "time", SimpleNamespace(monotonic=lambda: now))
    now += .1
    params["ControllerPress"] = {"button": "L", "time": now, "address": PAD}
    draw(layout)
    assert layout.preview.signal == "left"
    mocker.patch.object(ui, "time", SimpleNamespace(monotonic=lambda: time.monotonic() + 3))
    now += .1
    tap(layout, "nudge")
    assert layout.preview.message == "Confirmed left"
    tap(layout, "R")
    tap(layout, "L")
    assert layout.preview.message == "Cancelled"
    tap(layout, "back")
    assert layout.preview is None
    params.pop("ControllerPress")
    assert params == before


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
    tap(layout, "key-L")
    tap(layout, "assign")
    tap(layout, "row-bookmark")
    assert layout.params["ControllerConfig"]["profiles"][PAD]["bindings"] == {"L": "bookmark"}
    tap(layout, "options")
    assert not {"row-preview", "row-forget"} & set(layout.targets)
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

  def test_signal_preset_is_opt_in_and_preserves_other_assignments(self, layout):
    params = layout.params
    params["ControllerConfig"] = {"profiles": {PAD: {"profile": "zero2", "bindings": {"Y": "bookmark"},
                                                    "learned": {"key:309": "R"}}}}
    tap(layout, "row-" + PAD)
    tap(layout, "options")
    tap(layout, "turn_signals")
    assert layout.bindings == {"Y": "bookmark"}
    tap(layout, "back")
    assert params["ControllerConfig"]["profiles"][PAD]["bindings"] == {"Y": "bookmark"}
    tap(layout, "turn_signals")
    tap(layout, "apply")
    entry = params["ControllerConfig"]["profiles"][PAD]
    assert entry["bindings"] == {"Y": "bookmark", "L": "signal_left", "R": "signal_right", "B": "signal_cancel"}
    assert entry["learned"] == {"key:309": "R"}

  def test_individual_signal_assignment_requires_confirmation(self, layout):
    tap(layout, "row-" + PAD)
    tap(layout, "row-zero2")
    tap(layout, "key-R")
    layout._assign("signal_right")
    assert layout.page == "turn_signals" and not layout.bindings
    tap(layout, "apply")
    assert layout.bindings == {"R": "signal_right"}
