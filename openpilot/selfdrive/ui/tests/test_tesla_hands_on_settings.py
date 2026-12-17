import time

import pytest
import raylib_nb as rl

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix


@pytest.fixture
def panel(monkeypatch):
  monkeypatch.setenv("SCALE", "1")
  from openpilot.selfdrive.ui.sunnypilot.layouts.settings import nap

  monkeypatch.setattr(nap.gui_app, "font", lambda *_: rl.Font())
  monkeypatch.setattr(nap.gui_app, "texture", lambda *_, **__: rl.Texture())
  monkeypatch.setattr(nap.gui_app, "_nav_stack", [])
  with OpenpilotPrefix():
    params = Params()
    params.put_bool("TeslaPreapHandsOnPause", False, block=True)
    params.put("TeslaPreapHandsOnLevel", 1, block=True)
    monkeypatch.setattr(nap.ui_state, "params", params)
    monkeypatch.setattr(nap.ui_state, "started", False)
    monkeypatch.setattr(nap.ui_state, "CP", structs.CarParams(carFingerprint="TESLA_MODEL_S_PREAP"))
    monkeypatch.setattr(nap.ui_state, "CP_SP", structs.CarParamsSP(madsHandsOnPauseAvailable=True))
    layout = nap.NAPLayout()
    nap.gui_app.push_widget(layout)
    yield nap, layout, params


def test_only_development_menu_exposes_hands_on(panel):
  from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla import TeslaSettings
  nap, layout, params = panel
  settings = TeslaSettings()
  settings.update_settings()
  assert not any(item.is_visible for item in settings.items)
  entry = layout._main_items[-1]
  assert entry.title == "Development Settings" and entry.is_visible
  entry.callback()
  warning = nap.gui_app.get_active_widget()
  assert isinstance(warning, nap.ConfirmDialog)
  warning._cancel_button_callback()
  assert layout._page == "main"
  assert not params.get_bool("TeslaPreapHandsOnPause")
  assert params.get("TeslaPreapCooperativeSteering", return_default=True) is False

  entry.callback()
  nap.gui_app.get_active_widget()._confirm_button_callback()
  assert layout._page == "development"
  level = layout._hands_on_level.action_item
  assert level.buttons == ["2", "3"] and level.selected_button == 0
  assert not level.enabled
  layout._hands_on_pause.action_item.toggle._handle_mouse_release(rl.Vector2(0, 0))
  assert level.enabled and not layout._cooperative_steering.action_item.enabled
  level.set_rect(rl.Rectangle(0, 0, 320, 100))
  for index in (1, 0):
    level._handle_mouse_release(rl.Vector2((index + 0.5) * level.button_width, 50))
    deadline = time.monotonic() + 2
    while params.get("TeslaPreapHandsOnLevel") != index + 2 and time.monotonic() < deadline:
      time.sleep(0.01)
    assert params.get("TeslaPreapHandsOnLevel") == index + 2
  assert params.get_bool("TeslaPreapHandsOnPause")
  nap.ui_state.started = True
  assert not level.enabled and not layout._hands_on_pause.action_item.enabled
  layout._update_state()
  assert layout._page == "main"


def test_cooperative_steering_is_exclusive_and_offroad_only(panel):
  nap, layout, params = panel
  params.put("TeslaPreapHandsOnLevel", 3, block=True)
  layout._main_items[-1].callback()
  nap.gui_app.get_active_widget()._confirm_button_callback()
  pause = layout._hands_on_pause.action_item
  coop = layout._cooperative_steering.action_item
  level = layout._hands_on_level.action_item
  pos = rl.Vector2(0, 0)
  coop.toggle._handle_mouse_release(pos)
  assert params.get_bool("TeslaPreapCooperativeSteering")
  assert not params.get_bool("TeslaCoopSteering")
  assert not pause.enabled and not level.enabled
  pause.toggle._handle_mouse_release(pos)
  assert not pause.get_state() and not params.get_bool("TeslaPreapHandsOnPause")
  assert params.get("TeslaPreapHandsOnLevel") == 3

  coop.toggle._handle_mouse_release(pos)
  assert not params.get_bool("TeslaPreapCooperativeSteering") and pause.enabled
  pause.toggle._handle_mouse_release(pos)
  assert level.enabled and not coop.enabled
  pause.toggle._handle_mouse_release(pos)
  nap.ui_state.started = True
  assert not coop.enabled
  coop.toggle._handle_mouse_release(pos)
  assert not coop.get_state() and not params.get_bool("TeslaPreapCooperativeSteering")


def test_conflict_clears_only_after_confirmation(panel):
  nap, layout, params = panel
  params.put_bool("TeslaPreapCooperativeSteering", True, block=True)
  params.put_bool("TeslaPreapHandsOnPause", True, block=True)
  entry = layout._main_items[-1]
  entry.callback()
  nap.gui_app.get_active_widget()._cancel_button_callback()
  assert params.get_bool("TeslaPreapCooperativeSteering") and params.get_bool("TeslaPreapHandsOnPause")
  entry.callback()
  nap.gui_app.get_active_widget()._confirm_button_callback()
  assert not params.get_bool("TeslaPreapCooperativeSteering") and not params.get_bool("TeslaPreapHandsOnPause")
  assert layout._hands_on_pause.action_item.enabled and layout._cooperative_steering.action_item.enabled
  assert not layout._hands_on_level.action_item.enabled


def test_warning_does_not_grant_access_after_drive_starts(panel):
  nap, layout, params = panel
  entry = layout._main_items[-1]
  entry.callback()
  nap.ui_state.started = True
  nap.gui_app.get_active_widget()._confirm_button_callback()
  assert layout._page == "main" and not entry.action_item.enabled
  assert not params.get_bool("TeslaPreapHandsOnPause")
  nap.ui_state.started = False
  nap.ui_state.CP = structs.CarParams(carFingerprint="TESLA_MODEL_3")
  assert not entry.is_visible
  nap.ui_state.CP = structs.CarParams(carFingerprint="TESLA_MODEL_S_PREAP")
  nap.ui_state.CP_SP = None
  assert not entry.is_visible
  entry.callback()
  assert nap.gui_app.get_active_widget() is layout
