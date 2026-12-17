import time

import pytest
import raylib_nb as rl

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix


@pytest.fixture
def mici(monkeypatch):
  monkeypatch.setenv("SCALE", "1")
  from openpilot.selfdrive.ui.mici.layouts.settings import nap

  # Exercise the real navigation stack and controls without loading GPU resources.
  monkeypatch.setattr(nap.gui_app, "_nav_stack", [])
  monkeypatch.setattr(nap.gui_app, "font", lambda *_: rl.Font())
  monkeypatch.setattr(nap.gui_app, "texture", lambda _, width, height: rl.Texture(width=width, height=height))
  monkeypatch.setattr(rl, "get_time", time.monotonic)
  with OpenpilotPrefix():
    params = Params()
    params.put_bool("TeslaPreapHandsOnPause", False, block=True)
    params.put("TeslaPreapHandsOnLevel", 1, block=True)
    monkeypatch.setattr(nap.ui_state, "params", params)
    monkeypatch.setattr(nap.ui_state, "started", False)
    monkeypatch.setattr(nap.ui_state, "CP", structs.CarParams(carFingerprint="TESLA_MODEL_S_PREAP"))
    monkeypatch.setattr(nap.ui_state, "CP_SP", structs.CarParamsSP(madsHandsOnPauseAvailable=True))
    panel = nap.NAPLayoutMici()
    nap.gui_app.push_widget(panel)
    yield nap, panel


def _open_warning(nap, panel):
  entry = panel._scroller.items[-1]
  assert entry.text == "development settings"
  assert entry.is_visible and entry.enabled
  entry._handle_mouse_release(rl.Vector2(50, 50))
  warning = nap.gui_app.get_active_widget()
  assert isinstance(warning, nap.BigConfirmationDialog)
  assert "development only" in warning._slider._label.text
  assert "not for road use" in warning._slider._label.text
  return warning


def _finish_dismiss(app, widget):
  # NavWidget pops the dialog and runs the confirmation only when its animation finishes.
  for _ in range(120):
    widget._update_state()
    if not app.widget_in_stack(widget):
      return
  pytest.fail("widget did not dismiss")


def _assert_level(params, expected):
  deadline = time.monotonic() + 2
  while params.get("TeslaPreapHandsOnLevel") != expected and time.monotonic() < deadline:
    time.sleep(0.01)
  assert params.get("TeslaPreapHandsOnLevel") == expected


@pytest.mark.parametrize("onroad", [True, False], ids=["drive_started", "capability_lost"])
def test_invalidated_confirmation_leaves_hands_on_untouched(mici, onroad):
  nap, panel = mici
  warning = _open_warning(nap, panel)
  warning._slider._on_confirm()
  if onroad:
    nap.ui_state.started = True
  else:
    nap.ui_state.CP_SP = structs.CarParamsSP(madsHandsOnPauseAvailable=False)
  _finish_dismiss(nap.gui_app, warning)
  assert nap.gui_app.get_active_widget() is panel
  entry = panel._scroller.items[-1]
  assert not entry.enabled
  assert entry.is_visible == onroad
  assert nap.ui_state.params.get("TeslaPreapHandsOnLevel") == 1
  assert not nap.ui_state.params.get_bool("TeslaPreapHandsOnPause")


def test_development_requires_confirmation_then_cycles_only_supported_levels(mici):
  nap, panel = mici
  params = nap.ui_state.params
  assert not any(item.text.startswith(("hands-on", "cooperative")) for item in panel._scroller.items)
  warning = _open_warning(nap, panel)
  warning.dismiss()
  _finish_dismiss(nap.gui_app, warning)
  assert nap.gui_app.get_active_widget() is panel
  assert params.get("TeslaPreapHandsOnLevel") == 1

  warning = _open_warning(nap, panel)
  warning._slider._on_confirm()
  _finish_dismiss(nap.gui_app, warning)
  settings = nap.gui_app.get_active_widget()
  pause, coop, level = settings._scroller.items
  assert pause.enabled and coop.enabled and not level.enabled
  assert params.get("TeslaPreapCooperativeSteering", return_default=True) is False
  assert level.value == "2"
  _assert_level(params, 2)
  pause._handle_mouse_release(rl.Vector2(50, 50))
  assert params.get_bool("TeslaPreapHandsOnPause") and level.enabled and not coop.enabled
  for expected in (3, 2):
    level._handle_mouse_release(rl.Vector2(50, 50))
    assert level.value == str(expected)
    _assert_level(params, expected)

  nap.ui_state.CP_SP = None
  assert not pause.enabled and not coop.enabled and not level.enabled
  _finish_dismiss(nap.gui_app, settings)
  assert nap.gui_app.get_active_widget() is panel


def test_cooperative_steering_is_exclusive_and_offroad_only(mici):
  nap, panel = mici
  params = nap.ui_state.params
  params.put("TeslaPreapHandsOnLevel", 3, block=True)
  warning = _open_warning(nap, panel)
  warning._slider._on_confirm()
  _finish_dismiss(nap.gui_app, warning)
  settings = nap.gui_app.get_active_widget()
  pause, coop, level = settings._scroller.items
  pos = rl.Vector2(50, 50)
  coop._handle_mouse_release(pos)
  assert params.get_bool("TeslaPreapCooperativeSteering")
  assert not params.get_bool("TeslaCoopSteering")
  assert not pause.enabled and not level.enabled
  pause._handle_mouse_release(pos)
  assert not params.get_bool("TeslaPreapHandsOnPause")
  assert params.get("TeslaPreapHandsOnLevel") == 3

  coop._handle_mouse_release(pos)
  assert not params.get_bool("TeslaPreapCooperativeSteering") and pause.enabled
  pause._handle_mouse_release(pos)
  assert level.enabled and not coop.enabled
  pause._handle_mouse_release(pos)
  nap.ui_state.started = True
  assert not coop.enabled
  coop._handle_mouse_release(pos)
  assert not params.get_bool("TeslaPreapCooperativeSteering")
  _finish_dismiss(nap.gui_app, settings)
  nap.ui_state.started = False
  nap.ui_state.CP = structs.CarParams(carFingerprint="TESLA_MODEL_3")
  assert not panel._scroller.items[-1].is_visible


def test_conflict_clears_only_after_confirmation(mici):
  nap, panel = mici
  params = nap.ui_state.params
  params.put_bool("TeslaPreapCooperativeSteering", True, block=True)
  params.put_bool("TeslaPreapHandsOnPause", True, block=True)
  warning = _open_warning(nap, panel)
  warning.dismiss()
  _finish_dismiss(nap.gui_app, warning)
  assert params.get_bool("TeslaPreapCooperativeSteering") and params.get_bool("TeslaPreapHandsOnPause")
  warning = _open_warning(nap, panel)
  warning._slider._on_confirm()
  _finish_dismiss(nap.gui_app, warning)
  pause, coop, level = nap.gui_app.get_active_widget()._scroller.items
  assert not params.get_bool("TeslaPreapCooperativeSteering") and not params.get_bool("TeslaPreapHandsOnPause")
  assert pause.enabled and coop.enabled and not level.enabled
