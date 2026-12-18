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
    monkeypatch.setattr(nap.ui_state, "params", params)
    monkeypatch.setattr(nap.ui_state, "started", False)
    monkeypatch.setattr(nap.ui_state, "CP", structs.CarParams(carFingerprint="TESLA_MODEL_S_PREAP"))
    monkeypatch.setattr(nap.ui_state, "CP_SP", structs.CarParamsSP(madsRequired=True, madsCapabilityContractVersion=1))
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


@pytest.mark.parametrize("onroad", [True, False], ids=["drive_started", "contract_lost"])
def test_invalidated_confirmation_blocks_development_settings(mici, onroad):
  nap, panel = mici
  warning = _open_warning(nap, panel)
  warning._slider._on_confirm()
  if onroad:
    nap.ui_state.started = True
  else:
    nap.ui_state.CP_SP = structs.CarParamsSP(madsRequired=True)
  _finish_dismiss(nap.gui_app, warning)
  assert nap.gui_app.get_active_widget() is panel
  entry = panel._scroller.items[-1]
  assert not entry.enabled
  assert entry.is_visible == onroad
  assert not nap.ui_state.params.get_bool("TeslaPreapCooperativeSteering")


def test_cooperative_steering_requires_confirmation_and_defaults_off(mici):
  nap, panel = mici
  params = nap.ui_state.params
  assert not any(item.text == "cooperative steering" for item in panel._scroller.items)
  warning = _open_warning(nap, panel)
  warning.dismiss()
  _finish_dismiss(nap.gui_app, warning)
  assert nap.gui_app.get_active_widget() is panel

  warning = _open_warning(nap, panel)
  warning._slider._on_confirm()
  _finish_dismiss(nap.gui_app, warning)
  settings = nap.gui_app.get_active_widget()
  coop, = settings._scroller.items
  assert coop.text == "cooperative steering" and coop.enabled
  assert not coop._checked
  assert params.get("TeslaPreapCooperativeSteering", return_default=True) is False
  pos = rl.Vector2(50, 50)
  coop._handle_mouse_release(pos)
  assert coop._checked and params.get_bool("TeslaPreapCooperativeSteering")
  assert not params.get_bool("TeslaCoopSteering")
  coop._handle_mouse_release(pos)
  assert not coop._checked and not params.get_bool("TeslaPreapCooperativeSteering")

  nap.ui_state.CP_SP = None
  assert not coop.enabled
  coop._handle_mouse_release(pos)
  assert not coop._checked and not params.get_bool("TeslaPreapCooperativeSteering")
  _finish_dismiss(nap.gui_app, settings)
  assert nap.gui_app.get_active_widget() is panel


def test_saved_cooperative_steering_cannot_change_onroad(mici):
  nap, panel = mici
  params = nap.ui_state.params
  params.put_bool("TeslaPreapCooperativeSteering", True, block=True)
  warning = _open_warning(nap, panel)
  warning._slider._on_confirm()
  _finish_dismiss(nap.gui_app, warning)
  settings = nap.gui_app.get_active_widget()
  coop, = settings._scroller.items
  assert coop._checked
  nap.ui_state.started = True
  assert not coop.enabled
  coop._handle_mouse_release(rl.Vector2(50, 50))
  assert coop._checked and params.get_bool("TeslaPreapCooperativeSteering")
  _finish_dismiss(nap.gui_app, settings)
  assert nap.gui_app.get_active_widget() is panel
  nap.ui_state.started = False
  nap.ui_state.CP = structs.CarParams(carFingerprint="TESLA_MODEL_3")
  assert not panel._scroller.items[-1].is_visible
