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
    monkeypatch.setattr(nap.ui_state, "params", params)
    monkeypatch.setattr(nap.ui_state, "started", False)
    monkeypatch.setattr(nap.ui_state, "CP", structs.CarParams(carFingerprint="TESLA_MODEL_S_PREAP"))
    monkeypatch.setattr(nap.ui_state, "CP_SP", structs.CarParamsSP(madsRequired=True, madsCapabilityContractVersion=1))
    layout = nap.NAPLayout()
    nap.gui_app.push_widget(layout)
    yield nap, layout, params


def test_only_development_menu_exposes_preap_cooperative_steering(panel):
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
  assert params.get("TeslaPreapCooperativeSteering", return_default=True) is False

  entry.callback()
  nap.gui_app.get_active_widget()._confirm_button_callback()
  assert layout._page == "development"
  header, item = layout._development_items
  assert isinstance(header, nap.SectionHeader)
  assert item.title == "Cooperative Steering"
  coop = item.action_item
  assert coop.enabled and not coop.get_state()
  pos = rl.Vector2(0, 0)
  coop.toggle._handle_mouse_release(pos)
  assert coop.get_state() and params.get_bool("TeslaPreapCooperativeSteering")
  assert not params.get_bool("TeslaCoopSteering")
  coop.toggle._handle_mouse_release(pos)
  assert not coop.get_state() and not params.get_bool("TeslaPreapCooperativeSteering")


def test_saved_cooperative_steering_cannot_change_onroad(panel):
  nap, layout, params = panel
  params.put_bool("TeslaPreapCooperativeSteering", True, block=True)
  layout._main_items[-1].callback()
  nap.gui_app.get_active_widget()._confirm_button_callback()
  coop = layout._cooperative_steering.action_item
  assert coop.get_state()
  nap.ui_state.started = True
  assert not coop.enabled
  coop.toggle._handle_mouse_release(rl.Vector2(0, 0))
  assert coop.get_state() and params.get_bool("TeslaPreapCooperativeSteering")
  layout._update_state()
  assert layout._page == "main"


def test_warning_does_not_grant_access_after_drive_starts(panel):
  nap, layout, params = panel
  entry = layout._main_items[-1]
  entry.callback()
  nap.ui_state.started = True
  nap.gui_app.get_active_widget()._confirm_button_callback()
  assert layout._page == "main" and not entry.action_item.enabled
  assert not params.get_bool("TeslaPreapCooperativeSteering")


@pytest.mark.parametrize("required, version", [(False, 1), (True, 0)])
def test_warning_requires_current_mads_contract(panel, required, version):
  nap, layout, params = panel
  entry = layout._main_items[-1]
  entry.callback()
  nap.ui_state.CP_SP = structs.CarParamsSP(madsRequired=required, madsCapabilityContractVersion=version)
  nap.gui_app.get_active_widget()._confirm_button_callback()
  assert layout._page == "main" and not entry.is_visible
  assert not params.get_bool("TeslaPreapCooperativeSteering")


def test_development_requires_positive_platform_and_live_capabilities(panel):
  nap, layout, params = panel
  entry = layout._main_items[-1]
  nap.ui_state.CP = None
  assert not entry.is_visible
  nap.ui_state.CP = structs.CarParams(carFingerprint="TESLA_MODEL_3")
  assert not entry.is_visible
  nap.ui_state.CP = structs.CarParams(carFingerprint="TESLA_MODEL_S_PREAP")
  params.put("CarPlatformBundle", {"platform": "TESLA_MODEL_3"}, block=True)
  assert not entry.is_visible
  params.put("CarPlatformBundle", {"platform": "TESLA_MODEL_S_PREAP"}, block=True)
  assert entry.is_visible
  nap.ui_state.CP_SP = None
  assert not entry.is_visible
  entry.callback()
  assert nap.gui_app.get_active_widget() is layout
