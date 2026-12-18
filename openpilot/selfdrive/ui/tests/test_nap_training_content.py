import time

import pytest
import raylib_nb as rl

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.selfdrive.car.preap_enable import training_enabled


@pytest.fixture(params=[True, False], ids=['3x', 'four'])
def wizard(request, monkeypatch, tmp_path):
  from openpilot.selfdrive.ui.nap_onboarding import device, screen
  from openpilot.selfdrive.ui.nap_onboarding.vehicle import Vehicle, Gear

  app = device.gui_app
  monkeypatch.setattr(app, '_nav_stack', [screen.Screen()])
  monkeypatch.setattr(app, 'big_ui', lambda: request.param)
  monkeypatch.setattr(app, 'font', lambda *_: rl.Font())
  monkeypatch.setattr(app, 'texture', lambda *a, **kw: rl.Texture(width=100, height=100))
  monkeypatch.setattr(rl, 'get_time', time.monotonic)
  monkeypatch.setattr(screen.Screen, 'paragraph', lambda self, text, x, y, *args: y + 60)
  monkeypatch.setattr(screen.Screen, 'render', lambda *_: None)
  monkeypatch.setattr(screen.HtmlRenderer, 'get_total_height', lambda *_: 3000)
  monkeypatch.setattr(device.ui_state, 'params', Params(str(tmp_path)))
  monkeypatch.setattr(device.ui_state, 'sm', {'carParams': structs.CarParams.new_message(radarUnavailable=True)})
  monkeypatch.setattr(device, 'read_vehicle', lambda _: Vehicle('', Gear.park))
  device.open_training(lambda: None)
  w = app.get_active_widget()
  assert isinstance(w, device.DeviceWizard if request.param else device.DeviceFourWizard)
  return w


def click(w, index=-1):
  button, action = w.page.targets[index]
  assert button.enabled
  action()


def review(w):
  from openpilot.selfdrive.ui.nap_onboarding.screen import Notice

  while w.history[-1] != w.terms:
    click(w)
  assert not w.page.targets[-1][0].enabled
  notice = next(child for child in w.page._children if isinstance(child, Notice))
  notice.finished = True
  click(w)
  assert w.history[-1] == w.consent
  for i in (1, 2, 3):
    assert not w.page.targets[-1][0].enabled
    click(w, i)
  click(w)
  assert not training_enabled(w.params)


def test_skip_keeps_existing_hardware_and_requires_park_at_acceptance(wizard, monkeypatch):
  from openpilot.selfdrive.ui.nap_onboarding import device
  from openpilot.selfdrive.ui.nap_onboarding.vehicle import Vehicle

  w = wizard
  w.params.put_bool('NAPRadarEnabled', True, block=True)
  device.ui_state.sm['carParams'].radarUnavailable = False
  w.page.hold.done()
  review(w)
  parked = device.read_vehicle
  monkeypatch.setattr(device, 'read_vehicle', lambda _: Vehicle('Shift to Park.'))
  click(w)
  assert not training_enabled(w.params)
  confirm = w.page
  w.render()
  assert w.suspended_page is confirm
  monkeypatch.setattr(device, 'read_vehicle', parked)
  w.render()
  assert w.page is confirm and not training_enabled(w.params)
  click(w)
  assert training_enabled(w.params) and w.params.get_bool('NAPRadarEnabled')


def test_new_hardware_requires_refingerprint_and_explicit_enable(wizard):
  from openpilot.selfdrive.ui.nap_onboarding.device import ui_state

  w = wizard
  w.open(w.hardware)
  w.select_pedal(True)
  w.open(w.risks)
  review(w)
  click(w)
  assert w.params.get_bool('NAPPedalEnabled') and not training_enabled(w.params)
  assert not w.page.targets[-1][0].enabled
  ui_state.sm['carParams'].openpilotLongitudinalControl = True
  assert not training_enabled(w.params)
  click(w)
  assert training_enabled(w.params) and not w.params.get_bool('NAPPedalCalibDone')


def test_neutral_only_admitted_with_brake_during_pedal_step(wizard, monkeypatch):
  from openpilot.selfdrive.ui.nap_onboarding import device
  from openpilot.selfdrive.ui.nap_onboarding.vehicle import Vehicle, Gear

  w = wizard
  w.open(w.calibration)
  assert not w.page.targets[-1][0].enabled
  monkeypatch.setattr(device, 'read_vehicle', lambda _: Vehicle('', Gear.neutral, True))
  w.render()
  assert w.page.targets[-1][0].enabled and not w.page.targets[-2][0].enabled
  monkeypatch.setattr(device, 'read_vehicle', lambda _: Vehicle('', Gear.neutral, False))
  w.render()
  assert w.suspended_page is not None
  click(w)
  assert device.gui_app.get_active_widget() is not w
  assert not training_enabled(w.params) and not w.params.get_bool('DoReboot')
