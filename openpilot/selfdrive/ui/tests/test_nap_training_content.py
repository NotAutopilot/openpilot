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
  monkeypatch.setattr(device.ui_state, 'started', False)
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


def test_already_on_in_park_opens_without_waiting_for_car_params(wizard, monkeypatch):
  from openpilot.cereal import messaging
  from openpilot.selfdrive.ui.nap_onboarding import device, vehicle

  wizard.cancel_onboarding()
  state = device.ui_state
  monkeypatch.setattr(state, 'started', True)
  sm = messaging.SubMaster(['carState', 'carParams', 'deviceState'])
  monkeypatch.setattr(state, 'sm', sm)
  monkeypatch.setattr(vehicle, 'monotonic', lambda: 10.02)
  msg = messaging.new_message('carState', valid=True)
  msg.carState.canValid = True
  msg.carState.standstill = False
  msg.carState.gearShifter = 'park'
  sm.update_msgs(10., [msg])
  assert device.can_open_training()
  device.open_training(lambda: None)
  w = device.gui_app.get_active_widget()
  w.render()
  assert w.history[-1] == w.welcome and w.suspended_page is None
  assert not training_enabled(w.params)
  msg.carState.gearShifter = 'drive'
  sm.update_msgs(10.01, [msg])
  w.render()
  assert not device.can_open_training() and w.suspended_page is not None
  msg.carState.gearShifter = 'park'
  sm.update_msgs(10.02, [msg])
  w.render()
  assert w.suspended_page is None
  monkeypatch.setattr(vehicle, 'monotonic', lambda: 11.)
  assert not device.can_open_training()


def test_device_pull_lesson_waits_for_the_physical_stalk(wizard, monkeypatch):
  from openpilot.cereal import messaging
  from openpilot.selfdrive.ui.nap_onboarding import practice

  w = wizard
  w.open(w.single_pull)
  now = 1_000_000_000
  batch = []
  monkeypatch.setattr(practice, 'monotonic_ns', lambda: now)
  monkeypatch.setattr(messaging, 'sub_sock', lambda *_, **__: object())
  monkeypatch.setattr(messaging, 'drain_sock', lambda _: batch)
  w.render()
  assert not w.page.targets[-1][0].enabled
  # Idle, a quick pull and release, then idle through the double-pull window.
  for counter, lever in enumerate([0, 2, 0, 0, 0, 0]):
    now += 100_000_000
    packet = messaging.new_message('can', 1, valid=True, logMonoTime=now)
    frame = packet.can[0]
    frame.src, frame.address = 0, 0x45
    data = bytes([lever, 0, 0, 0, 0, 0, counter << 4])
    frame.dat = data + bytes([practice.STALK_CRC(data)])
    batch[:] = [packet]
    w.render()
  assert w.page.targets[-1][0].enabled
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
