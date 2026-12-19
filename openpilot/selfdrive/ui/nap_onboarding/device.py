"""Enable NAP on a parked Pre-AP. Practice controls never send vehicle commands."""
from collections.abc import Callable

from opendbc.car.tesla.preap.nap_params import NAPParamKeys as Keys
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.preap_enable import accept_training, training_enabled
from openpilot.selfdrive.ui.nap_onboarding.four import FourWizard
from openpilot.selfdrive.ui.nap_onboarding.vehicle import read_position, read_vehicle
from openpilot.selfdrive.ui.nap_onboarding.wizard import Wizard
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app


def can_open_training() -> bool:
  return ui_state.is_offroad() or read_position(ui_state).parked


class DeviceWizard(Wizard):
  live = True

  def __init__(self, refresh: Callable[[], None]):
    self.params = ui_state.params
    self.refresh = refresh
    self.vehicle = read_position(ui_state)
    self.started_in_park = self.vehicle.parked
    self.runner = None
    super().__init__()

  @property
  def covers_screen(self):
    return True

  def _clear_setup(self):
    super()._clear_setup()
    self._load_hardware()

  def _load_hardware(self):
    self.pedal = self.params.get_bool(Keys.PEDAL_ENABLED)
    self.radar = self.params.get_bool(Keys.RADAR_ENABLED)
    self.calibrated = self.params.get_bool(Keys.PEDAL_CALIB_DONE)

  def _show(self, build):
    page = self.screen_type()
    if build not in (self.paused, self.reload_hardware, self.save_failed):
      page.exit_button(self.cancel_onboarding)
    build(page)
    self._display(page)

  def _render(self, rect):
    if not self.enabled:
      return
    step = self.history[-1]
    lesson = self.suspended_page if self.suspended_page is not None else self.page
    needs_vehicle = lesson.practice is not None or step in (self.calibration, self.confirm_setup, self.reload_hardware)
    self.vehicle = read_vehicle(ui_state) if needs_vehicle else read_position(ui_state)
    if self.vehicle.parked:
      self.started_in_park = True
    if self.runner is not None:
      # Once the tool takes ownership, card and pandad stop. The calibrator
      # enforces speed, Neutral and brake from CAN until the safe handback.
      if self.runner.controller.handoff_requested or (self.vehicle.neutral and self.vehicle.brake_held):
        self.runner.render(rect)
        return
      self.runner.controller.request_exit()

    ready = self.vehicle.parked or (step == self.calibration and self.vehicle.neutral and self.vehicle.brake_held)
    if self.suspended_page is not None:
      if self.vehicle.parked:
        self._display(self.suspended_page)
        self.suspended_page = None
    elif not ready:
      self.suspended_page = self.page
      self.page.suspend()
      self._show(self.paused)
    if self.page.practice is not None:
      self.page.practice.update(self.vehicle.brake_held)
    self.page.render(rect)

  def paused(self, s):
    if not self.started_in_park:
      title = 'Start in Park'
      body = 'Stop safely and shift to Park. Setup starts once we confirm the car is stationary.'
    else:
      title = 'Onboarding paused'
      body = 'Stop safely and shift to Park. Your place is saved until you cancel setup.'
    s.prompt('NotAutopilot setup', title, body, lambda: self.vehicle.reason, self.cancel_onboarding, left='Cancel setup')

  def cancel_onboarding(self):
    self.page.suspended = True
    gui_app.pop_widget()
    self.refresh()

  def decline(self):
    self.cancel_onboarding()

  def steering(self, s):
    s.prompt('Vehicle setup', 'Check steering compatibility',
             'Patch required before engagement. Ask your installer about Flash EPAS in NAP settings.',
             lambda: self.vehicle.epas, self.back, lambda: self.open(self.pedal_intro if self.pedal else self.cruise), 'Continue')

  def select_pedal(self, checked):
    self.pedal = checked
    self.calibrated = checked and self.params.get_bool(Keys.PEDAL_CALIB_DONE)

  def defer_pedal(self):
    self.open(self.cruise)

  def pedal_intro(self, s):
    s.prompt('Vehicle setup', 'Pedal calibration',
             'Park on level ground. Clear the area. Stay off the accelerator and hold the brake.',
             'Calibration saved.' if self.calibrated else 'Cruise needs a calibrated pedal.',
             self.back, lambda: self.open(self.pedal_options), 'Continue')

  def pedal_options(self, s):
    s.prompt('Pedal setup', 'Calibrate now?',
             'The tool saves pedal settings. Return to Park and turn the car off before exiting.',
             'Keep the saved calibration or recalibrate.' if self.calibrated else 'If skipped, pedal cruise will not engage.',
             self.defer_pedal, lambda: self.open(self.calibration), 'Prepare to calibrate', left='Keep saved' if self.calibrated else 'Calibrate later')

  def calibration(self, s):
    s.prompt('Pedal calibration', 'Hold the brake, then shift',
             'Shift to Neutral. Stay off the accelerator. Check the CAN bus before pressing Start.',
             lambda: 'Ready in Neutral. Keep holding the brake.' if self.vehicle.neutral else 'Waiting for Neutral with the brake held.',
             self.back, self._open_tool, 'Open calibration', enabled=lambda: self.vehicle.neutral and self.vehicle.brake_held,
             back_enabled=lambda: self.vehicle.parked)

  def _open_tool(self):
    from openpilot.selfdrive.ui.layouts.settings.nap_content import CALIBRATE_PEDAL_INSTRUCTIONS
    from openpilot.sunnypilot.selfdrive.car.tesla.preap.tools.run_script import APPROVED_TOOLS, make_script_runner_widget
    from openpilot.sunnypilot.selfdrive.car.tesla.preap.tools.safety import admission_from_submaster

    def admission(sm):
      vehicle = read_vehicle(ui_state)
      if not vehicle.neutral or not vehicle.brake_held:
        return 'hold the brake in Neutral'
      return admission_from_submaster(sm)

    self.runner = make_script_runner_widget('Pedal Calibration', APPROVED_TOOLS['calibrate_pedal'], CALIBRATE_PEDAL_INSTRUCTIONS,
                                             hosted=True, admission_fn=admission, pop_fn=self._tool_exit)
    self.page.suspend()
    self.runner.show_event()

  def _tool_exit(self):
    from openpilot.sunnypilot.selfdrive.car.tesla.preap.tools.run_script import ScriptState
    assert self.runner is not None
    completed = self.runner.controller.state == ScriptState.COMPLETED
    self.runner.hide_event()
    self.runner = None
    self.calibrated = self.params.get_bool(Keys.PEDAL_CALIB_DONE)
    if completed and self.calibrated:
      self.history = self.history[:self.history.index(self.pedal_intro)]
      self.open(self.park)
    else:
      self.back()

  def park(self, s):
    s.prompt('Pedal calibration', 'Calibration saved', 'Keep the car in Park. You can release the brake.',
             'NAP stays off until you accept the terms.', self.back, lambda: self.open(self.cruise), 'Continue')

  def finish(self):
    if self.hardware not in self.history:
      # Backing out of hardware selection and then skipping discards edits.
      self._load_hardware()
    self.open(self.confirm_setup)

  def _hardware_matches(self):
    cp = ui_state.sm['carParams']
    return cp.openpilotLongitudinalControl == self.pedal and cp.radarUnavailable != self.radar

  def confirm_setup(self, s):
    mode = 'Comma Pedal' if self.pedal else 'Factory cruise'
    radar = 'Bosch radar' if self.radar else 'No Bosch radar'
    note = 'Pedal cruise needs calibration.' if self.pedal and not self.calibrated else 'You must brake to stop.'
    ready = self._hardware_matches()
    s.prompt('Research only', 'Confirm your setup', f'{mode}. {radar}. {note}',
             'Verify the EPAS patch before engaging.' if ready else 'Save, then power cycle the car to apply settings.',
             self.back, lambda: self._save(ready), 'Accept and enable NAP' if ready else 'Save setup')

  def reload_hardware(self, s):
    s.prompt('Vehicle setup', 'Reload vehicle settings',
             'Settings saved. Stay in Park. Turn the car off, then back on to reload the settings.',
             lambda: 'Ready to enable.' if self._hardware_matches() else 'Waiting for the new vehicle configuration.',
             self.cancel_onboarding, lambda: self._save(True), 'Accept and enable NAP', enabled=self._hardware_matches, left='Cancel setup')

  def save_failed(self, s):
    s.prompt('Vehicle setup', 'Could not save setup', 'Check your settings and try again before driving.',
             'Check Enable NAP in settings.', self.cancel_onboarding, left='Close')

  def _save(self, accept: bool):
    if not read_vehicle(ui_state).parked or self.suspended_page is not None or self.runner is not None:
      return
    if self.terms not in self.history or self.consent not in self.history or self.history[-1] not in (self.confirm_setup, self.reload_hardware):
      return
    try:
      if self.hardware in self.history:
        for key, value in ((Keys.PEDAL_ENABLED, self.pedal), (Keys.RADAR_ENABLED, self.radar)):
          if self.params.get_bool(key) != value:
            self.params.put_bool(key, value, block=True)
      if self.params.get_bool(Keys.PEDAL_ENABLED) != self.pedal or self.params.get_bool(Keys.RADAR_ENABLED) != self.radar:
        raise OSError('Vehicle settings changed')
      if not accept or not self._hardware_matches():
        self.open(self.reload_hardware)
        return
      if not read_vehicle(ui_state).parked:
        return
      accept_training(self.params)
    except (OSError, RuntimeError):
      cloudlog.exception('Unable to save NAP setup')
      self.open(self.save_failed)
      return
    self.cancel_onboarding()


class DeviceFourWizard(DeviceWizard, FourWizard):
  """Use the same activation and tool flow with the compact page layouts."""


def open_training(refresh: Callable[[], None]):
  if not can_open_training() or training_enabled(ui_state.params):
    refresh()
    return
  wizard = DeviceWizard if gui_app.big_ui() else DeviceFourWizard
  gui_app.push_widget(wizard(refresh))
