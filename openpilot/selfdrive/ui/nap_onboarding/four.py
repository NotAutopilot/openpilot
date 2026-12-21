"""Comma four onboarding pages."""
from functools import partial

from openpilot.selfdrive.ui.ui_state import UIStatus
from openpilot.selfdrive.ui.nap_onboarding.practice import Exercise, Practice
from openpilot.system.ui.lib.application import FontWeight
from openpilot.selfdrive.ui.nap_onboarding.four_screen import FourScreen, HoldPill
from openpilot.selfdrive.ui.nap_onboarding.screen import AMBER, ASSETS, BOLD, MUTED, WHITE, Notice, Rect
from openpilot.selfdrive.ui.nap_onboarding.wizard import Wizard


class FourWizard(Wizard):
  screen_type = FourScreen

  def paused(self, s):
    s.header('Vehicle safety', 'Onboarding paused')
    s.body('Stop safely, hold the brake and shift back into Park to resume.', WHITE)
    if self.history[-1] == self.interrupted:
      s.hint('Calibration stopped. You must restart it.', AMBER)
    else:
      s.hint('Canceling clears setup. NAP stays off.', AMBER)
    s.key('Cancel onboarding', self.cancel_onboarding, 10, 247)
    s.key('Simulate Park', self.return_to_park, 267, 259, primary=True)

  def cancelled(self, s):
    s.header('End of simulation', 'Onboarding canceled')
    s.body('NAP stays off. Your setup progress was cleared. No agreement was saved.')
    s.hint(lambda: 'You can start over now.' if self.parked else 'Shift to Park before starting again.')
    s.key('Start over', self.reset, 320, 206, lambda: self.parked, primary=True)

  def welcome(self, s):
    s.header('Pre-AP Model S')
    s.picture(str(ASSETS / 'logo.png'), 14, 53, 90, 90)
    s.label('NotAutopilot', 122, 37, 400, 40, WHITE, FontWeight.BOLD)
    s.label('Start in Park. Learn the controls', 124, 97, 398, 21)
    s.label('before your first drive.', 124, 125, 398, 21)
    s.hold = HoldPill(lambda: self.open(self.risks))
    s.target(s.hold, Rect(10, 174, 344, 56), s.hold.done)
    s.key('Get started', lambda: self.open(self.intro), 364, 162, primary=True)

  def page_info(self, s, section, title, message, destination, hint='', action='Next'):
    s.header(section, title)
    s.body(message)
    if hint:
      s.hint(hint, AMBER)
    s.nav(self.back, lambda: self.open(destination), action)

  def intro(self, s):
    self.page_info(s, 'Before setup', 'You are always the driver',
                   'Keep your eyes on the road and hands on the wheel. NAP can steer or accelerate unexpectedly.', self.limits)

  def limits(self, s):
    self.page_info(s, 'Before setup', 'You must brake to stop',
                   'NAP cannot apply friction brakes. Research only, in areas closed to public traffic.', self.hardware,
                   'Failure or misuse can cause serious injury or death.')

  def hardware(self, s):
    s.header('Hardware    1 / 2', 'Is a Comma Pedal installed?')
    s.body('Look for a pedal interceptor connected to the accelerator harness.')
    s.key('Back', self.back, 10, 100)
    s.key('No pedal', partial(self.choose_pedal, False), 120, 183)
    s.key('Pedal installed', partial(self.choose_pedal, True), 313, 213)

  def choose_pedal(self, installed):
    self.select_pedal(installed)
    self.open(self.radar_choice)

  def radar_choice(self, s):
    s.header('Hardware    2 / 2', 'Is a Bosch radar installed?')
    s.body('An AP1 forward-facing radar module for smarter distance control.')
    s.hint('Radar does not add automatic braking.', AMBER)
    s.key('Back', self.back, 10, 100)
    s.key('No radar', partial(self.choose_radar, False), 120, 183)
    s.key('Radar installed', partial(self.choose_radar, True), 313, 213)

  def choose_radar(self, installed):
    self.select_radar(installed)
    self.open(self.steering)

  def steering(self, s):
    s.header('Steering check', 'Turn the car on')
    s.body('Stay in Park. If the car is off, press the brake to turn it on.')
    s.hint('Waiting for the car before checking EPAS.')
    s.key('Back', self.back, 10, 100)
    s.key('Already on', lambda: self.open(self.epas_check), 120, 188)
    s.key('Press brake', lambda: self.open(self.epas_check), 318, 208, primary=True)

  def epas_check(self, s):
    s.header('Steering check', 'Waiting for steering data')
    s.body('The car is on. Patch status is unknown until the steering rack responds.')
    s.hint('Choose a simulated EPAS response:')
    s.key('Back', self.back, 10, 100)
    s.key('Not patched', partial(self.epas_result, False), 120, 195)
    s.key('Patched', partial(self.epas_result, True), 325, 201)

  def epas_result(self, patched):
    self.set_patch(patched)
    self.open(self.steering_result)

  def steering_result(self, s):
    s.header('Settings / NAP', 'EPAS patch detected' if self.patched else 'EPAS patch missing')
    if self.patched:
      s.body('The simulated rack reported patched firmware. This check does not engage steering.')
    else:
      s.body('Ask an installer about Flash EPAS. A failed flash can disable power steering.')
      s.hint('Patch required before engagement.', AMBER)
    s.nav(self.back, lambda: self.open(self.pedal_intro if self.pedal else self.cruise))

  def pedal_intro(self, s):
    s.header('Pedal setup', 'Next: pedal calibration')
    s.body('Park on level ground with the area clear. Stay off the accelerator.')
    s.hint('Cruise will not engage until you calibrate.', AMBER)
    s.key('Back', self.back, 10, 92)
    s.key('Calibrate pedal later', self.defer_pedal, 112, 247, size=19)
    s.key('Prepare', lambda: self.open(self.calibration), 369, 157, primary=True)

  def calibration(self, s):
    self.brake_held = False
    s.header('Pedal calibration    /    Stationary', 'Hold the brake, then shift')
    s.body('Assistance off. Hold the brake and shift into Neutral. Stay off the accelerator.')
    s.hint(lambda: ('Neutral' if self.neutral else 'Park') + ('   /   Brake held' if self.brake_held else '   /   Press the brake'))
    s.key('Back', self.back, 10, 80, lambda: self.parked, size=18)
    s.key(lambda: 'Release brake' if self.brake_held else 'Hold brake', self.toggle_brake, 98, 149, size=18)
    s.key(lambda: 'Park' if self.neutral else 'Neutral', self.shift_for_calibration, 255, 116, lambda: self.brake_held, size=19)
    s.key('Calibrate', lambda: self.open(self.calibrating), 379, 147, lambda: self.brake_held and self.neutral, primary=True)

  def calibrating(self, s):
    s.header('Pedal calibration    /    Neutral', 'Keep holding the brake')
    s.body('Stay off the accelerator. Stop if the car moves or the brake signal drops.')
    s.hint('Simulated calibration result:')
    s.key('Cancel', lambda: self.open(self.interrupted), 10, 112)
    s.key('Brake signal lost', lambda: self.open(self.interrupted), 132, 217, size=19)
    s.key('Success', lambda: self.open(self.park), 359, 167, primary=True)

  def interrupted(self, s):
    s.header('Pedal calibration', 'Calibration stopped')
    s.body('Hold the brake. Once stopped, shift to Park. Check the wiring before retrying.')
    s.hint('Nothing was saved. Do not use pedal control.', AMBER)
    s.key('Exit setup', self.cancel_onboarding, 10, 155)
    s.key(lambda: 'Retry' if self.parked else 'Shift to Park', self.retry, 320, 206, primary=True)

  def park(self, s):
    s.header('Pedal calibration    /    Success', 'Return to Park')
    s.body('Keep holding the brake. Shift back into Park before you release the brake.')
    s.key(lambda: 'Continue' if self.parked else 'Shift to Park', self.confirm_park, 320, 206, primary=True)

  def confirm_park(self):
    self.return_to_park()
    self.finish_calibration()

  def cruise(self, s):
    destination = self.radar_setup if self.radar else self.single_pull
    if self.pedal:
      s.header('Pedal cruise', 'Keep factory cruise disarmed')
      s.body('Keep the orange cruise light off. Regen may be weak. You must brake to stop.')
      s.hint('Lifting off the accelerator can resume cruise.' if self.calibrated else 'Practice only. Calibrate before using cruise.', AMBER)
    else:
      s.header('Factory cruise', 'Arm cruise with the end button')
      s.body('Orange means ready. One pull can engage cruise. It will not slow for traffic.')
      if self.live:
        s.hint('Use the stalk to adjust speed.', AMBER)
      else:
        s.hint('Button management is simulated only on this build.', AMBER)
        s.key(lambda: 'Button management: ' + ('on' if self.icbm else 'off'), lambda: self.set_icbm(not self.icbm), 119, 258, size=17)
    s.nav(self.back, lambda: self.open(destination), 'Radar' if self.radar else 'Practice')

  def radar_setup(self, s):
    self.page_info(s, 'Bosch radar', 'Check the installation',
                   'In Park, verify the mount, wiring, VIN and alignment. Center the target 3 to 10 meters ahead. Resolve faults first.',
                   self.single_pull, action='Practice')

  def single_pull(self, s):
    pulled = False

    def pull():
      nonlocal pulled
      pulled = True

    s.lesson('1 / 6' if self.pedal else '1 / 5', 'Pull once', ['Pull toward you and', 'release to request', 'steering assistance.'],
             picture='training/nap_stalk_pull.png')
    result = 'No saved MAX? Two quick pulls set your current speed.' if self.pedal else 'Check the Tesla cluster for cruise status.'
    if self.live:
      s.watch(Practice(Exercise.PULL, pull), lambda: 'One pull detected.' if pulled else 'Pull the cruise stalk once.')
    else:
      s.hint(lambda: result if pulled else 'Try one pull of the cruise stalk.')
      s.key('Pull', pull, 119, 258, lambda: not pulled)
    s.nav(self.back, lambda: self.open(partial(self.double_pull, False)), enabled=lambda: pulled)

  def double_pull(self, hold, s):
    if hold:
      count, title = '3 / 6', 'Set current speed'
      lines = ['Pull twice quickly.', 'Hold the second pull', 'until “Release now.”']
      result = 'MAX changed from 35 to 27 mph.'
    elif self.pedal:
      count, title = '2 / 6', 'Resume 35 mph'
      lines = ['Pull twice quickly.', 'Release both times.', 'The car may speed up.']
      result = 'Cruise resumed at the saved MAX of 35 mph.'
    else:
      count, title = '2 / 5', 'Factory cruise'
      lines = ['Pull twice quickly.', 'Check the set speed', 'on the Tesla cluster.']
      result = 'Cruise requested. Check the Tesla cluster.'
    road = s.lesson(count, title, lines, status=UIStatus.LAT_ONLY, target=35 if self.pedal else None, pedal=self.pedal)

    def engage():
      road.status = UIStatus.ENGAGED
      if hold:
        road.target = 27

    if self.live:
      pull = Practice(Exercise.HOLD if hold else Exercise.RESUME, engage)
      s.watch(pull, lambda: 'Two pulls detected. Check the example.' if pull.done else 'Use the cruise stalk.')
    else:
      pull = s.pull_key(hold, engage, result)
      if self.pedal:
        pull.hint = 'Driving at 27 mph. ' + ('Tap, then hold.' if hold else 'Tap twice quickly.')
    destination = partial(self.double_pull, True) if self.pedal and not hold else self.lower_speed
    s.nav(self.back, lambda: self.open(destination), enabled=lambda: pull.done)

  def lower_speed(self, s):
    lines = ['Watch MAX on the left.', 'Light press: -1 mph', 'Deep press: -5 mph'] if self.pedal else [
      'MAX is an example.', 'Check the Tesla cluster', 'for the set speed.']
    road = s.lesson('4 / 6' if self.pedal else '3 / 5', 'Lower set speed', lines, target=27, pedal=self.pedal)

    def adjust(change):
      road.target = max(0, min(90, road.target + change))

    if self.live:
      s.watch(Practice(Exercise.SPEED, adjust=adjust),
              lambda: f'Example MAX: {road.target} mph.' if road.target < 27 else 'Move the stalk down to set MAX below 27 mph.')
      s.nav(self.back, lambda: self.open(partial(self.brake, road.target if self.pedal else None)),
            enabled=lambda: road.target < 27 and s.practice.released)
      return
    s.hint(lambda: f'MAX is {road.target} mph. You are going 27 mph.' if road.target < 27 else 'Move the stalk down to set MAX below 27 mph.')
    s.key('Back', self.back, 10, 78, size=18)
    s.key('Up', partial(adjust, 1), 96, 75, lambda: road.target < 90, size=19)
    s.key('Light down' if self.pedal else 'Down', partial(adjust, -1), 179, 104 if self.pedal else 216, lambda: road.target > 0, size=16 if self.pedal else 19)
    if self.pedal:
      s.key('Deep down', partial(adjust, -5), 291, 104, lambda: road.target >= 5, size=16)
    s.key('Next', lambda: self.open(partial(self.brake, road.target if self.pedal else None)), 403, 123, lambda: road.target < 27, primary=True)

  def brake(self, target, s):
    braking = False

    def brake():
      nonlocal braking
      braking = True
      road.status = UIStatus.LAT_ONLY

    road = s.lesson('5 / 6' if self.pedal else '4 / 5', lambda: 'Cruise canceled' if braking else 'Cancel cruise', [
      lambda: 'You control speed.' if braking else 'Press the brake to',
      lambda: 'Steering can stay on' if braking else 'take over speed.',
      lambda: 'after braking.' if braking else 'Watch the dot.'], target=target, pedal=self.pedal)
    if self.live:
      s.watch(Practice(Exercise.BRAKE, brake), lambda: 'Brake detected. Cyan dot: steering only.')
    else:
      s.hint(lambda: 'Cyan dot: steering only.' if braking else 'In this example, steering and cruise are active.')
      s.key('Press the brake', brake, 119, 258, lambda: not braking)
    s.nav(self.back, lambda: self.open(partial(self.cancel, target)), enabled=lambda: braking)

  def cancel(self, target, s):
    def cancel():
      road.status = UIStatus.DISENGAGED

    road = s.lesson('6 / 6' if self.pedal else '5 / 5', 'Take full control', ['Push the whole stalk', 'away from you, not', 'the button on its end.'],
                    status=UIStatus.LAT_ONLY, target=target, pedal=self.pedal)
    if self.live:
      s.watch(Practice(Exercise.CANCEL, cancel), lambda: 'Cancel detected.' if road.status == UIStatus.DISENGAGED else 'Push the cruise stalk away.')
    else:
      s.hint(lambda: 'You steer and control speed.' if road.status == UIStatus.DISENGAGED else 'The green wheel means steering is still active.')
      s.key('Push away', cancel, 119, 258, lambda: road.status != UIStatus.DISENGAGED)
    s.nav(self.back, lambda: self.open(self.supervision), enabled=lambda: road.status == UIStatus.DISENGAGED)

  def supervision(self, s):
    s.header('Driver monitoring')
    s.picture('icons_mici/setup/green_dm.png', 18, 48, 94, 94)
    s.label('Stay ready to take over', 130, 32, 390, 29, WHITE, BOLD)
    s.paragraph('Keep the camera clear, eyes on the road and hands on the wheel. Never wait for an alert.', 130, 80, 390, 19)
    s.nav(self.back, lambda: self.open(partial(self.quiz, 1)), 'Quiz')

  def quiz(self, number, s):
    first = number == 1
    s.header(f'Knowledge check    {number} / 2', 'Traffic ahead has stopped.' if first else 'You just pressed the brake.')
    s.body('You are not slowing enough. What do you do?' if first else 'What could still be active?')
    correct = None

    def answer(value):
      nonlocal correct
      correct = value

    why = 'NAP cannot apply friction brakes.' if first else 'Braking may leave steering active.'
    s.hint(lambda: '' if correct is None else ('Correct. ' if correct else 'Try again. ') + why)
    s.key('Back', self.back, 10, 76, size=17)
    s.key('Wait for alert' if first else 'Steering', partial(answer, not first), 94, 153, lambda: not correct, size=17)
    s.key('Brake now' if first else 'Nothing', partial(answer, first), 255, 153, lambda: not correct, size=17)
    s.key('Next', lambda: self.open(partial(self.quiz, 2) if first else self.risks), 416, 110, lambda: bool(correct), primary=True)

  def risks(self, s):
    self.page_info(s, 'Required safety review    1 / 3', 'You must brake to stop',
                   'Regen can be weak. Never rely on NAP to stop for cars, people, lights or signs.', self.takeover_risk,
                   'NAP cannot apply the friction brakes.')

  def takeover_risk(self, s):
    self.page_info(s, 'Required safety review    2 / 3', 'Be ready to take over',
                   'NAP can steer or accelerate unexpectedly. Eyes on the road, hands on the wheel.', self.cancel_risk,
                   'Failure or misuse can cause serious injury or death.')

  def cancel_risk(self, s):
    self.page_info(s, 'Required safety review    3 / 3', 'Braking may leave steering on',
                   'Push the whole stalk away to cancel both controls. Check the display and take over immediately if needed.', self.terms, action='Read terms')

  def terms(self, s):
    s.header('Safety notice    /    June 12, 2026')
    doc = s._child(Notice(Rect(0, 30, 528, 136), 19))
    s.key('Back', self.back, 10, 90, size=18)
    s.key('Page up', lambda: doc.move(-1), 108, 113, size=18)
    s.key('Page down', lambda: doc.move(1), 229, 145, size=18)
    s.key('Review', lambda: self.open(self.consent), 382, 144, lambda: doc.finished, primary=True)

  def consent(self, s):
    s.header('Research only' if self.live else 'Research only    /    NAP stays off')
    checks = [False] * 3
    labels = ['I am responsible for steering and braking.', 'No public roads. I accept the risk of injury or death.',
              'I agree to the full notice dated June 12, 2026.']
    for i, label in enumerate(labels):
      s.key(lambda i=i, text=label: ('✓  ' if checks[i] else '○  ') + text, lambda i=i: checks.__setitem__(i, not checks[i]),
            10, 516, size=17, y=30 + i*46, height=43)
    s.key('Decline', self.decline, 10, 115, size=18)
    s.key('Back to notice', self.back, 133, 173, size=18)
    s.key('Review setup' if self.live else 'Accept in simulator', self.finish, 314, 212, lambda: all(checks), primary=True, size=18)

  def declined(self, s):
    s.header('End of simulation', 'NAP stays off')
    s.body('You declined the notice. Nothing was saved. You can review it without repeating setup.')
    s.key('Start over', self.reset, 10, 155)
    s.key('Review notice', self.review_again, 316, 210, primary=True)

  def completed(self, skipped, s):
    s.header('End of simulation', 'Walkthrough complete')
    if skipped:
      s.body('Setup was skipped. Hardware and calibration have not been verified.')
    else:
      if not self.patched:
        s.label('Patch required before engagement. See NAP settings.', 16, 77, 504, 18, AMBER)
      if self.pedal and not self.calibrated:
        s.label('Cruise requires pedal calibration.', 16, 105, 504, 18, AMBER)
    s.hint('No settings or agreement saved. NAP stays off.', MUTED)
    s.key('Start over', self.reset, 10, 155)
    s.key('Choose hardware' if skipped else 'Practice controls', lambda: self.open(self.hardware if skipped else self.single_pull),
          310, 216, primary=True, size=19)
