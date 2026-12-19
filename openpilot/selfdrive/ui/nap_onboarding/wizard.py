"""Shared walkthrough, comma 3X pages and desktop simulation inputs."""
from functools import partial

import raylib_nb as rl
from openpilot.selfdrive.ui.ui_state import UIStatus
from openpilot.selfdrive.ui.nap_onboarding.practice import Exercise, Practice
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ui.nap_onboarding.screen import (
  AMBER, ASSETS, BLUE, BOLD, CENTER, GREEN, MUTED, PAD, WHITE, WIDTH, Gear, HoldButton, Notice, Rect, RoadView, Screen,
)


class Wizard(Widget):
  screen_type = Screen
  live = False

  def __init__(self):
    super().__init__()
    self.gear = Gear.park
    self.reset()

  @property
  def parked(self):
    return self.gear == Gear.park

  @property
  def neutral(self):
    return self.gear == Gear.neutral

  def _clear_setup(self):
    self.pedal = self.radar = False
    self.patched = True
    self.calibrated = self.brake_held = False
    self.icbm = True
    self.history = []
    self.suspended_page = None

  def reset(self):
    if self.parked:
      self._clear_setup()
      self.open(self.welcome)

  def cancel_onboarding(self):
    self._clear_setup()
    self.open(self.cancelled)

  def open(self, build):
    self.history.append(build)
    self._show(build)

  def _show(self, build):
    page = self.screen_type()
    page.shifter(self.shift)
    build(page)
    self._display(page)

  def _display(self, page):
    if self._children:
      self.page.suspended = True
      self.page.hide_event()
      self._children.clear()
    self.page = self._child(page)
    self.page.suspended = False
    self.page.highlight_gear(self.gear)
    self.page.show_event()
    self.page.set_rect(self.rect)

  def shift(self, gear):
    if self.gear == gear:
      return
    self.gear = gear
    self.page.highlight_gear(gear)
    if self.suspended_page is not None:
      if self.parked:
        self._display(self.suspended_page)
        self.suspended_page = None
      return

    step = self.history[-1]
    if step == self.cancelled:
      return
    if step == self.calibrating:
      # Once Neutral is lost there is no calibration session to resume.
      self.history.pop()
      self.open(self.interrupted)
    if self.parked:
      return
    # Only the brake-held preparation step may *enter* Neutral. The result
    # and recovery pages stay in Neutral until the user returns to Park.
    if self.neutral and step == self.calibration and self.brake_held:
      return
    self.brake_held = False
    self.suspended_page = self.page
    self.page.suspend()
    self._show(self.paused)

  def return_to_park(self):
    self.shift(Gear.park)

  def paused(self, s):
    s.heading('Vehicle safety', 'Onboarding paused')
    s.paragraph('Stop safely, hold the brake and shift back into Park to resume. Do not use the screen while moving.', PAD, 286, WIDTH, 48, WHITE)
    if self.history[-1] == self.interrupted:
      s.label('Calibration stopped. You will need to start it again.', PAD, 532, WIDTH, 45, AMBER, BOLD)
    s.label('Canceling ends setup without accepting the terms. NAP stays off.', PAD, 709, WIDTH, 42)
    s.button('Cancel onboarding', self.cancel_onboarding, PAD, 890, 640)
    s.button('Simulate Park', self.return_to_park, 1282, 890, 770, primary=True)

  def cancelled(self, s):
    s.heading('End of simulation', 'Onboarding canceled')
    s.paragraph('NAP stays off. Setup progress was discarded and no agreement was saved.', PAD, 300, WIDTH, 48, WHITE)
    s.label(lambda: 'You can start over now.' if self.parked else 'Shift to Park before starting again.', PAD, 550, WIDTH, 44)
    s.button('Start over', self.reset, 1282, 890, 770, primary=True, enabled=lambda: self.parked)

  def back(self):
    if len(self.history) > 1:
      self.history.pop()
      self._show(self.history[-1])

  def _render(self, rect):
    if rl.is_key_pressed(rl.KEY_D):
      self.shift(Gear.drive)
    elif rl.is_key_pressed(rl.KEY_R):
      if rl.is_key_down(rl.KEY_LEFT_CONTROL):
        self.reset()
      else:
        self.shift(Gear.reverse)
    elif rl.is_key_pressed(rl.KEY_N):
      self.shift(Gear.neutral)
    elif rl.is_key_pressed(rl.KEY_P):
      self.return_to_park()
    self.page.render(rect)

  def welcome(self, s):
    s.picture(str(ASSETS / 'logo.png'), 978, 68, 204, 204)
    s.label('Welcome to NotAutopilot', PAD, 307, WIDTH, 92, WHITE, BOLD, CENTER)
    s.label('Set up your Model S and learn the controls.', PAD, 467, WIDTH, 50, align=CENTER)
    s.label('Start with the car in Park.', PAD, 542, WIDTH, 50, align=CENTER)
    s.button('Get started', lambda: self.open(self.intro), 524, 682, 1112, 154, primary=True, size=55)
    s.hold = HoldButton(lambda: self.open(self.risks))
    s.target(s.hold, Rect(330, 872, 1500, 124), s.hold.done)

  def info(self, s, section, title, paragraphs, destination, action='Continue'):
    s.heading(section, title)
    y = 290
    for index, text in enumerate(paragraphs):
      y = s.paragraph(text, PAD, y, WIDTH, 46, WHITE if index == 0 else MUTED) + 38
    s.footer(self.back, lambda: self.open(destination), action)

  def intro(self, s):
    self.info(s, 'Before setup', 'You are always the driver', [
      "Keep your eyes on the road and your hands on the wheel. NotAutopilot (NAP) can steer or accelerate when you don't expect it.",
      "NAP can't apply the friction brakes. You need to brake to stop. Be ready to take over at any time.",
      'Use NAP only for research in controlled areas closed to public traffic. A mistake or failure can cause serious injury or death.',
    ], self.hardware, 'Choose hardware')

  def hardware(self, s):
    s.heading('Vehicle setup', "What's installed?")
    s.label('Select the hardware fitted to your Pre-AP Model S.', PAD, 255, WIDTH, 42)
    s.toggle('Comma Pedal', self.pedal, self.select_pedal, 375, 'Pedal interceptor connected to the accelerator harness.')
    s.toggle('Bosch radar', self.radar, self.select_radar, 560, 'AP1 forward-facing radar module for smarter distance control.')
    s.label(lambda: 'Pedal mode: throttle control with limited regenerative slowing.' if self.pedal else
            'Stock cruise: fixed speed only. No adaptive following.', PAD, 770, WIDTH, 43, BLUE)
    s.footer(self.back, lambda: self.open(self.steering))

  def select_pedal(self, checked):
    self.pedal = checked
    self.icbm = not checked
    self.calibrated = False

  def select_radar(self, checked):
    self.radar = checked

  def steering(self, s):
    s.heading('Vehicle setup', 'Check steering compatibility')
    s.paragraph('Stay in Park. If the car is off, press the brake to turn it on.', PAD, 275, WIDTH, 48, WHITE)
    s.paragraph('NAP needs a compatible steering rack. Check whether its firmware has the EPAS patch before you try to engage.', PAD, 425, WIDTH)
    s.inputs([('Press brake', lambda: self.open(self.steering_result), True),
              ('Car is already on', lambda: self.open(self.steering_result), True)], 'Simulated vehicle')
    s.button('Back', self.back, PAD, 890, 480)

  def steering_result(self, s):
    s.heading('Settings / NAP', 'Steering compatibility')
    s.label('Simulated vehicle in Park', PAD, 254, WIDTH, 43)
    s.toggle('EPAS patch detected', self.patched, self.set_patch, 375, 'Change the simulated result to see what happens if the patch is missing.')
    s.paragraph('If the patch is missing, review Flash EPAS in Settings > NAP with a qualified installer. A failed flash can disable power steering.',
                PAD, 564, WIDTH, 41)
    s.label(lambda: 'Patch required before engagement' if not self.patched else '', PAD, 760, WIDTH, 46, AMBER, BOLD)
    s.label(lambda: 'Steering patch detected' if self.patched else '', PAD, 760, WIDTH, 46, GREEN, BOLD)
    s.footer(self.back, lambda: self.open(self.pedal_intro if self.pedal else self.cruise), 'Continue guide')

  def set_patch(self, checked):
    self.patched = checked

  def pedal_intro(self, s):
    s.heading('Vehicle setup', 'Next: pedal calibration')
    s.paragraph('Calibration teaches NAP how your accelerator responds. Park on level ground, keep the area clear and stay off the accelerator.',
                PAD, 270, WIDTH, 46, WHITE)
    s.paragraph("You'll hold the brake and shift into Neutral when prompted. Stay in Park until then.", PAD, 468, WIDTH)
    s.label("If you skip this step, cruise won't engage until you calibrate the pedal.", PAD, 708, WIDTH, 45, AMBER, BOLD)
    s.button('Back', self.back, PAD, 890, 380)
    s.button('Calibrate pedal later', self.defer_pedal, 522, 890, 694)
    s.button('Prepare to calibrate', lambda: self.open(self.calibration), 1282, 890, 770, primary=True)

  def defer_pedal(self):
    self.calibrated = False
    self.open(self.cruise)

  def calibration(self, s):
    s.heading('Pedal calibration', 'Prepare your vehicle')
    s.label('Keep assistance off. Hold the brake firmly and stay off the accelerator.', PAD, 251, WIDTH, 43)
    self.brake_held = False
    checks = [(lambda: True, 'Vehicle is on', ''), (lambda: True, 'Vehicle is stationary', ''),
              (lambda: self.brake_held, 'Brake is pressed', 'Press and hold the brake.'),
              (lambda: self.neutral, 'Neutral selected', 'With the brake held, shift into Neutral.')]
    for i, (ready, yes, no) in enumerate(checks):
      y = 351 + i * 82
      s.label(lambda ok=ready: '✓' if ok() else '', PAD, y, 68, 46, GREEN, BOLD)
      s.label(lambda ok=ready: '' if ok() else '○', PAD, y, 68, 45, AMBER)
      s.label(lambda ok=ready, text=yes: text if ok() else '', 188, y, 1864, 44, WHITE)
      s.label(lambda ok=ready, text=no: '' if ok() else text, 188, y, 1864, 44, AMBER)
    s.inputs([(lambda: 'Shift to Park' if self.neutral else 'Shift to Neutral', self.shift_for_calibration, lambda: self.brake_held),
              (lambda: 'Release brake' if self.brake_held else 'Press brake', self.toggle_brake, True)])
    s.button('Back', self.back, PAD, 890, 480, enabled=lambda: self.parked)
    s.button('Start calibration', lambda: self.open(self.calibrating), 1282, 890, 770, primary=True, enabled=lambda: self.brake_held and self.neutral)

  def toggle_brake(self):
    self.brake_held = not self.brake_held

  def shift_for_calibration(self):
    self.shift(Gear.park if self.neutral else Gear.neutral)

  def calibrating(self, s):
    s.heading('Pedal calibration', 'Hold the brake')
    s.paragraph('Stay in Neutral with your foot off the accelerator. Calibration must stop on brake loss, movement or stale vehicle data.',
                PAD, 294, WIDTH)
    s.label('Waiting for the simulated calibration result...', PAD, 560, WIDTH, 46, BLUE)
    s.inputs([('Brake signal lost', lambda: self.open(self.interrupted), True), ('Success', lambda: self.open(self.park), True)], 'Simulated result')
    s.button('Cancel calibration', lambda: self.open(self.interrupted), PAD, 890, 570)

  def retry(self):
    self.return_to_park()
    self.history = self.history[:self.history.index(self.calibration)]
    self.open(self.calibration)

  def interrupted(self, s):
    s.heading('Pedal calibration', 'Calibration stopped')
    s.paragraph('No calibration was saved. Do not use pedal control.', PAD, 296, WIDTH, 49, AMBER)
    s.paragraph('Hold the brake. Once stationary and the tool has stopped, return to Park. Check the connector, CAN bus and signals before retrying.',
                PAD, 442, WIDTH)
    s.footer(self.cancel_onboarding, self.retry, lambda: 'Review prerequisites' if self.parked else 'Shift to Park', left='Exit setup')

  def park(self, s):
    s.heading('Pedal calibration', 'Return to Park')
    s.paragraph('Calibration succeeded. Keep your foot on the brake and shift back into Park.', PAD, 296, WIDTH, 48, WHITE)
    s.label(lambda: 'Park confirmed. You can release the brake.' if self.parked else 'Waiting for Park...', PAD, 540, WIDTH, 44, BLUE)
    s.inputs([('Shift to Park', self.return_to_park, lambda: not self.parked)])
    s.button('Continue', self.finish_calibration, 1282, 890, 770, primary=True, enabled=lambda: self.parked)

  def finish_calibration(self):
    self.brake_held = False
    self.calibrated = True
    self.history = self.history[:self.history.index(self.pedal_intro)]
    self.open(self.cruise)

  def radar_setup(self, s):
    self.info(s, 'Radar setup', 'Check the radar installation', [
      'With the car safely parked, verify the mounting position and connections. Use the radar tools to check the VIN, alignment and sensor status.',
      'For alignment, center a calibration target 3 to 10 meters ahead on the vehicle centerline. Resolve any sensor faults before testing.',
      'Radar does not add automatic braking. A clear display does not mean the path is clear.',
    ], self.single_pull, 'Practice the controls')

  def cruise(self, s):
    destination = self.radar_setup if self.radar else self.single_pull
    if self.pedal:
      self.info(s, 'Cruise control', 'Keep factory cruise disarmed', [
        'Check that the orange cruise-ready light is off. Leave factory cruise off when using a Comma Pedal.',
        'A calibrated pedal can ease off the accelerator to slow down. Regeneration can be weak when the battery is cold or full. You must brake to stop.',
        "Cruise won't engage until you calibrate the pedal. You can still practice here." if not self.calibrated else
        'Pressing the accelerator only overrides cruise temporarily. When you lift off, cruise can resume.',
      ], destination, 'Check radar' if self.radar else 'Practice the controls')
    else:
      s.heading('Cruise control', 'Use factory cruise')
      s.paragraph("Press the button on the end of the stalk to arm cruise. The orange light means it's ready. The first pull can activate it.",
                  PAD, 258, WIDTH, 45, WHITE)
      s.paragraph("Factory cruise holds a fixed speed. It won't slow down for traffic. Check your set speed on the Tesla instrument cluster.",
                  PAD, 440, WIDTH, 43)
      if self.live:
        s.label('Use the stalk to adjust speed. Button management is not available on this car.', PAD, 650, WIDTH, 40, AMBER)
      else:
        s.toggle('sunnypilot cruise button management', self.icbm, self.set_icbm, 650,
                 "Simulator preference only. This Pre-AP build doesn't support automatic button presses.")
      s.footer(self.back, lambda: self.open(destination), 'Check radar' if self.radar else 'Practice the controls')

  def set_icbm(self, checked):
    self.icbm = checked

  def single_pull(self, s):
    s.heading('Practice the controls', count='1 of 6' if self.pedal else '1 of 5')
    s.picture('training/nap_stalk_pull.png', 64, 158, 855, 470)
    s.label('Pull the stalk once', 974, 151, 1090, 66, WHITE, BOLD)
    s.paragraph('Pull the cruise stalk toward you and release it. On a drive, a single pull requests steering assistance. In Park, nothing engages.',
                974, 266, 1090, 43)
    pulled = False

    def pull():
      nonlocal pulled
      pulled = True

    if self.live:
      s.watch(Practice(Exercise.PULL, pull), lambda: 'One pull detected.' if pulled else 'Pull the cruise stalk once.')
    else:
      s.label(lambda: 'Steering requested.' if pulled else 'Try one pull.', 974, 568, 1090, 41, BLUE, BOLD)
      s.inputs([('Pull', pull, lambda: not pulled)], 'Simulated stalk')
    s.footer(self.back, lambda: self.open(partial(self.double_pull, False)), enabled=lambda: pulled)

  def double_pull(self, hold, s):
    s.heading('Practice the controls', count=('3 of 6' if hold else '2 of 6') if self.pedal else '2 of 5')
    road = s._child(RoadView(UIStatus.LAT_ONLY, 35 if self.pedal else None))
    if hold:
      title = 'Set your current speed'
      action = 'Pull twice quickly. Hold the second pull until you see “Release now.”'
      detail = 'In this example, you’re going 27 mph. Watch MAX change from 35 to 27.'
      result = 'MAX changed from 35 to 27 mph.'
    elif self.pedal:
      title = 'Resume a saved speed'
      action = 'Pull twice quickly. Release both pulls right away.'
      detail = 'Example: at 27 mph with MAX at 35, the car may speed up. Without a saved speed, cruise uses your current speed.'
      result = 'Cruise resumed. MAX is still 35 mph.'
    else:
      title = 'Engage factory cruise'
      action = 'Pull twice quickly and release.'
      detail = "Check the Tesla cluster for the set speed. Factory cruise won't keep a gap to the car ahead."
      result = 'Cruise requested. Check the Tesla cluster.'
    s.label(title, 1220, 149, 832, 60, WHITE, BOLD)
    y = s.paragraph(action, 1220, 264, 832, 45, WHITE)
    s.paragraph(detail, 1220, y + 32, 832, 39)

    def engage():
      road.status = UIStatus.ENGAGED
      if hold:
        road.target = 27

    if self.live:
      pull = Practice(Exercise.HOLD if hold else Exercise.RESUME, engage)
      s.watch(pull, lambda: 'Two pulls detected. Check the example display.' if pull.done else 'Use the cruise stalk.')
    else:
      pull = s.pull_input(hold, engage, result)
    destination = partial(self.double_pull, True) if self.pedal and not hold else self.lower_speed
    s.footer(self.back, lambda: self.open(destination), enabled=lambda: pull.done)

  def lower_speed(self, s):
    s.heading('Practice the controls', count='4 of 6' if self.pedal else '3 of 5')
    road = s._child(RoadView(UIStatus.ENGAGED, 27))
    s.label('Lower the set speed', 1220, 149, 832, 60, WHITE, BOLD)
    s.paragraph('Move the stalk down. Watch MAX in the top left, not the speed in the center.', 1220, 264, 832, 45, WHITE)
    s.paragraph('A light press lowers MAX by 1 mph. A deeper press lowers it by 5 mph.' if self.pedal else
                'MAX is an example here. For factory cruise, check the set speed on the Tesla instrument cluster.', 1220, 488, 832, 39)

    def adjust(change):
      road.target = max(0, min(90, road.target + change))

    def feedback():
      if road.target == road.speed:
        return 'Lower MAX below 27 mph.'
      if road.target > road.speed:
        return 'That raised MAX. Try down.'
      return f'MAX is now {road.target} mph.'

    if self.live:
      s.watch(Practice(Exercise.SPEED, adjust=adjust), feedback)
    else:
      choices = [('Up', partial(adjust, 1), lambda: road.target < 90),
                 ('Light down' if self.pedal else 'Down', partial(adjust, -1), lambda: road.target > 0)]
      if self.pedal:
        choices.append(('Deep down', partial(adjust, -5), lambda: road.target >= 5))
      s.inputs(choices, feedback)
    s.footer(self.back, lambda: self.open(partial(self.brake, road.target if self.pedal else None)),
             enabled=lambda: road.target < road.speed and (s.practice is None or s.practice.released))

  def brake(self, target, s):
    s.heading('Practice the controls', count='5 of 6' if self.pedal else '4 of 5')
    road = s._child(RoadView(UIStatus.ENGAGED, target))
    braking = False

    def brake():
      nonlocal braking
      braking = True
      road.status = UIStatus.LAT_ONLY

    s.label(lambda: 'Cruise canceled' if braking else 'Brake to cancel cruise', 1220, 149, 832, 62, WHITE, BOLD)
    s.label(lambda: 'You control speed now.' if braking else 'Cruise controls speed.', 1220, 273, 832, 49, WHITE, BOLD)
    s.label(lambda: 'Steering can stay on after braking.' if braking else 'This example shows steering on.', 1220, 359, 832, 43)
    s.label(lambda: 'Cyan means steering only.' if braking else 'Watch the green border.', 1220, 542, 832, 42, BLUE, BOLD)
    if self.live:
      s.watch(Practice(Exercise.BRAKE, brake), lambda: 'Brake detected. The example border is cyan.')
    else:
      s.inputs([('Press the brake', brake, lambda: not braking)], 'Simulated brake')
    s.footer(self.back, lambda: self.open(partial(self.cancel, target)), enabled=lambda: braking)

  def cancel(self, target, s):
    s.heading('Practice the controls', count='6 of 6' if self.pedal else '5 of 5')
    road = s._child(RoadView(UIStatus.LAT_ONLY, target))
    s.label('Take full control', 1220, 149, 832, 65, WHITE, BOLD)
    s.paragraph("Push the whole stalk away from you to cancel steering and cruise. Don't press the button on the end.", 1220, 266, 832, 44)

    def cancel():
      road.status = UIStatus.DISENGAGED

    s.label(lambda: 'You steer and control speed.' if road.status == UIStatus.DISENGAGED else 'Cyan: steering is still active.',
            1220, 554, 832, 42, BLUE, BOLD)
    if self.live:
      s.watch(Practice(Exercise.CANCEL, cancel), lambda: 'Cancel detected.' if road.status == UIStatus.DISENGAGED else 'Push the cruise stalk away.')
    else:
      s.inputs([('Push away', cancel, lambda: road.status != UIStatus.DISENGAGED)], 'Simulated stalk')
    s.footer(self.back, lambda: self.open(self.supervision), enabled=lambda: road.status == UIStatus.DISENGAGED)

  def supervision(self, s):
    s.heading('Driver monitoring')
    s.picture('training/photo_driver.png', PAD, 178, 650, 626)
    s.label('Stay ready to take over', 820, 195, 1232, 69, WHITE, BOLD)
    s.paragraph('Keep both hands on the wheel and your eyes on the road. Leave the driver camera unobstructed.', 820, 337, 1232)
    s.paragraph('NAP can steer incorrectly in tight curves or poor visibility. Take over immediately when needed. Do not wait for an alert.', 820, 558, 1232)
    s.footer(self.back, lambda: self.open(partial(self.quiz, 1)), 'Check my understanding')

  def quiz(self, number, s):
    if number == 1:
      question = 'Traffic stops ahead. You are not slowing enough.'
      answers = ['Wait for a warning', 'Brake immediately and take control', 'Lower the set speed']
      correct = 1
      why = 'NAP cannot apply friction brakes. Do not wait for an alert.'
    else:
      question = 'You pressed the brake. What could still be active?'
      answers = ['Steering assistance may still be active', 'All assistance is definitely off']
      correct = 0
      why = 'Push the whole stalk away to cancel both steering and cruise.'
    s.heading('Knowledge check', question, f'{number} of 2')
    result = None

    def choose(choice):
      nonlocal result
      result = choice == correct

    for i, answer in enumerate(answers):
      s.button(answer, partial(choose, i), PAD, 280 + 143*i, WIDTH, 117, enabled=lambda: not result)
    s.label(lambda: '' if result is None else ('Correct. ' if result else 'Try again. ') + why, PAD, 743, WIDTH, 43, BLUE)
    s.footer(self.back, lambda: self.open(partial(self.quiz, 2) if number == 1 else self.risks), enabled=lambda: bool(result))

  def risks(self, s):
    s.heading('Required safety review', 'You must brake to stop', '1 of 3')
    s.paragraph('NAP cannot apply friction brakes. Regeneration can be weak. Never rely on NAP to stop for vehicles, pedestrians, lights or signs.',
                PAD, 270, WIDTH, 45, WHITE)
    s.paragraph('NAP can steer or accelerate unexpectedly or fail without warning. Keep both hands on the wheel, eyes on the road and be ready to take over.',
                PAD, 466, WIDTH, 45)
    s.paragraph('Braking may leave steering active. Push the stalk away to cancel both controls. Failure or misuse can cause serious injury or death.',
                PAD, 687, WIDTH, 44, AMBER)
    s.footer(self.back, lambda: self.open(self.terms), 'I understand')

  def terms(self, s):
    s.heading('Required safety review', 'Safety Notice & Disclaimer', '2 of 3')
    s.label('June 12, 2026   /   Offline copy', 1390, 148, 662, 35)
    notice = s._child(Notice())
    s.button('Back', self.back, PAD, 890, 308)
    s.button('Page up', lambda: notice.move(-1), 456, 890, 382)
    s.button('Page down', lambda: notice.move(1), 878, 890, 410)
    s.button(lambda: 'Review choices' if notice.finished else 'Scroll to the end', lambda: self.open(self.consent), 1330, 890, 722,
             primary=True, enabled=lambda: notice.finished)

  def consent(self, s):
    s.heading('Required safety review', 'Research use only', '3 of 3')
    s.paragraph('NAP is experimental, without warranty and not intended for public roads. Use only in controlled, non-public research environments.',
                PAD, 246, WIDTH, 43)
    checks = [False] * 3
    for i, label in enumerate(['I am responsible for steering and braking at all times.', 'I understand the restrictions and risk of serious injury or death.',
                               'I agree to the full safety notice dated June 12, 2026.']):
      s.toggle(label, False, partial(checks.__setitem__, i), 420 + i*121)
    message = 'Review your setup before enabling NAP.' if self.live else 'Simulation only. No agreement is recorded and NAP stays off.'
    s.label(message, PAD, 791, WIDTH, 40, AMBER)
    s.button('Decline', self.decline, PAD, 890, 412)
    s.button('Back to notice', self.back, 558, 890, 544)
    s.button('Review setup' if self.live else 'Accept in simulator', self.finish, 1282, 890, 770, primary=True, enabled=lambda: all(checks))

  def decline(self):
    self.open(self.declined)

  def declined(self, s):
    s.heading('End of simulation', 'NAP stays off')
    s.paragraph('You declined the notice. No settings were changed. You can review the notice again without repeating setup.', PAD, 300, WIDTH)
    s.footer(self.reset, self.review_again, 'Review notice', left='Start over')

  def review_again(self):
    self.history = self.history[:self.history.index(self.terms)]
    self.open(self.terms)

  def finish(self):
    skipped = self.hardware not in self.history
    self.history.clear()
    self.open(partial(self.completed, skipped))

  def completed(self, skipped, s):
    s.heading('End of simulation', 'Walkthrough complete')
    s.paragraph('You skipped setup. This does not verify hardware or restore missing calibration.' if skipped else
                'You finished the control exercises and safety review.', PAD, 280, WIDTH, 48, WHITE)
    s.paragraph('No vehicle was connected. No calibration, settings or agreement were saved. NAP remains off.', PAD, 470, WIDTH)
    if not skipped:
      if self.pedal and not self.calibrated:
        s.label("Cruise won't engage until you calibrate the pedal.", PAD, 672, WIDTH, 44, AMBER, BOLD)
      if not self.patched:
        s.label('Patch required before engagement. See Settings > NAP > Flash EPAS.', PAD, 757, WIDTH, 44, AMBER, BOLD)
    s.footer(self.reset, lambda: self.open(self.hardware if skipped else self.single_pull),
             'Choose hardware' if skipped else 'Practice controls', left='Start over')
