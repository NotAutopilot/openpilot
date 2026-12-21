"""comma four training layout, in 536 x 240 device coordinates."""
from functools import partial

import raylib_nb as rl
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.confidence_ball import ConfidenceBall, draw_circle_gradient
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import FONT_SIZES, WHEEL_GREEN, WHEEL_SIZE
from openpilot.selfdrive.ui.mici.widgets.button import BigPillButton
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer import PREAP_GREY
from openpilot.selfdrive.ui.ui_state import UIStatus
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label
from openpilot.selfdrive.ui.nap_onboarding.screen import AMBER, ASSETS, BOLD, GEARS, GREEN, MUTED, WHITE, HoldGesture, PullGesture, Rect, Screen


class MiciPill(BigPillButton):
  """Fit Mici's 402 x 180 setup button to a compact row without stretching its end caps."""
  LABEL_HORIZONTAL_PADDING = 5
  LABEL_VERTICAL_PADDING = 0

  def __init__(self, title, action=None, size=21, *, green=False):
    super().__init__('', green=green)
    self.set_text(title)
    self._label.set_font_size(size)
    self.set_click_callback(action)
    # A help long press would consume the second stalk pull or the three-second skip.
    self._long_press_callback = None
    if action is None:
      self._click_delay = None

  def _render(self, _):
    rect = self.rect
    texture, _, y, scale = self._handle_background()
    height = rect.height * scale
    # Limit horizontal growth to the gutter, even for full-width consent rows.
    width = min(rect.width * scale, rect.width + 6)
    x = rect.x + (rect.width - width) / 2
    cap = texture.height / 2
    radius = height / 2
    origin = rl.Vector2(0, 0)
    for start, span, left, length in (
      (0, cap, x, radius),
      (cap, texture.width - 2*cap, x + radius, width - height),
      (texture.width - cap, cap, x + width - radius, radius),
    ):
      rl.draw_texture_pro(texture, Rect(start, 0, span, texture.height), Rect(left, y, length, height), origin, 0, WHITE)
    self._draw_content(rect.y)


class HoldPill(HoldGesture, MiciPill):
  progress_inset = 28
  progress_color = GREEN

  def __init__(self, done):
    super().__init__('Hold 3s to skip setup and read terms', size=16)
    self.setup_hold(done)


class PullPill(PullGesture, MiciPill):
  def __init__(self, hold, success):
    super().__init__('Pull', size=23)
    self.setup_pull(hold, success)


class MiciRoad(Widget):
  """Fixed camera example. The Mici HUD uses the right-hand dot, not a 3X border."""
  def __init__(self, status: UIStatus, target: int | None, pedal: bool):
    super().__init__()
    self.status = status
    self.target = target
    self.set_rect(Rect(10, 32, 264, 118))
    # Rendered from the same logged frame with Mici's camera projection and model overlays.
    mode = 'pedal' if pedal else 'stock'
    self.assisted = gui_app.texture(str(ASSETS / f'mici-{mode}.png'))
    self.disengaged = gui_app.texture(str(ASSETS / f'mici-{mode}-off.png'))
    self.wheel = gui_app.texture('icons_mici/wheel.png', WHEEL_SIZE, WHEEL_SIZE)
    self.person = gui_app.texture('icons_mici/onroad/driver_monitoring/dm_person.png', 54, 54)
    icons = [('car', 40, 31, 96), ('distance_1', 33, 8, 123), ('distance_2', 40, 9, 138), ('distance_3', 48, 10, 155)] if pedal else [
      ('speed_dial', 56, 48, 120)]
    self.indicators = [(gui_app.texture(f'icons_mici/longitudinal/{name}.png', w, h, keep_aspect_ratio=False), y) for name, w, h, y in icons]

  def _render(self, rect):
    active = self.status == UIStatus.ENGAGED
    steering = self.status != UIStatus.DISENGAGED
    scale = rect.height / gui_app.height
    panel = SIDE_PANEL_WIDTH * scale
    view = Rect(rect.x + panel, rect.y, rect.width - panel, rect.height)
    rl.begin_scissor_mode(int(view.x), int(view.y), int(view.width + 1), int(view.height))
    photo = self.assisted if steering else self.disengaged
    rl.draw_texture_pro(photo, Rect(0, 0, photo.width, photo.height), view, rl.Vector2(0, 0), 0, WHITE)
    rl.draw_rectangle_gradient_v(int(view.x), int(view.y), int(view.width), 68, rl.Color(0, 0, 0, 135), rl.BLANK)
    if self.target is not None:
      color = WHITE if active else PREAP_GREY
      gui_label(Rect(view.x + 8, view.y - 3, 114, 63), str(self.target), round(FONT_SIZES.set_speed * scale), color, FontWeight.DISPLAY)
      gui_label(Rect(view.x + 12, view.y + 54, 80, 21), 'MAX', round(FONT_SIZES.max_speed * scale), color, BOLD)
    rl.draw_rectangle_rounded_lines_ex(view, 0.2, 10, 16, rl.BLACK)
    rl.end_scissor_mode()

    def icon(tex, center, tint):
      pos = rl.Vector2(rect.x + (panel - tex.width * scale) / 2, rect.y + (center - tex.height / 2) * scale)
      rl.draw_texture_ex(tex, pos, 0, scale, tint)

    icon(self.person, 36, WHITE)
    for tex, center in self.indicators:
      icon(tex, center, WHITE if active else rl.DARKGRAY)
    icon(self.wheel, 204, WHEEL_GREEN if steering else rl.DARKGRAY)
    if active:
      top, bottom = rl.Color(0, 255, 204, 255), rl.Color(0, 255, 38, 255)
    elif steering:
      top = bottom = ConfidenceBall.MADS_DOT_COLORS[UIStatus.LAT_ONLY]
    else:
      top, bottom = rl.GRAY, rl.DARKGRAY
    draw_circle_gradient(view.x + view.width - 14, view.y + (19 if steering else view.height - 14), 8, top, bottom)


class FourScreen(Screen):
  background = rl.BLACK
  focus_roundness = 1.0
  focus_gap = 2
  focus_width = 2

  def watch(self, practice, feedback):
    self.practice = practice
    self.hint(lambda: practice.hint or feedback())
    self.label('Practice in Park  /  NAP off', 119, 190, 258, 17, MUTED, BOLD, TextAlignment.CENTER)

  def exit_button(self, cancel):
    self.key('Exit setup', cancel, 408, 118, size=16, y=1, height=28)

  def prompt(self, section, title, body, hint, back, action=None, label='', enabled=True, left='Back', back_enabled=True):
    self.header(section, title)
    self.body(body)
    self.hint(hint, AMBER)
    self.key(left, back, 10, 184, back_enabled, size=19)
    if action is not None:
      self.key(label, action, 204, 322, enabled, primary=True, size=19)

  def shifter(self, shift):
    self.label('SIM', 325, 5, 32, 14, MUTED, BOLD)
    for i, (name, gear) in enumerate(GEARS):
      self.gear_keys[gear] = self.key(name, partial(shift, gear), 360 + 43*i, 39, size=16, y=1, height=28)

  def highlight_gear(self, selected):
    for gear, button in self.gear_keys.items():
      button.set_green(gear == selected)

  def header(self, section, title=None):
    self.label(section.upper(), 16, 5, 303, 15, GREEN, BOLD)
    if title:
      self.label(title, 16, 32, 504, 30, WHITE, FontWeight.BOLD)

  def body(self, text, color=MUTED):
    self.paragraph(text, 16, 79, 504, 21, color)

  def hint(self, text, color=GREEN):
    self.label(text, 16, 148, 504, 17, color, BOLD)

  def key(self, text, action, x, width, enabled=True, *, primary=False, size=21, y=174, height=56):
    control = MiciPill(text, action, size, green=primary)
    control.set_enabled(enabled)
    return self.target(control, Rect(x, y, width, height), action)

  def nav(self, back, forward, title='Next', enabled=True, left='Back'):
    self.key(left, back, 10, 100, size=19)
    self.key(title, forward, 386, 140, enabled, primary=True)

  def lesson(self, step, title, lines, *, status=UIStatus.ENGAGED, target=None, pedal=True, picture=None):
    self.header(f'Stalk practice    {step}')
    road = None
    if picture:
      self.picture(picture, 12, 33, 262, 116)
    else:
      road = self._child(MiciRoad(status, target, pedal))
    self.label(title, 286, 33, 240, 23, WHITE, FontWeight.BOLD)
    for i, line in enumerate(lines):
      self.label(line, 286, 70 + 24*i, 240, 18, MUTED)
    return road

  def pull_key(self, hold, success, result):
    pull = PullPill(hold, success)
    self.pull = pull
    self.target(pull, Rect(119, 174, 258, 56), pull.key_press)
    self.hint(lambda: result if pull.done else pull.feedback())
    return pull
