"""Shared input and training components with comma 3X layout defaults."""
import time
from collections.abc import Callable
from functools import partial
from pathlib import Path

import raylib_nb as rl
from opendbc.car import structs
from opendbc.car.tesla.preap.engagement import PEDAL_DOUBLE_PULL_MAX_MS, PEDAL_HOLD_MS
from openpilot.selfdrive.ui import UI_BORDER_SIZE
from openpilot.selfdrive.ui.nap_onboarding.practice import Practice
from openpilot.selfdrive.ui.onroad.augmented_road_view import BORDER_COLORS
from openpilot.selfdrive.ui.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.hud_renderer import HudRendererSP
from openpilot.selfdrive.ui.sunnypilot.onroad.preap_speed import SpeedDisplay
from openpilot.selfdrive.ui.ui_state import UIStatus
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, gui_app
from openpilot.system.ui.lib.scroll_panel import GuiScrollPanel
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.button import BUTTON_BACKGROUND_COLORS, Button, ButtonStyle
from openpilot.system.ui.widgets.html_render import ElementType, HtmlRenderer
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.widgets.toggle import Toggle

ASSETS = Path(__file__).resolve().parent
WHITE = rl.WHITE
MUTED = rl.Color(193, 200, 212, 255)
BLUE = rl.Color(147, 181, 255, 255)
GREEN = rl.Color(89, 223, 164, 255)
AMBER = rl.Color(255, 204, 114, 255)
PRIMARY = BUTTON_BACKGROUND_COLORS[ButtonStyle.PRIMARY]
BG = rl.Color(11, 13, 17, 255)
LINE = rl.Color(54, 59, 68, 255)
PAD, WIDTH = 108, 1944
CENTER = TextAlignment.CENTER
BOLD = FontWeight.SEMI_BOLD
Rect = rl.Rectangle
Action = Callable[[], None]
Gear = structs.CarState.GearShifter
GEARS = (('P', Gear.park), ('R', Gear.reverse), ('N', Gear.neutral), ('D', Gear.drive))


class Notice(Widget):
  def __init__(self, viewport=None, font_size=39):
    super().__init__()
    self.scroll = GuiScrollPanel()
    self.text = self._child(HtmlRenderer(file_path=str(ASSETS / 'safety.html'), text_size={ElementType.P: font_size}))
    self.set_rect(viewport or Rect(PAD, 222, WIDTH, 612))
    self.bar = round(font_size / 4)
    width = int(self.rect.width) - 3*self.bar
    height = self.text.get_total_height(width) + 24
    self.body = Rect(self.rect.x, self.rect.y, width, height)
    self.end = height - self.rect.height
    self.step = self.rect.height - round(font_size * 1.65)
    self.finished = False

  def _render(self, rect):
    if rl.is_key_pressed(rl.KEY_PAGE_DOWN):
      self.move(1)
    if rl.is_key_pressed(rl.KEY_PAGE_UP):
      self.move(-1)
    offset = self.scroll.update(rect, self.body)
    self.finished |= offset <= 1 - self.end
    self.body.y = rect.y + offset
    rl.begin_scissor_mode(int(rect.x), int(rect.y), int(rect.width), int(rect.height))
    self.text.render(self.body)
    rl.end_scissor_mode()
    progress = max(0, min(1, -offset / self.end))
    x = int(rect.x + rect.width) - self.bar
    thumb = max(20, int(rect.height / 9))
    rl.draw_rectangle(x, int(rect.y), self.bar, int(rect.height), LINE)
    rl.draw_rectangle(x, int(rect.y + (rect.height - thumb) * progress), self.bar, thumb, BLUE)

  def move(self, direction: int):
    self.scroll.set_offset(max(-self.end, min(0, self.scroll.offset - direction * self.step)))


class HoldGesture(Widget):
  progress_inset = 0
  progress_color = PRIMARY

  def setup_hold(self, done: Action):
    self.done = done
    self.keyboard_start: float | None = None

  def _render(self, _):
    rect = self.rect
    super()._render(rect)
    start = self._press_started[0] if self.is_pressed else self.keyboard_start
    if start is not None:
      fraction = min(1, (time.monotonic() - start) / 3)
      inset = self.progress_inset
      rl.draw_rectangle(int(rect.x) + inset, int(rect.y + rect.height - 10), int((rect.width - 2*inset) * fraction), 8, self.progress_color)
      if fraction >= 1:
        self.done()


class HoldButton(HoldGesture, Button):
  def __init__(self, done: Action):
    super().__init__('Returning user? Hold 3 seconds to skip setup and review terms', font_size=39,
                     button_style=ButtonStyle.TRANSPARENT_WHITE_TEXT, text_padding=6)
    self.setup_hold(done)


class RoadView(HudRendererSP):
  """The training camera still includes the logged lane, path and lead overlays."""
  def __init__(self, status: UIStatus, target: int | None):
    super().__init__()
    self.photo = gui_app.texture(str(ASSETS / 'road.png'))
    self.speed = 27
    self.status = status
    self.target = target
    self.set_rect(Rect(PAD, 142, 1040, 520))

  def _update_state(self):
    # Training values come from the exercise, never from live carState.
    self.is_cruise_available = self.target is not None

  def _draw_set_speed(self, rect):
    text = str(self.target)
    display = SpeedDisplay(True, text, text, self.status != UIStatus.ENGAGED, False)
    self._draw_preap_max(rect, display)

  def _draw_current_speed(self, rect):
    HudRenderer._draw_current_speed(self, rect)

  def _render(self, rect):
    w, h = gui_app.width, gui_app.height
    b = UI_BORDER_SIZE
    content = Rect(b, b, w - 2*b, h - 2*b)
    rl.rl_push_matrix()
    rl.rl_translatef(rect.x, rect.y, 0)
    rl.rl_scalef(rect.width / w, rect.height / h, 1)
    rl.draw_texture_ex(self.photo, rl.Vector2(0, 0), 0, w / self.photo.width, WHITE)
    # Only draw the speedometer and MAX, not overlays that require live carState.
    HudRenderer._render(self, content)
    rl.draw_rectangle_lines_ex(Rect(0, 0, w, h), b, rl.BLACK)
    rl.draw_rectangle_rounded_lines_ex(content, 0.12, 10, b, BORDER_COLORS[self.status])
    rl.rl_pop_matrix()


class PullGesture(Widget):
  """Time both pull edges, not the interval between releases."""
  def setup_pull(self, want_hold: bool, on_success: Action):
    self.want_hold = want_hold
    self.on_success = on_success
    self.first = self.second = None
    self.keyboard = False
    self.done = False
    self.hint = 'Tap, then hold' if want_hold else 'Tap twice quickly'
    self.set_enabled(lambda: not self.done)

  def press(self, now):
    if self.first is None or now - self.first >= PEDAL_DOUBLE_PULL_MAX_MS / 1000:
      self.first = now
      self.second = None
    else:
      self.second = now

  def release(self, now):
    if self.second is None:
      return
    held = now - self.second >= PEDAL_HOLD_MS / 1000
    self.first = self.second = None
    if held == self.want_hold:
      self.done = True
      self.on_success()
    else:
      self.hint = 'Hold the second pull longer.' if self.want_hold else 'Release the second pull sooner.'

  def feedback(self):
    if self.second is not None:
      if time.monotonic() - self.second >= PEDAL_HOLD_MS / 1000:
        return 'Release now.' if self.want_hold else 'Too long. Release and retry.'
      return 'Keep holding...' if self.want_hold else 'Release now.'
    if self.first is not None:
      if time.monotonic() - self.first >= PEDAL_DOUBLE_PULL_MAX_MS / 1000:
        return 'Try again, a little faster.'
      return 'Pull and hold!' if self.want_hold else 'Pull again!'
    return self.hint

  def key_press(self):
    self.keyboard = True
    self.press(time.monotonic())

  def _handle_mouse_event(self, mouse_event):
    if mouse_event.left_pressed:
      self.press(mouse_event.t)
    elif self.is_pressed and mouse_event.left_released and rl.check_collision_point_rec(rl.Vector2(mouse_event.pos.x, mouse_event.pos.y), self.rect):
      self.release(mouse_event.t)
    elif self._press_started[0] is None or mouse_event.left_released:
      self.first = self.second = None

  def _render(self, _):
    rect = self.rect
    super()._render(rect)
    if self.want_hold and self.second is not None:
      progress = min(1, (time.monotonic() - self.second) / (PEDAL_HOLD_MS / 1000))
      rl.draw_rectangle(int(rect.x) + 24, int(rect.y + rect.height) - 13, int((rect.width - 48)*progress), 8, GREEN)


class PullButton(PullGesture, Button):
  def __init__(self, want_hold: bool, on_success: Action):
    super().__init__('Pull', font_size=44, border_radius=28)
    self.setup_pull(want_hold, on_success)


class Screen(Widget):
  background = BG
  focus_roundness = 0.4
  focus_gap = 7
  focus_width = 5

  def __init__(self):
    super().__init__()
    self.lines = []
    self.pictures = []
    self.rules = []
    self.targets: list[tuple[Widget, Action]] = []
    self.focus: Widget | None = None
    self.hold: HoldGesture | None = None
    self.practice: Practice | None = None
    self.pull: PullGesture | None = None
    self.gear_keys = {}
    self.await_press = False
    self.suspended = False

  def hide_event(self):
    if self.practice is not None:
      self.practice.suspend()
    super().hide_event()

  def watch(self, practice: Practice, feedback: Callable[[], str]):
    self.practice = practice
    self.rules.append(690)
    self.label('Practice in Park  /  NAP off', PAD, 750, 600, 39, MUTED, BOLD)
    self.label(lambda: practice.hint or feedback(), 750, 750, 1302, 41, BLUE, BOLD)

  def exit_button(self, cancel):
    self.button('Exit setup', cancel, 1732, 28, 320, 84, size=36)

  def prompt(self, section, title, body, hint, back, action=None, label='', enabled=True, left='Back', back_enabled=True):
    self.heading(section, title)
    self.paragraph(body, PAD, 282, WIDTH, 48, WHITE)
    self.label(hint, PAD, 637, WIDTH, 43, AMBER, BOLD)
    self.button(left, back, PAD, 890, 585, enabled=back_enabled)
    if action is not None:
      self.button(label, action, 1232, 890, 820, primary=True, enabled=enabled)

  def shifter(self, shift):
    self.label('SIMULATOR', 1380, 49, 264, 31, MUTED, BOLD, TextAlignment.RIGHT)
    for i, (name, gear) in enumerate(GEARS):
      self.gear_keys[gear] = self.button(name, partial(shift, gear), 1668 + 98*i, 28, 90, 84, size=38)

  def highlight_gear(self, selected):
    for gear, button in self.gear_keys.items():
      button.set_button_style(ButtonStyle.PRIMARY if selected == gear else ButtonStyle.NORMAL)

  def suspend(self):
    self.suspended = True
    self.focus = None
    # A release or an unfinished gesture must not operate the resumed page.
    self.await_press = True
    for control, _ in self.targets:
      control.set_touch_valid_callback(lambda: not self.await_press)
    if self.hold:
      self.hold.keyboard_start = self.hold._press_started[0] = None
    if self.pull:
      self.pull.keyboard = False
      self.pull.first = self.pull.second = None
    for child in self._children:
      if isinstance(child, Notice):
        child.scroll.set_offset(child.scroll.offset)

  def label(self, text, x, y, w, size=44, color=MUTED, weight=FontWeight.NORMAL, align=TextAlignment.LEFT):
    self.lines.append((Rect(x, y, w, round(size * 1.32)), text, size, color, weight, align))

  def paragraph(self, text, x, y, width, size=45, color=MUTED):
    for line in wrap_text(gui_app.font(), text, size, width):
      self.label(line, x, y, width, size, color)
      y += round(size * 1.42)
    return y

  def heading(self, section, title='', count=''):
    self.label(section.upper(), PAD, 54, 1010, 35, BLUE, BOLD)
    if count:
      self.label(count, 1140, 49, 210, 32, MUTED, BOLD, TextAlignment.RIGHT)
    if title:
      self.label(title, PAD, 127, WIDTH, 70, WHITE, BOLD)

  def picture(self, asset, x, y, width, height):
    tex = gui_app.texture(asset)
    scale = min(width / tex.width, height / tex.height)
    pos = rl.Vector2(x + (width - tex.width * scale) / 2, y + (height - tex.height * scale) / 2)
    self.pictures.append((tex, pos, scale))

  def target(self, control, rect, action):
    control.set_rect(rect)
    self.targets.append((self._child(control), action))
    return control

  def button(self, title, action, x, y, width, height=126, primary=False, size=43, enabled=True):
    style = ButtonStyle.PRIMARY if primary else ButtonStyle.NORMAL
    b = Button(title, action, size, button_style=style, border_radius=28)
    b.set_enabled(enabled)
    return self.target(b, Rect(x, y, width, height), action)

  def toggle(self, title, checked, callback, y, detail=''):
    self.label(title, PAD, y, 1690, 44, WHITE, BOLD)
    if detail:
      self.label(detail, PAD, y + 68, 1690, 38)
    control = Toggle(checked, callback)

    def invert():
      control.set_state(not control.get_state())
      callback(control.get_state())

    self.target(control, Rect(1892, y + (16 if detail else -10), 160, 80), invert)
    self.rules.append(y + (149 if detail else 99))

  def footer(self, back, forward, title='Continue', enabled=True, left='Back'):
    self.button(left, back, PAD, 890, 480)
    self.button(title, forward, 1282, 890, 770, primary=True, enabled=enabled)

  def inputs(self, choices, caption='Simulated inputs'):
    self.rules.append(690)
    self.label(caption, PAD, 752, 670, 37)
    width = (1240 - (len(choices) - 1) * 24) // len(choices)
    for i, (name, action, enabled) in enumerate(choices):
      self.button(name, action, 812 + i * (width + 24), 728, width, 108, size=39, enabled=enabled)

  def pull_input(self, want_hold, on_success, result):
    self.rules.append(690)
    pull = PullButton(want_hold, on_success)
    self.pull = pull
    self.label(lambda: result if pull.done else pull.feedback(), PAD, 750, 1040, 42, BLUE, BOLD)
    self.target(pull, Rect(1220, 728, 832, 108), pull.key_press)
    return pull

  def _keyboard(self):
    if any(e.left_pressed for e in gui_app.mouse_events):
      self.await_press = False
      self.focus = None
    if rl.is_key_pressed(rl.KEY_TAB):
      active = [w for w, _ in self.targets if w.enabled]
      direction = -1 if rl.is_key_down(rl.KEY_LEFT_SHIFT) else 1
      index = active.index(self.focus) if self.focus in active else (-1 if direction > 0 else 0)
      self.focus = active[(index + direction) % len(active)]
    if self.pull and self.pull.keyboard:
      if self.focus is not self.pull:
        self.pull.keyboard = False
        self.pull.first = self.pull.second = None
      elif not (rl.is_key_down(rl.KEY_SPACE) or rl.is_key_down(rl.KEY_ENTER)):
        self.pull.keyboard = False
        self.pull.release(time.monotonic())
    if self.hold:
      if self.focus is not self.hold or not (rl.is_key_down(rl.KEY_SPACE) or rl.is_key_down(rl.KEY_ENTER)):
        self.hold.keyboard_start = None
      elif rl.is_key_pressed(rl.KEY_ENTER) or rl.is_key_pressed(rl.KEY_SPACE):
        self.hold.keyboard_start = time.monotonic()
    if self.focus and self.focus.enabled and (rl.is_key_pressed(rl.KEY_ENTER) or rl.is_key_pressed(rl.KEY_SPACE)):
      for control, action in self.targets:
        if control is self.focus and control is not self.hold:
          action()
          break

  def _render(self, rect):
    rl.clear_background(self.background)
    self._keyboard()
    for y in self.rules:
      rl.draw_rectangle(PAD, y, WIDTH, 2, LINE)
    for tex, pos, scale in self.pictures:
      rl.draw_texture_ex(tex, pos, 0, scale, WHITE)
    for box, text, size, color, weight, align in self.lines:
      gui_label(box, text() if callable(text) else text, size, color, weight, align)
    for widget in self._children:
      if self.suspended:
        break
      widget.render()
      if widget is self.focus and widget.enabled:
        r = widget.rect
        gap = self.focus_gap
        rl.draw_rectangle_rounded_lines_ex(Rect(r.x - gap, r.y - gap, r.width + 2*gap, r.height + 2*gap), self.focus_roundness, 12, self.focus_width, BLUE)
