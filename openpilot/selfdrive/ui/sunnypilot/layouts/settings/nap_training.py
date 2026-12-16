"""Enable NAP training, drawn in the same full-screen style as the openpilot training guide."""

from collections.abc import Callable

import raylib_nb as rl

from openpilot.common.qrcode import make_texture
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ui.layouts.training_guide import (
  BODY_GAP,
  BODY_LINE,
  BODY_SIZE,
  INTRO_LINE,
  INTRO_SIZE,
  BLUE,
  MARGIN,
  NAVY,
  NEXT_RECT,
  PEDAL_RECT,
  PHOTO_X,
  RED,
  TEAL,
  TITLE_LINE,
  TITLE_SIZE,
  BackButton,
  GuideButton,
  NextButton,
  PhotoStep,
  SectionStep,
  Span,
  Step,
  TextureLoader,
  draw_paragraphs,
)
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.nap_training_content import (
  SCREENS,
  TrainingScreen,
  url_lines,
)

DECLINE_RECT = rl.Rectangle(112, 820, 900, 150)
ACCEPT_RECT = rl.Rectangle(1048, 820, 1000, 150)
_DECLINE_COLOR = rl.Color(120, 32, 32, 255)
_STALK_IMAGES = (
  ("training/nap_stalk_pull.png", "Pull toward you"),
  ("training/nap_stalk_push.png", "Push away to cancel"),
)
_COLORS = {
  "brake": BLUE,
  "stalk": TEAL,
  "pedal": NAVY,
  "safety": NAVY,
  "research": RED,
}


def draw_stalk(rect: rl.Rectangle) -> None:
  """Pull-toward-you and push-away pictures of the Model S cruise stalk."""
  frames = [(gui_app.texture(path), caption) for path, caption in _STALK_IMAGES]
  total = sum(tex.height for tex, _caption in frames) or 1
  y = rect.y
  for tex, caption in frames:
    row_h = rect.height * tex.height / total
    _draw_stalk_row(tex, caption, rl.Rectangle(rect.x, y, rect.width, row_h))
    y += row_h


def _draw_stalk_row(tex: rl.Texture, caption: str, rect: rl.Rectangle) -> None:
  caption_h = 44
  avail_h = max(rect.height - caption_h, 1)
  scale = min(rect.width / tex.width, avail_h / tex.height)
  width = tex.width * scale
  height = tex.height * scale
  rl.draw_texture_ex(
    tex,
    rl.Vector2(rect.x + (rect.width - width) / 2, rect.y + (avail_h - height) / 2),
    0.0,
    scale,
    rl.WHITE,
  )
  font = gui_app.font(FontWeight.BOLD)
  label = tr(caption)
  label_size = 32
  label_width = measure_text_cached(font, label, label_size).x
  rl.draw_text_ex(
    font,
    label,
    rl.Vector2(rect.x + (rect.width - label_width) / 2, rect.y + avail_h + 4),
    label_size,
    0,
    rl.WHITE,
  )


class StalkDiagram(Widget):
  """Stalk pictures for the small-screen training scroller."""

  def __init__(self):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, 600, 720))

  def set_parent_rect(self, parent_rect: rl.Rectangle) -> None:
    super().set_parent_rect(parent_rect)
    self._rect.width = parent_rect.width
    self._rect.height = 720

  def _render(self, rect: rl.Rectangle):
    draw_stalk(rect)


class _TextStep(Step):
  def __init__(self, screen: TrainingScreen, on_next: Callable[[], None], on_decline: Callable[[], None] | None = None):
    colors = _COLORS[screen.key]
    super().__init__(colors[0])
    self._screen = screen
    self._title = screen.title
    self._body = screen.body
    self._qr: rl.Texture | None = None
    if screen.accept:
      if screen.decline and on_decline is not None:
        self.add_control(GuideButton(screen.decline, on_decline, _DECLINE_COLOR, rl.WHITE), DECLINE_RECT)
      self.add_control(GuideButton(screen.accept, on_next, rl.WHITE), ACCEPT_RECT)
    else:
      self.add_control(NextButton(colors[1], on_next), NEXT_RECT)

  def _draw(self, rect: rl.Rectangle):
    if self._screen.diagram:
      text_right = 1000
    elif self._screen.qr:
      text_right = PHOTO_X
    elif self._screen.accept:
      text_right = ACCEPT_RECT.x + ACCEPT_RECT.width
    else:
      text_right = NEXT_RECT.x
    title_width = text_right - MARGIN * 2
    y = draw_paragraphs((Span(self._title, bold=True),), rect.x + MARGIN, rect.y + 120, title_width, TITLE_SIZE, TITLE_LINE)
    y = draw_paragraphs(self._body, rect.x + MARGIN, y + 48, title_width, INTRO_SIZE, INTRO_LINE, BODY_GAP)
    if self._screen.url and not self._screen.qr and not self._screen.diagram:
      draw_paragraphs(url_lines(self._screen.url, max_chars=36), rect.x + MARGIN, y + 24, title_width, BODY_SIZE, BODY_LINE)
    if self._screen.diagram:
      draw_stalk(rl.Rectangle(rect.x + 1040, rect.y + 48, NEXT_RECT.x - 1040 - 28, rect.height - 96))
    elif self._screen.qr and self._screen.url:
      figure = rl.Rectangle(rect.x + PHOTO_X, rect.y + 80, NEXT_RECT.x - PHOTO_X - 24, rect.height - 220)
      self._draw_qr(figure)


  def _draw_qr(self, rect: rl.Rectangle) -> None:
    if self._qr is None:
      self._qr = make_texture(self._screen.url or "")
    side = min(rect.width, 460)
    plate = rl.Rectangle(rect.x, rect.y + 24, side, side)
    rl.draw_rectangle_rounded(plate, 0.06, 8, rl.WHITE)
    pad = 28
    scale = (side - pad * 2) / self._qr.height
    rl.draw_texture_ex(self._qr, rl.Vector2(plate.x + pad, plate.y + pad), 0.0, scale, rl.WHITE)
    font = gui_app.font(FontWeight.BOLD)
    rl.draw_text_ex(font, tr("notautopilot.com/safety"), rl.Vector2(plate.x, plate.y + side + 18), 32, 0, rl.WHITE)


class NapTrainingGuide(Widget):
  """Full-screen training. Calls completed_callback only after the research accept."""

  def __init__(self, completed_callback: Callable[[], None], declined_callback: Callable[[], None]):
    super().__init__()
    self._completed_callback = completed_callback
    self._declined_callback = declined_callback
    self._step = 0
    self._steps = self._build_steps()
    for step in self._steps:
      self._child(step)
    self._back_button = self._child(BackButton(self._back))

  def _build_steps(self) -> list[Step]:
    steps: list[Step] = []
    loader = TextureLoader()
    info_number = 1
    for screen in SCREENS:
      advance = self._accept if screen is SCREENS[-1] else self._advance
      if screen.photo:
        steps.append(PhotoStep(
          "disengage", screen.title, screen.body, "Tap the brake pedal to continue",
          screen.photo, _COLORS[screen.key], loader, PEDAL_RECT, advance,
        ))
      elif screen.accept or screen.diagram:
        steps.append(_TextStep(screen, advance, self._decline if screen.decline else None))
      else:
        steps.append(SectionStep(info_number, screen.title, screen.body, _COLORS[screen.key], self._advance, BODY_GAP))
        info_number += 1
    loader.queue([path for step in steps for path in step.textures()])
    self._loader = loader
    return steps

  def _advance(self) -> None:
    if self._step < len(self._steps) - 1:
      self._step += 1

  def _accept(self) -> None:
    gui_app.pop_widget()
    self._completed_callback()

  def _decline(self) -> None:
    gui_app.pop_widget()
    self._declined_callback()

  def _back(self) -> None:
    if self._step == 0:
      gui_app.pop_widget()
      return
    self._step -= 1

  def _render(self, rect: rl.Rectangle):
    self._steps[self._step].render(rect)
    if self._step < len(self._steps) - 1:
      height = 20
      width = int((self._step / (len(self._steps) - 1)) * rect.width)
      rl.draw_rectangle(int(rect.x), int(rect.y + rect.height - height), width, height, rl.Color(70, 91, 234, 255))
    self._back_button.render(rl.Rectangle(rect.x, rect.y + 980, 220, 80))
    return -1
