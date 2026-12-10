"""Enable NAP training for the comma 4, using the same screens as the comma 3 guide."""

from collections.abc import Callable

import raylib_nb as rl

from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.nav_widget import NavWidget
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigPillButton, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.qr import QR
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.nap_training import StalkDiagram
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.nap_training_content import SCREENS, TrainingScreen, url_lines


class NapTrainingStep(NavScroller):
  def __init__(self, screen: TrainingScreen, on_next: Callable[[], None], on_decline: Callable[[], None] | None = None):
    super().__init__()
    widgets = [GreyBigButton(tr(screen.title), tr("scroll to continue"))]
    for line in screen.body:
      widgets.append(GreyBigButton("", tr(line)))
    if screen.url and not screen.diagram:
      for line in url_lines(screen.url, max_chars=36):
        widgets.append(GreyBigButton("", line))
    if screen.diagram:
      widgets.append(StalkDiagram())
    if screen.qr and screen.url:
      widgets.append(QR(screen.url, width=280))
    if screen.decline and on_decline is not None:
      decline = BigPillButton(tr(screen.decline))
      decline.set_click_callback(on_decline)
      widgets.append(decline)
    label = tr(screen.accept) if screen.accept else tr("next")
    button = BigPillButton(label, green=screen.accept is not None)
    button.set_click_callback(on_next)
    widgets.append(button)
    self._scroller.add_widgets(widgets)

  def _render(self, _):
    rl.draw_rectangle_rec(self._rect, rl.BLACK)
    super()._render(_)


class NapTrainingMici(NavWidget):
  """Pushes each screen. completed_callback runs only from the research accept."""

  def __init__(self, completed_callback: Callable[[], None], declined_callback: Callable[[], None]):
    super().__init__()
    self._steps: list[NapTrainingStep] = []

    def push_step(index: int) -> Callable[[], None]:
      def go() -> None:
        gui_app.push_widget(self._steps[index])
      return go

    for index, screen in enumerate(SCREENS):
      if index + 1 < len(SCREENS):
        on_next = push_step(index + 1)
      else:
        on_next = completed_callback
      self._steps.append(NapTrainingStep(screen, on_next, declined_callback if screen.decline else None))
    self._child(self._steps[0])

  def _render(self, _):
    self._steps[0].render(self._rect)
