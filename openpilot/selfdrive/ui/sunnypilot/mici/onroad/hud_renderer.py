"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad.hud_renderer import FONT_SIZES, HudRenderer, _draw_text
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.sunnypilot.onroad.preap_speed import is_pedal_preap, read_preap_speed
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr

PREAP_GREY = rl.Color(166, 166, 166, 255)


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicators()
    self._sp_engaged: bool = False

  def _update_state(self) -> None:
    super()._update_state()
    self.blind_spot_indicators.update()

    sp_engaged = ui_state.engaged
    if sp_engaged != self._sp_engaged:
      self._chestnut_fade_time = rl.get_time() if sp_engaged else 0
    self._sp_engaged = sp_engaged

  def _should_draw_set_speed(self) -> bool:
    return super()._should_draw_set_speed() or is_pedal_preap(ui_state.CP)

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    display = read_preap_speed(ui_state)
    if not display.applies:
      super()._draw_set_speed(rect)
      return

    _, personality_alpha = self._set_speed_visibility()
    if not self._can_draw_top_icons:
      self._set_speed_alpha = 0.0
      return
    if personality_alpha > 1e-2:
      self._draw_personality(rect, personality_alpha)
      return

    # The pedal MAX stays visible after the normal set-speed timeout.
    self._set_speed_alpha = 1.0
    color = PREAP_GREY if display.grey else None
    x = rect.x
    y = rect.y
    _draw_text(self._font_display, display.prominent, rl.Vector2(x + 17, y - 4), FONT_SIZES.set_speed, self._set_speed_alpha, rect, color)
    _draw_text(self._font_semi_bold, display.caption(tr("MAX")), rl.Vector2(x + 25, y + FONT_SIZES.set_speed - 3),
               FONT_SIZES.max_speed, self._set_speed_alpha, rect, PREAP_GREY if display.dynamic else color)

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self.blind_spot_indicators.render(rect)
