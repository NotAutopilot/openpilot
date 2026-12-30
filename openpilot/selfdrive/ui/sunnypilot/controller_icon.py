"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget

ASPECT = 0.6  # height / width
COLORS = {"connected": rl.Color(255, 255, 255, 255), "waiting": rl.Color(90, 90, 90, 255)}


def draw_controller_icon(x: float, y: float, width: float) -> None:
  """A small gamepad. Solid when connected, dim when paired but not connected, otherwise nothing."""
  color = COLORS.get(ui_state.controller_state)
  if color is None:
    return
  height = width * ASPECT
  rl.draw_rectangle_rounded(rl.Rectangle(x, y, width, height), 0.8, 12, color)
  # D-pad and buttons are cut out of the body.
  cy, pad, bar = y + height / 2, width * 0.28, width * 0.09
  cx = x + width * 0.28
  rl.draw_rectangle_rec(rl.Rectangle(cx - pad / 2, cy - bar / 2, pad, bar), rl.BLACK)
  rl.draw_rectangle_rec(rl.Rectangle(cx - bar / 2, cy - pad / 2, bar, pad), rl.BLACK)
  cx, step = x + width * 0.72, width * 0.105
  for dx, dy in ((0, -step), (0, step), (-step, 0), (step, 0)):
    rl.draw_circle_v(rl.Vector2(cx + dx, cy + dy), width * 0.055, rl.BLACK)


class ControllerIcon(Widget):
  def __init__(self, width: int):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, width, round(width * ASPECT)))

  def _render(self, rect):
    draw_controller_icon(rect.x, rect.y, rect.width)
