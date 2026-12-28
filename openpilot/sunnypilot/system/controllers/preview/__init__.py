"""In-memory controller demonstration. Inputs and results stay on the parked settings page."""
import math

from openpilot.sunnypilot.system.controllers.preview.lane import LaneFrame, LanePreview
from openpilot.sunnypilot.system.controllers.preview.longitudinal import MPH_TO_KPH, LongitudinalState, apply_button


class DrivingPreview:
  def __init__(self, metric: bool):
    self.cruise = LongitudinalState(80. if metric else 50 * MPH_TO_KPH, metric=metric)
    self.lane = LanePreview()
    self._last_time = -math.inf
    self.signal = None
    self.blocked = False
    self.message = "Select a signal, then press L or R"

  @property
  def speed(self):
    return f"{self.cruise.speed_kph:.0f} km/h" if self.cruise.metric else f"{self.cruise.speed_kph / MPH_TO_KPH:.0f} mph"

  def update(self, now: float, connected: bool, button: str = "", control: str = ""):
    if not math.isfinite(now) or now <= self._last_time:
      return
    self._last_time = now
    if not connected:
      self.signal = None
    elif control in ("left", "right"):
      self.signal = None if self.signal == control else control
    elif control == "blindspot":
      self.blocked = not self.blocked
    if connected and button:
      self.cruise = apply_button(self.cruise, button)

    torque = 0.
    if control == "nudge" and self.signal:
      torque = 2. if self.signal == "left" else -2.
    frame = LaneFrame(now, self.cruise.speed_kph / 3.6, self.signal, torque, self.blocked, connected)
    result = self.lane.step(frame, button)
    if not connected:
      self.message = "Controller disconnected"
    elif result != "idle":
      self.message = result.capitalize()
    elif control or self.message == "Controller disconnected":
      self.message = f"Press {'L' if self.signal == 'left' else 'R'} to request" if self.signal else "Select a signal, then press L or R"
