"""In-memory controller demonstration. Inputs and results stay on the parked settings page."""
import math

from openpilot.sunnypilot.system.controllers.preview.lane import DIRECTIONS, LaneFrame, LanePreview
from openpilot.sunnypilot.system.controllers.preview.longitudinal import MPH_TO_KPH, LongitudinalState, apply_button


class DrivingPreview:
  def __init__(self, metric: bool):
    self.cruise = LongitudinalState(80. if metric else 50 * MPH_TO_KPH, metric=metric)
    self.lane = LanePreview()
    self._last_time = -math.inf
    self.blocked = False
    self.message = "Press L or R to signal after 2 s"

  @property
  def signal(self):
    return self.lane.signal

  @property
  def speed(self):
    return f"{self.cruise.speed_kph:.0f} km/h" if self.cruise.metric else f"{self.cruise.speed_kph / MPH_TO_KPH:.0f} mph"

  def update(self, now: float, connected: bool, button: str = "", control: str = ""):
    if not math.isfinite(now) or now <= self._last_time:
      return
    self._last_time = now
    if connected and control == "nudgeless":
      self.lane = LanePreview(nudgeless=not self.lane.nudgeless)
    if connected and control == "blindspot":
      self.blocked = not self.blocked
    if connected and button:
      self.cruise = apply_button(self.cruise, button)

    torque = 0.
    if control == "nudge" and self.signal:
      torque = 2. if self.signal == "left" else -2.
    frame = LaneFrame(now, self.cruise.speed_kph / 3.6, driver_torque=torque, blindspot=self.blocked, connected=connected)
    result = self.lane.step(frame, control if control in DIRECTIONS else button)
    if not connected:
      self.message = "Controller disconnected"
    elif self.signal and self.lane.nudgeless:
      seconds = math.ceil(self.lane.remaining(now) * 10) / 10
      self.message = f"Signaling {self.signal} • Change in {seconds:.1f} s"
    elif self.signal:
      self.message = f"Signaling {self.signal} • Nudge the wheel"
    elif self.lane.pending:
      seconds = math.ceil(self.lane.remaining(now) * 10) / 10
      self.message = f"{self.lane.pending.title()} signal in {seconds:.1f} s"
    elif result != "idle":
      self.message = result.capitalize()
    elif control or self.message == "Controller disconnected":
      self.message = "Press L or R to signal after 2 s"
