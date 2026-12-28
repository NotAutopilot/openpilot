"""Offline lane request replay. No vehicle interfaces or command output."""
import math
from dataclasses import dataclass

# Mirror Pre-AP DesireHelper's arm window and minimum speed. Replay uses
# driver torque samples after debouncing, as in Pre-AP carState.
DELAY_SECONDS = 2.0
ARM_SECONDS = 7.0
SIGNAL_SECONDS = 2.0
MIN_SPEED_MPS = 20 * 0.44704
TORQUE_THRESHOLD = 1.0
DIRECTIONS = {"L": "left", "R": "right"}


@dataclass(frozen=True)
class LaneFrame:
  """Indicator denotes an overriding physical stalk or hazards input."""
  now: float
  speed_mps: float
  indicator: str | None = None
  driver_torque: float = 0.
  blindspot: bool | None = None
  connected: bool = True
  active: bool = True


class LanePreview:
  """Simulate a delayed turn signal followed by a nudge or a timed confirmation."""

  def __init__(self, nudgeless: bool = False):
    self.nudgeless = nudgeless
    self._confirm_at = 0.
    self.pending: str | None = None
    self.signal: str | None = None
    self._activate_at = 0.
    self._last_time = -math.inf
    self._released = False

  def _clear(self, reason: str) -> str:
    self.pending = self.signal = None
    self._released = False
    return reason

  def step(self, frame: LaneFrame, button: str | None = None) -> str:
    """Process a replay frame and optional button press edge."""
    if not math.isfinite(frame.now) or frame.now <= self._last_time:
      return self._clear("blocked: stale frame")
    self._last_time = frame.now
    if not frame.connected or not frame.active:
      return self._clear("blocked: disconnected" if not frame.connected else "blocked: inactive")
    request = DIRECTIONS.get(button)
    if button == "B" or (self.pending and request):
      return self._clear("cancelled")
    direction = self.pending or request
    if not direction:
      return "idle"
    if frame.indicator is not None:
      return self._clear("blocked: indicator")
    if not math.isfinite(frame.speed_mps) or frame.speed_mps < MIN_SPEED_MPS:
      return self._clear("blocked: speed")
    if frame.blindspot is not False:
      return self._clear("blocked: blind spot" if frame.blindspot else "blocked: clearance unknown")
    if not math.isfinite(frame.driver_torque):
      return self._clear("blocked: invalid torque")

    nudge = abs(frame.driver_torque) > TORQUE_THRESHOLD
    if self.pending is None:
      if nudge:
        return "blocked: steering already applied"
      self.pending = direction
      self._activate_at = frame.now + DELAY_SECONDS
    if frame.now < self._activate_at:
      return f"pending {direction}"
    if frame.now >= self._activate_at + ARM_SECONDS:
      return self._clear("expired")
    if nudge and (frame.driver_torque > 0) != (direction == "left"):
      return self._clear("blocked: countersteer")
    if self.signal is None:
      self._confirm_at = frame.now + SIGNAL_SECONDS
    self.signal = direction
    if self.nudgeless:
      if frame.now >= self._confirm_at:
        return self._clear(f"simulated change {direction}")
      return f"signaling {direction}"
    if not nudge:
      self._released = True
    elif self._released:
      return self._clear(f"confirmed {direction}")
    return f"signaling {direction}"

  def remaining(self, now: float) -> float:
    deadline = self._confirm_at if self.signal and self.nudgeless else self._activate_at
    return max(0., deadline - now) if self.pending else 0.
