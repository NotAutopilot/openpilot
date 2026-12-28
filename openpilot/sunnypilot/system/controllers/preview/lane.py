"""Offline lane request replay. No vehicle interfaces or command output."""
import math
from dataclasses import dataclass

# Mirror Pre-AP DesireHelper's arm window and minimum speed. Replay uses
# driver torque samples after debouncing, as in Pre-AP carState.
ARM_SECONDS = 7.0
MIN_SPEED_MPS = 20 * 0.44704
TORQUE_THRESHOLD = 1.0
DIRECTIONS = {"L": "left", "R": "right"}


@dataclass(frozen=True)
class LaneFrame:
  """Indicator is the physical signal direction. Blindspot refers to that side."""
  now: float
  speed_mps: float
  indicator: str | None = None
  driver_torque: float = 0.
  blindspot: bool | None = None
  connected: bool = True
  active: bool = True


class LanePreview:
  """Allow one simulated request per signal, followed by a fresh driver nudge."""

  def __init__(self):
    self.pending: str | None = None
    self._deadline = 0.
    self._last_time = -math.inf
    self._spent = False

  def _clear(self, reason: str) -> str:
    self.pending = None
    return reason

  def step(self, frame: LaneFrame, button: str | None = None) -> str:
    """Process a replay frame and optional button press edge."""
    if not math.isfinite(frame.now) or frame.now <= self._last_time:
      return self._clear("blocked: stale frame")
    self._last_time = frame.now
    if not frame.connected or not frame.active:
      self._spent = True
      return self._clear("blocked: disconnected" if not frame.connected else "blocked: inactive")
    if frame.indicator is None:
      self._spent = False
    if button == "B":
      return self._clear("cancelled")
    if self.pending and frame.now >= self._deadline:
      return self._clear("expired")

    request = DIRECTIONS.get(button)
    if self.pending and request and request != self.pending:
      return self._clear("cancelled")
    direction = self.pending or request
    if direction is None:
      return "idle"
    if not self.pending and self._spent:
      return "blocked: reset indicator"
    self._spent = frame.indicator is not None
    if frame.indicator != direction:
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
      self._deadline = frame.now + ARM_SECONDS
    elif nudge:
      if (frame.driver_torque > 0) != (direction == "left"):
        return self._clear("blocked: countersteer")
      return self._clear(f"confirmed {direction}")
    return f"pending {direction}"
