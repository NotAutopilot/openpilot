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
  """Indicator denotes an overriding physical stalk or hazards input."""
  now: float
  speed_mps: float
  indicator: str | None = None
  driver_torque: float = 0.
  blindspot: bool | None = None
  connected: bool = True
  active: bool = True


class LanePreview:
  """Simulate a turn signal followed by a nudge, or by the configured lane change timer."""

  def __init__(self, delay: float = 0.):
    self.delay = delay  # 0 waits for a nudge
    self.signal: str | None = None
    self._started = 0.
    self._last_time = -math.inf
    self._released = False

  def _clear(self, reason: str) -> str:
    self.signal = None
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
    if button == "B" or (self.signal and request and request != self.signal):
      return self._clear("cancelled")
    direction = self.signal or request
    if not direction:
      return "idle"
    if frame.indicator is not None:
      return self._clear("blocked: indicator")
    if not math.isfinite(frame.speed_mps) or not math.isfinite(frame.driver_torque):
      return self._clear("blocked: invalid data")

    nudge = abs(frame.driver_torque) > TORQUE_THRESHOLD
    if self.signal is None:
      self.signal, self._started, self._released = direction, frame.now, not nudge
      return f"signaling {direction}"
    if frame.speed_mps < MIN_SPEED_MPS:
      return f"signaling {direction}"  # turn signal only
    if frame.now >= self._started + ARM_SECONDS:
      return self._clear("expired")
    if nudge and (frame.driver_torque > 0) != (direction == "left"):
      self._released = False
      return f"signaling {direction}"
    if frame.blindspot is not False:
      self._released &= not nudge
      return f"waiting {direction}"
    if nudge and self._released:
      return self._clear(f"confirmed {direction}")
    self._released |= not nudge
    if self.delay and frame.now >= self._started + self.delay:
      return self._clear(f"simulated change {direction}")
    return f"signaling {direction}"

  def remaining(self, now: float) -> float:
    return max(0., self._started + self.delay - now) if self.signal and self.delay else 0.
