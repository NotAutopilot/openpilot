"""Offline projection of one button press against an initialized PreAP pedal target."""
from dataclasses import dataclass, replace

# Keep the offline runner independent of the native MPC library and vehicle processes.
# The integration test checks these values against engagement.py and long_mpc.py.
MAX_SPEED_KPH = 145.0
MPH_TO_KPH = 1.609344
PERSONALITIES = ("aggressive", "standard", "relaxed")
FOLLOW_SECONDS = (1.25, 1.45, 1.45)


@dataclass(frozen=True)
class LongitudinalState:
  speed_kph: float
  personality: int = 1
  metric: bool = False

  def __post_init__(self):
    if isinstance(self.speed_kph, bool) or not isinstance(self.speed_kph, int | float) or not 0 <= self.speed_kph <= MAX_SPEED_KPH:
      raise ValueError("Expected a set speed between 0 and 145 km/h")
    if type(self.personality) is not int or self.personality not in range(len(PERSONALITIES)):
      raise ValueError("Unknown longitudinal personality")
    if type(self.metric) is not bool:
      raise ValueError("Expected a boolean metric flag")

  @property
  def personality_name(self) -> str:
    return PERSONALITIES[self.personality]

  @property
  def gap_seconds(self) -> float:
    return FOLLOW_SECONDS[self.personality]


def apply_button(state: LongitudinalState, button: str) -> LongitudinalState:
  """Consume a single validated edge. No vehicle signals or persistent settings are changed."""
  if button in ("UP", "DOWN"):
    unit = 1.0 if state.metric else MPH_TO_KPH
    speed = state.speed_kph + (unit if button == "UP" else -unit)
    return replace(state, speed_kph=max(0.0, min(speed, MAX_SPEED_KPH)))

  # PreAP derives the gap from personality. Only the cycle button wraps.
  if button == "LEFT":
    return replace(state, personality=max(0, state.personality - 1))
  if button == "RIGHT":
    return replace(state, personality=min(len(PERSONALITIES) - 1, state.personality + 1))
  if button == "A":
    return replace(state, personality=(state.personality - 1) % len(PERSONALITIES))
  return state
