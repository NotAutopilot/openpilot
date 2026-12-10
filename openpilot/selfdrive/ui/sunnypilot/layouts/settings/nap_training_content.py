"""Copy for the Enable NAP training. The device draws these screens in order."""

from dataclasses import dataclass


TESLA_STALK_URL = "https://www.tesla.com/ownersmanual/2012_2020_models/en_us/GUID-69AEB326-9831-424E-96AD-4021EABCB699.html"
SAFETY_URL = "https://notautopilot.com/safety"


@dataclass(frozen=True)
class TrainingScreen:
  key: str
  title: str
  body: tuple[str, ...]
  accept: str | None = None
  decline: str | None = None
  url: str | None = None
  diagram: bool = False
  photo: str | None = None
  qr: bool = False


SCREENS: tuple[TrainingScreen, ...] = (
  TrainingScreen(
    "brake",
    "Press the brake to stop",
    (
      "Pre-AP cannot brake.",
      "Press the brake to stop.",
    ),
    photo="pedal",
  ),
  TrainingScreen(
    "stalk",
    "How to enable NAP",
    (
      "Pull once for steering.",
      "Double pull for cruise.",
      "Push away to cancel.",
    ),
    url=TESLA_STALK_URL,
    diagram=True,
  ),
  TrainingScreen(
    "pedal",
    "Pedal and cruise",
    (
      "For pedal, cruise control has to be disarmed.",
      "For no pedal, leave cruise control on.",
      "A double pull engages standard cruise control.",
    ),
  ),
  TrainingScreen(
    "safety",
    "Safety Notice & Disclaimer",
    (
      "I have fully read the Safety Notice & Disclaimer.",
    ),
    accept="I accept",
    decline="Decline",
    url=SAFETY_URL,
    qr=True,
  ),
  TrainingScreen(
    "research",
    "Research only",
    (
      "I understand that this is for research purposes only",
      "and it is not intended to be used on public roads.",
    ),
    accept="Accept",
    decline="Decline",
  ),
)


def url_lines(url: str, max_chars: int = 42) -> tuple[str, ...]:
  """Break a URL on slashes so a single token does not run off the screen."""
  lines: list[str] = []
  rest = url
  while rest:
    if len(rest) <= max_chars:
      lines.append(rest)
      break
    cut = rest.rfind("/", 0, max_chars + 1)
    if cut <= 0:
      cut = max_chars
    else:
      cut += 1
    lines.append(rest[:cut])
    rest = rest[cut:]
  return tuple(lines)
