from openpilot.selfdrive.ui.sunnypilot.layouts.settings.nap_training_content import (
  SAFETY_URL,
  SCREENS,
  TESLA_STALK_URL,
  url_lines,
)


def _text() -> str:
  parts: list[str] = []
  for screen in SCREENS:
    parts.append(screen.title)
    parts.extend(screen.body)
    if screen.url:
      parts.append(screen.url)
    if screen.accept:
      parts.append(screen.accept)
    if screen.decline:
      parts.append(screen.decline)
  return "\n".join(parts)


def test_training_order_and_required_notices():
  text = _text()
  assert [screen.key for screen in SCREENS] == ["brake", "stalk", "pedal", "safety", "research"]
  assert "cannot brake" in text
  assert "Press the brake to stop" in text
  assert SCREENS[0].photo == "pedal"
  assert SCREENS[3].qr
  assert "Pull once for steering." in text
  assert "Double pull for cruise." in text
  assert "Push away to cancel." in text
  assert TESLA_STALK_URL in text
  assert "cruise control has to be disarmed" in text
  assert "standard cruise control" in text
  assert "Safety Notice & Disclaimer" in text
  assert SAFETY_URL in text
  assert "research purposes only" in text
  assert "not intended to be used on public roads" in text
  assert [screen.accept for screen in SCREENS if screen.accept] == ["I accept", "Accept"]
  assert [screen.decline for screen in SCREENS] == [None, None, None, "Decline", "Decline"]
  assert SCREENS[-2].key == "safety"
  assert SCREENS[-1].key == "research"
  assert SCREENS[-1].accept == "Accept"


def test_url_lines_rejoin_on_slashes():
  lines = url_lines(TESLA_STALK_URL, max_chars=42)
  assert len(lines) > 1
  assert "".join(lines) == TESLA_STALK_URL
  assert all(len(line) <= 42 for line in lines)
  assert url_lines(SAFETY_URL) == (SAFETY_URL,)
