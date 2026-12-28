"""Controller templates. Learn a physical button to override a firmware-specific layout."""

PROFILES = {"zero2": "8BitDo Zero 2", "xbox": "Xbox Wireless Controller", "ps4": "DualShock 4", "ps5": "DualSense", "generic": "Generic HID"}
BUTTONS = ("A", "B", "X", "Y", "L", "R", "UP", "DOWN", "LEFT", "RIGHT", "SELECT", "START", "LT", "RT", "L3", "R3")
ZERO2_BUTTONS = BUTTONS[:12]

# Linux input-event-codes.h. DualShock uses Cross, Circle, Square, Triangle for A, B, X, Y.
_COMMON = {
  0x136: "L", 0x137: "R", 0x138: "LT", 0x139: "RT", 0x13a: "SELECT", 0x13b: "START", 0x13d: "L3", 0x13e: "R3",
  0x220: "UP", 0x221: "DOWN", 0x222: "LEFT", 0x223: "RIGHT",
}
_STANDARD = {0x130: "A", 0x131: "B", 0x133: "Y", 0x134: "X"}
_ZERO2 = {
  0x130: "B", 0x131: "A", 0x133: "X", 0x134: "Y",
  # Keyboard mode sends C, D, E, F, G, H, I, J, K, M, N, O.
  46: "UP", 32: "DOWN", 18: "LEFT", 33: "RIGHT", 34: "A", 35: "X", 23: "Y", 36: "B", 37: "L", 50: "R", 49: "SELECT", 24: "START",
}


def default_buttons(profile: str) -> dict[str, str]:
  if profile not in PROFILES:
    return {}
  keys = _COMMON | (_ZERO2 if profile == "zero2" else _STANDARD)
  buttons = {f"key:{key}": button for key, button in keys.items()}
  buttons.update({"axis:16:-1": "LEFT", "axis:16:1": "RIGHT", "axis:17:-1": "UP", "axis:17:1": "DOWN"})
  if profile == "zero2":
    # Some Zero 2 modes report the D-pad as joystick axes.
    buttons.update({"axis:0:-1": "LEFT", "axis:0:1": "RIGHT", "axis:1:-1": "UP", "axis:1:1": "DOWN"})
    return {key: button for key, button in buttons.items() if button in ZERO2_BUTTONS}
  if profile in ("xbox", "ps4", "ps5"):
    buttons.update({"axis:2:1": "LT", "axis:5:1": "RT"})
  return buttons


def zero2_switch_keys(learned: dict[str, str]) -> dict[str, str]:
  """Switch-mode Zero 2 on AGNOS hid-generic. Preserve explicit calibration over defaults."""
  keys = {f"key:{code}": name for code, name in (
    (304, "B"), (305, "A"), (306, "Y"), (307, "X"), (308, "L"), (309, "R"), (312, "SELECT"), (313, "START"),
  ) if name not in learned.values()}
  return keys | learned
