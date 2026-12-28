"""Local controller actions. Driving commands are intentionally absent from the live allowlist."""
import time

from openpilot.sunnypilot.system.controllers.input import ControllerInput
from openpilot.sunnypilot.system.controllers.profiles import PROFILES, zero2_switch_keys

ACTIONS = {"": "Unassigned", "bookmark": "Bookmark drive", "rainbow": "Toggle rainbow path", "signals": "Toggle turn signal display"}
_VISUALS = {"rainbow": "RainbowMode", "signals": "ShowTurnSignals"}


def _dict(value):
  return value if isinstance(value, dict) else {}


class Controller:
  def __init__(self, params, reader):
    self.params = params
    self.reader = reader
    self.context = None
    self.last_action = 0.

  def step(self, now: float):
    p = self.params
    config = _dict(p.get("ControllerConfig"))
    address = config.get("address")
    status = _dict(p.get("ControllerPairStatus"))
    connected = status.get("connected")
    devices = _dict(p.get("ControllerDevices"))
    parked = p.get("IsOffroad")
    if (not p.get_bool("ControllersEnabled") or not isinstance(address, str) or
        address not in devices or not isinstance(connected, list) or address not in connected or
        not isinstance(parked, bool)):
      self.context = None
      self.reader.close()
      return

    entry = _dict(_dict(config.get("profiles")).get(address))
    profile = entry.get("profile")
    learned = entry.get("learned", {})
    if (not isinstance(profile, str) or profile not in PROFILES or not isinstance(learned, dict) or
        not all(isinstance(value, str) for value in learned.values())):
      self.reader.close()
      return
    until = _dict(p.get("ControllerTest")).get("until", 0)
    testing = isinstance(until, int | float) and now < until
    context = (address, entry, parked, testing)
    if self.context != context:
      self.reader.close()
      self.context = context

    if profile == "zero2" and devices.get(address) == "Pro Controller":
      learned = zero2_switch_keys(learned)
    presses = self.reader.poll(address, profile, learned)
    if not presses or len({press.button for press in presses}) != 1:
      return
    press = presses[0]
    if parked:
      p.put("ControllerPress", {"raw": press.raw, "button": press.button, "time": now, "address": address})
      return

    action = _dict(entry.get("bindings")).get(press.button)
    if (testing or not press.button or not isinstance(action, str) or action not in ACTIONS or not action or
        now - self.last_action < 0.5 or p.get("IsOffroad") is not False or not p.get_bool("ControllersEnabled")):
      return
    self.last_action = now
    if action == "bookmark":
      p.put("ControllerBookmark", {"time": now})
    elif action in _VISUALS:
      key = _VISUALS[action]
      p.put_bool(key, not p.get_bool(key))


def main():
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  reader = ControllerInput()
  controller = Controller(Params(), reader)
  try:
    while True:
      try:
        controller.step(time.monotonic())
        time.sleep(0.05)
      except Exception:
        reader.close()
        cloudlog.exception("Controller input unavailable")
        time.sleep(2.)
  finally:
    reader.close()
