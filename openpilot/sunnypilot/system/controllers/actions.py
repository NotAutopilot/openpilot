"""Local controller actions and short-lived Pre-AP requests."""
import time
from dataclasses import dataclass

from openpilot.sunnypilot.system.controllers.input import ControllerInput
from openpilot.sunnypilot.system.controllers.profiles import PROFILES, zero2_switch_keys


@dataclass(frozen=True)
class Action:
  label: str
  group: str
  help: str


SPEED, SIGNAL, DRIVE, DISPLAY = "Speed", "Turn signals", "Drive", "Display"
ACTIONS = {
  "cruise_up": Action("Speed up", SPEED, "Adds 1. Hold for 5 at a time."),
  "cruise_down": Action("Speed down", SPEED, "Drops 1. Hold for 5 at a time."),
  "signal_left": Action("Left signal", SIGNAL, "Works like tapping the stalk."),
  "signal_right": Action("Right signal", SIGNAL, "Works like tapping the stalk."),
  "signal_cancel": Action("Cancel signal", SIGNAL, "Also stops a lane change."),
  "personality": Action("Driving style", DRIVE, "Relaxed, standard, aggressive."),
  "bookmark": Action("Bookmark", DRIVE, "Saves this moment of the drive."),
  "dark": Action("Dark mode", DISPLAY, "Dims screen, hides camera."),
  "signals": Action("Signal icons", DISPLAY, "Shows or hides turn signals."),
  "rainbow": Action("Rainbow path", DISPLAY, "Turns the rainbow on or off."),
  "radar": Action("Radar display", DISPLAY, "Shows or hides radar tracks."),
  "torque_bar": Action("Steering bar", DISPLAY, "Shows or hides steering effort."),
  "road_name": Action("Road name", DISPLAY, "Needs downloaded maps."),
  "developer": Action("Developer info", DISPLAY, "Off, bottom, right, both."),
}
_CRUISE_STEPS = {"cruise_up": 1, "cruise_down": -1}
_DIRECTIONS = {"signal_left": "left", "signal_right": "right", "signal_cancel": "cancel"}
_TOGGLES = {"dark": "OnroadDarkMode", "rainbow": "RainbowMode", "signals": "ShowTurnSignals",
            "radar": "NAPRadarHud", "torque_bar": "TorqueBar", "road_name": "RoadNameToggle"}
_CYCLES = {"personality": ("LongitudinalPersonality", -1, 3), "developer": ("DevUIInfo", 1, 4)}  # param, step, count

CRUISE_FRESH = 0.25  # seconds a step stays usable
HOLD_DELAY = 2.0  # seconds held before larger steps
HOLD_INTERVAL = 0.5
HOLD_STEP = 5
HOLD_REPEATS_MAX = 5  # a lost release must not run on


@dataclass
class Hold:
  raw: str
  step: int
  since: float
  next_at: float
  repeats: int = 0


def _dict(value):
  return value if isinstance(value, dict) else {}


class Controller:
  def __init__(self, params, reader, volatile):
    self.params = params
    self.reader = reader
    self.volatile = volatile
    self.last_signal_id = 0
    self.signal = None
    self.context = None
    self.last_action = 0.
    self.last_cruise = 0.
    self.cruise_steps: list[dict] = []
    self.hold: Hold | None = None

  def _clear_cruise(self):
    self.hold = None
    if self.cruise_steps:
      self.cruise_steps = []
      self.volatile.remove("ControllerCruise")

  def _update_cruise(self, now: float, action: str | None, presses: list):
    """Queue every press, then larger steps while the button stays down."""
    fresh = []
    if presses:
      self.hold = None
    if action in _CRUISE_STEPS:
      step = _CRUISE_STEPS[action]
      # One button can report as two inputs. Count only the first.
      stamps = [edge.stamp for edge in presses if edge.raw == presses[0].raw and type(edge.stamp) is float and edge.stamp > self.last_cruise]
      fresh = [{"time": stamp, "since": stamp, "step": step} for stamp in stamps if 0 <= now - stamp <= CRUISE_FRESH]
      if fresh:
        self.last_cruise = fresh[-1]["time"]
        self.hold = Hold(presses[0].raw, step, self.last_cruise, self.last_cruise + HOLD_DELAY)
    elif self.hold is not None:
      hold = self.hold
      if not self.reader.held(hold.raw) or hold.repeats >= HOLD_REPEATS_MAX:
        self.hold = None
      elif now >= hold.next_at:
        fresh = [{"time": now, "since": hold.since, "step": hold.step * HOLD_STEP}]
        self.last_cruise = now
        hold.next_at = now + HOLD_INTERVAL
        hold.repeats += 1
    steps = [step for step in self.cruise_steps if now - step["time"] <= CRUISE_FRESH] + fresh
    if fresh:
      self.volatile.put("ControllerCruise", {"steps": steps}, block=True)
    elif self.cruise_steps and not steps:
      self.volatile.remove("ControllerCruise")
    self.cruise_steps = steps

  def _clear_signal(self):
    if self.signal is not None:
      self.signal = None
      self.volatile.remove("ControllerSignal")

  def close(self):
    self.context = None
    self.reader.close()
    self._clear_signal()
    self._clear_cruise()

  def _update_signal(self, now: float, direction: str | None):
    if direction:
      self.last_signal_id = max(self.last_signal_id + 1, time.monotonic_ns())
      self.signal = {"id": self.last_signal_id, "direction": direction, "time": now}
      self.volatile.put("ControllerSignal", self.signal, block=True)
    elif self.signal is not None and not 0 <= now - self.signal["time"] < 0.25:
      self._clear_signal()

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
      self.close()
      return

    entry = _dict(_dict(config.get("profiles")).get(address))
    profile = entry.get("profile")
    learned = entry.get("learned", {})
    if (not isinstance(profile, str) or profile not in PROFILES or not isinstance(learned, dict) or
        not all(isinstance(value, str) for value in learned.values())):
      self.close()
      return
    until = _dict(p.get("ControllerTest")).get("until", 0)
    testing = isinstance(until, int | float) and now < until
    context = (address, devices[address], entry, parked, testing)
    if self.context != context:
      self.close()
      self.context = context

    if profile == "zero2" and devices.get(address) == "Pro Controller":
      learned = zero2_switch_keys(learned)
    presses = self.reader.poll(address, profile, learned)
    if not self.reader.connected:
      self._clear_signal()
      self._clear_cruise()
      return
    press = presses[0] if len({edge.button for edge in presses}) == 1 else None
    if (parked or testing) and press is not None:
      p.put("ControllerPress", {"raw": press.raw, "button": press.button, "time": now, "address": address})
      return

    if parked or testing or p.get("IsOffroad") is not False or not p.get_bool("ControllersEnabled"):
      self._clear_signal()
      self._clear_cruise()
      return
    bindings = _dict(entry.get("bindings"))
    action = bindings.get(press.button) if press and press.button else None
    direction = _DIRECTIONS.get(action) if isinstance(action, str) else None
    # Two down edges in one poll must not arm or switch direction. Ignore unrelated chords.
    if len(presses) > 1 and any(bindings.get(edge.button) in tuple(_DIRECTIONS) for edge in presses if edge.button):
      direction = "cancel"
    self._update_signal(now, direction)
    # The press can be newer than the start of this step.
    self._update_cruise(max([now, *(edge.stamp for edge in presses if type(edge.stamp) is float and edge.stamp - now < 0.25)]), action, presses)
    if direction or not isinstance(action, str) or action not in ACTIONS:
      return
    if action in _CRUISE_STEPS:
      return
    if now - self.last_action < 0.5:
      return
    self.last_action = now
    if action == "bookmark":
      p.put("ControllerBookmark", {"time": now})
    elif action in _TOGGLES:
      key = _TOGGLES[action]
      p.put_bool(key, not p.get_bool(key))
    elif action in _CYCLES:
      key, step, count = _CYCLES[action]
      p.put(key, (p.get(key, return_default=True) + step) % count)


def main():
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  reader = ControllerInput()
  volatile = Params("/dev/shm/params")
  volatile.remove("ControllerSignal")
  volatile.remove("ControllerCruise")
  controller = Controller(Params(), reader, volatile)
  try:
    while True:
      try:
        controller.step(time.monotonic())
        time.sleep(0.05)
      except Exception:
        controller.close()
        cloudlog.exception("Controller input unavailable")
        time.sleep(2.)
  finally:
    controller.close()
