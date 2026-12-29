"""Bluetooth input setup shared by both displays. Pairing and the preview need a parked car."""

import math
import time
from collections.abc import Callable
from functools import partial

import raylib_nb as rl

from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AUTO_LANE_CHANGE_TIMER
from openpilot.sunnypilot.system.controllers.actions import ACTIONS
from openpilot.sunnypilot.system.controllers.preview import DrivingPreview
from openpilot.sunnypilot.system.controllers.profiles import BUTTONS, PROFILES, ZERO2_BUTTONS
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

PANEL = rl.Color(39, 45, 54, 255)
ACTIVE = rl.Color(23, 109, 203, 255)
ACCENT = rl.Color(104, 204, 255, 255)
DANGER = rl.Color(166, 48, 56, 255)
SHELL = rl.Color(177, 215, 235, 255)
INK = rl.Color(17, 27, 42, 255)

# Button centers in the 536 x 240 logical viewport.
ZERO2 = {
  "L": (75, 75), "R": (236, 75),
  "UP": (76, 117), "LEFT": (37, 156), "RIGHT": (115, 156), "DOWN": (76, 195),
  "X": (236, 117), "Y": (197, 156), "A": (275, 156), "B": (236, 195),
  "SELECT": (136, 197), "START": (176, 197),
}
SIGNAL_BINDINGS = {"L": "signal_left", "R": "signal_right", "B": "signal_cancel"}
PS4_LABELS = {"A": "Cross", "B": "Circle", "X": "Square", "Y": "Triangle", "SELECT": "Share", "START": "Options",
              "L": "L1", "R": "R1", "LT": "L2", "RT": "R2"}


def parked() -> bool:
  return not ui_state.started and not ui_state.ignition


PARKED_PAGES = ("scan", "preview", "forget")


class ControllersLayout(Widget):
  def __init__(self):
    super().__init__()
    self.params = ui_state.params
    self.preview: DrivingPreview | None = None
    self.page = "home"
    self.offset = 0
    self.address = ""
    self.profile = "zero2"
    self.bindings: dict[str, str] = {}
    self.learned: dict[str, str] = {}
    self.signal_action = ""
    self.button = "A"
    self.testing = ""
    self.until = self.last_press = self.next_poll = 0.0
    self.before_scan: set[str] = set()
    self.devices: dict[str, str] = {}
    self.status: dict = {}
    self.active = ""
    self.on = False
    self.targets: dict[str, tuple[rl.Rectangle, Callable]] = {}
    self.pressed = ""
    self.was_parked = parked()
    self.last_touch = time.monotonic()

  @property
  def covers_screen(self):
    return True

  def _request(self, action: str, address: str = ""):
    # Cold radio attachment and the parked BlueZ restart can both delay the first scan.
    expiry = time.monotonic() + (55 if action == "scan" else 5)
    self.params.put("ControllerPairRequest", {"action": action, "address": address, "expires_at": expiry}, block=True)

  def _goto(self, page: str):
    if self.page == "scan" and page != "scan":
      self._request("cancel")
    if self.testing:
      self.params.remove("ControllerTest")
      self.testing = ""
    self.preview = None
    if page == "preview":
      delay = AUTO_LANE_CHANGE_TIMER.get(self.params.get("AutoLaneChangeTimer"), 0.)
      self.preview = DrivingPreview(bool(self.params.get_bool("IsMetric")), delay)
    self.page, self.offset = page, 0
    self.last_press = time.monotonic()
    self.next_poll = 0.0

  def show_event(self):
    super().show_event()
    self.was_parked = parked()
    self.last_touch = time.monotonic()

  def hide_event(self):
    self._goto("home")
    super().hide_event()

  def _toggle(self):
    self.params.put_bool("ControllersEnabled", not self.on, block=True)
    self.next_poll = 0.0

  def _scan(self):
    self.before_scan = set(self.devices)
    self._goto("scan")
    self._request("scan")

  def _forget(self):
    self._request("forget", self.address)
    self._goto("home")

  def _select(self, address: str):
    self.address = address
    entry = (self.params.get("ControllerConfig") or {}).get("profiles", {}).get(address, {})
    self.button = "A"
    if entry.get("profile") not in PROFILES:
      self._goto("choose")
      return
    self.profile = entry["profile"]
    self.bindings = entry.get("bindings", {})
    self.learned = entry.get("learned", {})
    self._save()

  def _save(self):
    if self.address not in (self.params.get("ControllerDevices") or {}):
      self._goto("home")
      return
    config = self.params.get("ControllerConfig") or {}
    config.setdefault("profiles", {})[self.address] = {"profile": self.profile, "bindings": self.bindings, "learned": self.learned}
    config["address"] = self.address
    self.params.put("ControllerConfig", config, block=True)
    self._goto("map")

  def _reset(self, profile: str):
    self.profile, self.button = profile, "A"
    self.learned, self.bindings = {}, {}
    if self.page == "choose" and profile == "zero2" and self.devices.get(self.address) == "Pro Controller":
      self.bindings = {"Y": "bookmark", "X": "signals", "SELECT": "rainbow"}
    self._save()

  def _signal_options(self, action: str = ""):
    self.signal_action = action
    self._goto("turn_signals")

  def _apply_signals(self):
    if self.signal_action:
      self.bindings[self.button] = self.signal_action
    else:
      self.bindings.update(SIGNAL_BINDINGS)
    self._save()

  def _assign(self, action: str):
    if action in SIGNAL_BINDINGS.values():
      self._signal_options(action)
      return
    if action:
      self.bindings[self.button] = action
    else:
      self.bindings.pop(self.button, None)
    self._save()

  def _test(self, mode: str):
    self.testing = mode
    self.last_press = time.monotonic()
    self.until = self.last_press + 20
    self.params.put("ControllerTest", {"until": self.until}, block=True)

  def _read_press(self, now: float):
    event = self.params.get("ControllerPress") or {}
    stamp = event.get("time", 0)
    if self.preview is not None:
      fresh = event.get("address") == self.address and self.last_press < stamp <= now and now - stamp <= 0.25
      if fresh:
        self.last_press = stamp
      self._preview_step(now, button=event.get("button", "") if fresh else "")
      return
    if event.get("address") != self.address or not self.last_press < stamp <= now or now - stamp > 1:
      return
    self.last_press = stamp
    if self.testing == "learn" and event.get("raw"):
      self.learned = {raw: name for raw, name in self.learned.items() if name != self.button}
      self.learned[event["raw"]] = self.button
      self._save()
    elif event.get("button") in (ZERO2_BUTTONS if self.profile == "zero2" else BUTTONS):
      self.button = event["button"]

  def _update_state(self):
    now = time.monotonic()
    is_parked = parked()
    if not is_parked:
      # This page covers the road view. Close it when the car starts or the driver stops using it.
      idle = not self.testing and now - self.last_touch > device.interactive_timeout
      if (self.was_parked or idle) and gui_app.get_active_widget() is self:
        gui_app.pop_widget()
        return
      if self.page in PARKED_PAGES:
        self._goto("home")
    self.was_parked = is_parked
    if now < self.next_poll:
      return
    self.next_poll = now + (0.05 if self.page in ("map", "preview") else 0.25)
    self.on = self.params.get_bool("ControllersEnabled")
    self.status = self.params.get("ControllerPairStatus") or {}
    self.devices = self.params.get("ControllerDevices") or {}
    self.active = (self.params.get("ControllerConfig") or {}).get("address", "")
    if self.page == "scan" and self.devices.keys() - self.before_scan:
      self._goto("home")
    if self.page != "home" and (not self.on or (self.page != "scan" and self.address not in self.devices)):
      self._goto("home")
    if self.page in ("map", "preview"):
      if self.testing and now >= self.until:
        self._goto("map")
      else:
        self._read_press(now)

  def _target_at(self, pos: MousePos) -> str:
    return next((name for name, (rect, _) in self.targets.items() if rl.check_collision_point_rec(rl.Vector2(*pos), rect)), "")

  def _handle_mouse_press(self, pos):
    self.last_touch = time.monotonic()
    self.pressed = self._target_at(pos)

  def _handle_mouse_release(self, pos):
    name, self.pressed = self.pressed, ""
    self.last_touch = time.monotonic()
    if name and name == self._target_at(pos):
      callback = self.targets[name][1]
      self.targets.clear()
      callback()

  def _box(self, x, y, w, h):
    return rl.Rectangle(self.rect.x + x * self.sx, self.rect.y + y * self.sy, w * self.sx, h * self.sy)

  def _text(self, text, rect, size=17, color=rl.WHITE):
    font = gui_app.font(FontWeight.SEMI_BOLD)
    text = " ".join(text.split())[:90]
    size = round(size * min(self.sx, self.sy))
    dims = measure_text_cached(font, text, size)
    if dims.x > rect.width - 8 * self.sx:
      size = max(round(12 * self.sx), int(size * (rect.width - 8 * self.sx) / dims.x))
      dims = measure_text_cached(font, text, size)
    while dims.x > rect.width - 6 * self.sx and len(text) > 4:
      text = text.rstrip(".")[:-1] + "..."
      dims = measure_text_cached(font, text, size)
    rl.draw_text_ex(font, text, rl.Vector2(rect.x + (rect.width - dims.x) / 2, rect.y + (rect.height - dims.y) / 2), size, 0, color)

  def _button(self, name, label, rect, callback, color=PANEL, size=17, radius=0.4):
    self.targets[name] = (rect, callback)
    rl.draw_rectangle_rounded(rect, radius, 12, ACTIVE if self.is_pressed and name == self.pressed else color)
    if label:
      self._text(label, rect, size)

  def _header(self, title, back):
    self._button("back", tr("Back"), self._box(8, 5, 74, 40), back)
    self._text(title, self._box(88, 4, 304, 42), 20)

  def _rows(self, items):
    count = 3 if len(items) > 4 else 4
    self.offset = min(self.offset, max(0, (len(items) - 1) // count * count))
    for i, (key, label, callback, selected) in enumerate(items[self.offset:self.offset + count]):
      self._button("row-" + key, label, self._box(8, 52 + i * 47, 520, 42), callback, ACTIVE if selected else PANEL)
    if len(items) > count:
      for x, step, label in [(8, -count, tr("Previous")), (378, count, tr("Next"))]:
        if 0 <= self.offset + step < len(items):
          self._button(label, label, self._box(x, 193, 150, 42), partial(setattr, self, "offset", self.offset + step))
      self._text(f"{self.offset // count + 1} / {math.ceil(len(items) / count)}", self._box(158, 193, 220, 42))

  def _home(self):
    self._header(tr("Controllers"), gui_app.pop_widget)
    if parked():
      self._button("enabled", tr("On") if self.on else tr("Off"), self._box(400, 5, 128, 40), self._toggle, ACTIVE if self.on else PANEL)
    if not self.on:
      self._text(tr("Turn on controllers to pair and assign buttons.") if parked() else tr("Park to turn on controllers."), self._box(12, 96, 512, 48))
      return
    items = [("pair", tr("Pair a controller"), self._scan, False)] if parked() else []
    for address, name in self.devices.items():
      state = tr("Connected") if address in self.status.get("connected", []) else tr("Offline")
      items.append((address, f"{name[:21]}  ·  {address[-5:]}  ·  {state}", partial(self._select, address), address == self.active))
    self._rows(items)
    if self.status.get("error") and len(items) <= 3:
      self._text(self.status["error"], self._box(8, 195, 520, 41), 15, ACCENT)
    if not self.devices:
      hint = tr("Put your controller in pairing mode before scanning.") if parked() else tr("Park to pair a controller.")
      self._text(hint, self._box(6, 125, 524, 45), 16, ACCENT)

  def _scan_list(self):
    self._header(tr("Pair a controller"), partial(self._goto, "home"))
    state = self.status.get("state")
    if state == "scanning":
      self._text(tr("Scanning..."), self._box(390, 5, 138, 40), 16, ACCENT)
      items = [(addr, f"{name[:26]}  ·  {addr}", partial(self._request, "pair", addr), False)
               for addr, name in self.status.get("devices", {}).items() if addr not in self.devices]
      self._rows(items)
      if not items:
        self._text(tr("Looking for nearby controllers..."), self._box(8, 100, 520, 50))
    elif state == "confirming":
      self._text(tr("Press A on the controller"), self._box(8, 80, 520, 48), 24, ACCENT)
      self._text(tr("On PlayStation controllers, press Cross."), self._box(8, 132, 520, 44))
    elif state == "pairing":
      self._text(tr("Pairing..."), self._box(8, 100, 520, 50))
    else:
      self._text(self.status.get("error") or tr("Waiting for Bluetooth..."), self._box(8, 80, 520, 50))
      self._button("retry", tr("Scan again"), self._box(140, 156, 256, 50), self._scan)

  def _label(self, key):
    if self.profile == "ps5" and key == "SELECT":
      return "Create"
    return PS4_LABELS.get(key, key) if self.profile in ("ps4", "ps5") else key

  def _preview_step(self, now, button="", control=""):
    if self.preview is not None and parked():
      connected = self.address == self.active and self.address in self.status.get("connected", [])
      self.preview.update(now, connected, button, control)

  def _render_signal_options(self):
    self._header(tr("Turn signals"), partial(self._goto, "assign" if self.signal_action else "options"))
    keys = " / ".join(self._label(key) for key in SIGNAL_BINDINGS)
    label = (tr("Assign {} to {}").format(self._label(self.button), ACTIONS[self.signal_action]) if self.signal_action
             else tr("Assign {}").format(keys))
    self._text(tr("Pre-AP • Live turn signals"), self._box(8, 46, 520, 30), 19, ACCENT)
    self._text(tr("Works like the turn signal stalk."), self._box(8, 78, 520, 29), 16)
    self._text(tr("Uses your Auto Lane Change setting. Opposite signal cancels."), self._box(8, 108, 520, 29), 16)
    if not self.signal_action:
      self._text(tr("{} = left / right / cancel").format(keys), self._box(8, 138, 520, 29), 16)
    self._button("apply", label, self._box(46, 177, 444, 50), self._apply_signals, ACTIVE)

  def _render_preview(self):
    demo = self.preview
    if demo is None:
      return
    self._header(tr("Driving preview"), partial(self._goto, "options"))
    self._text(tr("Simulation only"), self._box(397, 5, 131, 40), 15, ACCENT)
    for x, label, value in [(8, tr("Up / down"), demo.speed), (183, tr("Left / right"), f"{demo.cruise.gap_seconds:.2f} s"),
                            (358, tr("A • Personality"), demo.cruise.personality_name.title())]:
      self._text(label, self._box(x, 46, 170, 22), 14)
      self._text(value, self._box(x, 68, 170, 33), 23, ACCENT)
    for i, (key, name, selected) in enumerate([
      ("L", tr("Left"), demo.signal == "left"), ("R", tr("Right"), demo.signal == "right"),
      ("blindspot", tr("Blind spot"), demo.blocked), ("nudge", tr("Nudge"), False),
    ]):
      self._button(key, name, self._box(8 + i * 131, 110, 126, 42),
                   lambda key=key: self._preview_step(time.monotonic(), control=key),
                   ACTIVE if selected else PANEL)
    self._text(demo.message, self._box(8, 157, 520, 39), 20, ACCENT)
    self._text(tr("B or opposite cancels"), self._box(8, 198, 244, 34), 16)
    lane_change = tr("Lane change after {} s").format(demo.lane.delay) if demo.lane.delay else tr("Lane change on nudge")
    self._text(lane_change, self._box(260, 198, 268, 34), 16)

  def _map(self):
    self._header(PROFILES[self.profile], partial(self._goto, "home"))
    if not self.testing:
      self._button("options", tr("Options"), self._box(400, 5, 128, 40), partial(self._goto, "options"))

    if self.profile == "zero2":
      rl.draw_rectangle_rounded(self._box(12, 86, 289, 143), 0.75, 20, SHELL)
      rl.draw_rectangle_rounded(self._box(71, 103, 11, 108), 1, 8, INK)
      rl.draw_rectangle_rounded(self._box(22, 150, 108, 12), 1, 8, INK)
      directions = {"UP": (0, -1), "DOWN": (0, 1), "LEFT": (-1, 0), "RIGHT": (1, 0)}
      for key, (x, y) in ZERO2.items():
        shoulder = key in ("L", "R")
        label = "" if key in directions else {"SELECT": "SEL", "START": "STA"}.get(key, key)
        w, h = (83, 35) if shoulder else (37, 37)
        self._key(key, label, self._box(x - w / 2, y - h / 2, w, h), 12 if len(label) > 1 else 17, 0.6 if shoulder else 1.0)
        if key in directions:
          dx, dy = directions[key]
          tip = self._box(x + dx * 4, y + dy * 4, 0, 0)
          for side in (-7, 7):
            end = self._box(x - dx * 3 + side * dy, y - dy * 3 + side * dx, 0, 0)
            rl.draw_line_ex(rl.Vector2(tip.x, tip.y), rl.Vector2(end.x, end.y), 3 * self.sx, rl.WHITE)
    else:
      for i, key in enumerate(BUTTONS):
        self._key(key, self._label(key), self._box(7 + i % 4 * 77, 53 + i // 4 * 46, 73, 42), 14, 0.35)

    self._text(self._label(self.button), self._box(320, 51, 208, 33), 21, ACCENT)
    action = ACTIONS.get(self.bindings.get(self.button, ""), tr("Unassigned"))
    if self.testing:
      prompt = tr("Press {} to learn").format(self._label(self.button)) if self.testing == "learn" else action
      self._text(prompt, self._box(320, 85, 208, 43), 16)
      self._text(tr("Actions disabled"), self._box(320, 130, 208, 43), 15, ACCENT)
      self._button("stop", tr("Stop ({}s)").format(max(0, math.ceil(self.until - time.monotonic()))), self._box(320, 185, 208, 45),
                   partial(self._goto, "map"), ACTIVE)
    else:
      self._button("assign", action, self._box(320, 85, 208, 45), partial(self._goto, "assign"), ACTIVE)
      self._button("learn", tr("Learn button"), self._box(320, 135, 208, 45), partial(self._test, "learn"))
      self._button("test", tr("Test buttons"), self._box(320, 185, 208, 45), partial(self._test, "test"))

  def _key(self, key, label, rect, size, radius):
    color = ACTIVE if key == self.button else INK
    self._button("key-" + key, label, rect, partial(setattr, self, "button", key), color, size, radius)
    if self.testing:
      del self.targets["key-" + key]

  def _render(self, rect):
    self.targets.clear()
    self.sx, self.sy = rect.width / 536, rect.height / 240
    rl.draw_rectangle_rec(rect, rl.BLACK)
    if self.page == "home":
      self._home()
    elif self.page == "scan":
      self._scan_list()
    elif self.page == "map":
      self._map()
    elif self.page == "preview":
      self._render_preview()
    elif self.page == "assign":
      self._header(tr("Assign {}").format(self._label(self.button)), partial(self._goto, "map"))
      self._rows([(key, name, partial(self._assign, key), key == self.bindings.get(self.button, "")) for key, name in ACTIONS.items()])
    elif self.page in ("choose", "profiles"):
      self._header(tr("Select layout") if self.page == "choose" else tr("Change and clear bindings"),
                   partial(self._goto, "home" if self.page == "choose" else "options"))
      self._rows([(key, label, partial(self._reset, key), False) for key, label in PROFILES.items()])
    elif self.page == "turn_signals":
      self._render_signal_options()
    elif self.page == "options":
      self._header(tr("Controller options"), partial(self._goto, "map"))
      self._button("turn_signals", tr("Turn signals"), self._box(396, 5, 132, 40), self._signal_options, ACTIVE)
      self._rows([(key, label, partial(self._goto, key), False) for key, label in
                  (("preview", tr("Driving preview")), ("profiles", tr("Change layout")), ("reset", tr("Reset assignments")),
                   ("forget", tr("Forget controller"))) if parked() or key not in PARKED_PAGES])
    elif self.page in ("reset", "forget"):
      self._header(tr("Confirm"), partial(self._goto, "options"))
      forget = self.page == "forget"
      self._text(tr("Forget this controller?") if forget else tr("Clear learned buttons and assignments?"), self._box(8, 70, 520, 56))
      self._button("confirm", tr("Forget") if forget else tr("Reset"), self._box(138, 150, 260, 56),
                   self._forget if forget else partial(self._reset, self.profile), DANGER)
