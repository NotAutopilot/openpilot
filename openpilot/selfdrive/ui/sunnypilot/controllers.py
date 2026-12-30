"""Bluetooth input setup shared by both displays. Pairing needs a parked car."""

import math
import time
from collections.abc import Callable
from functools import partial

import raylib_nb as rl

from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.sunnypilot.system.controllers.actions import ACTIONS, SIGNAL, SPEED
from openpilot.sunnypilot.system.controllers.profiles import BUTTONS, PROFILES, ZERO2_BUTTONS
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.scroll_panel import GuiScrollPanel
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

PANEL = rl.Color(39, 45, 54, 255)
ACTIVE = rl.Color(23, 109, 203, 255)
ACCENT = rl.Color(104, 204, 255, 255)
DANGER = rl.Color(166, 48, 56, 255)
SHELL = rl.Color(177, 215, 235, 255)
INK = rl.Color(17, 27, 42, 255)
AMBER = rl.Color(255, 184, 52, 255)
SLATE = rl.Color(92, 104, 120, 255)
MUTED = rl.Color(183, 192, 203, 255)
OUTLINE = rl.Color(135, 148, 165, 255)
GROUP_COLORS = {SPEED: ACTIVE, SIGNAL: AMBER}

# Button centers in the 536 x 240 logical viewport.
ZERO2 = {
  "L": (75, 75), "R": (236, 75),
  "UP": (76, 117), "LEFT": (37, 156), "RIGHT": (115, 156), "DOWN": (76, 195),
  "X": (236, 117), "Y": (197, 156), "A": (275, 156), "B": (236, 195),
  "SELECT": (136, 197), "START": (176, 197),
}
DIRECTIONS = {"UP": (0, -1), "DOWN": (0, 1), "LEFT": (-1, 0), "RIGHT": (1, 0)}
SUGGESTED = {"UP": "cruise_up", "DOWN": "cruise_down", "LEFT": "signal_left", "RIGHT": "signal_right",
             "B": "signal_cancel", "Y": "bookmark"}
PS4_LABELS = {"A": "Cross", "B": "Circle", "X": "Square", "Y": "Triangle", "SELECT": "Share", "START": "Options",
              "L": "L1", "R": "R1", "LT": "L2", "RT": "R2"}


def parked() -> bool:
  return not ui_state.started and not ui_state.ignition


PARKED_PAGES = ("scan", "forget")
PAD_PAGES = ("map", "pick", "fix")


class ControllersLayout(Widget):
  def __init__(self):
    super().__init__()
    self.params = ui_state.params
    self.scroll = GuiScrollPanel()
    self.set_touch_valid_callback(self.scroll.is_touch_valid)
    self.reveal = ""
    self.page = "home"
    self.address = ""
    self.profile = "zero2"
    self.bindings: dict[str, str] = {}
    self.learned: dict[str, str] = {}
    self.button = ""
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
    self.page, self.reveal = page, ""
    self.scroll.set_offset(0.)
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
    self.button = ""
    if entry.get("profile") not in PROFILES:
      self._goto("choose")
      return
    self.profile = entry["profile"]
    self.bindings = entry.get("bindings", {})
    self.learned = entry.get("learned", {})
    if self._save():
      self._goto("map")

  def _save(self) -> bool:
    if self.address not in (self.params.get("ControllerDevices") or {}):
      self._goto("home")
      return False
    config = self.params.get("ControllerConfig") or {}
    config.setdefault("profiles", {})[self.address] = {"profile": self.profile, "bindings": self.bindings, "learned": self.learned}
    config["address"] = self.address
    self.params.put("ControllerConfig", config, block=True)
    return True

  def _reset(self, profile: str):
    first = self.page == "choose"
    self.profile, self.button = profile, ""
    self.learned, self.bindings = {}, {}
    if self._save():
      self._goto("setup" if first else "map")

  def _use_suggested(self):
    self.bindings = dict(SUGGESTED)
    if self._save():
      self._goto("map")

  def _pick(self, button: str):
    if self.page != "pick":
      self._goto("pick")
    self.button = button
    self.reveal = self.bindings.get(button, "")

  def _fix(self, button: str):
    self.button = button
    self._test("learn")

  def _assign(self, action: str):
    if action:
      self.bindings[self.button] = action
    else:
      self.bindings.pop(self.button, None)
    self._save()

  def _try(self):
    self._goto("map")
    self.button = ""
    self._test("test")

  def _test(self, mode: str):
    self.testing = mode
    self.last_press = time.monotonic()
    self.until = self.last_press + 20
    self.params.put("ControllerTest", {"until": self.until}, block=True)

  def _read_press(self, now: float):
    event = self.params.get("ControllerPress") or {}
    stamp = event.get("time", 0)
    if event.get("address") != self.address or not self.last_press < stamp <= now or now - stamp > 1:
      return
    self.last_press = stamp
    if self.testing == "learn" and event.get("raw"):
      self.learned = {raw: name for raw, name in self.learned.items() if name != self.button}
      self.learned[event["raw"]] = self.button
      if self._save():
        self._goto("map")
    elif event.get("button") in (ZERO2_BUTTONS if self.profile == "zero2" else BUTTONS):
      if self.testing == "test":
        self.button = event["button"]
      elif self.page in ("map", "pick"):
        self._pick(event["button"])

  def _update_state(self):
    now = time.monotonic()
    is_parked = parked()
    if gui_app.mouse_events:
      self.last_touch = now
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
    self.next_poll = now + (0.05 if self.page in PAD_PAGES else 0.25)
    self.on = self.params.get_bool("ControllersEnabled")
    self.status = self.params.get("ControllerPairStatus") or {}
    self.devices = self.params.get("ControllerDevices") or {}
    self.active = (self.params.get("ControllerConfig") or {}).get("address", "")
    if self.page == "scan" and self.devices.keys() - self.before_scan:
      self._goto("home")
    if self.page != "home" and (not self.on or (self.page != "scan" and self.address not in self.devices)):
      self._goto("home")
    if self.page in PAD_PAGES:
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

  def _text(self, text, rect, size=17, color=rl.WHITE, left=False):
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
    x = rect.x if left else rect.x + (rect.width - dims.x) / 2
    rl.draw_text_ex(font, text, rl.Vector2(x, rect.y + (rect.height - dims.y) / 2), size, 0, color)

  def _button(self, name, label, rect, callback, color=PANEL, size=17, radius=0.4):
    self.targets[name] = (rect, callback)
    color = ACTIVE if self.is_pressed and name == self.pressed else color
    rl.draw_rectangle_rounded(rect, radius, 12, color)
    if label:
      self._text(label, rect, size, rl.BLACK if color is AMBER else rl.WHITE)

  def _header(self, title, back, subtitle="", width=304):
    self._button("back", tr("Back"), self._box(8, 5, 74, 40), back)
    if subtitle:
      self._text(title, self._box(92, 4, width, 24), 18, left=True)
      self._text(subtitle, self._box(92, 27, width, 17), 12, MUTED, left=True)
    else:
      self._text(title, self._box(92, 4, width, 42), 20, left=True)

  def _list(self, box, entries):
    """Scrollable rows of (key, height, draw, callback). A row without a callback is a heading."""
    view, gap = self._box(*box), 5 * self.sy
    tops, bottom = [], 0.
    for _, height, _, _ in entries:
      tops.append(bottom)
      bottom += height * self.sy + gap
    content = max(0., bottom - gap)
    room = max(0., content - view.height)
    if self.reveal:
      top = next((top for top, entry in zip(tops, entries, strict=True) if entry[0] == "row-" + self.reveal), 0.)
      self.scroll.set_offset(-min(max(0., top - 66 * self.sy), room))
      self.reveal = ""
    offset = self.scroll.update(view, rl.Rectangle(view.x, view.y, view.width, content))
    width = view.width - (8 * self.sx if room else 0)
    rl.begin_scissor_mode(int(view.x), int(view.y), int(view.width), int(view.height))
    for top, (key, height, draw, callback) in zip(tops, entries, strict=True):
      rect = rl.Rectangle(view.x, view.y + top + offset, width, height * self.sy)
      y, end = max(rect.y, view.y), min(rect.y + rect.height, view.y + view.height)
      if end - y < 1:
        continue
      draw(rect, self.is_pressed and key == self.pressed)
      if callback:
        self.targets[key] = (rl.Rectangle(rect.x, y, width, end - y), callback)
    rl.end_scissor_mode()
    if room:
      size = view.height * view.height / content
      y = view.y + (view.height - size) * min(max(-offset / room, 0.), 1.)
      rl.draw_rectangle_rounded(rl.Rectangle(view.x + view.width - 4 * self.sx, y, 4 * self.sx, size), 1, 8, SLATE)

  def _row(self, rect, pressed, label="", detail="", color=PANEL, keys=()):
    rl.draw_rectangle_rounded(rect, 0.35, 12, ACTIVE if pressed else color)
    text_color = rl.BLACK if color is AMBER and not pressed else rl.WHITE
    x, right = rect.x + 12 * self.sx, rect.x + rect.width - 8 * self.sx
    for key in reversed(keys[:3]):
      name = {"SELECT": "SEL", "START": "STA"}.get(key, key) if self.profile == "zero2" else self._label(key)
      width = (24 if key in DIRECTIONS or len(name) == 1 else 10 + 7 * len(name)) * self.sx
      chip = rl.Rectangle(right - width, rect.y + rect.height / 2 - 12 * self.sy, width, 24 * self.sy)
      fill = self._color(self.bindings[key])
      rl.draw_rectangle_rounded(chip, 1, 12, fill)
      self._symbol(key, name, chip, 12, rl.BLACK if fill is AMBER else rl.WHITE)
      right -= width + 4 * self.sx
    lines = [(label, 16, text_color)] + ([(detail, 12, text_color if color is not PANEL else MUTED)] if detail else [])
    height = rect.height / len(lines)
    for i, (text, size, ink) in enumerate(lines):
      # Pull two lines together so they read as one row.
      nudge = (3 if i == 0 else -3) * self.sy if detail else 0
      self._text(text, rl.Rectangle(x, rect.y + i * height + nudge, right - x, height), size, ink, left=True)

  def _heading(self, text, rect, _pressed):
    self._text(text, rect, 14, MUTED, left=True)

  def _rows(self, items, box=(8, 52, 520, 184)):
    self._list(box, [("row-" + key, 42, partial(self._row, label=label, detail=detail, color=ACTIVE if selected else PANEL), callback)
                     for key, label, detail, callback, selected in items])

  def _symbol(self, key, label, rect, size, color=rl.WHITE):
    if key not in DIRECTIONS:
      self._text(label, rect, size, color)
      return
    dx, dy = DIRECTIONS[key]
    x, y, scale = rect.x + rect.width / 2, rect.y + rect.height / 2, min(self.sx, self.sy) * size / 17
    for side in (-7, 7):
      rl.draw_line_ex(rl.Vector2(x + dx * 4 * scale, y + dy * 4 * scale),
                      rl.Vector2(x + (side * dy - dx * 3) * scale, y + (side * dx - dy * 3) * scale), 3 * scale, color)

  @staticmethod
  def _color(action):
    return GROUP_COLORS.get(ACTIONS[action].group, SLATE) if action in ACTIONS else INK

  def _home(self):
    self._header(tr("Controllers"), gui_app.pop_widget)
    if parked():
      self._button("enabled", tr("On") if self.on else tr("Off"), self._box(400, 5, 128, 40), self._toggle, ACTIVE if self.on else PANEL)
    if not self.on:
      self._text(tr("Turn on controllers to pair and assign buttons.") if parked() else tr("Park to turn on controllers."), self._box(12, 96, 512, 48))
      return
    items = [("pair", tr("Pair a controller"), "", self._scan, False)] if parked() else []
    for address, name in self.devices.items():
      state = tr("Connected") if address in self.status.get("connected", []) else tr("Offline")
      items.append((address, name[:40], f"{state} - {address[-5:]}", partial(self._select, address), address == self.active))
    error = self.status.get("error")
    self._rows(items, (8, 52, 520, 138 if error or not self.devices else 184))
    if error:
      self._text(error, self._box(8, 195, 520, 41), 15, ACCENT)
    elif not self.devices:
      hint = tr("Put your controller in pairing mode before scanning.") if parked() else tr("Park to pair a controller.")
      self._text(hint, self._box(8, 195, 520, 41), 15, ACCENT)

  def _scan_list(self):
    self._header(tr("Pair a controller"), partial(self._goto, "home"))
    state = self.status.get("state")
    if state == "scanning":
      self._text(tr("Scanning..."), self._box(390, 5, 138, 40), 16, ACCENT)
      items = [(addr, name[:40], addr, partial(self._request, "pair", addr), False)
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

  def _pad(self, bindings, callback=None):
    if self.profile == "zero2":
      rl.draw_rectangle_rounded(self._box(12, 86, 289, 143), 0.75, 20, SHELL)
      rl.draw_rectangle_rounded(self._box(71, 103, 11, 108), 1, 8, INK)
      rl.draw_rectangle_rounded(self._box(22, 150, 108, 12), 1, 8, INK)
      for key, (x, y) in ZERO2.items():
        shoulder = key in ("L", "R")
        w, h = (83, 35) if shoulder else (37, 37)
        label = {"SELECT": "SEL", "START": "STA"}.get(key, key)
        self._key(key, label, self._box(x - w / 2, y - h / 2, w, h), 12 if len(label) > 1 else 17, 0.6 if shoulder else 1.0, bindings, callback)
    else:
      for i, key in enumerate(BUTTONS):
        self._key(key, self._label(key), self._box(9 + i % 4 * 76, 54 + i // 4 * 46, 70, 40), 14, 0.35, bindings, callback)

  def _key(self, key, label, rect, size, radius, bindings, callback):
    color = self._color(bindings.get(key))
    edge, line = (3, rl.WHITE) if key == self.button else (1, OUTLINE if color is INK else color)
    dx, dy = edge * self.sx, edge * self.sy
    rl.draw_rectangle_rounded(rl.Rectangle(rect.x - dx, rect.y - dy, rect.width + 2 * dx, rect.height + 2 * dy), radius, 12, line)
    if self.is_pressed and self.pressed == "key-" + key:
      color = ACTIVE
    rl.draw_rectangle_rounded(rect, radius, 12, color)
    self._symbol(key, label, rect, size, rl.BLACK if color is AMBER else rl.WHITE)
    if callback:
      self.targets["key-" + key] = (rect, partial(callback, key))

  def _button_name(self, key):
    if key in DIRECTIONS:
      return {"UP": tr("D-pad up"), "DOWN": tr("D-pad down"), "LEFT": tr("D-pad left"), "RIGHT": tr("D-pad right")}[key]
    return self._label(key).title()

  def _stop_button(self):
    self._button("stop", tr("Stop ({}s)").format(max(0, math.ceil(self.until - time.monotonic()))), self._box(312, 185, 216, 45),
                 partial(self._goto, "map"), ACTIVE)

  def _map(self):
    if self.testing:
      self._header(PROFILES[self.profile], partial(self._goto, "map"), tr("Trying buttons. Nothing happens in the car."), 430)
      self._pad(self.bindings)
      action = ACTIONS.get(self.bindings.get(self.button, ""))
      if self.button:
        self._text(self._button_name(self.button), self._box(312, 60, 216, 26), 16, MUTED)
        self._text(action.label if action else tr("Not used"), self._box(312, 88, 216, 36), 25)
        self._text(action.help if action else "", self._box(312, 126, 216, 24), 13)
      else:
        self._text(tr("Press any button"), self._box(312, 88, 216, 36), 21)
      self._stop_button()
      return
    connected = self.address == self.active and self.address in self.status.get("connected", [])
    self._header(PROFILES[self.profile], partial(self._goto, "home"),
                 tr("Tap a button to change it") if connected else tr("Not connected"), 212)
    self._button("setup", tr("Quick setup"), self._box(312, 5, 126, 40), partial(self._goto, "setup"), size=16)
    self._button("more", tr("More"), self._box(444, 5, 84, 40), partial(self._goto, "more"), size=16)
    self._pad(self.bindings, self._pick)
    self._text(tr("What your buttons do"), self._box(314, 49, 214, 20), 14, MUTED, left=True)
    entries = []
    for name, action in ACTIONS.items():
      keys = [key for key in (ZERO2_BUTTONS if self.profile == "zero2" else BUTTONS) if self.bindings.get(key) == name]
      if keys:
        entries.append(("row-" + name, 40, partial(self._row, label=action.label, keys=keys), partial(self._pick, keys[0])))
    if entries:
      self._list((312, 72, 216, 164), entries)
    else:
      self._text(tr("Nothing yet. Try Quick setup."), self._box(312, 120, 216, 40), 15)

  def _render_pick(self):
    done = partial(self._goto, "map")
    self._header(self._button_name(self.button), done, tr("Choose what it does"), 212)
    self._button("done", tr("Done"), self._box(444, 5, 84, 40), done, ACTIVE)
    self._pad(self.bindings, self._pick)
    current, group, entries = self.bindings.get(self.button, ""), "", []
    for name, action in ACTIONS.items():
      if action.group != group:
        group = action.group
        entries.append(("", 18, partial(self._heading, group), None))
      color = self._color(name) if name == current else PANEL
      entries.append(("row-" + name, 44, partial(self._row, label=action.label, detail=action.help, color=color), partial(self._assign, name)))
    # Clearing a button should not need a scroll to the end.
    entries.insert(0, ("row-", 36, partial(self._row, label=tr("Not used"), color=PANEL if current else SLATE), partial(self._assign, "")))
    self._list((312, 50, 216, 186), entries)

  def _render_setup(self):
    self._header(tr("Quick setup"), partial(self._goto, "map"), width=430)
    self._pad(SUGGESTED)
    lines = [(tr("Up and down"), tr("Speed")), (tr("Left and right"), tr("Turn signals")),
             (self._label("B"), tr("Cancel signal")), (self._label("Y"), tr("Bookmark"))]
    for i, (key, action) in enumerate(lines):
      self._text(key, self._box(314, 52 + i * 25, 104, 24), 14, MUTED, left=True)
      self._text(action, self._box(420, 52 + i * 25, 108, 24), 15, left=True)
    self._text(tr("Replaces your current buttons."), self._box(314, 156, 214, 22), 13, MUTED, left=True)
    self._button("apply", tr("Use this layout"), self._box(312, 185, 216, 45), self._use_suggested, ACTIVE)

  def _render_fix(self):
    learning = self.testing == "learn"
    self._header(tr("Fix a wrong button"), partial(self._goto, "map" if learning else "more"), width=430)
    self._pad(self.bindings, None if learning else self._fix)
    if learning:
      self._text(tr("On your controller, press"), self._box(312, 72, 216, 28), 15, MUTED)
      self._text(self._button_name(self.button), self._box(312, 102, 216, 40), 25)
      self._stop_button()
    else:
      self._text(tr("In the picture, tap the"), self._box(312, 100, 216, 24), 15)
      self._text(tr("button that is wrong."), self._box(312, 124, 216, 24), 15)

  def _render_more(self):
    self._header(tr("More"), partial(self._goto, "map"))
    items = [("try", tr("Try buttons"), tr("See what each one does without doing it"), self._try),
             ("fix", tr("Fix a wrong button"), tr("If pressing A lights up B, for example"), partial(self._goto, "fix"))]
    if parked():
      items.append(("pair", tr("Pair another controller"), "", self._scan))
    items += [("profiles", tr("Change controller type"), tr("Clears your buttons"), partial(self._goto, "profiles")),
              ("reset", tr("Clear all buttons"), "", partial(self._goto, "reset"))]
    if parked():
      items.append(("forget", tr("Forget this controller"), "", partial(self._goto, "forget")))
    self._rows([(*item, False) for item in items])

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
    elif self.page == "pick":
      self._render_pick()
    elif self.page == "setup":
      self._render_setup()
    elif self.page == "fix":
      self._render_fix()
    elif self.page == "more":
      self._render_more()
    elif self.page in ("choose", "profiles"):
      self._header(tr("Which controller is it?") if self.page == "choose" else tr("Change controller type"),
                   partial(self._goto, "home" if self.page == "choose" else "more"))
      self._rows([(key, label, "", partial(self._reset, key), False) for key, label in PROFILES.items()])
    elif self.page in ("reset", "forget"):
      self._header(tr("Confirm"), partial(self._goto, "more"))
      forget = self.page == "forget"
      self._text(tr("Forget this controller?") if forget else tr("Clear all buttons and button fixes?"), self._box(8, 70, 520, 56))
      self._button("confirm", tr("Forget") if forget else tr("Clear"), self._box(138, 150, 260, 56),
                   self._forget if forget else partial(self._reset, self.profile), DANGER)
