"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Adapted for this fork from zoompilot's Jetlink models control.

The user's say over the Jetlink setting, shared by the mici and tici models panels:
Off, USB (a Jetson, a Linux PC or a Mac) or iOS (an iPhone), stored as an
index into the adapter's MODES. The small model is picked as ever: manager
runs whichever modeld that bundle needs and the link joins it, so the setting
never changes which modeld runs.
"""
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.jetlink_adapter import KEYS, MODES
from openpilot.system.ui.lib.multilang import tr

LINK_MODE_TITLES = {"off": "Off", "usb": "USB", "ios": "iOS"}


def link_mode() -> str:
  """The setting as stored, one of MODES: the panel shows it even when
  jetlink cannot run, so a link that will not start can be turned off."""
  index = ui_state.params.get(KEYS.link, return_default=True)
  return MODES[index] if isinstance(index, int) and 0 <= index < len(MODES) else "off"


def link_toggle_meaningful() -> bool:
  """Offered wherever jetlink is checked out, except beside a chestnut, which
  runs the big model itself; and while the setting is on, whatever else.
  Presence cannot be the gate: with the link off there is no gadget for a
  Jetson to enumerate, so the toggle that turns it on would wait for the
  thing it enables."""
  if link_mode() != "off":
    return True
  return not ui_state.chestnut_present and ui_state.jetlink is not None


def link_status() -> str:
  """One line under the toggle: what is on the comma's USB-C port right now."""
  jetlink = ui_state.jetlink
  if link_mode() == "wifi":
    return tr("Jetlink over {}, set over SSH.").format(jetlink.transport if jetlink is not None else "Wi-Fi")
  port = jetlink.port_state if jetlink is not None else None
  if port == "connected" and jetlink is not None:
    return f"{tr('Jetlink connected:')} {jetlink.transport}."
  return {"empty": tr("Nothing on the USB port."), "device": tr("A device is on the USB port.")}.get(port, "")


def standin_model() -> str | None:
  """The big model jetlink drives while the pick is still being downloaded or prepared."""
  return None if ui_state.chestnut_present else getattr(ui_state.jetlink, "standin", None)
