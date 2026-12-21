"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Adapted for this fork from zoompilot's accelerator events.

Onroad events for a Jetlink host that joins mid-drive: jetlink's swap events
read off this fork's messages, and their flags raised as this fork's events.
With no jetlink on the device there are none.
"""
import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import Events, EventName
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

EventNameSP = custom.OnroadEventSP.EventName

# jetlink's lengths (events.OFFER_S, HANDBACK_S, SWITCHING_S) in selfdrived's
# ticks, for the tests; written out, as selfdrived starts without jetlink
OFFER_TICKS = round(3. / DT_CTRL)
HANDBACK_TICKS = round(5. / DT_CTRL)
SWITCHING_TICKS = round(1. / DT_CTRL)


class AcceleratorEvents:
  # An accelerator is optional: its daemon exiting costs the big model, never
  # engagement. manager restarts jetlinkd, and a dead link owner must not be
  # processNotRunning for the whole drive
  OPTIONAL_PROCESSES = frozenset({jetlink_adapter.OWNER})

  def __init__(self):
    # jetlink's tracker, behind the hooks' net; None without jetlink
    self.swap = jetlink_adapter.swap_events(DT_CTRL)
    self._model_valid = False

  @property
  def settling(self) -> bool:
    """Within a second of the big model swapping in or handing back."""
    return self._model_valid and self.swap is not None and self.swap.settling

  def update(self, sm: messaging.SubMaster, in_control: bool, events: Events, events_sp: EventsSP) -> None:
    """`in_control`: openpilot or MADS is engaged, MADS even while its lateral
    is paused, the rule the adapter's swap gate waits on (Adapter.engaged)."""
    if self.swap is None:
      return
    # A missing frame is not a handback. Keep the last model identity, but
    # don't let the swap warmup mask a communication fault during the gap.
    self._model_valid = sm.seen['modelV2'] and sm.alive['modelV2'] and sm.valid['modelV2']
    if not self._model_valid:
      return
    fresh = sm.seen['modelDataV2SP'] and sm.alive['modelDataV2SP'] and sm.valid['modelDataV2SP']
    big = sm['modelV2'].big
    state = sm['modelDataV2SP'].acceleratorState or 'none'
    flags = self.swap.update(fresh, big, in_control, state=str(state))
    if flags.offer:
      events_sp.add(EventNameSP.bigModelAvailable)
    if flags.link_lost and not big:
      events_sp.add(EventNameSP.bigModelLinkLost)
    if flags.no_entry or flags.chime:
      # the native block's chime on the swap waits for the end of the second,
      # when it means the driver can engage
      events_sp.remove(EventNameSP.bigModelReady)
    if flags.no_entry:
      # upstream's no-entry for a big model that is not ready to drive.
      # Native, since the main state machine reads only native events
      events.add(EventName.bigModelLoading)
    if flags.chime:
      events_sp.add(EventNameSP.bigModelReady)
