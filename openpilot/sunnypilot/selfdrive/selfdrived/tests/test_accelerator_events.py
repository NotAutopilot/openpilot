from types import SimpleNamespace

import pytest

from openpilot.cereal import custom, log
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.accelerator_events import AcceleratorEvents, SWITCHING_TICKS
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP


class ModelStreams(dict):
  def __init__(self):
    super().__init__(modelV2=SimpleNamespace(big=True), modelDataV2SP=SimpleNamespace(acceleratorState='running'))
    self.seen = dict.fromkeys(self, True)
    self.alive = self.seen.copy()
    self.valid = self.seen.copy()


def tick(tracker, sm, engaged=True):
  events, events_sp = Events(), EventsSP()
  tracker.update(sm, engaged, events, events_sp)
  return events.names, events_sp.names


@pytest.mark.parametrize('health', ['alive', 'valid'])
def test_model_loss_is_not_a_handback(health):
  sm = ModelStreams()
  tracker = AcceleratorEvents()
  lost = custom.OnroadEventSP.EventName.bigModelLinkLost
  for _ in range(SWITCHING_TICKS + 1):
    tick(tracker, sm, engaged=False)

  getattr(sm, health)['modelV2'] = False
  sm.alive['modelDataV2SP'] = False
  assert lost not in tick(tracker, sm)[1]
  assert not tracker.settling

  # Recovery on the same model should not start another swap or warmup.
  getattr(sm, health)['modelV2'] = True
  events, events_sp = tick(tracker, sm)
  assert log.OnroadEvent.EventName.bigModelLoading not in events
  assert lost not in events_sp
  assert not tracker.settling

  # A valid local frame confirms fallback even if the auxiliary stream is late.
  sm['modelV2'].big = False
  assert lost in tick(tracker, sm)[1]
  assert tracker.settling
  sm.alive['modelV2'] = False
  assert lost not in tick(tracker, sm)[1]
  assert not tracker.settling
