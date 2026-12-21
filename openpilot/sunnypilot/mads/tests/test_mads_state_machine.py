"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""


from unittest.mock import patch

from opendbc.car.tesla.values import CAR
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.mads.state import StateMachine, SOFT_DISABLE_TIME
from openpilot.selfdrive.selfdrived.events import ET, NormalPermanentAlert, Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP, EVENTS_SP
from openpilot.common.test import OpenpilotTestCase

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventNameSP = custom.OnroadEventSP.EventName

# The event types that maintain the current state
MAINTAIN_STATES = {State.enabled: (None,), State.disabled: (None,), State.softDisabling: (ET.SOFT_DISABLE,),
                   State.paused: (None,), State.overriding: (ET.OVERRIDE_LATERAL,)}
ALL_STATES = (State.schema.enumerants.values())
# The event types checked in DISABLED section of state machine
ENABLE_EVENT_TYPES = (ET.ENABLE, ET.OVERRIDE_LATERAL)


def make_event(event_types):
  event = {}
  for ev in event_types:
    event[ev] = NormalPermanentAlert("alert")
  EVENTS_SP[0] = event  # type: ignore[assignment] # ty: ignore[invalid-assignment]
  return 0


class MockMADS:
  def __init__(self, mocker):
    self.selfdrive = mocker.MagicMock()
    self.selfdrive.state_machine = mocker.MagicMock()
    self.selfdrive.events = Events()
    self.selfdrive.events_sp = EventsSP()


class TestMADSStateMachine(OpenpilotTestCase):
  def setup_method(self):
    mocker = self._fixture("mocker")
    # Synthetic event 0 must not replace lkasEnable for later tests.
    self.enterContext(patch.dict(EVENTS_SP))
    self.mads = MockMADS(mocker)
    self.state_machine = StateMachine(self.mads)
    self.events = self.mads.selfdrive.events
    self.events_sp = self.mads.selfdrive.events_sp
    self.mads.selfdrive.state_machine.soft_disable_timer = int(SOFT_DISABLE_TIME / DT_CTRL)

  def clear_events(self):
    self.events.clear()
    self.events_sp.clear()

  def test_immediate_disable(self):
    for state in ALL_STATES:
      for et in MAINTAIN_STATES[state]:
        self.events_sp.add(make_event([et, ET.IMMEDIATE_DISABLE]))
        self.state_machine.state = state
        self.state_machine.update()
        assert State.disabled == self.state_machine.state
        self.clear_events()

  def test_user_disable(self):
    for state in ALL_STATES:
      for et in MAINTAIN_STATES[state]:
        self.events_sp.add(make_event([et, ET.USER_DISABLE]))
        self.state_machine.state = state
        self.state_machine.update()
        assert State.disabled == self.state_machine.state
        self.clear_events()

  def test_user_disable_to_paused(self):
    paused_events = (EventNameSP.silentLkasDisable, )
    for state in ALL_STATES:
      for et in MAINTAIN_STATES[state]:
        self.events_sp.add(make_event([et, ET.USER_DISABLE]))
        for en in paused_events:
          self.events_sp.add(en)
          self.state_machine.state = state
          self.state_machine.update()
          final_state = State.paused if self.events_sp.has(en) and state != State.disabled else State.disabled
          assert self.state_machine.state == final_state
          self.clear_events()

  def test_soft_disable(self):
    for state in ALL_STATES:
      for et in MAINTAIN_STATES[state]:
        self.events_sp.add(make_event([et, ET.SOFT_DISABLE]))
        self.state_machine.state = state
        self.state_machine.update()
        assert self.state_machine.state == State.disabled if state == State.disabled else State.softDisabling
        self.clear_events()

  def test_soft_disable_timer(self):
    self.state_machine.state = State.enabled
    self.events_sp.add(make_event([ET.SOFT_DISABLE]))
    self.state_machine.update()
    for _ in range(int(SOFT_DISABLE_TIME / DT_CTRL)):
      assert self.state_machine.state == State.softDisabling
      self.mads.selfdrive.state_machine.soft_disable_timer -= 1
      self.state_machine.update()

    assert self.state_machine.state == State.disabled
    self.clear_events()

  def test_no_entry(self):
    for et in ENABLE_EVENT_TYPES:
      self.events_sp.add(make_event([ET.NO_ENTRY, et]))
      self.state_machine.update()
      assert self.state_machine.state == State.disabled
      self.clear_events()

  def test_preap_model_loading_takes_priority_over_brake_hold(self):
    self.mads.selfdrive.CP.carFingerprint = CAR.TESLA_MODEL_S_PREAP
    self._begin_step(long_active=False)
    self.events.add(log.OnroadEvent.EventName.bigModelLoading)
    self.events_sp.add(EventNameSP.silentBrakeHold)
    self.events_sp.add(EventNameSP.lkasEnable)
    assert self.state_machine.update() == (False, False)
    assert ET.NO_ENTRY in self.mads.selfdrive.state_machine.current_alert_types

  def test_preap_brake_hold_preserves_pause_across_model_loading(self):
    self.mads.selfdrive.CP.carFingerprint = CAR.TESLA_MODEL_S_PREAP
    self.events_sp.add(EventNameSP.silentBrakeHold)
    self.events_sp.add(EventNameSP.lkasEnable)
    assert self.state_machine.update() == (True, False)
    self.clear_events()
    self.events.add(log.OnroadEvent.EventName.bigModelLoading)
    self.events_sp.add(EventNameSP.silentLkasEnable)
    assert self.state_machine.update() == (True, False)
    self.clear_events()
    self.events_sp.add(EventNameSP.silentLkasEnable)
    assert self.state_machine.update() == (True, True)

  def test_non_preap_model_loading_allows_paused_entry(self):
    self.mads.selfdrive.CP.carFingerprint = CAR.TESLA_MODEL_3
    self.events.add(log.OnroadEvent.EventName.bigModelLoading)
    self.events_sp.add(EventNameSP.lkasEnable)
    assert self.state_machine.update() == (True, False)

  def test_no_entry_paused(self):
    self.state_machine.state = State.paused
    self.events_sp.add(make_event([ET.NO_ENTRY]))
    self.state_machine.update()
    assert self.state_machine.state == State.paused
    self.clear_events()

  def test_override_lateral(self):
    self.state_machine.state = State.enabled
    self.events_sp.add(make_event([ET.OVERRIDE_LATERAL]))
    self.state_machine.update()
    assert self.state_machine.state == State.overriding
    self.clear_events()

  def test_paused_to_enabled(self):
    self.state_machine.state = State.paused
    self.events_sp.add(make_event([ET.ENABLE]))
    self.state_machine.update()
    assert self.state_machine.state == State.enabled
    self.clear_events()

  def test_maintain_states(self):
    for state in ALL_STATES:
      for et in MAINTAIN_STATES[state]:
        self.state_machine.state = state
        self.events_sp.add(make_event([et]))
        self.state_machine.update()
        assert self.state_machine.state == state
        self.clear_events()

  def _begin_step(self, *, long_active: bool):
    self.mads.selfdrive.enabled = long_active
    self.mads.selfdrive.state_machine.current_alert_types = [ET.PERMANENT]

  def test_paused_to_enabled_appends_enable_while_long_active(self):
    self._begin_step(long_active=True)
    self.state_machine.state = State.paused
    self.events_sp.add(EventNameSP.silentLkasEnable)
    self.state_machine.update()
    assert self.state_machine.state == State.enabled
    assert ET.ENABLE in self.mads.selfdrive.state_machine.current_alert_types
    self.clear_events()

  def test_disabled_to_enabled_suppresses_enable_while_long_active(self):
    self._begin_step(long_active=True)
    self.state_machine.state = State.disabled
    self.events_sp.add(EventNameSP.lkasEnable)
    self.state_machine.update()
    assert self.state_machine.state == State.enabled
    assert ET.ENABLE not in self.mads.selfdrive.state_machine.current_alert_types
    self.clear_events()

  def test_disabled_to_enabled_appends_enable_when_long_inactive(self):
    self._begin_step(long_active=False)
    self.state_machine.state = State.disabled
    self.events_sp.add(EventNameSP.lkasEnable)
    self.state_machine.update()
    assert self.state_machine.state == State.enabled
    assert ET.ENABLE in self.mads.selfdrive.state_machine.current_alert_types
    self.clear_events()

  def test_paused_resume_does_not_reappend_enable(self):
    self._begin_step(long_active=True)
    self.state_machine.state = State.paused
    self.events_sp.add(EventNameSP.silentLkasEnable)
    self.state_machine.update()
    assert self.state_machine.state == State.enabled
    self._begin_step(long_active=True)
    self.state_machine.update()
    assert self.state_machine.state == State.enabled
    assert ET.ENABLE not in self.mads.selfdrive.state_machine.current_alert_types
    self.clear_events()

  def test_hard_user_disable_from_pause_appends_while_long_active(self):
    self._begin_step(long_active=True)
    self.state_machine.state = State.paused
    self.events_sp.add(EventNameSP.lkasDisable)
    self.state_machine.update()
    assert self.state_machine.state == State.disabled
    assert ET.USER_DISABLE in self.mads.selfdrive.state_machine.current_alert_types
    assert ET.ENABLE not in self.mads.selfdrive.state_machine.current_alert_types
    self.clear_events()

  def test_paused_no_entry_blocks_enable_alert(self):
    self._begin_step(long_active=True)
    self.state_machine.state = State.paused
    self.events_sp.add(EventNameSP.silentLkasEnable)
    self.events_sp.add(EventNameSP.silentBrakeHold)
    self.state_machine.update()
    assert self.state_machine.state == State.paused
    assert ET.ENABLE not in self.mads.selfdrive.state_machine.current_alert_types
    self.clear_events()
