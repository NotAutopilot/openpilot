import unittest
from unittest.mock import MagicMock, patch

from openpilot.cereal import custom, log
from opendbc.car import structs
from opendbc.car.tesla.preap.sp.platform import PREAP_FLAG_COOPERATIVE_STEERING
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.mads.mads import COOP_GRANT_TIMEOUT_US, ModularAssistiveDrivingSystem

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
GearShifter = structs.CarState.GearShifter


class FakeSM(dict):
  def __init__(self, panda):
    super().__init__({"pandaStates": [panda]})
    self.updated = {"pandaStates": True}
    self.panda_valid = True

  def all_checks(self, services):
    return self.panda_valid and services == ["pandaStates"]


def make_mads(*, cooperative=True):
  CP = structs.CarParams()
  CP.brand = "tesla"
  CP.carFingerprint = "TESLA_MODEL_S_PREAP"
  safety = structs.CarParams.SafetyConfig()
  safety.safetyModel = structs.CarParams.SafetyModel.teslaPreap
  safety.safetyParam = PREAP_FLAG_COOPERATIVE_STEERING if cooperative else 0
  CP.safetyConfigs = [safety]
  CP_SP = structs.CarParamsSP()
  CP_SP.madsCapabilityContractVersion = 1
  CP_SP.madsRequired = True
  CP_SP.madsMainCruiseInputKind = structs.CarParamsSP.MadsMainCruiseInputKind.momentary
  sd = MagicMock()
  sd.CP = CP
  sd.CP_SP = CP_SP
  sd.params.get_bool.side_effect = lambda k: k == "Mads"
  sd.events = Events()
  sd.events_sp = EventsSP()
  sd.enabled = False
  sd.initialized = True
  sd.cs_fresh = True
  sd.CS_prev = structs.CarState()
  sd.state_machine.current_alert_types = []
  sd.state_machine.soft_disable_timer = 100
  ps = log.PandaState.new_message(safetyModel="teslaPreap", safetyParam=safety.safetyParam, controlsAllowedLateral=True)
  sd.sm = FakeSM(ps)
  cs = structs.CarState()
  cs.gearShifter = GearShifter.drive
  cs.vEgo = 10.0
  cs.cruiseState.available = True
  return ModularAssistiveDrivingSystem(sd), sd, cs, ps


class TestPreAPCooperativeSteering(unittest.TestCase):
  def setUp(self):
    self.clock = self.enterContext(patch("openpilot.sunnypilot.mads.mads._mono_us", return_value=0))

  def test_waits_for_new_grant_before_engage_or_chime(self):
    mads, sd, cs, ps = make_mads()
    sd.sm.updated["pandaStates"] = False
    sd.events_sp.add(EventNameSP.lkasEnable)
    mads.update(cs)
    self.assertEqual(mads.state_machine.state, State.disabled)
    self.assertFalse(sd.events_sp.has(EventNameSP.lkasEnable))
    sd.sm.updated["pandaStates"] = True
    ps.controlsAllowedLateral = False
    for elapsed in (50_000, 150_000):
      self.clock.return_value = elapsed
      mads.update(cs)
      self.assertFalse(mads.enabled or mads.active)
      self.assertFalse(sd.events_sp.has(EventNameSP.lkasDisable))
      self.assertNotIn(ET.ENABLE, sd.state_machine.current_alert_types)

    self.clock.return_value = COOP_GRANT_TIMEOUT_US - 1
    ps.controlsAllowedLateral = True
    mads.update(cs)
    self.assertTrue(mads.enabled and mads.active)
    self.assertTrue(sd.events_sp.has(EventNameSP.lkasEnable))
    self.assertIn(ET.ENABLE, sd.state_machine.current_alert_types)

  def test_delayed_grant_during_override_then_loss(self):
    mads, sd, cs, ps = make_mads()
    cs.steeringPressed = True
    sd.events.add(EventName.steerOverride)
    sd.events_sp.add(EventNameSP.lkasEnable)
    ps.controlsAllowedLateral = False
    mads.update(cs)
    self.assertFalse(mads.enabled)
    self.clock.return_value = 150_000
    ps.controlsAllowedLateral = True
    mads.update(cs)
    self.assertEqual(mads.state_machine.state, State.overriding)
    sd.events_sp.clear()
    ps.controlsAllowedLateral = False
    mads.update(cs)
    self.assertTrue(sd.events_sp.has(EventNameSP.lkasDisable))
    self.assertEqual(mads.state_machine.state, State.disabled)

  def test_late_grant_needs_new_pull(self):
    mads, sd, cs, ps = make_mads()
    ps.controlsAllowedLateral = False
    sd.events_sp.add(EventNameSP.lkasEnable)
    mads.update(cs)
    self.clock.return_value = COOP_GRANT_TIMEOUT_US
    ps.controlsAllowedLateral = True
    mads.update(cs)
    self.assertTrue(sd.events_sp.has(EventNameSP.controlsMismatchLateral))
    self.assertFalse(mads.enabled or mads.active)
    sd.events.add(EventName.buttonEnable)
    sd.events_sp.clear()
    mads.update(cs)
    self.assertFalse(mads.enabled or mads.active)
    sd.events.clear()
    sd.events_sp.add(EventNameSP.lkasEnable)
    mads.update(cs)
    self.assertTrue(mads.active)

  def test_pending_pull_is_revoked_before_grant(self):
    for reason in ("cancel", "stale", "takeover", "door", "no_entry", "dm", "missing", "wrong_primary"):
      with self.subTest(reason=reason):
        mads, sd, cs, ps = make_mads()
        ps.controlsAllowedLateral = False
        sd.events_sp.add(EventNameSP.lkasEnable)
        mads.update(cs)
        ps.controlsAllowedLateral = True
        cs.doorOpen = reason == "door"
        cs.steeringDisengage = reason == "takeover"
        sd.sm.panda_valid = reason != "stale"
        if reason == "cancel":
          sd.events_sp.add(EventNameSP.lkasDisable)
        elif reason == "no_entry":
          sd.events.add(EventName.bigModelLoading)
        elif reason == "dm":
          sd.events.add(EventName.driverDistracted3)
        elif reason == "missing":
          sd.sm["pandaStates"] = []
        elif reason == "wrong_primary":
          sd.sm["pandaStates"].insert(0, log.PandaState.new_message(safetyModel="noOutput"))
        mads.update(cs)
        self.assertFalse(mads.enabled or mads.active)
        sd.events.clear()
        sd.events_sp.clear()
        sd.sm = FakeSM(ps)
        cs.doorOpen = cs.steeringDisengage = False
        mads.update(cs)
        self.assertFalse(mads.enabled or mads.active)

  def test_inhibited_pull_is_not_queued(self):
    mads, sd, cs, ps = make_mads()
    ps.steeringControlInhibited = True
    sd.events_sp.add(EventNameSP.lkasEnable)
    mads.update(cs)
    self.assertFalse(mads.enabled)
    self.assertFalse(sd.events_sp.has(EventNameSP.lkasEnable))
    ps.steeringControlInhibited = False
    mads.update(cs)
    self.assertFalse(mads.enabled)

  def test_takeover_and_faults_require_new_pull(self):
    for reason in ("host", "panda", "stale", "mode", "inhibit", "gear", "door", "stale_cs", "epas", "dm", "immediate"):
      with self.subTest(reason=reason):
        mads, sd, cs, ps = make_mads()
        cs.steeringPressed = True
        sd.events_sp.add(EventNameSP.lkasEnable)
        mads.update(cs)
        self.assertTrue(mads.active)
        sd.events_sp.clear()
        cs.steeringDisengage = reason == "host"
        cs.steerFaultTemporary = reason == "epas"
        cs.doorOpen = reason == "door"
        cs.gearShifter = GearShifter.reverse if reason == "gear" else GearShifter.drive
        ps.controlsAllowedLateral = reason != "panda"
        ps.safetyParam = 0 if reason == "mode" else PREAP_FLAG_COOPERATIVE_STEERING
        ps.steeringControlInhibited = reason == "inhibit"
        sd.sm.panda_valid = reason != "stale"
        sd.cs_fresh = reason != "stale_cs"
        if reason == "dm":
          sd.events.add(EventName.driverUnresponsive3)
        elif reason == "immediate":
          sd.events.add(EventName.steerUnavailable)
        mads.update(cs)
        self.assertTrue(sd.events_sp.has(EventNameSP.lkasDisable))
        self.assertFalse(mads.enabled)
        self.assertFalse(sd.events_sp.has(EventNameSP.silentLkasDisable))
        sd.events.clear()
        sd.events_sp.clear()
        cs.steeringDisengage = cs.steerFaultTemporary = cs.doorOpen = False
        cs.gearShifter = GearShifter.drive
        ps.safetyParam = PREAP_FLAG_COOPERATIVE_STEERING
        ps.steeringControlInhibited = False
        ps.controlsAllowedLateral = True
        sd.sm.panda_valid = sd.cs_fresh = True
        mads.update(cs)
        self.assertFalse(mads.enabled)

  def test_takeover_while_brake_paused_prevents_silent_resume(self):
    mads, sd, cs, _ = make_mads()
    sd.events_sp.add(EventNameSP.lkasEnable)
    mads.update(cs)
    sd.events_sp.clear()
    sd.events.add(EventName.brakeHold)
    mads.update(cs)
    self.assertEqual(mads.state_machine.state, State.paused)
    sd.events.clear()
    sd.events_sp.clear()
    cs.steeringDisengage = True
    mads.update(cs)
    self.assertEqual(mads.state_machine.state, State.disabled)
    sd.events_sp.clear()
    cs.steeringDisengage = False
    mads.update(cs)
    self.assertFalse(mads.enabled)

  def test_takeover_beats_simultaneous_brake_hold_without_cooperative_steering(self):
    mads, sd, cs, _ = make_mads(cooperative=False)
    sd.events_sp.add(EventNameSP.lkasEnable)
    mads.update(cs)
    self.assertTrue(mads.active)
    sd.events_sp.clear()
    sd.events.add(EventName.brakeHold)
    sd.events.add(EventName.steerDisengage)
    cs.steeringDisengage = True
    mads.update(cs)
    self.assertEqual(mads.state_machine.state, State.disabled)
    sd.events.clear()
    sd.events_sp.clear()
    cs.steeringDisengage = False
    mads.update(cs)
    self.assertFalse(mads.enabled)

  def test_default_off_standstill_door_hard_disables(self):
    for seatbelt in (False, True):
      with self.subTest(seatbelt=seatbelt):
        mads, sd, cs, ps = make_mads(cooperative=False)
        ps.controlsAllowedLateral = False
        sd.events_sp.add(EventNameSP.lkasEnable)
        mads.update(cs)
        self.assertTrue(mads.active)
        sd.events_sp.clear()
        sd.events.add(EventName.doorOpen)
        if seatbelt:
          sd.events.add(EventName.seatbeltNotLatched)
        cs.doorOpen = cs.standstill = True
        cs.vEgo = 0.0
        mads.update(cs)
        self.assertTrue(sd.events_sp.has(EventNameSP.lkasDisable))
        self.assertFalse(sd.events_sp.has(EventNameSP.silentLkasDisable))
        self.assertEqual(mads.state_machine.state, State.disabled)

  def test_non_preap_standstill_door_still_pauses(self):
    mads, sd, cs, _ = make_mads(cooperative=False)
    sd.CP.brand = "honda"
    sd.CP.carFingerprint = "HONDA_CIVIC"
    sd.events_sp.add(EventNameSP.lkasEnable)
    mads.update(cs)
    sd.events_sp.clear()
    sd.events.add(EventName.doorOpen)
    cs.doorOpen = cs.standstill = True
    cs.vEgo = 0.0
    mads.update(cs)
    self.assertTrue(sd.events_sp.has(EventNameSP.silentLkasDisable))
    self.assertFalse(sd.events_sp.has(EventNameSP.lkasDisable))
    self.assertEqual(mads.state_machine.state, State.paused)


if __name__ == "__main__":
  unittest.main()
