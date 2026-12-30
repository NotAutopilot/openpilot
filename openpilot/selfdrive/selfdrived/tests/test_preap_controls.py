import pytest

from opendbc.car.structs import car
from opendbc.car.tesla.preap.nap_conf import NAPConf
from opendbc.car.tesla.preap.sp.platform import PREAP_FLAG_COOPERATIVE_STEERING
from openpilot.cereal import custom, log, messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.car.preap_enable import PREAP_FINGERPRINT, accept_training
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

SafetyModel = car.CarParams.SafetyModel
State = log.SelfdriveState.OpenpilotState
MadsState = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName


def _publish(params, *, passive, fingerprint=PREAP_FINGERPRINT, dashcam_only=False, model=None, safety_param=3):
  cp = car.CarParams.new_message(brand="tesla", carFingerprint=fingerprint, passive=passive, dashcamOnly=dashcam_only,
                                 openpilotLongitudinalControl=True, pcmCruise=False)
  config = cp.init("safetyConfigs", 1)[0]
  config.safetyModel = model if model is not None else (SafetyModel.noOutput if passive else SafetyModel.teslaPreap)
  config.safetyParam = 0 if passive else safety_param
  params.put("CarParams", cp.to_bytes(), block=True)


@pytest.fixture
def start_selfdrived(monkeypatch):
  with OpenpilotPrefix():
    params = Params()
    params.put_bool("OpenpilotEnabledToggle", True, block=True)
    params.put_bool("Mads", True, block=True)

    def start(*, passive, sample_sockets=False):
      if not passive:
        accept_training(params)
      _publish(params, passive=passive)
      sd = SelfdriveD(CP_SP=custom.CarParamsSP.new_message())
      sd.initialized = True
      if sample_sockets:
        return sd
      sd.cs_fresh = sd.cs_sp_fresh = sd._pedal_messages_valid = True
      cs = car.CarState.new_message(canValid=True, gearShifter="drive")
      cs.cruiseState.available = True
      monkeypatch.setattr(sd, "data_sample", lambda: cs)
      return sd

    yield start


@pytest.fixture
def pedal_cycle(start_selfdrived, monkeypatch):
  sd = start_selfdrived(passive=False, sample_sockets=True)
  monkeypatch.setattr(NAPConf, "pedal_calibrated", property(lambda self: True))
  monkeypatch.setattr(sd.sm, "update", lambda timeout: None)
  for service in sd.sm.services:
    sd.sm.alive[service] = sd.sm.freq_ok[service] = sd.sm.valid[service] = True
  sd.sm.data["deviceState"] = log.DeviceState.new_message(freeSpacePercent=50)
  sd.sm.data["extrinsicsCalibration"] = log.ExtrinsicsCalibration.new_message(calStatus="calibrated")

  now = 0

  def cycle(high, sequence=None, intent="none", *, blocked=False, can_valid=True, cs_valid=True, sp_valid=True,
            sp_offset_ms=0, lateral="none", gas=False):
    nonlocal now
    now += 10_000_000
    cs = messaging.new_message("carState", valid=cs_valid, logMonoTime=now)
    cs.carState.gasPressed = gas
    cs.carState.canValid = can_valid
    cs.carState.gearShifter = "drive"
    cs.carState.cruiseState.available = True
    cs.carState.cruiseState.enabled = True
    cs.carState.enableLongControl = bool(high)
    sp = None
    if sequence is not None:
      sp = messaging.new_message("carStateSP", valid=sp_valid, logMonoTime=now + sp_offset_ms * 1_000_000)
      sp.carStateSP.preapLateralIntent = lateral
      sp.carStateSP.preapIntentSequence = sequence
      sp.carStateSP.preapLongitudinalIntent = intent
    monkeypatch.setattr(messaging, "recv_one", lambda sock: cs if high is not None else None)
    monkeypatch.setattr(messaging, "recv_one_or_none", lambda sock: sp)
    sd.chestnut_loading = blocked
    sd.step()
    return sd

  cycle(False, 0)
  return cycle


@pytest.mark.parametrize("repeated", [False, True])
def test_preap_steering_only_pairs_leading_intent_and_chimes_once(pedal_cycle, repeated):
  sd = pedal_cycle(False, 1, lateral="mainCruiseRequest", gas=True)
  assert sd.mads.enabled and not sd.enabled
  pedal_cycle(False, 2, lateral="mainCruiseRequest", gas=True)
  pedal_cycle(False, 3, "enable", sp_offset_ms=10, gas=True)
  assert not sd.enabled and not sd.events.has(EventName.pedalCruiseEnabled)
  pedal_cycle(True, 3 if repeated else None, "enable", gas=True)
  assert sd.enabled and sd.mads.enabled and sd.events.has(EventName.buttonEnable)
  assert sd.events.has(EventName.pedalCruiseEnabled)
  assert sd.AM.current_alert.alert_text_1 == "Pedal Cruise Engaged"
  assert sd.AM.current_alert.alert_type == "pedalCruiseEnabled/permanent"
  assert sd.AM.current_alert.audible_alert == log.SelfdriveState.AudibleAlert.engage
  pedal_cycle(True, 3, "enable", gas=False)
  assert sd.enabled and not sd.events.has(EventName.buttonEnable)
  assert not sd.events.has(EventName.pedalCruiseEnabled) and not sd.events.has(EventName.pedalCruiseDisabled)
  pedal_cycle(False, 4, "disable")
  assert not sd.enabled and sd.events.has(EventName.pedalCruiseDisabled)


@pytest.mark.parametrize("fault", ["no_entry", "mismatch", "timeout", "invalid", "cancel", "same_time_low"])
def test_preap_unmatched_or_rejected_intent_cannot_chime_or_replay(pedal_cycle, fault):
  offset = {"mismatch": 15, "same_time_low": 0}.get(fault, 10)
  sd = pedal_cycle(False, 1, "enable", sp_offset_ms=offset, blocked=fault == "no_entry")
  assert not sd.enabled and not sd.events.has(EventName.pedalCruiseEnabled)
  if fault == "cancel":
    pedal_cycle(False, 2, "disable")
  else:
    pedal_cycle(None if fault == "timeout" else True, cs_valid=fault != "invalid")
  assert not sd.enabled and not sd.events.has(EventName.pedalCruiseEnabled)
  pedal_cycle(True, 1, "enable")
  assert not sd.enabled and not sd.events.has(EventName.pedalCruiseEnabled)
  pedal_cycle(False, 3, "disable")
  pedal_cycle(True, 4, "enable")
  assert sd.enabled and sd.events.has(EventName.pedalCruiseEnabled)


def test_preap_no_entry_before_delayed_pedal_intent_requires_fresh_pair(pedal_cycle):
  sd = pedal_cycle(True, blocked=True)
  assert sd.events.has(EventName.bigModelLoading) and not sd.enabled
  assert not sd.events.has(EventName.pedalCruiseEnabled)
  pedal_cycle(True, 1, "enable")
  assert not sd.events.has(EventName.bigModelLoading)
  assert not sd.enabled and not sd.events.has(EventName.buttonEnable)
  pedal_cycle(True, 1, "enable")
  assert not sd.enabled
  pedal_cycle(False, 2, "disable")
  pedal_cycle(True)  # A clean carState-first request still tolerates transport skew.
  assert not sd.enabled and not sd.events.has(EventName.pedalCruiseEnabled)
  pedal_cycle(True, 3, "enable")
  assert sd.enabled and sd.events.has(EventName.pedalCruiseEnabled)


def test_preap_intent_before_state_does_not_queue_enable(pedal_cycle):
  sd = pedal_cycle(False, 1, "enable", blocked=True)
  assert not sd.events.has(EventName.buttonEnable)
  pedal_cycle(True, 1, "enable")
  assert not sd.enabled
  pedal_cycle(False, 2, "disable")
  pedal_cycle(True, 3, "enable")
  assert sd.enabled


@pytest.mark.parametrize("invalid", [{"can_valid": False}, {"cs_valid": False}, {"sp_valid": False}])
def test_preap_invalid_low_does_not_rearm_rejected_pedal_request(pedal_cycle, invalid):
  sd = pedal_cycle(True, blocked=True)
  pedal_cycle(False, 0, **invalid)
  pedal_cycle(True, 1, "enable")
  assert not sd.enabled and not sd.events.has(EventName.buttonEnable)


def test_preap_cached_high_cannot_admit_late_pedal_intent(pedal_cycle):
  sd = pedal_cycle(True)
  pedal_cycle(None, 1, "enable")
  assert not sd.enabled
  pedal_cycle(True, 1, "enable")
  assert not sd.enabled


def test_preap_entry_only_block_preserves_active_long_until_cancel(pedal_cycle):
  sd = pedal_cycle(True, 1, "enable")
  assert sd.enabled
  pedal_cycle(True, 1, "enable", blocked=True)
  assert sd.events.has(EventName.bigModelLoading) and sd.enabled
  pedal_cycle(False, 2, "disable", blocked=True)
  assert not sd.enabled


def test_preap_stalk_selects_personality_only_on_movement(start_selfdrived, monkeypatch):
  sd = start_selfdrived(passive=False)
  personality = log.LongitudinalPersonality
  sd.personality = personality.standard

  def sample(position, valid=True):
    cs = car.CarState.new_message(canValid=valid, gearShifter="drive", napStalkFollowDistance=position)
    monkeypatch.setattr(sd, "data_sample", lambda: cs)
    sd.step()

  sample(1)
  assert sd.personality == personality.standard  # First sample is not a turn.
  for position, expected in ((3, personality.relaxed), (2, personality.standard), (1, personality.aggressive)):
    sample(position)
    assert sd.personality == expected
    assert sd.events.has(EventName.personalityChanged)

  sd.personality = personality.standard  # Screen or controller selection while the dial stays still.
  sample(1)
  assert sd.personality == personality.standard
  assert sd.events.has(EventName.personalityChanged)  # Shown once.
  for position in (1, 4, 5, 6, 7, 0, 1):
    sample(position)
    assert sd.personality == personality.standard
    assert not sd.events.has(EventName.personalityChanged)
  sample(2, valid=False)
  sample(3)
  assert sd.personality == personality.standard


def test_preap_waits_for_card_before_leaving_dashcam(start_selfdrived):
  sd = start_selfdrived(passive=True)
  accept_training(sd.params)
  sd._sync_preap_controls_flag()
  sd.step()
  assert sd.CP.passive and sd.events.has(EventName.dashcamMode)

  _publish(sd.params, passive=False)
  sd._sync_preap_controls_flag()
  sd.step()
  assert not sd.events.has(EventName.dashcamMode)
  assert not sd.enabled and not sd.mads.enabled
  for consumer in (sd, sd.car_events, sd.car_events_sp, sd.mads, sd.icbm):
    assert not consumer.CP.passive
    config, = consumer.CP.safetyConfigs
    assert config.safetyModel == SafetyModel.teslaPreap and config.safetyParam == 3


@pytest.mark.parametrize("invalid", [{"fingerprint": "other"}, {"dashcam_only": True}, {"model": SafetyModel.noOutput}])
def test_preap_rejects_incompatible_active_params(start_selfdrived, invalid):
  sd = start_selfdrived(passive=True)
  accept_training(sd.params)
  _publish(sd.params, passive=False, **invalid)
  sd._sync_preap_controls_flag()
  sd.step()
  assert sd.CP.passive and sd.events.has(EventName.dashcamMode)
  assert sd.CP.safetyConfigs[0].safetyModel == SafetyModel.noOutput


def test_preap_passive_discards_pending_cooperative_pull(start_selfdrived):
  sd = start_selfdrived(passive=True)
  safety_param = 3 | PREAP_FLAG_COOPERATIVE_STEERING
  ps = log.PandaState.new_message(safetyModel="teslaPreap", safetyParam=safety_param)
  sd.sm.data["pandaStates"] = [ps]
  sd.sm.alive["pandaStates"] = sd.sm.freq_ok["pandaStates"] = sd.sm.valid["pandaStates"] = sd.sm.updated["pandaStates"] = True

  def switch_mode(passive):
    if passive:
      sd.params.put_bool("NAPEnabled", False, block=True)
    else:
      accept_training(sd.params)
    _publish(sd.params, passive=passive, safety_param=safety_param)
    sd._sync_preap_controls_flag()

  switch_mode(False)
  sd.step()
  assert not sd.CP.passive
  sd.events.clear()
  sd.events_sp.clear()
  sd.events_sp.add(EventNameSP.lkasEnable)
  sd.mads.update(sd.data_sample())
  assert not sd.mads.enabled
  assert not sd.events_sp.has(EventNameSP.lkasEnable)

  # Even a passive interval between frames must invalidate the request.
  switch_mode(True)
  switch_mode(False)
  ps.controlsAllowedLateral = True
  sd.step()
  assert not sd.CP.passive and not sd.mads.enabled
  sd.events.clear()
  sd.events_sp.clear()
  sd.events_sp.add(EventNameSP.lkasEnable)
  sd.mads.update(sd.data_sample())
  assert sd.mads.active


def test_preap_requires_training_and_openpilot_toggle(start_selfdrived):
  sd = start_selfdrived(passive=True)
  sd.params.put_bool("NAPEnabled", True, block=True)  # No matching training revision.
  _publish(sd.params, passive=False)
  sd._sync_preap_controls_flag()
  sd.step()
  assert sd.CP.passive
  sd.params.put_bool("OpenpilotEnabledToggle", False, block=True)
  accept_training(sd.params)
  sd._sync_preap_controls_flag()
  sd.step()
  assert sd.CP.passive


def test_preap_passive_clears_engagement_and_discards_latched_pull(start_selfdrived):
  sd = start_selfdrived(passive=False)
  sd.step()  # Seed the intent sequence before engagement.
  sd.enabled = sd.active = sd.mads.enabled = sd.mads.active = True
  sd.state_machine.state = State.enabled
  sd.mads.state_machine.state = MadsState.enabled

  sd.params.put_bool("NAPEnabled", False, block=True)
  _publish(sd.params, passive=True)
  sd._sync_preap_controls_flag()
  sd.step()
  assert sd.events.has(EventName.dashcamMode) and sd.mads.CP.passive
  config, = sd.CP.safetyConfigs
  assert config.safetyModel == SafetyModel.noOutput and config.safetyParam == 0
  assert not sd.enabled and not sd.active and sd.state_machine.state == State.disabled
  assert not sd.mads.enabled and not sd.mads.active and sd.mads.state_machine.state == MadsState.disabled

  sd.CS_SP.preapIntentSequence = 1
  sd.CS_SP.preapLateralIntent = "mainCruiseRequest"
  sd.CS_SP.preapLongitudinalIntent = "enable"
  sd.step()
  accept_training(sd.params)
  _publish(sd.params, passive=False)
  sd._sync_preap_controls_flag()
  sd.step()
  assert not sd.CP.passive and not sd.events.has(EventName.dashcamMode)
  assert not sd.events.has(EventName.buttonEnable) and not sd.events_sp.has(EventNameSP.lkasEnable)
  assert not sd.enabled and not sd.mads.enabled

  sd.CS_SP.preapIntentSequence = 2
  sd.data_sample().enableLongControl = True
  sd.step()
  assert sd.events.has(EventName.buttonEnable) and sd.events_sp.has(EventNameSP.lkasEnable)
