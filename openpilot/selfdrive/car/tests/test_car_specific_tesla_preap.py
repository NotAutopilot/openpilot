"""Tesla Pre-AP pedal calibration and authority-failure events.

CarEvents must raise pedalNotCalibrated only when:
  carFingerprint == TESLA_MODEL_S_PREAP  (pre-AP car)
  and not pcmCruise                      (pedal mode — we're the longitudinal actuator)
  and nap_conf.pedal_calibrated is False (calibration not trusted)

All three conditions together.

The authority-failure regression also crosses the real controller, engagement,
CarState publication, event-selection, and alert-definition seams.
"""
from unittest.mock import PropertyMock, patch

from openpilot.cereal import log
from opendbc.can import CANPacker
from opendbc.car import CanData, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from opendbc.car.tesla.values import CruiseButtons

from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import ET, EVENTS


EventName = log.OnroadEvent.EventName
NAP_CONF_PATH = "opendbc.car.tesla.preap.nap_conf.NAPConf.pedal_calibrated"
NAP_USE_PEDAL_PATH = "opendbc.car.tesla.preap.nap_conf.NAPConf.use_pedal"
NAP_PEDAL_FACTOR_PATH = "opendbc.car.tesla.preap.nap_conf.NAPConf.pedal_factor"
GAS_COMMAND_ID = 0x551


def _make_cp(*, fingerprint="TESLA_MODEL_S_PREAP", brand="tesla", pcm_cruise=False,
             op_long=True):
  cp = car.CarParams.new_message()
  cp.carFingerprint = fingerprint
  cp.brand = brand
  cp.pcmCruise = pcm_cruise
  cp.openpilotLongitudinalControl = op_long
  return cp


def _make_cs():
  cs = car.CarState.new_message()
  cs.cruiseState.available = True
  cs.gearShifter = "drive"
  return cs


def _run(cp, calibrated, cs=None):
  with patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=calibrated):
    ce = CarEvents(cp)
    events = ce.update(cs or _make_cs(), _make_cs(), car.CarControl.new_message())
  return events.names


def _drive_packet(packer, t_ms, button):
  messages: tuple[tuple[str, dict[str, float]], ...] = (
    ("DI_torque2", {"DI_gear": 4}),
    ("DI_torque1", {}),
    ("DI_state", {}),
    ("BrakeMessage", {"driverBrakeStatus": 1}),
    ("GTW_carState", {}),
    ("STW_ANGLHP_STAT", {}),
    ("EPAS_sysStatus", {}),
    ("SDM1", {"SDM_bcklDrivStatus": 1}),
    ("ESP_B", {"ESP_vehicleSpeed": 72, "ESP_vehicleSpeedQF": 3}),
    ("STW_ACTN_RQ", {"SpdCtrlLvr_Stat": button, "DTR_Dist_Rq": 255}),
  )
  frames = [CanData(*packer.make_can_msg(message, 0, values)) for message, values in messages]
  return [(t_ms * 1_000_000, frames)]


def test_fires_in_preap_pedal_mode_when_uncalibrated():
  cp = _make_cp(pcm_cruise=False, op_long=True)
  assert EventName.pedalNotCalibrated in _run(cp, calibrated=False)


def test_silent_in_preap_pedal_mode_when_calibrated():
  cp = _make_cp(pcm_cruise=False, op_long=True)
  assert EventName.pedalNotCalibrated not in _run(cp, calibrated=True)


def test_silent_in_preap_nopedal_mode_even_when_uncalibrated():
  # no-pedal mode doesn't use the Comma Pedal; calibration is irrelevant
  cp = _make_cp(pcm_cruise=True, op_long=False)
  assert EventName.pedalNotCalibrated not in _run(cp, calibrated=False)


def test_silent_on_non_preap_tesla():
  cp = _make_cp(fingerprint="TESLA_MODEL_3", pcm_cruise=False, op_long=True)
  assert EventName.pedalNotCalibrated not in _run(cp, calibrated=False)


def test_silent_on_non_tesla_brand():
  cp = _make_cp(fingerprint="HONDA_CIVIC_2022", brand="honda", pcm_cruise=True, op_long=False)
  assert EventName.pedalNotCalibrated not in _run(cp, calibrated=False)


def test_pedal_authority_failure_warns_only_in_preap_pedal_mode():
  cs = _make_cs()
  cs.pedalAuthorityFailed = True

  pedal_mode = _make_cp(pcm_cruise=False, op_long=True)
  assert EventName.pedalUnavailable in _run(pedal_mode, calibrated=True, cs=cs)

  no_pedal_mode = _make_cp(pcm_cruise=True, op_long=False)
  assert EventName.pedalUnavailable not in _run(no_pedal_mode, calibrated=True, cs=cs)

  longitudinal_disabled = _make_cp(pcm_cruise=False, op_long=False)
  assert EventName.pedalUnavailable not in _run(longitudinal_disabled, calibrated=True, cs=cs)

  non_preap = _make_cp(fingerprint="TESLA_MODEL_3", pcm_cruise=False, op_long=True)
  assert EventName.pedalUnavailable not in _run(non_preap, calibrated=True, cs=cs)


def _pedal_interface():
  CarInterface = interfaces["TESLA_MODEL_S_PREAP"]
  fingerprint = {bus: {} for bus in range(8)}
  cp = CarInterface.get_params(
    "TESLA_MODEL_S_PREAP", fingerprint, [], alpha_long=False, is_release=False, docs=False,
  )
  cp_sp = CarInterface.get_params_sp(
    cp, "TESLA_MODEL_S_PREAP", fingerprint, [], alpha_long=False, is_release_sp=False, docs=False,
  )
  interface = CarInterface(cp, cp_sp)
  interface.CS.engagement.enableDoublePull = True
  interface.CS.engagement.double_pull_window_ms = 400
  return interface


def test_model_loading_interrupts_pending_can_pull_even_if_ready_at_release():
  with (
    patch(NAP_USE_PEDAL_PATH, new_callable=PropertyMock, return_value=True),
    patch(NAP_PEDAL_FACTOR_PATH, new_callable=PropertyMock, return_value=1.0),
    patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=True),
  ):
    interface = _pedal_interface()
    packer = CANPacker("tesla_preap")
    for t_ms, button in ((1000, CruiseButtons.IDLE), (1050, CruiseButtons.MAIN), (1150, CruiseButtons.IDLE),
                         (1250, CruiseButtons.MAIN), (1300, CruiseButtons.MAIN), (1350, CruiseButtons.IDLE),
                         (1450, CruiseButtons.MAIN), (1550, CruiseButtons.IDLE), (1650, CruiseButtons.MAIN)):
      # card saw a no-entry only on the held frame, not at either edge.
      interface.CS.pedal_gesture_blocked = t_ms == 1300
      state, intent = interface.update(_drive_packet(packer, t_ms, button))
      assert not state.enableLongControl
      assert intent.preapLongitudinalIntent != structs.CarStateSP.PreapLongitudinalIntent.enable
      assert state.cruiseState.speed == state.cruiseState.speedCluster == -1

    state, intent = interface.update(_drive_packet(packer, 1750, CruiseButtons.IDLE))
    assert state.cruiseState.enabled and state.enableLongControl
    assert intent.preapLongitudinalIntent == structs.CarStateSP.PreapLongitudinalIntent.enable


def test_pedal_acquisition_failure_keeps_lateral_and_surfaces_alert():
  with (
    patch(NAP_USE_PEDAL_PATH, new_callable=PropertyMock, return_value=True),
    patch(NAP_PEDAL_FACTOR_PATH, new_callable=PropertyMock, return_value=1.0),
    patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=True),
  ):
    interface = _pedal_interface()
    packer = CANPacker("tesla_preap")
    internal_state = interface.CS
    for t_ms, button in ((1000, CruiseButtons.IDLE), (1050, CruiseButtons.MAIN), (1150, CruiseButtons.IDLE),
                         (1250, CruiseButtons.MAIN)):
      state, _ = interface.update(_drive_packet(packer, t_ms, button))
      assert not state.enableLongControl
      assert not state.buttonEnable
      assert state.cruiseState.speed == state.cruiseState.speedCluster == -1

    state, intent = interface.update(_drive_packet(packer, 1350, CruiseButtons.IDLE))
    assert state.cruiseState.enabled and state.enableLongControl
    assert state.cruiseState.speed == state.cruiseState.speedCluster > 0
    assert intent.preapLongitudinalIntent == structs.CarStateSP.PreapLongitudinalIntent.enable
    internal_state.pedal.available = False
    internal_state.pedal.interceptor_state = 5
    internal_state.pedal.idx = 0

    control = car.CarControl.new_message()
    control.enabled = True
    control.latActive = True
    control.longActive = True
    control.actuators.accel = 0.5
    control = control.as_reader()

    pedal_commands = []
    for update_index in range(9):
      if interface.CC.frame % 2 == 0:
        internal_state.pedal.idx = (internal_state.pedal.idx + 1) % 16
      _, can_sends = interface.apply(control, structs.CarControlSP(), now_nanos=(1350 + update_index * 10) * 1_000_000)
      pedal_commands.extend(command for command in can_sends if command[0] == GAS_COMMAND_ID)

    assert len(pedal_commands) == 4
    assert all(not command[1][4] & 0x80 for command in pedal_commands)
    assert internal_state.engagement.cruiseEnabled
    assert not internal_state.engagement.enableLongControl
    assert internal_state.engagement.enableJustCC
    assert internal_state.engagement.pedal_unavailable

    public_state, intent = interface.update(_drive_packet(packer, 1450, CruiseButtons.IDLE))
    assert public_state.cruiseState.enabled
    assert not public_state.enableLongControl
    assert public_state.cruiseState.speed == public_state.cruiseState.speedCluster == -1
    assert intent.preapLongitudinalIntent == structs.CarStateSP.PreapLongitudinalIntent.disable
    assert not public_state.pedalLongActive
    assert public_state.pedalAuthorityFailed

    events = CarEvents(interface.CP).update(public_state, state, control)
    assert EventName.pedalUnavailable in events.names

    event_types = EVENTS[EventName.pedalUnavailable]
    assert set(event_types) == {ET.WARNING}


def test_preap_pedal_first_pull_does_not_pcm_enable():
  cp = _make_cp(pcm_cruise=False, op_long=True)
  cs_prev = _make_cs()
  cs = _make_cs()
  cs.cruiseState.enabled = True
  with patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=True):
    events = CarEvents(cp).update(cs, cs_prev, car.CarControl.new_message())
  assert EventName.pcmEnable not in events.names
  assert EventName.pcmDisable not in events.names


def test_preap_pedal_idle_does_not_pcm_disable():
  cp = _make_cp(pcm_cruise=False, op_long=True)
  with patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=True):
    events = CarEvents(cp).update(_make_cs(), _make_cs(), car.CarControl.new_message())
  assert EventName.pcmDisable not in events.names
  assert EventName.pcmEnable not in events.names


def test_preap_nopedal_first_pull_still_pcm_enables():
  cp = _make_cp(pcm_cruise=True, op_long=False)
  cs_prev = _make_cs()
  cs = _make_cs()
  cs.cruiseState.enabled = True
  with patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=True):
    events = CarEvents(cp).update(cs, cs_prev, car.CarControl.new_message())
  assert EventName.pcmEnable in events.names


def test_preap_nopedal_idle_still_pcm_disables():
  cp = _make_cp(pcm_cruise=True, op_long=False)
  with patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=True):
    events = CarEvents(cp).update(_make_cs(), _make_cs(), car.CarControl.new_message())
  assert EventName.pcmDisable in events.names


def test_preap_pedal_cancel_button_still_user_disables():
  cp = _make_cp(pcm_cruise=False, op_long=True)
  cs = _make_cs()
  cs.cruiseState.enabled = True
  be = car.CarState.ButtonEvent.new_message()
  be.type = car.CarState.ButtonEvent.Type.cancel
  be.pressed = True
  cs.buttonEvents = [be]
  with patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=True):
    events = CarEvents(cp).update(cs, _make_cs(), car.CarControl.new_message())
  assert EventName.buttonCancel in events.names


def test_preap_pedal_stalk_adjust_is_not_enable_or_cancel():
  cp = _make_cp(pcm_cruise=False, op_long=True)
  cs_prev = _make_cs()
  cs_prev.cruiseState.enabled = True
  cs = _make_cs()
  cs.cruiseState.enabled = True
  cs.enableLongControl = True
  cs.cruiseState.speed = cs.cruiseState.speedCluster = 20.0
  be = car.CarState.ButtonEvent.new_message()
  be.type = car.CarState.ButtonEvent.Type.accelCruise
  be.pressed = True
  cs.buttonEvents = [be]
  with patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=True):
    events = CarEvents(cp).update(cs, cs_prev, car.CarControl.new_message())
  assert EventName.pcmEnable not in events.names
  assert EventName.buttonEnable not in events.names
  assert EventName.buttonCancel not in events.names


def test_preap_pedal_permanent_steer_fault_is_immediate_disable():
  cp = _make_cp(pcm_cruise=False, op_long=True)
  cs = _make_cs()
  cs.cruiseState.enabled = True
  cs.enableLongControl = True
  cs.steerFaultPermanent = True
  with patch(NAP_CONF_PATH, new_callable=PropertyMock, return_value=True):
    events = CarEvents(cp).update(cs, _make_cs(), car.CarControl.new_message())
  assert EventName.steerUnavailable in events.names
  assert ET.IMMEDIATE_DISABLE in EVENTS[EventName.steerUnavailable]
