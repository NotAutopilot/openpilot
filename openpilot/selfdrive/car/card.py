#!/usr/bin/env python3
import os
import time
import threading
from typing import cast

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log, custom
from opendbc.car.structs import car

from openpilot.common.hardware import AGNOS
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.tesla.preap.sp.carstate import PreAPCarState
from opendbc.car.tesla.values import CAR
from opendbc.car.tesla.preap.sp.platform import preap_cooperative_steering
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.controller_cruise import ControllerCruise
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.helpers import convert_carControlSP, convert_to_capnp
from openpilot.selfdrive.car.preap_enable import controls_passive, training_enabled

from openpilot.sunnypilot.mads.helpers import set_alternative_experience, set_car_specific_params
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


def startup_get_car(params: Params, can_recv: CanRecvCallable, can_send: CanSendCallable,
                    set_obd_multiplexing: ObdCallback, alpha_long_allowed: bool, is_release: bool,
                    cached_params, init_params_list_sp, is_release_sp: bool):
  # Manual override when CAN fingerprinting does not recognize a Pre-AP Model S.
  # An explicit FINGERPRINT environment variable still wins. With the override
  # off, discovery is the normal firmware query followed by CAN.
  fixed_fingerprint = None
  skip_fw_query = None
  if not os.environ.get("FINGERPRINT") and params.get_bool("NAPForcePreAP"):
    fixed_fingerprint = CAR.TESLA_MODEL_S_PREAP
    skip_fw_query = True
  return get_car(can_recv, can_send, set_obd_multiplexing, alpha_long_allowed, is_release,
                 cached_params=cached_params, fixed_fingerprint=fixed_fingerprint,
                 init_params_list_sp=init_params_list_sp, is_release_sp=is_release_sp,
                 skip_fw_query=skip_fw_query)


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams
  CP_SP: structs.CarParamsSP
  CP_SP_capnp: custom.CarParamsSP

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'] + ['carControlSP', 'longitudinalPlanSP'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'] + ['carParamsSP', 'carStateSP'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.CS_SP_prev = custom.CarStateSP.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = False  # self.params.get_bool("IsReleaseBranch")
    is_release_sp = self.params.get_bool("IsReleaseSpBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      init_params_list_sp = sunnypilot_interfaces.initialize_params(self.params)

      self.CI = startup_get_car(self.params, *self.can_callbacks, obd_callback(self.params),
                                alpha_long_allowed, is_release, cached_params,
                                init_params_list_sp, is_release_sp)
      sunnypilot_interfaces.setup_interfaces(self.CI, self.params)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP, self.CI.CP_SP)
      self.CP = self.CI.CP
      self.CP_SP = self.CI.CP_SP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP, self.CP_SP = CI, CI.CP, CI.CP_SP
      self.RI = RI

    self.CP.alternativeExperience = 0
    # mads
    set_alternative_experience(self.CP, self.CP_SP, self.params)
    set_car_specific_params(self.CP, self.CP_SP, self.params)

    tesla_preap = any(cfg.safetyModel == car.CarParams.SafetyModel.teslaPreap for cfg in self.CP.safetyConfigs)
    self._other_safety_configs = None
    self._nap_enabled = training_enabled(self.params)
    self._nap_enabled_live = self._nap_enabled
    self._apply_controls_flag(self._nap_enabled)

    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    self._publish_car_params()

    # Write CarParamsSP for controls
    # convert to pycapnp representation for caching and logging
    self.CP_SP_capnp = convert_to_capnp(self.CP_SP)
    cp_sp_bytes = self.CP_SP_capnp.to_bytes()
    self.params.put("CarParamsSP", cp_sp_bytes, block=True)
    self.params.put("CarParamsSPCache", cp_sp_bytes)
    self.params.put("CarParamsSPPersistent", cp_sp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)
    self.controller_cruise = None
    if AGNOS and not REPLAY and self.v_cruise_helper.preap_pedal and self.params.get_bool("ControllersEnabled"):
      self.controller_cruise = ControllerCruise(Params("/dev/shm/params"))

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

    self._can_packets: list[CanData] = []
    self.radar_donor_vin = None
    if tesla_preap:
      from opendbc.car.tesla.preap.nap_conf import nap_conf
      from opendbc.car.tesla.preap.radar_donor_vin import RadarDonorVinCommissioner

      def store_donor_vin(vin: str) -> None:
        nap_conf.radar_donor_vin = vin
        self.params.put("NAPRadarVinReadStatus", f"saved {vin}")
        cloudlog.info("preap radar donor vin stored")

      self._nap_conf = nap_conf
      self.radar_donor_vin = RadarDonorVinCommissioner(store_donor_vin)

  def _apply_controls_flag(self, nap_enabled: bool) -> None:
    """Apply changes in Pre-AP training consent without a reboot."""
    openpilot_enabled = self.params.get_bool("OpenpilotEnabledToggle")
    passive = controls_passive(
      self.CP.carFingerprint, nap_enabled, openpilot_enabled, self.CI.CC is not None, self.CP.dashcamOnly,
    )
    # A list of builders aliases the field and is cleared on replacement. Swap the
    # two lists within the same message instead of allocating on every transition.
    if self._other_safety_configs is None:
      if passive:
        self._other_safety_configs = self.CP.disown("safetyConfigs")
        self.CP.init("safetyConfigs", 1)[0].safetyModel = car.CarParams.SafetyModel.noOutput
    elif passive != self.CP.passive:
      current = self.CP.disown("safetyConfigs")
      self.CP.adopt("safetyConfigs", self._other_safety_configs)
      self._other_safety_configs = current
    if self.CP.passive and not passive:
      self.initialized_prev = False
    self.CP.passive = passive

  def _publish_car_params(self) -> None:
    cp_bytes = self.CP.to_bytes()
    self.CP.clear_write_flag()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

  def _sync_controls_flag(self) -> None:
    nap_enabled = self._nap_enabled_live
    if nap_enabled == self._nap_enabled:
      return
    self._nap_enabled = nap_enabled
    self._apply_controls_flag(nap_enabled)
    self._publish_car_params()

  def state_update(self) -> tuple[car.CarState, custom.CarStateSP, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)
    self._can_packets = [CanData(addr, dat, src) for _ts, frames in can_list for addr, dat, src in frames]

    preap_pedal = self.v_cruise_helper.preap_pedal
    if preap_pedal:
      # Sample before processing the stalk: a no-entry on the hold threshold must cancel the gesture now.
      # resumeBlocked refers to generic RES with no previous speed, not a Pre-AP MAIN pull.
      self.sm.update(0)
      cast(PreAPCarState, self.CI.CS).pedal_gesture_blocked = (
        self.CP.passive or not self.sm.seen['onroadEvents'] or not self.sm.alive['onroadEvents'] or not self.sm.valid['onroadEvents']
        or any(e.noEntry and e.name != EventName.resumeBlocked for e in self.sm['onroadEvents'])
      )

    # Update carState from CAN
    CS, CS_SP = self.CI.update(can_list)
    if self.controller_cruise is not None:
      self.controller_cruise.update(time.monotonic(), self.sm, CS, cast(PreAPCarState, self.CI.CS))

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    if not preap_pedal:
      self.sm.update(0)

    CS_SP = convert_to_capnp(CS_SP)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    if not preap_pedal:
      self.v_cruise_helper.update_speed_limit_assist(self.is_metric, self.sm['longitudinalPlanSP'])
    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, CS_SP, RD

  def state_publish(self, CS: car.CarState, CS_SP: custom.CarStateSP, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

    # carParamsSP - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_sp_send = messaging.new_message('carParamsSP')
      cp_sp_send.valid = True
      cp_sp_send.carParamsSP = self.CP_SP_capnp
      self.pm.send('carParamsSP', cp_sp_send)

    cs_sp_send = messaging.new_message('carStateSP')
    if self.v_cruise_helper.preap_pedal:
      # The queued state and conflated intent describe the same CAN update.
      cs_sp_send.logMonoTime = cs_send.logMonoTime
    cs_sp_send.valid = CS.canValid
    cs_sp_send.carStateSP = CS_SP
    self.pm.send('carStateSP', cs_sp_send)

  def controls_update(self, CS: car.CarState, CC: car.CarControl, CC_SP: custom.CarControlSP):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, self.CP_SP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      # Panda's angle-rate anchor stays on the measured wheel until it accepts
      # an enabled command. Tell the Pre-AP controller before it builds 0x488,
      # using the same pandaStates sample this loop already trusts.
      cc = getattr(self.CI, "CC", None)
      if hasattr(cc, "set_panda_steer_allowed"):
        # A Panda steering veto takes precedence over cruise authority.
        pandas = self.sm['pandaStates']
        steer_allowed = self.sm.all_checks(['pandaStates']) and bool(pandas) and (
          pandas[0].safetyModel == car.CarParams.SafetyModel.teslaPreap and
          (pandas[0].controlsAllowed or pandas[0].controlsAllowedLateral) and not pandas[0].steeringControlInhibited
        )
        if steer_allowed and preap_cooperative_steering(self.CI.CP):
          steer_allowed = pandas[0].safetyParam == self.CI.CP.safetyConfigs[0].safetyParam and pandas[0].controlsAllowedLateral
        cc.set_panda_steer_allowed(steer_allowed)
      self.last_actuators_output, can_sends = self.CI.apply(CC, convert_carControlSP(CC_SP), now_nanos)
      can_sends = list(can_sends)
      if self.radar_donor_vin is not None:
        controls_allowed = False
        if self.sm.valid['pandaStates']:
          controls_allowed = any(ps.controlsAllowed for ps in self.sm['pandaStates'])
        force_read = self.params.get_bool("NAPRadarReadVin")
        if force_read and not self._nap_conf.radar_enabled:
          self.params.put("NAPRadarVinReadStatus", "enable radar first")
          self.params.put_bool("NAPRadarReadVin", False)
        else:
          can_sends.extend(self.radar_donor_vin.update(
            self._can_packets,
            time.monotonic(),
            radar_enabled=self._nap_conf.radar_enabled,
            stored_vin=self._nap_conf.radar_donor_vin,
            controls_allowed=controls_allowed,
            enabled=bool(CC.enabled),
            force_read=force_read,
          ))
          if force_read and self.radar_donor_vin.read_finished:
            if not self.radar_donor_vin.reader.vin and self.radar_donor_vin.reader.failure:
              self.params.put(
                "NAPRadarVinReadStatus",
                self.radar_donor_vin.reader.failure.name.lower().replace("_", " "),
              )
            self.params.put_bool("NAPRadarReadVin", False)
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC

  def step(self):
    self._sync_controls_flag()
    CS, CS_SP, RD = self.state_update()

    self.state_publish(CS, CS_SP, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'], self.sm['carControlSP'])

    self.initialized_prev = initialized
    self.CS_prev = CS
    self.CS_SP_prev = CS_SP

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)
      self._nap_enabled_live = training_enabled(self.params)

      # sunnypilot
      self.v_cruise_helper.read_custom_set_speed_params()

      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
