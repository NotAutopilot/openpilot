"""Pre-AP steering input and stalk admission through the production CAN parsers."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, CanData, structs
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.preap.sp.platform import PREAP_FLAG_COOPERATIVE_STEERING, PREAP_PLATFORM
from opendbc.car.tesla.values import CruiseButtons
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


class TestCoopCarState(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("tesla_preap")
    self.now = 10_000_000_000
    self.enterContext(patch("opendbc.car.tesla.preap.carstate.nap_conf", SimpleNamespace(use_pedal=False, pedal_factor=1.0, pedal_can_zero=False)))
    self.enterContext(patch("opendbc.car.tesla.preap.carstate._current_time_millis", side_effect=lambda: self.now // 1_000_000))
    self.epas_counter = 0
    self.wheel_counter = 0
    self.ci = self.interface(PREAP_FLAG_COOPERATIVE_STEERING)
    self.ci.CS.engagement.enableDoublePull = True
    self.ci.CS.engagement.double_pull_window_ms = 750

  @staticmethod
  def interface(safety_param, flags=0):
    cp = CarInterface.get_non_essential_params(PREAP_PLATFORM)
    cp.openpilotLongitudinalControl = False
    cp.safetyConfigs[0].safetyParam = safety_param
    sp = structs.CarParamsSP()
    sp.flags = int(flags)
    return CarInterface(cp, sp)

  def frame(self, name, **values):
    return CanData(*self.packer.make_can_msg(name, 0, values))

  def epas(self, torque=0.0, hands=0, status=1, error=0, fault=0, angle=0.0):
    self.epas_counter = (self.epas_counter + 1) % 16
    return self.frame("EPAS_sysStatus", EPAS_sysStatusCounter=self.epas_counter, EPAS_torsionBarTorque=torque, EPAS_handsOnLevel=hands, EPAS_eacStatus=status,
                      EPAS_eacErrorCode=error, EPAS_steeringFault=fault, EPAS_internalSAS=angle)

  def wheel(self, rate=0.0, status=0, angle=0.0):
    self.wheel_counter = (self.wheel_counter + 1) % 16
    return self.frame("STW_ANGLHP_STAT", MC_STW_ANGLHP_STAT=self.wheel_counter, StW_AnglHP_Spd=rate, StW_AnglHP_Sens_Stat=status, StW_AnglHP=angle)

  def update(self, *frames, main=False, dt=10_000_000):
    self.now += dt
    return self.ci.update([(self.now, [
      self.frame("DI_torque2", DI_gear=4), self.frame("SDM1", SDM_bcklDrivStatus=1), self.frame("GTW_carState"),
      self.frame("STW_ACTN_RQ", SpdCtrlLvr_Stat=CruiseButtons.MAIN if main else CruiseButtons.IDLE), *frames,
    ])])

  def test_signed_nudge_and_inhibited_idle(self):
    for torque in (-2.99, 2.99):
      for _ in range(6):
        state, _ = self.update(self.epas(torque, hands=1, status=0), self.wheel(-12.5))
      self.assertTrue(self.ci.CS.coop_steering_valid)
      self.assertFalse(state.steeringDisengage)
      self.assertTrue(state.steeringPressed)
      self.assertAlmostEqual(state.steeringTorque, -torque, places=5)
      self.assertEqual(state.steeringRateDeg, 12.5)

  def test_transient_takeover_wins_over_second_pull_and_held_main(self):
    for torque in (-3.0, 3.0):
      with self.subTest(torque=torque):
        self.update(self.epas(), self.wheel())
        state, _ = self.update(self.epas(), self.wheel(), main=True)
        self.assertTrue(state.cruiseState.enabled)
        self.update(self.wheel())
        state, sp = self.update(self.epas(torque), self.epas(), self.wheel(), main=True)
        self.assertTrue(state.steeringDisengage)
        self.assertFalse(state.cruiseState.enabled)
        self.assertFalse(state.enableLongControl)
        self.assertEqual(sp.preapLateralIntent, structs.CarStateSP.PreapLateralIntent.forceDisable)
        state, _ = self.update(self.epas(), self.wheel(), main=True)
        self.assertFalse(state.cruiseState.enabled)
        self.assertFalse(state.steeringDisengage)
        self.update(self.wheel())
        state, _ = self.update(self.wheel(), main=True)
        self.assertTrue(state.cruiseState.enabled)
        self.assertFalse(state.enableLongControl)

  def test_held_override_blocks_subsequent_pulls_and_longitudinal(self):
    self.update(self.epas(), self.wheel(), main=True)
    self.update(self.wheel())
    state, _ = self.update(self.epas(), self.wheel(), main=True)
    self.assertTrue(state.enableLongControl)
    state, sp = self.update(self.epas(hands=2), self.wheel())
    self.assertTrue(state.steeringDisengage)
    self.assertFalse(state.enableLongControl)
    self.assertEqual(sp.preapLongitudinalIntent, structs.CarStateSP.PreapLongitudinalIntent.disable)
    state, _ = self.update(self.epas(hands=2), self.wheel(), main=True)
    self.assertFalse(state.cruiseState.enabled)
    state, _ = self.update(self.epas(), self.wheel(), main=True)
    self.assertFalse(state.cruiseState.enabled)

  def test_batch_faults_cannot_be_masked_by_later_good_frames(self):
    bad = [self.epas(hands=2), self.epas(hands=3), self.epas(status=3), self.epas(status=4), self.epas(fault=1),
           self.epas(angle=819.1), self.wheel(rate=4095.5), self.wheel(angle=819.1),
           *(self.wheel(status=s) for s in (1, 2, 3)), *(self.epas(status=0, error=e) for e in (3, 6, 7, 8, 9, 11))]
    for frame in bad:
      with self.subTest(frame=frame):
        self.update(self.epas(), self.wheel())
        state, _ = self.update(frame, self.epas(), self.wheel(), main=True)
        self.assertFalse(self.ci.CS.coop_steering_valid)
        self.assertTrue(state.steeringDisengage)
        self.assertFalse(state.cruiseState.enabled)

  def test_reserved_torque_never_carries_a_nudge(self):
    for _ in range(6):
      state, _ = self.update(self.epas(1.5), self.wheel())
    self.assertTrue(state.steeringPressed)
    for raw in (0, 4094, 4095):
      state, _ = self.update(self.epas(raw * 0.01 - 20.5), self.wheel())
      self.assertTrue(state.steeringDisengage)
      self.assertFalse(state.steeringPressed)
      self.assertEqual(state.steeringTorque, 0.0)
    state, _ = self.update(self.epas(1.5), self.wheel())
    self.assertFalse(state.steeringPressed)

  def test_nonfinite_sensor_cannot_authorize_a_pull(self):
    for message, signal, value in (("EPAS_sysStatus", "EPAS_torsionBarTorque", math.nan), ("STW_ANGLHP_STAT", "StW_AnglHP_Spd", math.inf)):
      self.update(self.epas(), self.wheel())
      cp = self.ci.can_parsers[Bus.chassis]
      cp.update([(self.now + 1, [self.epas(), self.wheel(), self.frame("STW_ACTN_RQ", SpdCtrlLvr_Stat=CruiseButtons.MAIN)])])
      cp.vl[message][signal] = cp.vl_all[message][signal][0] = value
      state, _ = self.ci.CS.update(self.ci.can_parsers)
      self.assertTrue(state.steeringDisengage)
      self.assertFalse(state.cruiseState.enabled)
      self.assertTrue(math.isfinite(state.steeringTorque) and math.isfinite(state.steeringRateDeg))

  def test_both_sensors_required_and_expire_independently(self):
    state, _ = self.update(self.epas(), main=True)
    self.assertTrue(state.steeringDisengage)
    self.assertFalse(state.cruiseState.enabled)
    for fresh in (self.epas, self.wheel):
      self.update(self.epas(), self.wheel())
      state, _ = self.update(fresh(), dt=100_000_000, main=True)
      self.assertTrue(state.cruiseState.enabled)
      state, _ = self.update(fresh(), dt=1)
      self.assertTrue(state.steeringDisengage)
      self.assertFalse(state.cruiseState.enabled)
      state, _ = self.update(fresh(), main=True)
      self.assertFalse(state.cruiseState.enabled)
      state, _ = self.update(self.epas(), self.wheel(), main=True)
      self.assertFalse(state.cruiseState.enabled)

  def test_late_good_feedback_cannot_bridge_an_outage(self):
    state, _ = self.update(self.epas(), self.wheel(), main=True)
    self.assertTrue(state.cruiseState.enabled)
    state, _ = self.update(self.epas(), self.wheel(), dt=100_000_001)
    self.assertTrue(state.steeringDisengage)
    self.assertFalse(state.cruiseState.enabled)

  def test_repeated_counter_disengages_but_skips_are_accepted(self):
    for sensor, other in ((self.epas, self.wheel), (self.wheel, self.epas)):
      repeated = sensor()
      state, _ = self.update(repeated, other(), main=True)
      self.assertTrue(state.cruiseState.enabled)
      state, _ = self.update(repeated, other())
      self.assertTrue(state.steeringDisengage)
      self.assertFalse(state.cruiseState.enabled)
      sensor()  # skip one counter
      state, _ = self.update(sensor(), other())
      self.assertTrue(self.ci.CS.coop_steering_valid)
      self.assertFalse(state.cruiseState.enabled)

  def test_stale_batch_member_and_frozen_clock(self):
    state, _ = self.ci.update([(self.now - 100_000_001, [self.epas()]), (self.now, [self.epas(), self.wheel()])])
    self.assertTrue(state.steeringDisengage)
    state, _ = self.update(self.epas(), self.wheel(), main=True)
    self.assertTrue(state.cruiseState.enabled)
    state, _ = self.ci.update([])
    self.assertTrue(state.steeringDisengage)
    self.assertFalse(state.cruiseState.enabled)

  def test_rapid_wheel_motion_blocks_only_new_pulls(self):
    for rate in (-40.0, 40.0):
      self.update(self.epas(), self.wheel())
      state, _ = self.update(self.epas(), self.wheel(rate), self.wheel(), main=True)
      self.assertFalse(state.cruiseState.enabled)
      state, _ = self.update(self.wheel(), main=True)
      self.assertFalse(state.cruiseState.enabled)
    self.update(self.wheel())
    state, _ = self.update(self.epas(), self.wheel(39.5), main=True)
    self.assertTrue(state.cruiseState.enabled)
    state, _ = self.update(self.wheel(-60))
    self.assertTrue(state.cruiseState.enabled)
    self.assertFalse(state.steeringDisengage)

  def test_modern_flag_does_not_enable_guard(self):
    self.ci = self.interface(0, TeslaFlagsSP.COOP_STEERING)
    state, _ = self.update(self.epas(4.0), main=True)
    self.assertFalse(state.steeringDisengage)
    self.assertTrue(state.cruiseState.enabled)
