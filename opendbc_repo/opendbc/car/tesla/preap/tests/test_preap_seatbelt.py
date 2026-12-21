#!/usr/bin/env python3
"""Packed-CAN seatbelt, pedal coexistence, and steering takeover tests for Pre-AP."""
import unittest
from unittest.mock import PropertyMock, patch

from opendbc.can import CANPacker
from opendbc.car import CanData, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.preap.nap_conf import nap_conf
from opendbc.car.tesla.preap.sp.platform import PREAP_FLAG_COOPERATIVE_STEERING
from opendbc.car.tesla.values import CruiseButtons

ForceDisable = structs.CarStateSP.PreapLateralIntent.forceDisable
LATCHED = (("SDM1", {"SDM_bcklDrivStatus": 1}),)


class TestPreAPSeatbeltAndHandsOn(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("tesla_preap")
    self._millis = 1000

  def _make_interface(self, *, pedal=False, cooperative=False):
    self.enterContext(patch.object(type(nap_conf), "use_pedal", new_callable=PropertyMock, return_value=pedal))
    if pedal:
      self.enterContext(patch.object(type(nap_conf), "pedal_factor", new_callable=PropertyMock, return_value=1.0))
    CarInterface = interfaces["TESLA_MODEL_S_PREAP"]
    CP = CarInterface.get_params("TESLA_MODEL_S_PREAP",
                                 {i: {} for i in range(8)},
                                 [],
                                 alpha_long=False, is_release=False, docs=False)
    if cooperative:
      CP.safetyConfigs[0].safetyParam |= PREAP_FLAG_COOPERATIVE_STEERING
    return CarInterface(CP)

  def _frames(self, messages, t=1, bus=0):
    frames = []
    for name, values in messages:
      address, dat, src = self.packer.make_can_msg(name, bus, values)
      frames.append(CanData(address, dat, src))
    return [(t, frames)]

  def _chassis(self, extra, stalk=CruiseButtons.IDLE, gear=4, hands=0):
    messages = [
      ("ESP_B", {"ESP_vehicleSpeed": 72, "ESP_vehicleSpeedQF": 3}),
      ("BrakeMessage", {"driverBrakeStatus": 1}),
      ("DI_state", {"DI_speedUnits": 1}),
      ("DI_torque2", {"DI_gear": gear}),
      ("DI_torque1", {}),
      ("GTW_carState", {}),
      ("STW_ANGLHP_STAT", {}),
      ("EPAS_sysStatus", {
        "EPAS_handsOnLevel": hands,
        "EPAS_eacStatus": 1,
        "EPAS_eacErrorCode": 0,
      }),
      ("STW_ACTN_RQ", {"SpdCtrlLvr_Stat": stalk}),
    ]
    messages.extend(extra)
    return messages

  def _update(self, CI, extra=LATCHED, stalk=CruiseButtons.IDLE, gear=4, hands=0, t=None, bus=0):
    if t is None:
      self._millis += 50
      t = self._millis * 1_000_000
    return CI.update(self._frames(self._chassis(extra, stalk=stalk, gear=gear, hands=hands), t=t, bus=bus))

  def _second_pull(self, CI, extra=LATCHED):
    self._update(CI, extra)
    self._update(CI, extra, stalk=CruiseButtons.MAIN)
    self._update(CI, extra)
    return self._update(CI, extra, stalk=CruiseButtons.MAIN)

  def _double_pull(self, CI, extra=LATCHED):
    self._second_pull(CI, extra)
    return self._update(CI, extra)

  def test_cooperative_takeover_cancels_pending_and_active_pedal_gestures(self):
    ci = self._make_interface(pedal=True, cooperative=True)
    ci.CS.engagement.enableDoublePull = True
    ci.CS.engagement.double_pull_window_ms = 400

    def tick(stalk=CruiseButtons.IDLE, *, torque=0.0, rate=0.0):
      self._millis += 50
      messages = self._chassis(LATCHED, stalk=stalk)
      counter = (self._millis // 50) % 16
      for name, values in messages:
        if name == "EPAS_sysStatus":
          values.update(EPAS_torsionBarTorque=torque, EPAS_sysStatusCounter=counter)
        elif name == "STW_ANGLHP_STAT":
          values.update(StW_AnglHP_Spd=rate, MC_STW_ANGLHP_STAT=counter)
      return ci.update(self._frames(messages, t=self._millis * 1_000_000))[0]

    def pair():
      tick()
      tick(CruiseButtons.MAIN)
      tick()
      state = tick(CruiseButtons.MAIN)
      self.assertTrue(state.cruiseState.enabled)
      self.assertFalse(state.enableLongControl)

    tick()
    tick(CruiseButtons.RES_ACCEL)
    pair()
    resumed = tick(torque=1.2)
    self.assertTrue(resumed.enableLongControl)
    self.assertAlmostEqual(resumed.cruiseState.speed, 73 * CV.KPH_TO_MS, places=5)
    takeover = tick(torque=3.0)
    self.assertFalse(takeover.enableLongControl or takeover.cruiseState.enabled)
    self.assertEqual(takeover.cruiseState.speed, resumed.cruiseState.speed)
    self.assertEqual(takeover.cruiseState.speedCluster, resumed.cruiseState.speedCluster)
    self.assertFalse(tick().cruiseState.enabled)
    pair()
    self.assertEqual(tick().cruiseState.speed, resumed.cruiseState.speed)
    self.assertFalse(tick(torque=-3.0).enableLongControl)

    # Takeover must win both before SET and on the 250 ms threshold.
    for ticks_before_takeover in (0, 4):
      pair()
      for _ in range(ticks_before_takeover):
        self.assertFalse(tick(CruiseButtons.MAIN).enableLongControl)
      self.assertTrue(tick(CruiseButtons.MAIN, torque=-3.0).steeringDisengage)
      for _ in range(11):
        self.assertFalse(tick(CruiseButtons.MAIN).enableLongControl)
      released = tick()
      self.assertFalse(released.enableLongControl)
      self.assertEqual(released.cruiseState.speed, resumed.cruiseState.speed)

    pair()
    for _ in range(4):
      self.assertFalse(tick(CruiseButtons.MAIN).enableLongControl)
    held = tick(CruiseButtons.MAIN)
    self.assertTrue(held.enableLongControl)
    self.assertAlmostEqual(held.cruiseState.speed, 72 * CV.KPH_TO_MS, places=5)
    self.assertTrue(tick(rate=40).enableLongControl)

    # A sensor fault while the driver is still overriding must invalidate MAX.
    self.assertEqual(tick(torque=3.0).cruiseState.speed, held.cruiseState.speed)
    invalid = tick(torque=3.0, rate=4095.5)
    self.assertTrue(invalid.steeringDisengage)
    self.assertEqual(invalid.cruiseState.speed, -1.0)
    self.assertEqual(tick().cruiseState.speedCluster, -1.0)

    for raw in (0, 4094, 4095):
      self.assertGreater(tick(CruiseButtons.RES_ACCEL).cruiseState.speed, 0)
      self.assertEqual(tick(torque=raw * 0.01 - 20.5).cruiseState.speed, -1.0)
      tick()

    self.assertGreater(tick(CruiseButtons.RES_ACCEL).cruiseState.speed, 0)
    self._millis += 51  # 101 ms between samples; both sensors expired.
    self.assertEqual(tick().cruiseState.speed, -1.0)

  def test_pedal_max_publishes_on_detent_release_and_brake(self):
    CI = self._make_interface(pedal=True)
    CS, _ = self._update(CI)
    self.assertEqual(CS.cruiseState.speed, -1.0)
    self.assertEqual(CS.cruiseState.speedCluster, -1.0)

    CS, _ = self._update(CI, stalk=CruiseButtons.RES_ACCEL)
    self.assertFalse(CS.cruiseState.enabled)
    self.assertAlmostEqual(CS.cruiseState.speed, 73 * CV.KPH_TO_MS, places=5)
    self.assertEqual(CS.cruiseState.speedCluster, CS.cruiseState.speed)
    CS, _ = self._second_pull(CI)
    self.assertTrue(CS.cruiseState.enabled)
    self.assertFalse(CS.enableLongControl)
    self.assertAlmostEqual(CS.cruiseState.speed, 73 * CV.KPH_TO_MS, places=5)

    CS, intent = self._update(CI)
    self.assertTrue(CS.enableLongControl)
    self.assertFalse(CS.pedalLongActive)  # Request, not feedback-confirmed authority.
    self.assertEqual(intent.preapLongitudinalIntent, structs.CarStateSP.PreapLongitudinalIntent.enable)
    self.assertAlmostEqual(CS.cruiseState.speedCluster, 73 * CV.KPH_TO_MS, places=5)
    CS, intent = self._update(CI, [*LATCHED, ("BrakeMessage", {"driverBrakeStatus": 2})])
    self.assertTrue(CS.brakePressed)
    self.assertTrue(CS.cruiseState.enabled)
    self.assertFalse(CS.enableLongControl)
    self.assertEqual(intent.preapLongitudinalIntent, structs.CarStateSP.PreapLongitudinalIntent.disable)
    self.assertAlmostEqual(CS.cruiseState.speed, 73 * CV.KPH_TO_MS, places=5)

  def test_zero_max_survives_cancel_until_park(self):
    CI = self._make_interface(pedal=True)
    self._update(CI, [*LATCHED, ("ESP_B", {"ESP_vehicleSpeed": 0, "ESP_vehicleSpeedQF": 3})], stalk=CruiseButtons.DECEL_SET)
    CS, _ = self._double_pull(CI)
    self.assertTrue(CS.enableLongControl)
    self.assertEqual(CS.cruiseState.speed, 0.0)
    CS, _ = self._update(CI, stalk=CruiseButtons.CANCEL)
    self.assertFalse(CS.cruiseState.enabled)
    self.assertEqual(CS.cruiseState.speedCluster, 0.0)
    CS, _ = self._update(CI, gear=1)
    self.assertEqual(CS.cruiseState.speed, -1.0)
    self.assertEqual(CS.cruiseState.speedCluster, -1.0)

  def test_submillisecond_pull_and_release_resume_saved_max(self):
    CI = self._make_interface(pedal=True)
    CI.CS.engagement.double_pull_window_ms = 400
    self._update(CI, stalk=CruiseButtons.RES_ACCEL, t=750_000_000)
    self._update(CI, t=800_000_000)
    # 399.95 ms between pulls and 249.2 ms held. Flooring the endpoints
    # would reject the pair or replace the saved 73 kph with 72 kph.
    self._update(CI, stalk=CruiseButtons.MAIN, t=850_950_000)
    for ms in (950, 1050, 1150):
      self._update(CI, t=ms * 1_000_000)
    self._update(CI, stalk=CruiseButtons.MAIN, t=1_250_900_000)
    for ms in (1350, 1450):
      CS, _ = self._update(CI, stalk=CruiseButtons.MAIN, t=ms * 1_000_000)
      self.assertFalse(CS.enableLongControl)
    CS, _ = self._update(CI, t=1_500_100_000)
    self.assertTrue(CS.enableLongControl)
    self.assertAlmostEqual(CS.cruiseState.speed, 73 * CV.KPH_TO_MS, places=5)

  def test_431_ms_second_pull_sets_lower_speed_once_before_release(self):
    CI = self._make_interface(pedal=True)
    self._update(CI, stalk=CruiseButtons.RES_ACCEL)
    self._second_pull(CI)
    second_ms = self._millis
    for elapsed in (101, 201):
      CS, _ = self._update(CI, stalk=CruiseButtons.MAIN, t=(second_ms + elapsed) * 1_000_000)
      self.assertFalse(CS.enableLongControl)
      self.assertAlmostEqual(CS.cruiseState.speed, 73 * CV.KPH_TO_MS, places=5)

    slower = [*LATCHED, ("ESP_B", {"ESP_vehicleSpeed": 54, "ESP_vehicleSpeedQF": 3})]
    CS, intent = self._update(CI, slower, stalk=CruiseButtons.MAIN, t=(second_ms + 301) * 1_000_000)
    self.assertTrue(CS.enableLongControl)
    self.assertEqual(intent.preapLongitudinalIntent, structs.CarStateSP.PreapLongitudinalIntent.enable)
    self.assertAlmostEqual(CS.cruiseState.speed, 54 * CV.KPH_TO_MS, places=5)
    sequence = intent.preapIntentSequence

    # Neither a later MAIN nor release at 72 kph may recapture speed.
    for elapsed, button in ((401, CruiseButtons.MAIN), (431, CruiseButtons.IDLE)):
      CS, intent = self._update(CI, stalk=button, t=(second_ms + elapsed) * 1_000_000)
      self.assertTrue(CS.enableLongControl)
      self.assertEqual(intent.preapIntentSequence, sequence)
      self.assertAlmostEqual(CS.cruiseState.speed, 54 * CV.KPH_TO_MS, places=5)
      self.assertEqual(CS.cruiseState.speedCluster, CS.cruiseState.speed)

  def test_reordered_idle_does_not_repeat_held_deep_detent(self):
    CI = self._make_interface(pedal=True)
    self._update(CI, t=950_000_000)
    CS, _ = self._update(CI, stalk=CruiseButtons.RES_ACCEL_2ND, t=1_000_000_000)
    self.assertAlmostEqual(CS.cruiseState.speed, 77 * CV.KPH_TO_MS, places=5)
    self._update(CI, t=990_000_000)
    CS, _ = self._update(CI, stalk=CruiseButtons.RES_ACCEL_2ND, t=1_050_000_000)
    self.assertAlmostEqual(CS.cruiseState.speed, 77 * CV.KPH_TO_MS, places=5)
    self._update(CI, t=1_100_000_000)
    CS, _ = self._update(CI, stalk=CruiseButtons.RES_ACCEL_2ND, t=1_150_000_000)
    self.assertAlmostEqual(CS.cruiseState.speed, 82 * CV.KPH_TO_MS, places=5)

  def test_cached_main_cannot_finish_hold(self):
    CI = self._make_interface(pedal=True)
    self._update(CI, stalk=CruiseButtons.RES_ACCEL)
    self._second_pull(CI)
    for _ in range(4):
      self._update(CI, stalk=CruiseButtons.MAIN)
    self._millis += 50
    CS, _ = CI.update(self._frames([("ESP_B", {"ESP_vehicleSpeed": 54, "ESP_vehicleSpeedQF": 3})], t=self._millis * 1_000_000))
    self.assertFalse(CS.enableLongControl)
    self.assertAlmostEqual(CS.cruiseState.speed, 73 * CV.KPH_TO_MS, places=5)
    CS, _ = self._update(CI, [*LATCHED, ("ESP_B", {"ESP_vehicleSpeed": 54, "ESP_vehicleSpeedQF": 3})])
    self.assertTrue(CS.enableLongControl)
    self.assertAlmostEqual(CS.cruiseState.speed, 54 * CV.KPH_TO_MS, places=5)
    self.assertEqual(CS.cruiseState.speedCluster, CS.cruiseState.speed)

  def test_interrupted_second_pull_does_not_enable_on_release(self):
    for interruption in ("host", "hands", "door", "belt", "brake", "quality", "gap", "reversal", "duplicate", "conflated"):
      with self.subTest(interruption=interruption):
        CI = self._make_interface(pedal=True)
        self._second_pull(CI)
        CI.CS.pedal_gesture_blocked = interruption == "host"
        extra = list(LATCHED)
        if interruption == "door":
          extra.append(("GTW_carState", {"DOOR_STATE_FL": 1}))
        elif interruption == "belt":
          extra.append(("SDM1", {"SDM_bcklDrivStatus": 0}))
        elif interruption == "brake":
          extra.extend([("BrakeMessage", {"driverBrakeStatus": 2}), ("BrakeMessage", {"driverBrakeStatus": 1})])
        elif interruption == "quality":
          extra.append(("ESP_B", {"ESP_vehicleSpeedQF": 2}))
        elif interruption == "conflated":
          extra.extend([("STW_ACTN_RQ", {"SpdCtrlLvr_Stat": 0}), ("STW_ACTN_RQ", {"SpdCtrlLvr_Stat": 2})])
        self._millis += {"gap": 151, "reversal": -60, "duplicate": -50}.get(interruption, 0)
        CS, _ = self._update(CI, extra, stalk=CruiseButtons.MAIN, hands=2 if interruption == "hands" else 0)
        self.assertFalse(CS.enableLongControl)
        CI.CS.pedal_gesture_blocked = False
        CS, _ = self._update(CI)
        self.assertFalse(CS.enableLongControl)
        self.assertEqual(CS.cruiseState.speed, -1.0)

  def test_host_no_entry_keeps_lateral_edge_but_requires_two_new_pulls(self):
    CI = self._make_interface(pedal=True)
    self._update(CI)
    CI.CS.pedal_gesture_blocked = True
    CS, intent = self._update(CI, stalk=CruiseButtons.MAIN)
    self.assertEqual(intent.preapLateralIntent, structs.CarStateSP.PreapLateralIntent.mainCruiseRequest)
    self.assertFalse(CS.enableLongControl)
    self._update(CI)
    CI.CS.pedal_gesture_blocked = False
    self._update(CI, stalk=CruiseButtons.MAIN)
    CS, _ = self._update(CI)
    self.assertFalse(CS.enableLongControl)
    self.assertEqual(CS.cruiseState.speed, -1.0)
    self._update(CI, stalk=CruiseButtons.MAIN)
    CS, _ = self._update(CI)
    self.assertTrue(CS.enableLongControl)
    self.assertEqual(CS.cruiseState.speed, 20.0)

  def test_fresh_lever_cannot_capture_stale_speed(self):
    CI = self._make_interface(pedal=True)
    self._second_pull(CI)
    for elapsed, button in ((100, CruiseButtons.MAIN), (200, CruiseButtons.MAIN), (201, CruiseButtons.IDLE)):
      messages = [("STW_ACTN_RQ", {"SpdCtrlLvr_Stat": button})]
      CS, _ = CI.update(self._frames(messages, t=(self._millis + elapsed) * 1_000_000))
      self.assertFalse(CS.enableLongControl)
      self.assertEqual(CS.cruiseState.speed, -1.0)

  def test_brake_source_gap_on_release_cancels_second_pull(self):
    for missing in ("BrakeMessage", "DI_torque2"):
      with self.subTest(missing=missing):
        CI = self._make_interface(pedal=True)
        self._second_pull(CI)
        messages = [(name, values) for name, values in self._chassis(LATCHED, stalk=CruiseButtons.MAIN) if name != missing]
        for _ in range(2):
          self._millis += 100
          CI.update(self._frames(messages, t=self._millis * 1_000_000))
        # The missing brake source first returns clear with the release.
        self._millis += 1
        CS, _ = self._update(CI, t=self._millis * 1_000_000)
        self.assertTrue(CS.canValid)
        self.assertFalse(CS.enableLongControl)
        self.assertEqual(CS.cruiseState.speed, -1.0)
        self._update(CI, stalk=CruiseButtons.MAIN)
        CS, _ = self._update(CI)
        self.assertFalse(CS.enableLongControl)

  def test_coalesced_main_release_drops_only_long_and_cannot_start_pair(self):
    CI = self._make_interface(pedal=True)
    CS, _ = self._double_pull(CI)
    self.assertTrue(CS.enableLongControl)
    extra = [*LATCHED, ("STW_ACTN_RQ", {"SpdCtrlLvr_Stat": CruiseButtons.IDLE})]
    CS, intent = self._update(CI, extra, stalk=CruiseButtons.MAIN)
    self.assertTrue(CS.cruiseState.enabled)
    self.assertFalse(CS.enableLongControl)
    self.assertEqual(CS.cruiseState.speed, 20.0)
    self.assertEqual(intent.preapLateralIntent, structs.CarStateSP.PreapLateralIntent.none)
    self.assertEqual(intent.preapLongitudinalIntent, structs.CarStateSP.PreapLongitudinalIntent.disable)
    self._update(CI, stalk=CruiseButtons.MAIN)
    CS, _ = self._update(CI)
    self.assertFalse(CS.enableLongControl)

  def test_takeover_in_same_batch_as_recovery_and_pull_requires_new_gesture(self):
    for pedal in (False, True):
      with self.subTest(pedal=pedal):
        CI = self._make_interface(pedal=pedal)
        CI.CS.engagement.enableDoublePull = True
        self._update(CI, stalk=CruiseButtons.MAIN)
        self._update(CI)
        extra = [*LATCHED, ("EPAS_sysStatus", {"EPAS_handsOnLevel": 0, "EPAS_eacStatus": 1})]
        CS, intent = self._update(CI, extra, hands=2, stalk=CruiseButtons.MAIN)
        self.assertTrue(CS.steeringDisengage)
        self.assertFalse(CS.cruiseState.enabled)
        self.assertFalse(CS.enableLongControl)
        self.assertFalse(CS.buttonEvents)
        self.assertEqual(intent.preapLateralIntent, ForceDisable)
        for button in (CruiseButtons.MAIN, CruiseButtons.IDLE):
          CS, recovered = self._update(CI, stalk=button)
          self.assertFalse(CS.steeringDisengage)
          self.assertFalse(CS.cruiseState.enabled)
          self.assertFalse(CS.enableLongControl)
          self.assertEqual(recovered.preapIntentSequence, intent.preapIntentSequence)
        CS, fresh = self._update(CI, stalk=CruiseButtons.MAIN)
        self.assertTrue(CS.cruiseState.enabled)
        self.assertFalse(CS.enableLongControl)
        self.assertEqual(fresh.preapLateralIntent, structs.CarStateSP.PreapLateralIntent.mainCruiseRequest)
        CS, _ = self._update(CI)
        self.assertFalse(CS.enableLongControl)

  def test_conflated_cancel_preempts_main(self):
    CI = self._make_interface(pedal=True)
    self._double_pull(CI)
    CS, intent = self._update(CI, [*LATCHED, ("STW_ACTN_RQ", {"SpdCtrlLvr_Stat": CruiseButtons.MAIN})], stalk=CruiseButtons.CANCEL)
    self.assertFalse(CS.cruiseState.enabled)
    self.assertFalse(CS.enableLongControl)
    self.assertEqual(intent.preapLateralIntent, ForceDisable)
    self.assertEqual(CS.cruiseState.speed, 20.0)

  def test_takeover_preserves_max_unless_epas_faults(self):
    for status, hands, error, expected in ((1, 2, 0, 20.0), (1, 3, 0, 20.0), (3, 0, 0, -1.0), (0, 0, 6, -1.0), (3, 2, 0, -1.0)):
      with self.subTest(status=status, hands=hands, error=error):
        CI = self._make_interface(pedal=True)
        CS, _ = self._double_pull(CI)
        self.assertTrue(CS.enableLongControl)
        epas = {"EPAS_eacStatus": status, "EPAS_handsOnLevel": hands, "EPAS_eacErrorCode": error}
        CS, intent = self._update(CI, [*LATCHED, ("EPAS_sysStatus", epas)], stalk=CruiseButtons.RES_ACCEL)
        self.assertTrue(CS.steeringDisengage)
        self.assertEqual(CS.steerFaultPermanent, status == 3)
        self.assertFalse(CS.cruiseState.enabled)
        self.assertFalse(CS.enableLongControl)
        self.assertEqual(CS.cruiseState.speed, expected)
        self.assertEqual(CS.cruiseState.speedCluster, expected)
        self.assertEqual(intent.preapLateralIntent, ForceDisable)
        self.assertEqual(intent.preapLongitudinalIntent, structs.CarStateSP.PreapLongitudinalIntent.disable)
        CS, _ = self._update(CI)
        self.assertFalse(CS.cruiseState.enabled)
        self.assertFalse(CS.enableLongControl)

  def test_missing_sdm1_is_unlatched_and_does_not_poison_can_valid(self):
    CI = self._make_interface()
    CS, _ = self._update(CI, extra=[])
    self.assertTrue(CS.seatbeltUnlatched)
    self.assertTrue(CS.canValid)

  def test_status_one_is_latched(self):
    CI = self._make_interface()
    CS, _ = self._update(CI, extra=[("SDM1", {"SDM_bcklDrivStatus": 1})])
    self.assertFalse(CS.seatbeltUnlatched)

  def test_status_not_one_is_unlatched(self):
    CI = self._make_interface()
    for status in (0, 2, 3):
      with self.subTest(status=status):
        CS, _ = self._update(CI, extra=[("SDM1", {"SDM_bcklDrivStatus": status})])
        self.assertTrue(CS.seatbeltUnlatched)

  def test_stale_sdm1_is_unlatched(self):
    CI = self._make_interface()
    CS, _ = self._update(CI, extra=[("SDM1", {"SDM_bcklDrivStatus": 1})], t=1)
    self.assertFalse(CS.seatbeltUnlatched)
    CS, _ = CI.update([(1 + int(2e9), [])])
    self.assertTrue(CS.seatbeltUnlatched)

  def test_sdm1_stale_while_other_can_continues_is_unlatched(self):
    CI = self._make_interface()
    CS, _ = self._update(CI, extra=[("SDM1", {"SDM_bcklDrivStatus": 1})], t=1)
    self.assertFalse(CS.seatbeltUnlatched)
    CS, _ = self._update(CI, extra=[], t=1 + int(2e9))
    self.assertTrue(CS.seatbeltUnlatched)
    self.assertTrue(CS.canValid)

  def test_future_sdm1_timestamp_is_unlatched(self):
    CI = self._make_interface()
    CS, _ = self._update(CI, extra=[("SDM1", {"SDM_bcklDrivStatus": 1})], t=int(2e9))
    self.assertFalse(CS.seatbeltUnlatched)
    CS, _ = self._update(CI, extra=[], t=1)
    self.assertTrue(CS.seatbeltUnlatched)
    self.assertTrue(CS.canValid)

  def test_unlatched_refuses_engagement(self):
    CI = self._make_interface()
    CS, _ = self._double_pull(CI, extra=[("SDM1", {"SDM_bcklDrivStatus": 0})])
    self.assertTrue(CS.seatbeltUnlatched)
    self.assertFalse(CS.cruiseState.enabled)
    self.assertFalse(CI.CS.engagement.cruiseEnabled)

  def test_active_unlatch_tears_down_engagement_and_emits_force_disable(self):
    CI = self._make_interface()
    CS, _ = self._double_pull(CI, extra=[("SDM1", {"SDM_bcklDrivStatus": 1})])
    self.assertFalse(CS.seatbeltUnlatched)
    self.assertTrue(CS.cruiseState.enabled)

    CS, CS_SP = self._update(CI, extra=[("SDM1", {"SDM_bcklDrivStatus": 0})], stalk=CruiseButtons.IDLE)
    self.assertTrue(CS.seatbeltUnlatched)
    self.assertFalse(CS.cruiseState.enabled)
    self.assertFalse(CI.CS.engagement.cruiseEnabled)
    self.assertEqual(CS_SP.preapLateralIntent, ForceDisable)

  def test_pedal_on_bus0_coexists_with_sdm1(self):
    with patch.object(type(nap_conf), "pedal_can_zero", new_callable=PropertyMock, return_value=True):
      CI = self._make_interface()
      CS, _ = self._update(CI, extra=[
        ("SDM1", {"SDM_bcklDrivStatus": 1}),
        ("GAS_SENSOR", {"STATE": 5, "INTERCEPTOR_GAS": 0.5, "INTERCEPTOR_GAS2": 0.5}),
      ], bus=0)
      self.assertFalse(CS.seatbeltUnlatched)
      self.assertEqual(CI.CS.pedal.interceptor_state, 5)

  def test_obsolete_safety_bits_cannot_change_takeover_threshold(self):
    for bits in (1 << 8, 8 | (3 << 8)):
      with self.subTest(bits=bits):
        CI = self._make_interface()
        CI.CP.safetyConfigs[0].safetyParam = bits
        CS, _ = self._update(CI, hands=1, stalk=CruiseButtons.MAIN)
        self.assertFalse(CS.steeringDisengage)
        self.assertTrue(CS.cruiseState.enabled)
        CS, _ = self._update(CI, hands=2)
        self.assertTrue(CS.steeringDisengage)
        self.assertFalse(CS.cruiseState.enabled)


if __name__ == "__main__":
  unittest.main()
