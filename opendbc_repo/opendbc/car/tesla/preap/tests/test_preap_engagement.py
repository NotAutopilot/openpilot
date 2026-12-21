#!/usr/bin/env python3
"""Tests for Pre-AP engagement FSM, specifically the brake-to-disengage path.

The panda safety layer hardcodes brake_pressed=false for Pre-AP (tesla_preap.h:340).
Brake-to-disengage is handled here in the Python layer via the PreAPEngagement FSM.
This test verifies that the brake properly drops longitudinal while keeping lateral.
"""
import unittest

from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from opendbc.car.tesla.values import CruiseButtons as B


class TestPreAPBrakeDisengage(unittest.TestCase):
  """Verify the brake-to-disengage path that the panda safety tests reference."""

  def _make_engagement(self, double_pull=False):
    return PreAPEngagement(double_pull_enabled=double_pull, double_pull_window_ms=750)

  def _engage_single_pull(self, eng, use_pedal=True):
    """Simulate a single-pull engage with pedal mode."""
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,  # MAIN rising edge
      curr_time_ms=1000, v_ego=10.0, speed_units="KPH",
      use_pedal=use_pedal, pedal_long_allowed=use_pedal,
      long_control_allowed=True, real_brake_pressed=False)

  def test_brake_drops_longitudinal_keeps_lateral(self):
    # This is the core invariant: brake drops pedal but keeps steering.
    eng = self._make_engagement()
    self._engage_single_pull(eng, use_pedal=True)
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.enableLongControl)

    # Brake rising edge
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=True)

    # Longitudinal dropped, lateral stays
    self.assertTrue(eng.cruiseEnabled, "Lateral should stay active after brake")
    self.assertFalse(eng.enableLongControl, "Longitudinal should drop on brake")
    self.assertTrue(eng.enableJustCC, "Should transition to CC-only mode")

  def test_brake_no_effect_without_pedal(self):
    # In non-pedal mode (stock CC only), brake doesn't trigger any action
    # in the engagement FSM — stock CC handles its own brake disengage.
    eng = self._make_engagement()
    self._engage_single_pull(eng, use_pedal=False)
    self.assertTrue(eng.cruiseEnabled)

    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=10.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=True)

    # No change — stock CC handles brake disengage independently
    self.assertTrue(eng.cruiseEnabled)

  def test_held_brake_cannot_retain_longitudinal(self):
    eng = self._make_engagement()
    self._engage_single_pull(eng, use_pedal=True)

    eng.preap_brake_pressed_prev = True
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=True)

    self.assertTrue(eng.cruiseEnabled)
    self.assertFalse(eng.enableLongControl)
    self.assertTrue(eng.enableJustCC)

  def test_brake_disengage_then_reengage(self):
    # After brake drops longitudinal, a stalk pull should re-engage everything.
    eng = self._make_engagement()
    self._engage_single_pull(eng, use_pedal=True)

    # Brake drops longitudinal
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=True)
    self.assertFalse(eng.enableLongControl)
    self.assertTrue(eng.cruiseEnabled)

    # Release brake
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=3000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=False)

    # Stalk pull re-engages
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=4000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=False)
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.enableLongControl)


class TestPedalStalk(unittest.TestCase):
  def _new(self, window_ms=750, double_pull=True):
    self.previous = B.IDLE
    self.eng = PreAPEngagement(double_pull_enabled=double_pull, double_pull_window_ms=window_ms)
    return self.eng

  def _sample(self, ms, button, speed=10.0, units="KPH", *, valid=True, sample_ns=None, brake=False, pedal_allowed=True, long_allowed=True):
    events = self.eng.process_buttons(button, self.previous, ms, speed, units, True, pedal_allowed, long_allowed, brake,
                                      pedal_input_valid=valid, stalk_sample_ns=sample_ns)
    self.previous = button
    return events

  def _pair(self, start=1000, gap=250):
    self._sample(start, B.MAIN)
    self._sample(start + 50, B.IDLE)
    self._sample(start + gap, B.MAIN)

  def test_first_pair_captures_on_release_then_resumes_across_brake_and_first_pull(self):
    eng = self._new()
    self._pair()
    self.assertTrue(eng.cruiseEnabled)
    self.assertFalse(eng.enableLongControl)
    self.assertFalse(eng.target_speed_initialized)
    self._sample(1300, B.IDLE, speed=12.0)
    self.assertTrue(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 43.0)
    self._sample(1350, B.IDLE, brake=True)
    self.assertTrue(eng.cruiseEnabled)
    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 43.0)

    # No overlap with the previous second pull, even in rapid succession.
    self._sample(1400, B.MAIN)
    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 43.0)
    self._sample(1450, B.IDLE)
    self._sample(1550, B.MAIN)
    self.assertFalse(eng.enableLongControl)
    self._sample(1600, B.IDLE, speed=25.0)
    self.assertTrue(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 43.0)
    self._sample(1650, B.MAIN)
    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 43.0)

  def test_double_pull_window_is_strict_and_capped(self):
    for window, gap, enabled in ((750, 399, True), (750, 400, False), (250, 249, True), (250, 250, False)):
      with self.subTest(window=window, gap=gap):
        eng = self._new(window)
        self._pair(start=0, gap=gap)
        self.assertFalse(eng.enableLongControl)
        self._sample(gap + 50, B.IDLE)
        self.assertEqual(eng.enableLongControl, enabled)

  def test_double_pull_uses_exact_can_interval(self):
    for interval_ns, enabled in ((399_999_999, True), (400_000_000, False)):
      with self.subTest(interval_ns=interval_ns):
        eng = self._new()
        first_ns = 1_000_900_000
        self._sample(1000, B.MAIN, sample_ns=first_ns)
        self._sample(1050, B.IDLE)
        self._sample(1400, B.MAIN, sample_ns=first_ns + interval_ns)
        self._sample(1450, B.IDLE)
        self.assertEqual(eng.enableLongControl, enabled)

  def test_hold_uses_exact_can_interval(self):
    for duration_ns, expected in ((249_999_999, 37.0), (250_000_000, 72.0)):
      with self.subTest(duration_ns=duration_ns):
        eng = self._new()
        self._sample(800, B.RES_ACCEL)
        self._sample(850, B.IDLE)
        self._sample(1000, B.MAIN)
        self._sample(1050, B.IDLE)
        second_ns = 1_250_900_000
        self._sample(1250, B.MAIN, sample_ns=second_ns)
        self._sample(1450, B.MAIN)
        self.assertFalse(eng.enableLongControl)
        self._sample(1500, B.IDLE, speed=20.0, sample_ns=second_ns + duration_ns)
        self.assertTrue(eng.enableLongControl)
        self.assertEqual(eng.pedal_speed_kph, expected)

  def test_release_cannot_bridge_gap_over_200_ms(self):
    for gap_ns, enabled in ((200_000_000, True), (200_000_001, False)):
      with self.subTest(gap_ns=gap_ns):
        eng = self._new()
        self._pair()
        self._sample(1450, B.IDLE, sample_ns=1_250_000_000 + gap_ns)
        self.assertEqual(eng.enableLongControl, enabled)
        self.assertEqual(eng.target_speed_initialized, enabled)

  def test_one_sustained_pull_never_enables(self):
    eng = self._new()
    for ms in range(0, 801, 100):
      self._sample(ms, B.MAIN)
    self._sample(850, B.IDLE)
    self.assertTrue(eng.cruiseEnabled)
    self.assertFalse(eng.enableLongControl)
    self.assertFalse(eng.target_speed_initialized)

  def test_hold_captures_once_on_first_fresh_threshold_sample(self):
    for duration, button, expected in ((249, B.IDLE, 37.0), (250, B.IDLE, 72.0), (250, B.MAIN, 72.0)):
      with self.subTest(duration=duration, button=button):
        eng = self._new()
        self._sample(800, B.RES_ACCEL)
        self._sample(850, B.IDLE)
        self._pair()
        self._sample(1350, B.MAIN)
        self._sample(1250 + duration - 1, B.MAIN)
        self.assertFalse(eng.enableLongControl)
        self.assertEqual(eng.pedal_speed_kph, 37.0)
        self._sample(1250 + duration, button, speed=20.0)
        self.assertTrue(eng.enableLongControl)
        self.assertEqual(eng.pedal_speed_kph, expected)
        self._sample(1600, button, speed=21.0)
        self._sample(1650, B.IDLE, speed=22.0)
        self.assertTrue(eng.enableLongControl)
        self.assertEqual(eng.pedal_speed_kph, expected)

  def test_cached_frames_do_not_extend_or_complete_hold(self):
    eng = self._new()
    self._pair()
    self._sample(1450, B.MAIN)
    self._sample(1500, B.MAIN, sample_ns=1_450_000_000)
    self.assertFalse(eng.enableLongControl)
    self._sample(1510, B.MAIN, speed=20.0, sample_ns=1_500_000_000)
    self.assertTrue(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 72.0)

  def test_stale_release_backwards_time_or_missing_frames_abort(self):
    for button, timestamp in ((B.IDLE, 1250), (B.MAIN, 1249), (B.IDLE, 1451), (B.MAIN, 1451)):
      with self.subTest(button=button, timestamp=timestamp):
        eng = self._new()
        self._pair()
        self._sample(1451, button, sample_ns=timestamp * 1_000_000)
        self._sample(1500, B.IDLE)
        self.assertFalse(eng.enableLongControl)
        self.assertFalse(eng.target_speed_initialized)

  def test_brake_or_lost_permission_aborts_either_phase_even_on_cached_frame(self):
    for interrupt in ({"brake": True}, {"valid": False}, {"pedal_allowed": False}, {"long_allowed": False}):
      for first in (True, False):
        with self.subTest(interrupt=interrupt, first=first):
          eng = self._new()
          self._sample(1000, B.MAIN)
          self._sample(1050, B.IDLE)
          if first:
            self._sample(1100, B.IDLE, sample_ns=1_050_000_000, **interrupt)
          self._sample(1250, B.MAIN)
          if not first:
            self._sample(1260, B.MAIN, sample_ns=1_250_000_000, **interrupt)
          self._sample(1300, B.IDLE)
          self.assertTrue(eng.cruiseEnabled)
          self.assertFalse(eng.enableLongControl)
          self.assertFalse(eng.target_speed_initialized)

  def test_cancel_wins_during_either_pull_and_immediately_after_resolution_or_adjustment(self):
    for phase in ("first", "second", "active", "adjusted"):
      with self.subTest(phase=phase):
        eng = self._new()
        self._sample(800, B.RES_ACCEL)
        self._sample(850, B.IDLE)
        self._sample(1000, B.MAIN)
        if phase != "first":
          self._sample(1050, B.IDLE)
          self._sample(1250, B.MAIN)
        if phase in ("active", "adjusted"):
          self._sample(1300, B.IDLE)
          self.assertTrue(eng.enableLongControl)
        if phase == "adjusted":
          self._sample(1320, B.RES_ACCEL)
        events = self._sample(1340, B.CANCEL)
        self.assertEqual(events[0].type, structs.CarState.ButtonEvent.Type.cancel)
        self.assertFalse(eng.cruiseEnabled)
        self.assertFalse(eng.enableLongControl)
        self._sample(1360, B.IDLE)
        self.assertTrue(eng.target_speed_initialized)
        self.assertEqual(eng.pedal_speed_kph, 38.0 if phase == "adjusted" else 37.0)
        self._sample(1380, B.MAIN)
        self._sample(1400, B.IDLE)
        self.assertFalse(eng.enableLongControl)

  def test_interrupted_second_pull_cannot_resolve_or_repeat(self):
    eng = self._new()
    self._pair()
    self._sample(1300, B.DECEL_SET)
    self._sample(1350, B.IDLE)
    self._sample(1400, B.MAIN)
    self._sample(1450, B.IDLE)
    self.assertFalse(eng.enableLongControl)
    self.assertFalse(eng.target_speed_initialized)

  def test_invalid_main_is_not_a_request_even_after_cancel(self):
    eng = self._new()
    self._sample(1000, B.CANCEL)
    self.assertEqual(self._sample(1050, B.MAIN, valid=False), [])
    self._sample(1100, B.MAIN)
    self._sample(1150, B.IDLE)
    self.assertFalse(eng.cruiseEnabled)
    self.assertFalse(eng.enableLongControl)

  def test_detents_adjust_saved_max_not_actual_and_never_engage(self):
    for soft, deep, sign in ((B.RES_ACCEL, B.RES_ACCEL_2ND, 1), (B.DECEL_SET, B.DECEL_2ND, -1)):
      with self.subTest(direction=sign):
        eng = self._new()
        self._sample(1000, soft, speed=12.0)
        self.assertEqual(eng.pedal_speed_kph, 43.0 + sign)
        self._sample(1050, deep, speed=30.0)
        self._sample(1100, deep, speed=30.0)
        self._sample(1150, soft, speed=30.0)
        self._sample(1200, B.IDLE)
        self.assertEqual(eng.pedal_speed_kph, 43.0 + 5 * sign)
        self._sample(1250, deep, speed=30.0)
        self._sample(1300, B.IDLE)
        self.assertEqual(eng.pedal_speed_kph, 43.0 + 10 * sign)
        self.assertFalse(eng.cruiseEnabled)
        self.assertFalse(eng.enableLongControl)
        self._pair(1500)
        self._sample(1800, B.IDLE)
        self._sample(1850, soft, speed=30.0)
        self.assertTrue(eng.enableLongControl)
        self.assertEqual(eng.pedal_speed_kph, 43.0 + 11 * sign)

  def test_rejected_neutral_cannot_repeat_held_detent(self):
    for rejected in ({"sample_ns": 990_000_000}, {"sample_ns": 1_000_000_000}, {"valid": False}):
      with self.subTest(rejected=rejected):
        eng = self._new()
        self._sample(1000, B.RES_ACCEL_2ND)
        self.assertEqual(eng.pedal_speed_kph, 41.0)
        self._sample(1020, B.IDLE, **rejected)
        self._sample(1050, B.RES_ACCEL_2ND)
        self.assertEqual(eng.pedal_speed_kph, 41.0)
        self._sample(1100, B.IDLE)
        self._sample(1150, B.RES_ACCEL_2ND)
        self.assertEqual(eng.pedal_speed_kph, 46.0)

  def test_no_entry_allows_active_adjustment_but_not_reengagement(self):
    eng = self._new()
    self._pair()
    self._sample(1300, B.IDLE)
    self._sample(1350, B.RES_ACCEL, long_allowed=False)
    self.assertEqual(eng.pedal_speed_kph, 37.0)
    self._sample(1400, B.RES_ACCEL_2ND, long_allowed=False)
    self.assertEqual(eng.pedal_speed_kph, 41.0)
    self._sample(1450, B.IDLE, long_allowed=False)
    self._sample(1500, B.DECEL_2ND, long_allowed=False)
    self.assertEqual(eng.pedal_speed_kph, 36.0)
    self.assertTrue(eng.enableLongControl)
    self._sample(1550, B.IDLE)
    self._sample(1600, B.MAIN, long_allowed=False)
    self.assertFalse(eng.enableLongControl)
    self._sample(1650, B.IDLE)
    self._sample(1700, B.MAIN)
    self._sample(1750, B.IDLE)
    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 36.0)

  def test_active_adjustment_requires_healthy_fresh_input(self):
    for block in ({"brake": True}, {"pedal_allowed": False}, {"valid": False}, {"sample_ns": 1_300_000_000},
                  {"speed": float("nan")}, {"units": "UNKNOWN"}):
      with self.subTest(block=block):
        eng = self._new()
        self._pair()
        self._sample(1300, B.IDLE)
        self._sample(1350, B.RES_ACCEL_2ND, long_allowed=False, **block)
        self._sample(1400, B.RES_ACCEL_2ND)
        self.assertEqual(eng.pedal_speed_kph, 36.0)

  def test_drop_pedal_longitudinal_cancels_pending_and_preserves_max(self):
    eng = self._new()
    self._pair()
    self._sample(1300, B.IDLE)
    eng.drop_pedal_longitudinal()
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.enableJustCC)
    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 36.0)
    self._pair(1500)
    eng.drop_pedal_longitudinal()
    self._sample(1800, B.IDLE, speed=20.0)
    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 36.0)

  def test_mph_capture_and_adjustment(self):
    eng = self._new()
    self._pair()
    self._sample(1300, B.IDLE, speed=40.7 * CV.MPH_TO_MS, units="MPH")
    self.assertAlmostEqual(eng.pedal_speed_kph, 41 * CV.MPH_TO_KPH)
    self._sample(1350, B.DECEL_2ND, units="MPH")
    self.assertAlmostEqual(eng.pedal_speed_kph, 36 * CV.MPH_TO_KPH)
    self._sample(1400, B.IDLE)
    self._sample(1450, B.RES_ACCEL, speed=30.0, units="MPH")
    self.assertAlmostEqual(eng.pedal_speed_kph, 37 * CV.MPH_TO_KPH)

  def test_zero_resumes_and_upper_bound_applies_to_hold_and_detents(self):
    eng = self._new()
    self._sample(800, B.DECEL_2ND, speed=0.5)
    self._sample(850, B.IDLE)
    self._pair()
    self._sample(1300, B.IDLE)
    self.assertTrue(eng.target_speed_initialized)
    self.assertTrue(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 0.0)
    self._pair(1500)
    for ms in range(1850, 2251, 100):
      self._sample(ms, B.MAIN, speed=50.0)
    self.assertEqual(eng.pedal_speed_kph, 145.0)
    self._sample(2300, B.IDLE)
    self._sample(2350, B.RES_ACCEL_2ND)
    self.assertEqual(eng.pedal_speed_kph, 145.0)

  def test_blocked_detent_never_applies_later(self):
    for interrupt in ({"brake": True}, {"valid": False}, {"pedal_allowed": False}, {"long_allowed": False},
                      {"speed": float("nan")}, {"units": "UNKNOWN"}):
      with self.subTest(interrupt=interrupt):
        eng = self._new()
        self._sample(1000, B.RES_ACCEL, **interrupt)
        self._sample(1050, B.RES_ACCEL)
        self._sample(1100, B.RES_ACCEL_2ND)
        self._sample(1150, B.IDLE)
        self.assertFalse(eng.target_speed_initialized)
        self.assertFalse(eng.enableLongControl)

  def test_takeover_while_disengaged_preserves_even_zero_max(self):
    eng = self._new()
    self._sample(800, B.DECEL_2ND, speed=0.5)
    self._sample(850, B.IDLE)
    eng.handle_steering_disengage(True)
    eng.handle_steering_disengage(False)
    self.assertTrue(eng.target_speed_initialized)
    self.assertEqual(eng.pedal_speed_kph, 0.0)
    self.assertFalse(eng.cruiseEnabled or eng.enableLongControl)

  def test_fault_or_drive_exit_clears_max_and_pending_request(self):
    for cause in ("pedal", "gear"):
      with self.subTest(cause=cause):
        eng = self._new()
        self._sample(800, B.RES_ACCEL)
        self._sample(850, B.IDLE)
        self._pair()
        if cause == "pedal":
          eng.handle_pedal_unavailable()
        else:
          eng.check_can_engage(False, structs.CarState.GearShifter.park, False)
        self._sample(1300, B.IDLE)
        self.assertFalse(eng.enableLongControl)
        self.assertFalse(eng.target_speed_initialized)
        self.assertEqual(eng.pedal_speed_kph, 0.0)

  def test_single_pull_captures_immediately_and_reset_revokes_long_only(self):
    eng = self._new(double_pull=False)
    self._sample(800, B.RES_ACCEL)
    self._sample(850, B.IDLE)
    self._sample(1000, B.MAIN, speed=20.0)
    self.assertTrue(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 72.0)
    eng.reset_pedal_speed()
    self.assertTrue(eng.cruiseEnabled)
    self.assertFalse(eng.enableLongControl)
    self.assertFalse(eng.target_speed_initialized)
    self.assertEqual(eng.pedal_speed_kph, 0.0)


class TestNoPedalCCEngage(unittest.TestCase):
  """Tests for no-pedal stock CC engage: DI state gating, double-pull behavior."""

  def _make_engagement(self):
    return PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=750)

  def _double_pull(self, eng, t1=1000, t2=1400, di_cruise_state="OFF"):
    """Simulate a double-pull in no-pedal mode."""
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=t1, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state=di_cruise_state)
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=2,
      curr_time_ms=t1 + 50, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state=di_cruise_state)
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=t2, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state=di_cruise_state)
    return eng

  def test_stock_cancel_echo_still_ignored(self):
    eng = self._make_engagement()
    eng.process_buttons(B.MAIN, B.IDLE, 1000, 15.0, "KPH", False, False, True, False)
    events = eng.process_buttons(B.CANCEL, B.MAIN, 1100, 15.0, "KPH", False, False, True, False)
    self.assertEqual(events[0].type, structs.CarState.ButtonEvent.Type.unknown)
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.pending_enable)

  def test_double_pull_di_off_engage_needed_set_anyway(self):
    """Double-pull with DI OFF still sets engage_needed. SET_ACCEL spoofs to
    an unarmed DI are ignored — the spoofer's 500ms ENGAGING timeout exits
    cleanly, and teslaCCNotArmed surfaces the unarmed state to the user.
    Broader gate (was STANDBY-only) avoids missing the engage when DI is
    transitioning through PRE_FAULT/STANDSTILL/etc at the second-pull frame."""
    eng = self._make_engagement()
    self._double_pull(eng, di_cruise_state="OFF")
    self.assertTrue(eng.cruiseEnabled, "Lateral should be enabled")
    self.assertTrue(eng.preap_cc_engage_needed,
                    "engage_needed fires on any non-ENABLED DI state")

  def test_double_pull_di_standby_sets_engage(self):
    """Double-pull with DI STANDBY should set engage_needed for SET_ACCEL spoof."""
    eng = self._make_engagement()
    self._double_pull(eng, di_cruise_state="STANDBY")
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.preap_cc_engage_needed, "Should engage when DI is STANDBY")

  def test_single_pull_cc_running_cancels_immediately(self):
    """Single pull with DI ENABLED: cancel fires on the same frame for safety —
    no scheduled-window delay. The spoofer's CANCEL_DELAY_FRAMES (100ms) and
    frame-slot alignment still apply downstream."""
    eng = self._make_engagement()
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=1000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="ENABLED")
    self.assertTrue(eng.preap_cc_cancel_needed,
                    "Cancel must fire immediately on first pull, not after window")

  def test_double_pull_cc_running_cancel_then_reengage(self):
    """Double-pull with DI ENABLED: first pull fires cancel immediately
    (visible briefly on the bus), second pull re-engages. The cancel-then-
    engage flicker is the accepted tradeoff for instant single-pull cancel."""
    eng = self._make_engagement()
    self._double_pull(eng, t1=1000, t2=1400, di_cruise_state="ENABLED")
    # After the double-pull, engage_needed is the live event from the second
    # pull (single-frame semantics — the first pull's cancel_needed was on
    # an earlier frame, already consumed by the spoofer).
    self.assertTrue(
      eng.preap_cc_engage_needed,
      "Second pull within window must set engage_needed even if first pull already canceled",
    )

  def test_single_pull_cc_standby_cancels_immediately(self):
    """Single pull with DI STANDBY: cancel must fire on the same frame so any
    DI auto-engage from the driver's physical MAIN pull is killed within ~100ms.
    Was previously gated on a 750/400ms window expiry; that left CC briefly
    engaged in normal driving — see drive d0cdc986 follow-up."""
    eng = self._make_engagement()
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=1000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")
    self.assertTrue(eng.preap_cc_cancel_needed,
                    "Cancel must fire on the same frame regardless of DI state")
    self.assertTrue(eng.cruiseEnabled)
    self.assertFalse(eng.enableLongControl)

  def test_happy_path_armed_double_pull_engages(self):
    """Regression: user arms CC (STANDBY), double-pulls → engage fires, no cancel."""
    eng = self._make_engagement()
    self._double_pull(eng, di_cruise_state="STANDBY")
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.preap_cc_engage_needed)
    self.assertFalse(eng.preap_cc_cancel_needed, "Must not cancel the user's armed CC")

  def test_double_pull_di_off_then_arm_and_repull(self):
    """User double-pulls with DI OFF (lateral on, engage_needed fires futilely),
    later arms cruise, pulls again."""
    eng = self._make_engagement()
    self._double_pull(eng, t1=1000, t2=1400, di_cruise_state="OFF")
    self.assertTrue(eng.preap_cc_engage_needed,
                    "Broader gate fires engage_needed on OFF too; spoofer times out")
    self.assertTrue(eng.cruiseEnabled)

    # User presses end-stalk (MAIN) to arm — seen as a first pull (>750ms later)
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=3000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")
    self.assertTrue(eng.pending_enable)

    # Second pull within window — double-pull with DI now STANDBY
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=2,
      curr_time_ms=3050, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=3500, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")
    self.assertTrue(eng.preap_cc_engage_needed, "Should engage after arming + re-pull")


class TestNoPedalUpDownPassthrough(unittest.TestCase):
  """In no-pedal mode, up/down stalk presses must not mutate NAP's FSM. Stock CC
  speed adjust is handled by the DI reading the driver's direct stalk messages;
  NAP has nothing to contribute. See the stalk-fsm-single-pull-cancel thread."""

  def _engage_lateral_only(self, eng):
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=1000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")

  def test_accel_press_leaves_enable_long_false(self):
    eng = PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=750)
    self._engage_lateral_only(eng)
    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 0.0)

    # Driver presses stalk up (RES_ACCEL = 16)
    eng.process_buttons(
      cruise_buttons=16, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="ENABLED")

    self.assertFalse(eng.enableLongControl,
                     "Up press in no-pedal must not auto-promote enableLongControl")
    self.assertEqual(eng.pedal_speed_kph, 0.0,
                     "Up press in no-pedal must not mutate pedal_speed_kph")

  def test_decel_press_leaves_enable_long_false(self):
    eng = PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=750)
    self._engage_lateral_only(eng)

    eng.process_buttons(
      cruise_buttons=32, prev_cruise_buttons=0,  # DECEL_SET
      curr_time_ms=2000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="ENABLED")

    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 0.0)


if __name__ == "__main__":
  unittest.main()
