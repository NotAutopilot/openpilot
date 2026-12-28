import pytest

from openpilot.sunnypilot.system.controllers.preview.longitudinal import LongitudinalState, apply_button


@pytest.mark.parametrize("metric,step", [(True, 1.0), (False, 1.609344)])
def test_one_display_unit_per_press(metric, step):
  state = LongitudinalState(80.25, metric=metric)
  faster = apply_button(state, "UP")
  assert faster.speed_kph == pytest.approx(80.25 + step)
  assert apply_button(faster, "DOWN").speed_kph == pytest.approx(state.speed_kph)
  assert state.speed_kph == 80.25
  assert apply_button(LongitudinalState(144.9, metric=metric), "UP").speed_kph == 145.0
  assert apply_button(LongitudinalState(0.5, metric=metric), "DOWN").speed_kph == 0.0


def test_personality_changes_bounded_gap_and_cycle_wraps():
  standard = LongitudinalState(80.)
  aggressive = apply_button(standard, "LEFT")
  relaxed = apply_button(standard, "RIGHT")
  assert (aggressive.gap_seconds, standard.gap_seconds, relaxed.gap_seconds) == (1.25, 1.45, 1.45)
  assert apply_button(aggressive, "LEFT") == aggressive
  assert apply_button(relaxed, "RIGHT") == relaxed
  assert apply_button(standard, "A") == aggressive
  assert apply_button(aggressive, "A") == relaxed
  assert apply_button(relaxed, "A") == standard
  assert apply_button(standard, "B") is standard


@pytest.mark.parametrize("speed", [-1., 255., float("nan"), float("inf"), True])
def test_invalid_or_uninitialized_speed(speed):
  with pytest.raises(ValueError):
    LongitudinalState(speed)


@pytest.mark.parametrize("personality", [-1, 3, 1.0, True])
def test_invalid_personality(personality):
  with pytest.raises(ValueError):
    LongitudinalState(80., personality=personality)


def test_projection_matches_preap_and_planner():
  from opendbc.car.common.conversions import Conversions as CV
  from opendbc.car.tesla.preap.engagement import PEDAL_MAX_SPEED_KPH
  from openpilot.cereal import log
  from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW
  from openpilot.sunnypilot.system.controllers.preview.longitudinal import MAX_SPEED_KPH, MPH_TO_KPH

  assert MAX_SPEED_KPH == PEDAL_MAX_SPEED_KPH
  assert MPH_TO_KPH == pytest.approx(CV.MPH_TO_KPH)
  for idx in range(3):
    state = LongitudinalState(80., idx)
    assert getattr(log.LongitudinalPersonality, state.personality_name) == idx
    assert get_T_FOLLOW(idx) == state.gap_seconds
