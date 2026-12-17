from dataclasses import replace
from types import SimpleNamespace

from openpilot.selfdrive.ui.sunnypilot.onroad.preap_speed import (
  UNSET_TEXT,
  SpeedInputs,
  is_pedal_preap,
  read_preap_speed,
  select_preap_speed,
)
from openpilot.selfdrive.ui.ui_state import UIStatus


ACTIVE = SpeedInputs(
  pedal_preap=True,
  saved_kph=72.0,
  metric=True,
  long_active=True,
  long_control_fresh=True,
  pedal_authority=True,
  car_state_fresh=True,
  gas_override=False,
  plan_fresh=True,
  plan_source="cruise",
  plan_v_target_ms=20.0,
)


def _pedal_cp(**overrides):
  cp = SimpleNamespace(brand="tesla", carFingerprint="TESLA_MODEL_S_PREAP", openpilotLongitudinalControl=True, pcmCruise=False)
  vars(cp).update(overrides)
  return cp


def test_other_cars_and_no_pedal_do_not_apply():
  assert not is_pedal_preap(None)
  assert not is_pedal_preap(_pedal_cp(brand="honda", carFingerprint="HONDA_CIVIC"))
  assert not is_pedal_preap(_pedal_cp(carFingerprint="TESLA_MODEL_3"))
  assert not is_pedal_preap(_pedal_cp(openpilotLongitudinalControl=False, pcmCruise=True))
  assert is_pedal_preap(_pedal_cp())
  assert not select_preap_speed(replace(ACTIVE, pedal_preap=False, plan_source="sccVision", plan_v_target_ms=10.0)).applies


def test_unset_dash_is_not_literal_zero():
  unset = select_preap_speed(replace(ACTIVE, saved_kph=255.0, long_active=False))
  negative = select_preap_speed(replace(ACTIVE, saved_kph=-1.0, long_active=False))
  zero = select_preap_speed(replace(ACTIVE, saved_kph=0.0, long_active=False))

  assert unset.prominent == UNSET_TEXT and unset.saved_text == ""
  assert negative.prominent == UNSET_TEXT and negative.saved_text == ""
  assert zero.prominent == "0" and zero.saved_text == "0"
  assert zero.prominent != unset.prominent
  assert unset.grey and not unset.dynamic
  assert zero.grey and not zero.dynamic


def test_off_and_lateral_only_keep_saved_max_grey():
  off = select_preap_speed(replace(ACTIVE, long_active=False, pedal_authority=False))
  lateral = select_preap_speed(replace(ACTIVE, long_active=False, pedal_authority=False, saved_kph=64.0))

  assert off.prominent == "72" and off.caption("MAX") == "MAX"
  assert off.grey and not off.dynamic
  assert lateral.prominent == "64" and lateral.grey


def test_active_cruise_shows_normal_max_including_zero():
  cruise = select_preap_speed(ACTIVE)
  zero = select_preap_speed(replace(ACTIVE, saved_kph=0.0, plan_v_target_ms=0.0))

  assert cruise.applies and not cruise.grey and not cruise.dynamic
  assert cruise.prominent == "72" and cruise.caption("MAX") == "MAX"
  assert zero.prominent == "0" and not zero.grey and zero.caption("MAX") == "MAX"


def test_fresh_lower_dynamic_sources_stay_in_front_of_saved_max():
  for source in ("sccVision", "sccMap", "speedLimitAssist", 1, 2, 3, "LongitudinalPlanSource.sccVision"):
    shown = select_preap_speed(replace(ACTIVE, plan_source=source, plan_v_target_ms=10.0, saved_kph=50.0))
    assert shown.dynamic and shown.prominent == "36" and shown.saved_text == "50"
    assert shown.caption("MAX") == "MAX 50"
    assert not shown.grey


def test_dynamic_target_must_be_a_fresh_lower_winner():
  lower = replace(ACTIVE, plan_source="sccVision", plan_v_target_ms=10.0)
  assert not select_preap_speed(replace(lower, plan_source="cruise")).dynamic
  assert not select_preap_speed(replace(lower, plan_v_target_ms=30.0)).dynamic
  assert not select_preap_speed(replace(lower, plan_v_target_ms=20.0)).dynamic
  assert not select_preap_speed(replace(lower, plan_v_target_ms=19.9, metric=False)).dynamic
  assert not select_preap_speed(replace(lower, plan_v_target_ms=float("nan"))).dynamic
  assert not select_preap_speed(replace(lower, plan_v_target_ms=-1.0)).dynamic
  assert not select_preap_speed(replace(lower, saved_kph=255.0, plan_source="sccMap")).dynamic

  stale = select_preap_speed(replace(lower, plan_fresh=False))
  assert stale.prominent == "72" and not stale.grey and not stale.dynamic


def test_override_stale_control_and_authority_off_are_not_active():
  lower = replace(ACTIVE, plan_source="sccVision", plan_v_target_ms=10.0)
  for inputs in (
    replace(lower, gas_override=True),
    replace(lower, long_active=False),
    replace(lower, long_control_fresh=False),
    replace(lower, pedal_authority=False),
    replace(lower, car_state_fresh=False),
  ):
    shown = select_preap_speed(inputs)
    assert shown.grey and not shown.dynamic
    assert shown.prominent == "72" and shown.caption("MAX") == "MAX"


def test_imperial_conversion_uses_the_hud_factor():
  shown = select_preap_speed(replace(ACTIVE, metric=False, saved_kph=50.0, plan_source="speedLimitAssist", plan_v_target_ms=10.0))
  assert shown.prominent == "22" and shown.saved_text == "31" and shown.caption("MAX") == "MAX 31"


def _state(sm, cp=None, status=UIStatus.ENGAGED, metric=True, started_frame=0):
  return SimpleNamespace(CP=cp if cp is not None else _pedal_cp(), sm=sm, status=status, is_metric=metric, started_frame=started_frame)


class _Sm(dict):
  def __init__(self, saved=72.0, long_active=True, authority=True, override=False, source="cruise", v_target=20.0, alive=True, valid=True, recv=1):
    super().__init__(
      {
        "carState": SimpleNamespace(vCruiseCluster=saved, pedalLongActive=authority),
        "carControl": SimpleNamespace(longActive=long_active, cruiseControl=SimpleNamespace(override=override)),
        "longitudinalPlanSP": SimpleNamespace(longitudinalPlanSource=source, vTarget=v_target),
      }
    )
    services = ("carState", "carControl", "longitudinalPlanSP")
    self.recv_frame = dict.fromkeys(services, recv)
    self.alive = dict.fromkeys(services, alive)
    self.valid = dict.fromkeys(services, valid)


def test_reader_uses_cluster_kph_and_refuses_false_authority():
  zero = read_preap_speed(_state(_Sm(saved=0.0, long_active=False, authority=False)))
  unset = read_preap_speed(_state(_Sm(saved=255.0, long_active=False, authority=False)))
  unseen = read_preap_speed(_state(_Sm(saved=0.0), started_frame=5))
  assert zero.prominent == "0" and zero.grey
  assert unset.prominent == UNSET_TEXT and unset.saved_text == ""
  assert unseen.prominent == UNSET_TEXT

  active = read_preap_speed(_state(_Sm()))
  assert active.prominent == "72" and not active.grey and not active.dynamic

  for state in (
    _state(_Sm(long_active=False, source="sccVision", v_target=10.0)),
    _state(_Sm(authority=False, source="sccVision", v_target=10.0)),
    _state(_Sm(override=True, source="sccVision", v_target=10.0)),
    _state(_Sm(source="sccVision", v_target=10.0), status=UIStatus.OVERRIDE),
    _state(_Sm(alive=False, source="sccVision", v_target=10.0)),
    _state(_Sm(valid=False, source="sccVision", v_target=10.0)),
  ):
    shown = read_preap_speed(state)
    assert shown.grey and not shown.dynamic and shown.prominent == "72"

  no_pedal = read_preap_speed(_state(_Sm(source="sccVision", v_target=10.0), cp=_pedal_cp(pcmCruise=True, openpilotLongitudinalControl=False)))
  assert not no_pedal.applies


def test_reader_falls_back_from_zero_target_when_only_plan_goes_stale():
  sm = _Sm(source="sccVision", v_target=0.0)
  state = _state(sm)
  stopped = read_preap_speed(state)
  assert stopped.prominent == "0" and stopped.caption("MAX") == "MAX 72"
  sm.alive["longitudinalPlanSP"] = False
  resumed = read_preap_speed(state)
  assert resumed.prominent == "72" and not resumed.grey and not resumed.dynamic
