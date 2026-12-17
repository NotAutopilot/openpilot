"""Cold-start vehicle selection for the Pre-AP Model S.

CAN fingerprint treats address 551 (0x227) at 5 bytes as TESLA_MODEL_S_PREAP.
A 4-byte frame at that address matches no platform, so NAPForcePreAP must
still construct PREAP. With the override off, the 5-byte frame selects PREAP
from CAN. An explicit FINGERPRINT environment variable wins over the override.
"""
from functools import partialmethod
from unittest.mock import MagicMock

import pytest

from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.tesla.preap import nap_conf
from opendbc.car.tesla.values import CAR

from openpilot.cereal import custom, log
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.car.card import Car, startup_get_car

# Decimal 551 (0x227). The logged cars send 5 bytes; 4 bytes matches nobody.
_MATCHING_PREAP = CanData(0x227, b"\x00" * 5, 0)
_UNRECOGNIZED = CanData(0x227, b"\x00" * 4, 0)


class _Params:
  def __init__(self, values: dict[str, bool] | None = None):
    self._values = values or {}

  def get_bool(self, key: str) -> bool:
    return bool(self._values[key]) if key in self._values else False


def _can_recv_factory(frame: CanData):
  def _can_recv(wait_for_one: bool = False):
    del wait_for_one
    return [[frame]]

  return _can_recv


def _can_send(*args, **kwargs):
  del args, kwargs


def _set_obd(_obd: bool) -> None:
  return None


def _startup(params, monkeypatch, frame, *, fingerprint_env=None, skip_fw_query_env=None):
  monkeypatch.delenv("FINGERPRINT", raising=False)
  monkeypatch.delenv("SKIP_FW_QUERY", raising=False)
  if fingerprint_env is not None:
    monkeypatch.setenv("FINGERPRINT", fingerprint_env)
  if skip_fw_query_env is not None:
    monkeypatch.setenv("SKIP_FW_QUERY", skip_fw_query_env)
  return startup_get_car(params, _can_recv_factory(frame), _can_send, _set_obd, False, False, None, None, False)


def test_nap_force_preap_true_constructs_preap_when_can_does_not_match(monkeypatch):
  CI = _startup(_Params({"NAPForcePreAP": True}), monkeypatch, _UNRECOGNIZED)
  assert CI.CP.carFingerprint == CAR.TESLA_MODEL_S_PREAP
  assert CI.CP.brand == "tesla"
  assert not CI.CP.dashcamOnly
  assert CI.CP.safetyConfigs[0].safetyModel == CarParams.SafetyModel.teslaPreap
  assert CI.CP.fingerprintSource == CarParams.FingerprintSource.fixed


@pytest.mark.parametrize("enabled_at_boot", [True, False])
def test_published_preap_safety_survives_passive_transitions(monkeypatch, enabled_at_boot):
  with OpenpilotPrefix():
    # Finish cache writes before the temporary Params directory is removed.
    monkeypatch.setattr(Params, "put", partialmethod(Params.put, block=True))
    params = Params()
    monkeypatch.setattr(nap_conf, "_params", params)
    for key in ("NAPForcePreAP", "OpenpilotEnabledToggle", "NAPPedalEnabled", "NAPRadarEnabled"):
      params.put_bool(key, True, block=True)
    params.put_bool("NAPEnabled", enabled_at_boot, block=True)
    ci = _startup(params, monkeypatch, _UNRECOGNIZED)
    daemon = Car(CI=ci, RI=ci.RadarInterface(ci.CP, ci.CP_SP))

    sizes = []
    for enabled in (enabled_at_boot, not enabled_at_boot) * 3:
      daemon._nap_enabled_live = enabled
      daemon._sync_controls_flag()
      raw = params.get("CarParams")
      sizes.append(len(raw))
      with CarParams.from_bytes(raw) as cp:
        assert cp.passive == (not enabled)
        config, = cp.safetyConfigs
        assert config.safetyModel == (CarParams.SafetyModel.teslaPreap if enabled else CarParams.SafetyModel.noOutput)
        assert config.safetyParam == (3 if enabled else 0)
      if enabled:
        assert daemon.radar_donor_vin is not None
    assert sizes[-2:] == sizes[2:4]


def test_paused_or_stale_panda_revokes_steer_even_with_active_cruise():
  daemon = Car.__new__(Car)
  daemon.initialized_prev = True
  daemon.CI = MagicMock()
  daemon.CI.apply.return_value = (None, [])
  daemon.radar_donor_vin = None
  daemon.pm = MagicMock()
  daemon.sm = MagicMock()
  daemon.can_log_mono_time = 0
  ps = log.PandaState.new_message(safetyModel="teslaPreap", controlsAllowed=True, controlsAllowedLateral=True)
  daemon.sm.__getitem__.return_value = [ps]
  cs = car.CarState.new_message(canValid=True)
  cc = car.CarControl.new_message(latActive=True)
  cc_sp = custom.CarControlSP.new_message()
  for fresh, inhibited, expected in ((True, False, True), (True, True, False), (True, False, True), (False, False, False)):
    ps.steeringControlInhibited = inhibited
    daemon.sm.all_checks.return_value = fresh
    daemon.controls_update(cs, cc, cc_sp)
    daemon.CI.CC.set_panda_steer_allowed.assert_called_with(expected)


def test_coop_requires_matching_panda_mode_and_lateral_permission():
  daemon = Car.__new__(Car)
  daemon.initialized_prev = True
  daemon.CI = MagicMock()
  daemon.CI.CP = CarParams(carFingerprint=CAR.TESLA_MODEL_S_PREAP, safetyConfigs=[{"safetyModel": "teslaPreap", "safetyParam": 129}])
  daemon.CI.apply.return_value = (None, [])
  daemon.radar_donor_vin = None
  daemon.pm = MagicMock()
  daemon.sm = MagicMock()
  daemon.can_log_mono_time = 0
  ps = log.PandaState.new_message(safetyModel="teslaPreap", controlsAllowed=True)
  daemon.sm.__getitem__.return_value = [ps]
  for param, lateral, allowed in ((1, True, False), (129, False, False), (129, True, True)):
    ps.safetyParam = param
    ps.controlsAllowedLateral = lateral
    daemon.controls_update(car.CarState(canValid=True), car.CarControl(latActive=True), custom.CarControlSP())
    daemon.CI.CC.set_panda_steer_allowed.assert_called_with(allowed)


def test_nap_force_preap_false_does_not_force_unrecognized_can(monkeypatch):
  CI = _startup(_Params({"NAPForcePreAP": False}), monkeypatch, _UNRECOGNIZED, skip_fw_query_env="1")
  assert CI.CP.carFingerprint != CAR.TESLA_MODEL_S_PREAP
  assert CI.CP.carFingerprint == "MOCK"
  assert CI.CP.dashcamOnly


def test_nap_force_preap_absent_does_not_force_unrecognized_can(monkeypatch):
  CI = _startup(_Params(), monkeypatch, _UNRECOGNIZED, skip_fw_query_env="1")
  assert CI.CP.carFingerprint != CAR.TESLA_MODEL_S_PREAP
  assert CI.CP.carFingerprint == "MOCK"
  assert CI.CP.dashcamOnly


def test_can_fingerprint_selects_preap_when_override_is_off(monkeypatch):
  CI = _startup(_Params({"NAPForcePreAP": False}), monkeypatch, _MATCHING_PREAP, skip_fw_query_env="1")
  assert CI.CP.carFingerprint == CAR.TESLA_MODEL_S_PREAP
  assert CI.CP.fingerprintSource == CarParams.FingerprintSource.can
  assert not CI.CP.dashcamOnly
  assert CI.CP.safetyConfigs[0].safetyModel == CarParams.SafetyModel.teslaPreap


def test_env_fingerprint_wins_over_nap_force_preap(monkeypatch):
  CI = _startup(_Params({"NAPForcePreAP": True}), monkeypatch, _MATCHING_PREAP,
                fingerprint_env="MOCK", skip_fw_query_env="1")
  assert CI.CP.carFingerprint == "MOCK"
  assert CI.CP.dashcamOnly
