"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from pathlib import Path

from opendbc.car.structs import car
from openpilot.common.params import ParamKeyFlag, Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.system.params_migration import TORQUE_CONTROL_TUNE_MIGRATION_VERSION, _migrate_model_bundle_slots, \
  _migrate_preap_auto_lane_change, _migrate_torque_control_tune, clear_conflicting_preap_steering


class TestPreapSteeringMigration(OpenpilotTestCase):
  def test_retiring_pause_cannot_activate_a_conflicting_opt_in(self):
    params = Params()
    pause = Path(params.get_param_path("TeslaPreapHandsOnPause"))
    for old_pause, coop, expected in ((True, True, False), (True, False, False), (False, True, True), (None, True, True)):
      if old_pause is not None:
        pause.write_bytes(b"1" if old_pause else b"0")
      params.put_bool("TeslaPreapCooperativeSteering", coop, block=True)
      clear_conflicting_preap_steering(params)
      params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
      assert not pause.exists()
      assert params.get_bool("TeslaPreapCooperativeSteering") == expected


class TestPreapAutoLaneChangeMigration(OpenpilotTestCase):
  def _params(self, timer, platform):
    params = Params()
    params.put("AutoLaneChangeTimer", timer, block=True)
    if platform:
      params.put("CarPlatformBundle", {"platform": platform}, block=True)
    _migrate_preap_auto_lane_change(params)
    return params

  def test_saved_value_returns_to_nudge_once(self):
    for timer in (-1, 1, 5):
      params = self._params(timer, "TESLA_MODEL_S_PREAP")
      assert params.get("AutoLaneChangeTimer") == 0
      params.put("AutoLaneChangeTimer", timer, block=True)
      _migrate_preap_auto_lane_change(params)
      assert params.get("AutoLaneChangeTimer") == timer
      params.remove("PreapAutoLaneChangeMigrated")

  def test_fingerprinted_car_without_bundle(self):
    params = Params()
    params.put("CarParamsPersistent", car.CarParams.new_message(carFingerprint="TESLA_MODEL_S_PREAP").to_bytes(), block=True)
    params.put("AutoLaneChangeTimer", 3, block=True)
    _migrate_preap_auto_lane_change(params)
    assert params.get("AutoLaneChangeTimer") == 0

  def test_other_cars_keep_their_setting(self):
    assert self._params(3, "TESLA_MODEL_3").get("AutoLaneChangeTimer") == 3

  def test_unknown_car_is_checked_again_later(self):
    params = self._params(3, None)
    assert params.get("AutoLaneChangeTimer") == 3
    params.put("CarPlatformBundle", {"platform": "TESLA_MODEL_S_PREAP"}, block=True)
    _migrate_preap_auto_lane_change(params)
    assert params.get("AutoLaneChangeTimer") == 0


class TestModelBundleSlotMigration(OpenpilotTestCase):
  """Pre-split, a chestnut user's big-model selection lived in the single ActiveBundle.
  The migration seeds both slots; per-source validation later drops whichever does not
  match its own manifest."""

  def test_seeds_chestnut_slot_from_active_bundle(self):
    params = Params()
    bundle = {"ref": "big", "minimumSelectorVersion": 18}
    params.put("ModelManager_ActiveBundle", bundle, block=True)
    _migrate_model_bundle_slots(params)
    assert params.get("ModelManager_ActiveBundleChestnut") == bundle
    assert params.get("ModelManager_ActiveBundle") == bundle

  def test_noop_when_chestnut_slot_already_set(self):
    params = Params()
    params.put("ModelManager_ActiveBundle", {"ref": "small"}, block=True)
    params.put("ModelManager_ActiveBundleChestnut", {"ref": "big"}, block=True)
    _migrate_model_bundle_slots(params)
    assert params.get("ModelManager_ActiveBundleChestnut") == {"ref": "big"}

  def test_noop_when_no_selection(self):
    params = Params()
    _migrate_model_bundle_slots(params)
    assert params.get("ModelManager_ActiveBundleChestnut") is None


class TestTorqueControlTuneMigration(OpenpilotTestCase):
  def test_clears_seeded_v0(self):
    params = Params()
    params.put("TorqueControlTune", 0.0, block=True)
    _migrate_torque_control_tune(params)
    assert params.get("TorqueControlTune") is None
    assert params.get("TorqueControlTuneMigrated") == TORQUE_CONTROL_TUNE_MIGRATION_VERSION

  def test_keeps_v0_with_enforce_torque(self):
    params = Params()
    params.put_bool("EnforceTorqueControl", True, block=True)
    params.put("TorqueControlTune", 0.0, block=True)
    _migrate_torque_control_tune(params)
    assert params.get("TorqueControlTune") == 0.0
    assert params.get("TorqueControlTuneMigrated") == TORQUE_CONTROL_TUNE_MIGRATION_VERSION

  def test_keeps_v1(self):
    params = Params()
    params.put("TorqueControlTune", 1.0, block=True)
    _migrate_torque_control_tune(params)
    assert params.get("TorqueControlTune") == 1.0

  def test_v0_chosen_after_migration_stays(self):
    params = Params()
    _migrate_torque_control_tune(params)
    params.put("TorqueControlTune", 0.0, block=True)
    _migrate_torque_control_tune(params)
    assert params.get("TorqueControlTune") == 0.0
