"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.sunnypilot.sunnylink.athena import sunnylinkd
from openpilot.common.test import OpenpilotTestCase


class TestSunnylinkdMethods(OpenpilotTestCase):
  def setup_method(self):
    self.saved_params = []

    self.original_save = sunnylinkd.save_param_from_base64_encoded_string

    def mock_save_param(key, value, compression=False):
      self.saved_params.append((key, value, compression))

    sunnylinkd.save_param_from_base64_encoded_string = mock_save_param  # ty: ignore[invalid-assignment]

  def teardown_method(self):
    sunnylinkd.save_param_from_base64_encoded_string = self.original_save  # ty: ignore[invalid-assignment]

  def test_saveParams_blocked(self):
    blocked_params = {
      "GithubUsername": "attacker",
      "GithubSshKeys": "ssh-rsa attacker_key",
    }

    sunnylinkd.saveParams(blocked_params)

    assert len(self.saved_params) == 0

  def test_saveParams_allowed(self):
    allowed_params = {
      "SpeedLimitOffset": "5",
      "MyCustomParam": "123"
    }

    sunnylinkd.saveParams(allowed_params)

    # verify content
    assert len(self.saved_params) == 2
    keys_saved = [p[0] for p in self.saved_params]
    assert "SpeedLimitOffset" in keys_saved
    assert "MyCustomParam" in keys_saved

  def test_required_mads_cannot_be_modified(self, monkeypatch):
    monkeypatch.setattr(sunnylinkd, "_mads_required", lambda: True)
    sunnylinkd.saveParams({"Mads": "0", "SpeedLimitOffset": "5"})
    assert [item[0] for item in self.saved_params] == ["SpeedLimitOffset"]

  def test_optional_mads_remains_writable(self, monkeypatch):
    monkeypatch.setattr(sunnylinkd, "_mads_required", lambda: False)
    sunnylinkd.saveParams({"Mads": "0"})
    assert [item[0] for item in self.saved_params] == ["Mads"]

  def test_saveParams_mixed(self, monkeypatch):
    monkeypatch.setattr(sunnylinkd, "params", sunnylinkd.Params())
    monkeypatch.setattr(sunnylinkd, "generate_capabilities", lambda params: {"tesla_preap": True})
    mixed_params = {
      "GithubUsername": "attacker",
      "TeslaPreapCooperativeSteering": "MQ==",
      "TeslaPreapHandsOnPause": "MQ==",
      "TeslaPreapHandsOnLevel": "Mw==",
      "TeslaPreapHandsOnMigrated": "MQ==",
      "SpeedLimitOffset": "10"
    }

    sunnylinkd.saveParams(mixed_params)

    # should save allowed one
    assert len(self.saved_params) == 1
    assert self.saved_params[0][0] == "SpeedLimitOffset"
    assert self.saved_params[0][1] == "10"

  def test_saveParams_refuses_local_and_bluetooth_params(self):
    sunnylinkd.saveParams({
      "SunnylinkLocalBleGrants": "e30=",
      "SunnylinkLocalConnectPhoneRequest": "e30=",
      "AthenadUploadQueue": "W10=",
      "BluetoothAllowed": "MQ==",
      "BluetoothEnabled": "MQ==",
      "SpeedLimitOffset": "5",
    })

    assert [p[0] for p in self.saved_params] == ["SpeedLimitOffset"]

  def test_local_params_are_hidden(self, mocker):
    params = mocker.patch.object(sunnylinkd, "Params").return_value
    params.all_keys.return_value = [b"SunnylinkEnabled", b"SunnylinkLocalBleGrants", b"SunnylinkLocalConnectPhoneWindow"]
    mocker.patch.object(sunnylinkd, "get_param_as_byte", return_value=b"1")

    assert sunnylinkd.getParamsAllKeys() == ["SunnylinkEnabled"]
    response = sunnylinkd.getParams(["SunnylinkEnabled", "SunnylinkLocalBleGrants", "SunnylinkLocalConnectPhoneWindow"])
    assert set(response) == {"SunnylinkEnabled", "params"}
    assert "SunnylinkLocal" not in response["params"]

  def test_toggleLogUpload_survives_session_process(self):
    sunnylinkd.DISALLOW_LOG_UPLOAD.clear()
    session = sunnylinkd.fork(sunnylinkd.toggleLogUpload, False)
    session.join()
    assert sunnylinkd.DISALLOW_LOG_UPLOAD.is_set()
    sunnylinkd.DISALLOW_LOG_UPLOAD.clear()
