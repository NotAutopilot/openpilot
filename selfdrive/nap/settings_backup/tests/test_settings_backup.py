"""Fast unit tests for the fork-safe NAP settings backup (no native Params needed)."""
from __future__ import annotations

import json
import os
import re
from pathlib import Path

import pytest

from openpilot.selfdrive.nap.settings_backup import backup as bk

REPO_ROOT = Path(__file__).resolve().parents[4]
PARAMS_KEYS_H = REPO_ROOT / "common" / "params_keys.h"

# Defaults as declared in common/params_keys.h / opendbc nap_params DEFAULTS.
FEATURE_DEFAULTS = {
  "NAPAdaptiveAccel": True,
  "NAPFollowDistance": 4,
  # Hardware entries are present in the real DEFAULTS table and must be ignored by reset.
  "NAPPedalEnabled": False,
  "NAPPedalCalibDone": False,
  "NAPRadarEnabled": False,
  "NAPForcePreAP": False,
}


class FakeParams:
  """Minimal stand-in for openpilot.common.params.Params (typed get/put)."""

  def __init__(self, values=None):
    self.values = dict(values or {})

  def get(self, key, block=False, return_default=False):
    return self.values.get(key)

  def put(self, key, value):
    assert not isinstance(value, bool), f"bool written with put() for {key}"
    self.values[key] = value

  def put_bool(self, key, value):
    self.values[key] = bool(value)

  def remove(self, key):
    self.values.pop(key, None)


def parse_nap_keys_from_header() -> dict[str, tuple[str, str]]:
  """Return {key: (flags, type)} for every NAP* key declared in params_keys.h."""
  text = PARAMS_KEYS_H.read_text()
  out = {}
  for m in re.finditer(r'\{\s*"(NAP[A-Za-z0-9_]*)"\s*,\s*\{\s*([^,}]+?)\s*,\s*([A-Z]+)', text):
    out[m.group(1)] = (m.group(2).strip(), m.group(3).strip())
  return out


def header_types() -> dict[str, str]:
  return {k: t for k, (_, t) in parse_nap_keys_from_header().items()}


LIVE = {
  "NAPPedalEnabled": True,
  "NAPPedalCanBus": 0,
  "NAPPedalProfile": 3,
  "NAPPedalCalibDone": True,
  "NAPPedalCalibFactor": 1.25,
  "NAPPedalCalibMax": 98.0,
  "NAPPedalCalibMin": -2.5,
  "NAPPedalCalibZero": 0.4,
  "NAPRadarEnabled": True,
  "NAPRadarBehindNosecone": True,
  "NAPRadarOffset": -0.27,
  "NAPiBoosterEnabled": False,
  "NAPBrakeFactor": 1.5,
  "NAPForcePreAP": True,
  "NAPAdaptiveAccel": False,
  "NAPFollowDistance": 6,
}


# --- key classification ------------------------------------------------------

def test_key_classification_matches_params_header():
  declared = parse_nap_keys_from_header()
  assert declared, "no NAP* keys found in params_keys.h"
  persistent = {k for k, (flags, _) in declared.items() if "PERSISTENT" in flags}
  shared = set(bk.SHARED_HARDWARE_NAP_KEYS)
  feature = set(bk.FORK_FEATURE_KEYS)

  assert not (shared & feature), "a key cannot be both shared hardware and fork feature"
  assert shared | feature == persistent, (
    f"missing: {sorted(persistent - shared - feature)}, extra: {sorted((shared | feature) - persistent)}")
  # Every transient NAP key is known and excluded.
  transient = set(declared) - persistent
  assert transient == set(bk.TRANSIENT_NAP_KEYS)
  assert not (transient & (shared | feature))


def test_key_types_match_params_header():
  types = header_types()
  for key in bk.ALL_BACKED_UP_KEYS:
    if key in bk._BOOL_KEYS:
      assert types[key] == "BOOL", key
    elif key in bk._INT_KEYS:
      assert types[key] == "INT", key
    elif key in bk._FLOAT_KEYS:
      assert types[key] == "FLOAT", key
    else:
      pytest.fail(f"{key} has no declared type in backup.py")
  typed = bk._BOOL_KEYS | bk._INT_KEYS | bk._FLOAT_KEYS
  assert typed == set(bk.ALL_BACKED_UP_KEYS)


def test_upstream_fork_identity_is_nap():
  assert bk.FORK_ID == "nap"
  assert len(bk.SHARED_HARDWARE_NAP_KEYS) == 14
  assert len(bk.FORK_FEATURE_KEYS) == 2


# --- paths / fork isolation --------------------------------------------------

def test_backup_path_uses_fork_id(tmp_path, monkeypatch):
  monkeypatch.delenv("NAP_SETTINGS_BACKUP_PATH", raising=False)
  monkeypatch.setenv("NAP_FORK_DATA_ROOT", str(tmp_path))
  assert bk.backup_path() == str(tmp_path / "nap" / "settings_backup.json")
  assert bk.fork_data_dir("myfork") == str(tmp_path / "myfork")


def test_downstream_fork_id_isolation(tmp_path, monkeypatch):
  monkeypatch.delenv("NAP_SETTINGS_BACKUP_PATH", raising=False)
  monkeypatch.setenv("NAP_FORK_DATA_ROOT", str(tmp_path))
  nap_params = FakeParams(LIVE)
  assert bk.save_settings_backup(nap_params)
  nap_file = tmp_path / "nap" / "settings_backup.json"
  before = nap_file.read_text()

  # A downstream fork with its own FORK_ID writes only to its own folder.
  monkeypatch.setattr(bk, "FORK_ID", "myfork")
  other = dict(LIVE, NAPFollowDistance=2)
  assert bk.save_settings_backup(FakeParams(other))
  my_file = tmp_path / "myfork" / "settings_backup.json"
  assert my_file.exists()
  assert json.loads(my_file.read_text())["fork_id"] == "myfork"
  assert nap_file.read_text() == before
  assert sorted(p.name for p in tmp_path.iterdir()) == ["myfork", "nap"]


# --- save --------------------------------------------------------------------

def test_save_writes_all_keys_atomically(tmp_path):
  path = tmp_path / "nap" / "settings_backup.json"
  assert bk.save_settings_backup(FakeParams(LIVE), path=str(path)) is True
  data = json.loads(path.read_text())
  assert data["version"] == bk.BACKUP_VERSION
  assert data["fork_id"] == "nap"
  assert data["params"] == LIVE
  # No temp files left behind.
  assert [p.name for p in path.parent.iterdir()] == ["settings_backup.json"]
  # Unchanged snapshot is not rewritten.
  assert bk.save_settings_backup(FakeParams(LIVE), path=str(path)) is False


def test_save_replaces_existing_file_atomically(tmp_path, monkeypatch):
  path = tmp_path / "settings_backup.json"
  bk.save_settings_backup(FakeParams(LIVE), path=str(path))
  replaced = []
  real_replace = os.replace

  def spy(src, dst):
    # Before the rename the previous backup is still intact.
    assert json.loads(Path(dst).read_text())["params"]["NAPFollowDistance"] == 6
    replaced.append((src, dst))
    return real_replace(src, dst)

  monkeypatch.setattr(bk.os, "replace", spy)
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPFollowDistance=3)), path=str(path))
  assert len(replaced) == 1
  assert json.loads(path.read_text())["params"]["NAPFollowDistance"] == 3


def test_save_ignores_transient_and_unknown_keys(tmp_path):
  path = tmp_path / "settings_backup.json"
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPScriptRunning=True, IsMetric=True)), path=str(path))
  saved = json.loads(path.read_text())["params"]
  assert "NAPScriptRunning" not in saved
  assert "IsMetric" not in saved


# --- restore -----------------------------------------------------------------

def _boot(params, path):
  """Simulate manager_init ordering: restore, then fill declared defaults."""
  restored = bk.restore_settings_backup(params, path=str(path))
  defaults = {"NAPForcePreAP": True, "NAPPedalCanBus": 2, "NAPAdaptiveAccel": True,
              "NAPFollowDistance": 4, "NAPBrakeFactor": 1.0, "NAPRadarOffset": 0.0}
  for k, v in defaults.items():
    if params.get(k) is None:
      params.values[k] = v
  bk.save_settings_backup(params, path=str(path))
  return restored


def test_boot_restore_does_not_clobber_live_values(tmp_path):
  path = tmp_path / "settings_backup.json"
  bk.save_settings_backup(FakeParams(LIVE), path=str(path))
  live = FakeParams(dict(LIVE, NAPFollowDistance=2, NAPRadarOffset=0.1, NAPPedalEnabled=False))
  restored = _boot(live, path)
  assert restored == 0
  assert live.values["NAPFollowDistance"] == 2
  assert live.values["NAPRadarOffset"] == 0.1
  assert live.values["NAPPedalEnabled"] is False
  # Backup follows the live values afterwards.
  saved = json.loads(path.read_text())["params"]
  assert saved["NAPFollowDistance"] == 2


def test_hardware_keys_recovered_after_wipe(tmp_path):
  path = tmp_path / "settings_backup.json"
  bk.save_settings_backup(FakeParams(LIVE), path=str(path))
  wiped = FakeParams()  # a non-NAP fork switch cleared /data/params
  restored = _boot(wiped, path)
  assert restored == len(LIVE)
  assert wiped.values == LIVE


def test_partial_wipe_restores_only_missing_keys(tmp_path):
  path = tmp_path / "settings_backup.json"
  bk.save_settings_backup(FakeParams(LIVE), path=str(path))
  partial = FakeParams({"NAPFollowDistance": 1, "NAPPedalCanBus": 2})
  _boot(partial, path)
  assert partial.values["NAPFollowDistance"] == 1
  assert partial.values["NAPPedalCanBus"] == 2
  for key in bk.SHARED_HARDWARE_NAP_KEYS:
    if key != "NAPPedalCanBus":
      assert partial.values[key] == LIVE[key], key


def test_restore_ignores_keys_outside_lists_and_corrupt_files(tmp_path):
  path = tmp_path / "settings_backup.json"
  path.write_text(json.dumps({"version": 1, "params": {"DongleId": "abc", "NAPScriptRunning": True,
                                                     "NAPFollowDistance": 5}}))
  p = FakeParams()
  assert bk.restore_settings_backup(p, path=str(path)) == 1
  assert p.values == {"NAPFollowDistance": 5}

  path.write_text("{not json")
  p = FakeParams()
  assert bk.restore_settings_backup(p, path=str(path)) == 0
  assert p.values == {}

  assert bk.restore_settings_backup(FakeParams(), path=str(tmp_path / "missing.json")) == 0


def test_first_boot_without_backup_creates_it(tmp_path):
  path = tmp_path / "nap" / "settings_backup.json"
  p = FakeParams()
  assert _boot(p, path) == 0
  assert path.exists()


# --- reset -------------------------------------------------------------------

def test_reset_preserves_shared_hardware_and_updates_backup(tmp_path):
  path = tmp_path / "settings_backup.json"
  p = FakeParams(LIVE)
  bk.save_settings_backup(p, path=str(path))
  reset = bk.reset_feature_settings_to_defaults(p, FEATURE_DEFAULTS, path=str(path))
  assert sorted(reset) == ["NAPAdaptiveAccel", "NAPFollowDistance"]
  assert p.values["NAPAdaptiveAccel"] is True
  assert p.values["NAPFollowDistance"] == 4
  for key in bk.SHARED_HARDWARE_NAP_KEYS:
    assert p.values[key] == LIVE[key], key
  saved = json.loads(path.read_text())["params"]
  assert saved["NAPFollowDistance"] == 4
  assert saved["NAPPedalCalibFactor"] == LIVE["NAPPedalCalibFactor"]

  # Next boot must not bring the pre-reset feature values back.
  _boot(p, path)
  assert p.values["NAPFollowDistance"] == 4
