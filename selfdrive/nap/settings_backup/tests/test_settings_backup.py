"""Unit tests for the fork-safe NAP settings backup (no native Params needed)."""
from __future__ import annotations

import json
import os
import re
from pathlib import Path

import pytest

from openpilot.selfdrive.nap.settings_backup import backup as bk

REPO_ROOT = Path(__file__).resolve().parents[4]
PARAMS_KEYS_H = REPO_ROOT / "common" / "params_keys.h"

# opendbc nap_params DEFAULTS (Reset to Defaults table).
FEATURE_DEFAULTS = {
  "NAPAdaptiveAccel": True,
  "NAPPedalEnabled": False,
  "NAPFollowDistance": 4,
  "NAPPedalProfile": 4,
  "NAPPedalCanBus": 2,
  "NAPPedalCalibDone": False,
  "NAPPedalCalibMin": -3.0,
  "NAPPedalCalibMax": 99.6,
  "NAPPedalCalibFactor": 1.0,
  "NAPPedalCalibZero": 0.0,
  "NAPRadarEnabled": False,
  "NAPRadarBehindNosecone": False,
  "NAPRadarOffset": 0.0,
  "NAPiBoosterEnabled": False,
  "NAPBrakeFactor": 1.0,
  "NAPForcePreAP": False,
}

# manager default-fill for keys that declare a default in params_keys.h.
DECLARED_DEFAULTS = {
  "NAPBrakeFactor": 1.0, "NAPFollowDistance": 4, "NAPForcePreAP": True,
  "NAPPedalCalibFactor": 1.0, "NAPPedalCalibMax": 99.6, "NAPPedalCalibMin": -3.0,
  "NAPPedalCalibZero": 0.0, "NAPPedalCanBus": 2, "NAPAdaptiveAccel": True,
  "NAPPedalProfile": 4, "NAPRadarOffset": 0.0,
}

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


class Device:
  """A simulated comma: /data/params plus /data/media/0."""

  def __init__(self, root: Path, monkeypatch):
    self.root = root
    self.mp = monkeypatch
    self.params = FakeParams()

  @property
  def hw(self) -> Path:
    return self.root / "car_hardware_backup.json"

  def fork_file(self, fork_id: str) -> Path:
    return self.root / fork_id / "settings_backup.json"

  def use(self, fork_id: str, extra_hw: tuple | None = None, prefix: str | None = None, decls: dict | None = None):
    """Switch the simulated device to a fork: its id, prefix and declared params."""
    self.mp.setattr(bk, "FORK_ID", fork_id)
    self.mp.setattr(bk, "FORK_KEY_PREFIX", prefix or ("NAP" if fork_id == "nap" else fork_id.upper()))
    if extra_hw is not None:
      self.mp.setattr(bk, "EXTRA_SHARED_HARDWARE_KEYS", tuple(extra_hw))
    if decls is not None:
      install_header(self.mp, decls or {})

  def boot(self, fork_id: str = "nap", **kw) -> FakeParams:
    self.use(fork_id, **kw)
    bk.restore_settings_backup(self.params)
    for k, v in DECLARED_DEFAULTS.items():
      if self.params.get(k) is None:
        self.params.values[k] = v
    bk.save_settings_backup(self.params)
    return self.params

  def wipe_params(self):
    """Stock openpilot / non-NAP fork clears /data/params."""
    self.params = FakeParams()

  def offroad_transition(self):
    bk.save_settings_backup(self.params)


# Fork X declares one extra hardware key outside the hardware prefixes, one under
# NAPRadar*, its own FX* features and a transient FX* key.
FORK_X_HW = ("NAPExtraHW",)
FORK_X_DECLS = {
  "NAPExtraHW": (True, "int"),
  "NAPRadarVIN": (True, "str"),
  "FXFeature": (True, "int"),
  "FXOther": (True, "str"),
  "FXTemp": (False, "bool"),
}

# Expected upstream classification (asserted against discovery, not used by backup.py).
UPSTREAM_HW = (
  "NAPPedalEnabled", "NAPPedalCanBus", "NAPPedalProfile", "NAPPedalCalibDone",
  "NAPPedalCalibFactor", "NAPPedalCalibMax", "NAPPedalCalibMin", "NAPPedalCalibZero",
  "NAPRadarEnabled", "NAPRadarBehindNosecone", "NAPRadarOffset",
  "NAPiBoosterEnabled", "NAPBrakeFactor", "NAPForcePreAP",
)
UPSTREAM_FEATURES = ("NAPAdaptiveAccel", "NAPFollowDistance")


def _real_header_decls():
  text = PARAMS_KEYS_H.read_text()
  out = {}
  for m in re.finditer(r'\{\s*"([A-Za-z0-9_]+)"\s*,\s*\{\s*([^,}]+?)\s*,\s*([A-Z]+)', text):
    t = {"STRING": "str", "BOOL": "bool", "INT": "int", "FLOAT": "float", "JSON": "json"}.get(m.group(3), "str")
    out[m.group(1)] = ("PERSISTENT" in m.group(2), t)
  return out


def install_header(mp, extra: dict) -> None:
  """Simulate a fork's params_keys.h = upstream declarations + extra keys."""
  decls = _real_header_decls()
  decls.update(extra)
  sig = tuple(sorted((k, v) for k, v in extra.items()))
  mp.setattr(bk, "_header_declarations", lambda: (dict(decls), sig))
  bk._registry_cache["sig"] = None


def read(path: Path) -> dict:
  return json.loads(path.read_text())


def write_doc(path: Path, params, **meta) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(json.dumps({"version": 1, **meta, "params": params}))


@pytest.fixture
def dev(tmp_path, monkeypatch):
  monkeypatch.setenv("NAP_FORK_DATA_ROOT", str(tmp_path / "media"))
  monkeypatch.setattr(bk, "FORK_ID", "nap")
  monkeypatch.setattr(bk, "FORK_KEY_PREFIX", "NAP")
  monkeypatch.setattr(bk, "EXTRA_SHARED_HARDWARE_KEYS", ())
  monkeypatch.setattr(bk, "EXTRA_FORK_FEATURE_KEYS", ())
  monkeypatch.setattr(bk, "EXCLUDED_KEYS", ())
  (tmp_path / "media").mkdir()
  return Device(tmp_path / "media", monkeypatch)


def parse_nap_keys_from_header() -> dict[str, tuple[str, str]]:
  text = PARAMS_KEYS_H.read_text()
  out = {}
  for m in re.finditer(r'\{\s*"(NAP[A-Za-z0-9_]*)"\s*,\s*\{\s*([^,}]+?)\s*,\s*([A-Z]+)', text):
    out[m.group(1)] = (m.group(2).strip(), m.group(3).strip())
  return out


# --- classification & layout -------------------------------------------------

def test_key_classification_matches_params_header():
  declared = parse_nap_keys_from_header()
  persistent = {k for k, (flags, _) in declared.items() if "PERSISTENT" in flags}
  hw, feat = bk._classify(FakeParams())
  shared, feature = set(hw), set(feat)
  assert len(shared) == 14 and len(feature) == 2
  assert shared == set(UPSTREAM_HW) and feature == set(UPSTREAM_FEATURES)
  assert not (shared & feature)
  assert shared | feature == persistent
  assert "NAPScriptRunning" in set(declared) - persistent
  assert "NAPScriptRunning" not in shared | feature
  # No hardcoded key lists remain in backup.py.
  src = (REPO_ROOT / "selfdrive" / "nap" / "settings_backup" / "backup.py").read_text()
  for key in UPSTREAM_HW + UPSTREAM_FEATURES + ("NAPScriptRunning",):
    if key not in bk.LEGACY_SHARED_HARDWARE_KEYS:
      assert f'"{key}"' not in src, key


def test_key_types_match_params_header():
  types = {k: t for k, (_, t) in parse_nap_keys_from_header().items()}
  bk._classify(FakeParams())
  for key in UPSTREAM_HW + UPSTREAM_FEATURES:
    assert types[key].lower() == bk._key_type(key), key


def test_two_file_layout(dev):
  assert bk.FORK_ID == "nap"
  assert bk.hardware_backup_path() == str(dev.hw)
  assert bk.backup_path() == str(dev.fork_file("nap"))
  assert bk.backup_path("forkx") == str(dev.fork_file("forkx"))


def test_save_splits_hardware_and_features(dev):
  dev.params = FakeParams(dict(LIVE, NAPScriptRunning=True))
  assert bk.save_settings_backup(dev.params)
  hw = read(dev.hw)["params"]
  feat = read(dev.fork_file("nap"))
  assert hw == {k: LIVE[k] for k in UPSTREAM_HW}
  assert feat["params"] == {k: LIVE[k] for k in UPSTREAM_FEATURES}
  assert feat["fork_id"] == "nap"
  # Unchanged second save writes nothing.
  assert bk.save_settings_backup(dev.params) is False


def test_downstream_fork_isolation(dev):
  dev.params = FakeParams(LIVE)
  bk.save_settings_backup(dev.params)
  nap_before = dev.fork_file("nap").read_text()
  dev.use("forkx", FORK_X_HW, prefix="FX", decls=FORK_X_DECLS)
  bk.save_settings_backup(FakeParams({"FXFeature": 1, "NAPExtraHW": 7}))
  assert dev.fork_file("nap").read_text() == nap_before
  assert read(dev.fork_file("forkx"))["params"] == {"FXFeature": 1}
  assert sorted(p.name for p in dev.root.iterdir() if p.is_dir()) == ["forkx", "nap"]
  assert dev.hw.exists()


def test_invalid_fork_id_disables_feature_file_but_not_hardware(dev, monkeypatch):
  monkeypatch.setattr(bk, "FORK_ID", "../evil")
  dev.params = FakeParams(LIVE)
  bk.save_settings_backup(dev.params)
  assert dev.hw.exists()
  assert not (dev.root.parent / "evil").exists()
  dev.wipe_params()
  assert bk.restore_settings_backup(dev.params) == 14


# --- atomicity, .bak ------------------------------------------------------------

def test_atomic_write_uses_unique_temp_and_leaves_none(dev, monkeypatch):
  seen = []
  real = os.replace

  def spy(src, dst):
    seen.append(os.path.basename(src))
    return real(src, dst)

  monkeypatch.setattr(bk.os, "replace", spy)
  bk.save_settings_backup(FakeParams(LIVE))
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPFollowDistance=2)))
  assert seen and all(str(os.getpid()) in n and n.endswith(".tmp") for n in seen)
  leftovers = list(dev.root.rglob("*.tmp"))
  assert leftovers == []


def test_bak_keeps_previous_good_version(dev):
  bk.save_settings_backup(FakeParams(LIVE))
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPPedalCalibFactor=2.0, NAPFollowDistance=2)))
  assert read(Path(str(dev.hw) + ".bak"))["params"]["NAPPedalCalibFactor"] == 1.25
  assert read(Path(str(dev.fork_file("nap")) + ".bak"))["params"]["NAPFollowDistance"] == 6


def test_corrupt_primary_falls_back_to_bak_and_does_not_poison_bak(dev):
  bk.save_settings_backup(FakeParams(LIVE))
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPFollowDistance=5, NAPPedalCalibFactor=1.5)))
  dev.hw.write_text("{\"params\": {")  # truncated
  dev.fork_file("nap").write_bytes(b"\x00\xff garbage")
  dev.wipe_params()
  dev.boot()
  assert dev.params.values["NAPPedalCalibFactor"] == 1.25
  assert dev.params.values["NAPFollowDistance"] == 6  # .bak of feature file
  # The corrupt primary was not copied over the good .bak.
  assert read(Path(str(dev.hw) + ".bak"))["params"]["NAPPedalCalibFactor"] == 1.25


def test_hardware_falls_back_to_legacy_fork_file(dev):
  # Backup written by the previous single-file version: hardware + features together.
  write_doc(dev.fork_file("nap"), LIVE, fork_id="nap")
  dev.boot()
  for k, v in LIVE.items():
    assert dev.params.values[k] == v, k
  # Migrated into the shared file.
  assert read(dev.hw)["params"]["NAPPedalCalibFactor"] == 1.25


def test_shared_file_wins_over_legacy_fork_file(dev):
  write_doc(dev.fork_file("nap"), dict(LIVE, NAPPedalCanBus=0), fork_id="nap")
  write_doc(dev.hw, {"NAPPedalCanBus": 2})
  dev.boot()
  assert dev.params.values["NAPPedalCanBus"] == 2


# --- forward / backward compatibility ------------------------------------------

def test_older_fork_preserves_unknown_hardware_keys(dev):
  write_doc(dev.hw, {"NAPPedalCanBus": 0, "NAPExtraHW": 7, "NAPRadarVIN": "5YJ", "NAPHUDBrightness": 0.5,
                     "NAPEPAS*weird key": {"nested": [1, 2]}}, future_field={"x": 1})
  dev.params = FakeParams(dict(LIVE, NAPPedalCanBus=2))
  bk.save_settings_backup(dev.params)
  doc = read(dev.hw)
  assert doc["params"]["NAPExtraHW"] == 7
  assert doc["params"]["NAPRadarVIN"] == "5YJ"
  assert doc["params"]["NAPHUDBrightness"] == 0.5
  assert doc["params"]["NAPEPAS*weird key"] == {"nested": [1, 2]}
  assert doc["future_field"] == {"x": 1}
  assert doc["params"]["NAPPedalCanBus"] == 2


def test_unknown_keys_survive_corrupt_primary_via_bak(dev):
  write_doc(dev.hw, {"NAPExtraHW": 7})
  Path(str(dev.hw) + ".bak").write_text(dev.hw.read_text())
  dev.hw.write_text("corrupt")
  bk.save_settings_backup(FakeParams(LIVE))
  assert read(dev.hw)["params"]["NAPExtraHW"] == 7


def test_unset_live_key_does_not_erase_backup(dev):
  bk.save_settings_backup(FakeParams(LIVE))
  partial = dict(LIVE)
  del partial["NAPPedalCalibFactor"]
  bk.save_settings_backup(FakeParams(partial))
  assert read(dev.hw)["params"]["NAPPedalCalibFactor"] == 1.25


def test_newer_feature_keys_in_fork_file_preserved(dev):
  write_doc(dev.fork_file("nap"), {"NAPFollowDistance": 3, "NAPFutureFeature": True}, fork_id="nap")
  bk.save_settings_backup(FakeParams(LIVE))
  assert read(dev.fork_file("nap"))["params"]["NAPFutureFeature"] is True


# --- corrupt / hostile input -----------------------------------------------------

HOSTILE = [
  b"",
  b"{",
  b"{\"params\": {\"NAPFollowDistance\": 3",
  b"\x00\x01\xff\xfe",
  b"[]",
  b"5",
  b"null",
  b"\"str\"",
  b"{\"params\": []}",
  b"{\"params\": 3}",
  b"{\"params\": null}",
  b"{}",
  b"[" * 100000 + b"]" * 100000,
]


@pytest.mark.parametrize("blob", HOSTILE)
def test_hostile_files_never_crash(dev, blob):
  dev.hw.write_bytes(blob)
  Path(str(dev.hw) + ".bak").write_bytes(blob)
  dev.fork_file("nap").parent.mkdir(parents=True, exist_ok=True)
  dev.fork_file("nap").write_bytes(blob)
  Path(str(dev.fork_file("nap")) + ".bak").write_bytes(blob)
  dev.wipe_params()
  assert bk.restore_settings_backup(dev.params) == 0
  dev.params.values.update(LIVE)
  bk.save_settings_backup(dev.params)
  assert bk.reset_feature_settings_to_defaults(dev.params, FEATURE_DEFAULTS) is not None
  # Saving recovered a valid shared file from live values.
  dev.wipe_params()
  dev.boot()
  assert dev.params.values["NAPPedalCalibFactor"] == 1.25


def test_oversized_file_ignored(dev):
  dev.hw.write_text(" " * (bk.MAX_BACKUP_BYTES + 10))
  assert bk._read_doc(str(dev.hw)) is None


BAD_VALUES = ["abc", {"a": 1}, [1], None, float("nan"), float("inf"), -float("inf")]


def test_one_bad_key_does_not_block_siblings(dev):
  hw = {k: LIVE[k] for k in UPSTREAM_HW}
  hw.update({"NAPPedalCalibFactor": "abc", "NAPPedalEnabled": {"x": 1}, "NAPRadarOffset": float("nan"),
             "NAPBrakeFactor": float("inf"), "NAPPedalCanBus": 2.5, "NAPPedalProfile": 2 ** 40})
  dev.hw.write_text(json.dumps({"version": 1, "params": hw}))
  write_doc(dev.fork_file("nap"), {"NAPFollowDistance": "abc", "NAPAdaptiveAccel": [True]})
  dev.boot()
  bad = {"NAPPedalCalibFactor", "NAPPedalEnabled", "NAPRadarOffset", "NAPBrakeFactor", "NAPPedalCanBus", "NAPPedalProfile"}
  for k in UPSTREAM_HW:
    if k not in bad:
      assert dev.params.values[k] == LIVE[k], k
  # Bad keys fell through to declared defaults (or stayed unset).
  assert dev.params.values["NAPPedalCalibFactor"] == 1.0
  assert dev.params.values.get("NAPPedalEnabled") is None
  assert dev.params.values["NAPFollowDistance"] == 4
  assert dev.params.values["NAPAdaptiveAccel"] is True


def test_bad_primary_value_falls_through_to_bak_per_key(dev):
  write_doc(Path(str(dev.hw) + ".bak"), {"NAPPedalCalibFactor": 1.25})
  write_doc(dev.hw, {"NAPPedalCalibFactor": "abc", "NAPRadarOffset": -0.27})
  dev.boot()
  assert dev.params.values["NAPPedalCalibFactor"] == 1.25
  assert dev.params.values["NAPRadarOffset"] == -0.27


def test_numeric_strings_and_bool_forms_accepted(dev):
  write_doc(dev.hw, {"NAPPedalCalibFactor": "1.25", "NAPPedalCanBus": "0", "NAPPedalEnabled": "1",
                     "NAPRadarEnabled": "false", "NAPRadarBehindNosecone": 0})
  dev.boot()
  v = dev.params.values
  assert v["NAPPedalCalibFactor"] == 1.25 and v["NAPPedalCanBus"] == 0
  assert v["NAPPedalEnabled"] is True and v["NAPRadarEnabled"] is False and v["NAPRadarBehindNosecone"] is False


# --- value fidelity -------------------------------------------------------------

def test_false_zero_values_preserved(dev):
  off = dict(LIVE, NAPPedalEnabled=False, NAPRadarEnabled=False, NAPPedalCalibDone=False,
             NAPiBoosterEnabled=False, NAPForcePreAP=False, NAPAdaptiveAccel=False,
             NAPPedalCanBus=0, NAPPedalProfile=0, NAPRadarOffset=0.0, NAPPedalCalibZero=0.0)
  bk.save_settings_backup(FakeParams(off))
  assert read(dev.hw)["params"]["NAPForcePreAP"] is False
  dev.wipe_params()
  dev.boot()
  for k, v in off.items():
    assert dev.params.values[k] == v and type(dev.params.values[k]) is type(v), k


# --- live precedence --------------------------------------------------------------

def test_live_params_win_and_update_shared_file(dev):
  bk.save_settings_backup(FakeParams(LIVE))  # old backup: bus 0
  dev.params = FakeParams(dict(LIVE, NAPPedalCanBus=2, NAPRadarOffset=0.5))  # Fork B changed live values
  dev.boot("nap")
  assert dev.params.values["NAPPedalCanBus"] == 2
  assert dev.params.values["NAPRadarOffset"] == 0.5
  assert read(dev.hw)["params"]["NAPPedalCanBus"] == 2
  assert read(dev.hw)["params"]["NAPRadarOffset"] == 0.5


# --- filesystem failures ----------------------------------------------------------

def test_media_root_is_a_file(dev):
  import shutil
  shutil.rmtree(dev.root)
  dev.root.write_text("not a dir")
  dev.params = FakeParams(LIVE)
  assert bk.restore_settings_backup(dev.params) == 0
  assert bk.save_settings_backup(dev.params) is False
  assert bk.reset_feature_settings_to_defaults(dev.params, FEATURE_DEFAULTS) == ["NAPAdaptiveAccel", "NAPFollowDistance"]


def test_missing_parent_dirs_are_created(dev):
  import shutil
  shutil.rmtree(dev.root)
  assert bk.save_settings_backup(FakeParams(LIVE))
  assert dev.hw.exists() and dev.fork_file("nap").exists()


@pytest.mark.parametrize("errno_name", ["EROFS", "EACCES", "ENOSPC"])
def test_write_failures_are_graceful(dev, monkeypatch, errno_name):
  import errno as errno_mod
  err = getattr(errno_mod, errno_name)
  bk.save_settings_backup(FakeParams(LIVE))
  before = dev.hw.read_text()

  def fail(*a, **k):
    raise OSError(err, os.strerror(err))

  monkeypatch.setattr(bk.os, "replace", fail)
  assert bk.save_settings_backup(FakeParams(dict(LIVE, NAPFollowDistance=1))) is False
  assert dev.hw.read_text() == before
  assert list(dev.root.rglob("*.tmp")) == []
  dev.wipe_params()
  assert bk.restore_settings_backup(dev.params) >= 14


def test_unreadable_file_permission_denied(dev):
  bk.save_settings_backup(FakeParams(LIVE))
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPFollowDistance=5, NAPPedalCanBus=2)))
  files = [p for p in dev.root.rglob("*backup.json*") if p.is_file()]
  assert files
  for p in files:
    os.chmod(p, 0)
  try:
    dev.wipe_params()
    assert bk.restore_settings_backup(dev.params) == 0
    assert bk.save_settings_backup(FakeParams(LIVE)) in (True, False)
  finally:
    for p in files:
      os.chmod(p, 0o644)
  dev.wipe_params()
  assert bk.restore_settings_backup(dev.params) >= 14


def test_params_errors_never_raise(dev):
  class Broken:
    def get(self, key):
      raise RuntimeError("boom")

    def put(self, key, value):
      raise RuntimeError("boom")

    def put_bool(self, key, value):
      raise RuntimeError("boom")

  bk.save_settings_backup(FakeParams(LIVE))
  assert bk.restore_settings_backup(Broken()) == 0
  assert bk.save_settings_backup(Broken()) is False
  assert bk.reset_feature_settings_to_defaults(Broken(), FEATURE_DEFAULTS) == []
  assert bk.restore_settings_backup(None) == 0
  assert bk.save_settings_backup(None) is False


def test_concurrent_saves_keep_files_valid(dev):
  import threading
  errors = []

  def worker(i):
    try:
      for j in range(20):
        bk.save_settings_backup(FakeParams(dict(LIVE, NAPFollowDistance=(i + j) % 7 + 1, NAPPedalProfile=i % 4)))
        bk.restore_settings_backup(FakeParams())
    except Exception as e:  # pragma: no cover
      errors.append(e)

  threads = [threading.Thread(target=worker, args=(i,)) for i in range(4)]
  for t in threads:
    t.start()
  for t in threads:
    t.join()
  assert errors == []
  assert isinstance(read(dev.hw)["params"], dict)
  assert isinstance(read(dev.fork_file("nap"))["params"], dict)


# --- reset -------------------------------------------------------------------------

def test_reset_preserves_hardware_and_shared_file(dev):
  dev.params = FakeParams(LIVE)
  bk.save_settings_backup(dev.params)
  doc = read(dev.hw)
  doc["params"]["NAPExtraHW"] = 9
  dev.hw.write_text(json.dumps(doc))
  hw_before = dev.hw.read_text()
  reset = bk.reset_feature_settings_to_defaults(dev.params, FEATURE_DEFAULTS)
  assert sorted(reset) == ["NAPAdaptiveAccel", "NAPFollowDistance"]
  assert dev.hw.read_text() == hw_before
  for k in UPSTREAM_HW:
    assert dev.params.values[k] == LIVE[k], k
  dev.boot()  # reboot must not bring back pre-reset feature values
  assert dev.params.values["NAPFollowDistance"] == 4
  assert dev.params.values["NAPAdaptiveAccel"] is True


# --- multi-fork lifecycle -------------------------------------------------------------

def test_scenario_a_multi_fork_lifecycle(dev):
  # Fresh NAP install -> configure pedal/radar.
  dev.boot("nap")
  dev.params.values.update(LIVE)
  bk.save_settings_backup(dev.params)

  # Switch to downstream Fork X (extra hardware key + its own features).
  dev.boot("forkx", extra_hw=FORK_X_HW, prefix="FX", decls=FORK_X_DECLS)
  assert dev.params.values["NAPPedalCalibFactor"] == 1.25  # shared hardware carried over live
  dev.params.values.update({"FXFeature": 42, "FXOther": "hello", "NAPExtraHW": 3})
  bk.save_settings_backup(dev.params)
  # Modify pedal + NAPExtraHW in Fork X.
  dev.params.values.update({"NAPPedalCalibFactor": 1.75, "NAPPedalCanBus": 2, "NAPExtraHW": 8})
  bk.save_settings_backup(dev.params)

  # Switch to stock openpilot: full /data/params wipe.
  dev.wipe_params()

  # Boot back into NAP.
  dev.boot("nap")
  assert dev.params.values["NAPPedalCalibFactor"] == 1.75  # Fork X's updated pedal
  assert dev.params.values["NAPPedalCanBus"] == 2
  assert dev.params.values["NAPFollowDistance"] == 6  # NAP's own feature settings
  assert dev.params.values["NAPAdaptiveAccel"] is False
  assert read(dev.hw)["params"]["NAPExtraHW"] == 8  # preserved for Fork X
  assert "FXFeature" not in dev.params.values

  # Switch back to Fork X.
  dev.wipe_params()
  dev.boot("forkx", extra_hw=FORK_X_HW, prefix="FX", decls=FORK_X_DECLS)
  assert dev.params.values["NAPExtraHW"] == 8
  assert dev.params.values["FXFeature"] == 42
  assert dev.params.values["FXOther"] == "hello"
  assert dev.params.values["NAPPedalCalibFactor"] == 1.75


def test_scenario_a_fork_x_without_declaring_extra_hw_still_keeps_it(dev):
  # Even a fork that does not list NAPExtraHW never strips it from the shared file.
  write_doc(dev.hw, {"NAPExtraHW": 8})
  dev.boot("nap")
  dev.params.values["NAPRadarOffset"] = 0.2
  bk.save_settings_backup(dev.params)
  assert read(dev.hw)["params"]["NAPExtraHW"] == 8


def test_scenario_b_calibration_script_saved_on_offroad_transition(dev):
  dev.params = FakeParams(LIVE)
  bk.save_settings_backup(dev.params)
  doc = read(dev.hw)
  doc["params"]["NAPHUDMode"] = 2
  dev.hw.write_text(json.dumps(doc))
  # Pedal calibration script writes new calibration values.
  dev.params.values.update({"NAPPedalCalibMin": -1.1, "NAPPedalCalibMax": 97.2, "NAPPedalCalibZero": 0.2,
                            "NAPPedalCalibFactor": 1.9, "NAPPedalCalibDone": True})
  dev.offroad_transition()
  hw = read(dev.hw)["params"]
  assert hw["NAPPedalCalibFactor"] == 1.9 and hw["NAPPedalCalibMin"] == -1.1
  assert hw["NAPHUDMode"] == 2


def test_scenario_c_reset_to_defaults(dev):
  dev.params = FakeParams(LIVE)
  bk.save_settings_backup(dev.params)
  hw_before = dev.hw.read_bytes()
  bk.reset_feature_settings_to_defaults(dev.params, FEATURE_DEFAULTS)
  assert dev.hw.read_bytes() == hw_before
  dev.boot()
  assert dev.params.values["NAPFollowDistance"] == 4
  assert dev.params.values["NAPAdaptiveAccel"] is True
  for k in UPSTREAM_HW:
    assert dev.params.values[k] == LIVE[k], k
  assert dev.hw.read_bytes() == hw_before


def test_scenario_d_comma_four_deferred_save(dev):
  """Run the comma four deferred-save helpers with stubbed gui_app / Params."""
  import ast
  src = (REPO_ROOT / "selfdrive" / "ui" / "mici" / "layouts" / "settings" / "nap.py").read_text()
  tree = ast.parse(src)
  wanted = {"_save_backup_after_write", "_save_backup_now", "_chain"}
  funcs = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in wanted]
  assert {f.name for f in funcs} == wanted

  ticks = []

  class GuiApp:
    def add_nav_stack_tick(self, fn):
      if fn not in ticks:
        ticks.append(fn)

    def remove_nav_stack_tick(self, fn):
      if fn in ticks:
        ticks.remove(fn)

  live = FakeParams(LIVE)
  ns = {"gui_app": GuiApp(), "Params": lambda: live, "save_settings_backup": bk.save_settings_backup}
  exec(compile(ast.Module(body=funcs, type_ignores=[]), "mici_nap", "exec"), ns)

  # Widget order: callback first, then the widget writes the param.
  ns["_chain"](None)(False)
  live.values["NAPRadarEnabled"] = False
  assert not dev.hw.exists()  # nothing saved before the write
  assert len(ticks) == 1
  for fn in list(ticks):  # next UI frame
    fn()
  assert ticks == []
  assert read(dev.hw)["params"]["NAPRadarEnabled"] is False


def test_hooks_present_in_manager_and_ui():
  mgr = (REPO_ROOT / "system" / "manager" / "manager.py").read_text()
  assert mgr.index("restore_settings_backup(params)") < mgr.index("# set unset params to their default value")
  assert mgr.index("save_settings_backup(params)") > mgr.index("# set unset params to their default value")
  tici = (REPO_ROOT / "selfdrive" / "ui" / "layouts" / "settings" / "nap.py").read_text()
  assert "reset_feature_settings_to_defaults(self._params, DEFAULTS)" in tici

# --- pass 2 additions -------------------------------------------------------------

def test_non_regular_file_does_not_hang_or_crash(dev):
  os.mkfifo(dev.hw)
  dev.fork_file("nap").mkdir(parents=True)  # a directory where the file should be
  dev.wipe_params()
  assert bk.restore_settings_backup(dev.params) == 0
  assert bk.save_settings_backup(FakeParams(LIVE)) in (True, False)


def test_downstream_json_and_string_feature_keys_round_trip(dev):
  dev.use("forkx", FORK_X_HW, prefix="FX", decls=dict(FORK_X_DECLS, FXFeature=(True, "bool"), FXLabel=(True, "str"), FXMap=(True, "json")))
  vals = {"FXFeature": False, "FXLabel": "", "FXMap": {"a": [1, 2]}, "NAPExtraHW": 0, "NAPRadarVIN": ""}
  bk.save_settings_backup(FakeParams(vals))
  assert read(dev.fork_file("forkx"))["params"] == {"FXFeature": False, "FXLabel": "", "FXMap": {"a": [1, 2]}}
  dev.wipe_params()
  bk.restore_settings_backup(dev.params)
  for k, v in vals.items():
    assert dev.params.values[k] == v and type(dev.params.values[k]) is type(v), k


def test_migration_from_previous_single_file_commit_format(dev):
  # Format written by commit 4385d45a8b: hardware + features in the fork file.
  write_doc(dev.fork_file("nap"), LIVE, fork_id="nap")
  dev.wipe_params()
  dev.boot()
  assert dev.params.values == LIVE
  assert read(dev.hw)["params"] == {k: LIVE[k] for k in UPSTREAM_HW}

# --- prefix-based auto-detection ---------------------------------------------------

CAMERA_DECLS = {
  "NAPCameraSideLeftCalib": (True, "json"),
  "NAPCameraSideRightCalib": (True, "json"),
  "NAPCameraRearEnable": (True, "bool"),
  "NAPCameraConfig": (True, "json"),
  "NAPEPASMode": (True, "int"),
  "NAPHUDEnabled": (True, "bool"),
  "NAPHWUltrasonicBus": (True, "int"),
  "NAPCameraTempFrame": (False, "int"),  # CLEAR_ON_MANAGER_START
}
CAMERA_VALUES = {
  "NAPCameraSideLeftCalib": {"yaw": 1.5},
  "NAPCameraSideRightCalib": {"yaw": -1.5},
  "NAPCameraRearEnable": False,
  "NAPCameraConfig": {"sides": 2, "rear": True},
  "NAPEPASMode": 2,
  "NAPHUDEnabled": True,
  "NAPHWUltrasonicBus": 1,
  "NAPCameraTempFrame": 7,
}

EV_DECLS = {
  "EVFollowDistance": (True, "int"),
  "EVQuietChimes": (True, "bool"),
  "EVCurveSpeedScale": (True, "float"),
  "EVTempCounter": (False, "int"),
}


def test_upstream_header_classification_is_discovered(dev):
  hw, feat = bk._classify(FakeParams())
  assert set(hw) == set(UPSTREAM_HW) and len(hw) == 14
  assert set(feat) == set(UPSTREAM_FEATURES) and len(feat) == 2
  assert "NAPScriptRunning" not in hw + feat


def test_future_camera_and_hardware_keys_route_to_shared_file(dev):
  install_header(dev.mp, CAMERA_DECLS)
  hw, feat = bk._classify(FakeParams())
  for key in CAMERA_DECLS:
    if key == "NAPCameraTempFrame":
      assert key not in hw + feat
    else:
      assert key in hw, key
      assert key not in feat, key  # hardware wins over the NAP fork prefix
  dev.params = FakeParams(dict(LIVE, **CAMERA_VALUES))
  bk.save_settings_backup(dev.params)
  saved = read(dev.hw)["params"]
  for key, val in CAMERA_VALUES.items():
    if key == "NAPCameraTempFrame":
      assert key not in saved
    else:
      assert saved[key] == val, key
  feat_saved = read(dev.fork_file("nap"))["params"]
  assert not any(k.startswith(("NAPCamera", "NAPEPAS", "NAPHUD", "NAPHW")) for k in feat_saved)

  # Wipe and restore: camera/EPAS/HUD/HW values come back from the shared file.
  dev.wipe_params()
  dev.boot()
  for key, val in CAMERA_VALUES.items():
    if key != "NAPCameraTempFrame":
      assert dev.params.values[key] == val, key
  assert "NAPCameraTempFrame" not in dev.params.values


def test_runtime_params_metadata_limits_to_registered_keys(dev):
  class RuntimeParams(FakeParams):
    def all_keys(self):
      return [k.encode() for k in list(LIVE) + ["NAPScriptRunning"]]  # no camera keys registered

    def get_type(self, key):
      return {"bool": 1, "int": 2, "float": 3}[bk._HEADER_TYPES and
                                              {k: t for k, (_, t) in _real_header_decls().items()}[key]]

  install_header(dev.mp, CAMERA_DECLS)
  hw, feat = bk._classify(RuntimeParams(LIVE))
  assert set(hw) == set(UPSTREAM_HW)
  assert set(feat) == set(UPSTREAM_FEATURES)
  assert bk._key_type("NAPPedalEnabled") == "bool"
  assert bk._key_type("NAPRadarOffset") == "float"


def test_downstream_ev_prefix_routes_features_and_shares_hardware(dev):
  decls = dict(CAMERA_DECLS, **EV_DECLS)
  dev.params = FakeParams(LIVE)
  dev.boot("nap")
  dev.params.values.update(LIVE)
  bk.save_settings_backup(dev.params)

  # Switch to EV downstream fork: only FORK_ID / FORK_KEY_PREFIX differ.
  dev.boot("ev", prefix="EV", decls=decls)
  assert bk.backup_path() == str(dev.fork_file("ev"))
  dev.params.values.update({"EVFollowDistance": 3, "EVQuietChimes": False, "EVCurveSpeedScale": 0.8,
                            "EVTempCounter": 5, "NAPCameraRearEnable": True,
                            "NAPCameraConfig": {"sides": 2}, "NAPHWUltrasonicBus": 3,
                            "NAPPedalCanBus": 2})
  bk.save_settings_backup(dev.params)
  ev_saved = read(dev.fork_file("ev"))["params"]
  assert ev_saved == {"EVFollowDistance": 3, "EVQuietChimes": False, "EVCurveSpeedScale": 0.8}
  hw_saved = read(dev.hw)["params"]
  assert hw_saved["NAPCameraRearEnable"] is True
  assert hw_saved["NAPCameraConfig"] == {"sides": 2}
  assert hw_saved["NAPHWUltrasonicBus"] == 3
  assert hw_saved["NAPPedalCanBus"] == 2
  assert not any(k.startswith("EV") for k in hw_saved)
  # NAP's own feature file untouched by EV.
  assert read(dev.fork_file("nap"))["params"]["NAPFollowDistance"] == LIVE["NAPFollowDistance"]

  dev.wipe_params()
  dev.boot("nap", decls=decls)
  assert dev.params.values["NAPCameraRearEnable"] is True
  assert dev.params.values["NAPHWUltrasonicBus"] == 3
  assert dev.params.values["NAPPedalCanBus"] == 2
  assert "EVFollowDistance" not in dev.params.values

  dev.wipe_params()
  dev.boot("ev", prefix="EV", decls=decls)
  assert dev.params.values["EVFollowDistance"] == 3
  assert dev.params.values["EVQuietChimes"] is False
  assert dev.params.values["EVCurveSpeedScale"] == 0.8
  assert "EVTempCounter" not in dev.params.values
  assert dev.params.values["NAPCameraConfig"] == {"sides": 2}


def test_excluded_and_extra_overrides(dev):
  dev.mp.setattr(bk, "EXCLUDED_KEYS", ("NAPFollowDistance",))
  hw, feat = bk._classify(FakeParams())
  assert "NAPFollowDistance" not in feat
  dev.mp.setattr(bk, "EXCLUDED_KEYS", ("NAPPedalCanBus",))
  hw, feat = bk._classify(FakeParams())
  assert "NAPPedalCanBus" in hw  # hardware is never excluded by the feature exclusion list
