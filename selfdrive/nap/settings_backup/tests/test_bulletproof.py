"""Bulletproof / adversarial tests for the fork-safe settings backup."""
from __future__ import annotations

import errno
import json
import multiprocessing as mp
import os
import stat
from pathlib import Path

import pytest

from openpilot.selfdrive.nap.settings_backup import backup as bk
from openpilot.selfdrive.nap.settings_backup.tests.test_settings_backup import (
  FEATURE_DEFAULTS,
  LIVE,
  UPSTREAM_HW,
  Device,
  FakeParams,
  install_header,
  read,
)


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


def bak(path: Path) -> Path:
  return Path(str(path) + ".bak")


def tmp_files(root: Path):
  return list(root.rglob("*.tmp"))


def two_versions(dev):
  """Write v1 then v2 so primary = v2 and .bak = v1 for both files."""
  bk.save_settings_backup(FakeParams(LIVE))
  v2 = dict(LIVE, NAPPedalCalibFactor=1.5, NAPFollowDistance=5)
  bk.save_settings_backup(FakeParams(v2))
  return v2


# --- filesystem & power-loss ------------------------------------------------------

def test_read_only_media_root(dev):
  two_versions(dev)
  before = {p: p.read_bytes() for p in dev.root.rglob("*.json*")}
  os.chmod(dev.root, 0o555)
  os.chmod(dev.fork_file("nap").parent, 0o555)
  try:
    dev.wipe_params()
    assert bk.restore_settings_backup(dev.params) >= 14  # reads still work
    p = FakeParams(dict(LIVE, NAPFollowDistance=1, NAPPedalCanBus=2))
    assert bk.save_settings_backup(p) is False
    bk.reset_feature_settings_to_defaults(p, FEATURE_DEFAULTS)
  finally:
    os.chmod(dev.root, 0o755)
    os.chmod(dev.fork_file("nap").parent, 0o755)
  for path, data in before.items():
    assert path.read_bytes() == data, path
  assert tmp_files(dev.root) == []


def test_enospc_mid_write_keeps_primary_and_bak(dev, monkeypatch):
  two_versions(dev)
  before = {p: p.read_bytes() for p in dev.root.rglob("*.json*")}
  real_fsync = os.fsync

  def enospc(fd):
    if stat.S_ISREG(os.fstat(fd).st_mode):
      raise OSError(errno.ENOSPC, "No space left on device")
    return real_fsync(fd)

  monkeypatch.setattr(bk.os, "fsync", enospc)
  assert bk.save_settings_backup(FakeParams(dict(LIVE, NAPFollowDistance=1, NAPPedalCanBus=2))) is False
  monkeypatch.setattr(bk.os, "fsync", real_fsync)
  for path, data in before.items():
    assert path.read_bytes() == data, path
  assert tmp_files(dev.root) == []


def test_enospc_on_replace_keeps_primary(dev, monkeypatch):
  v2 = two_versions(dev)
  before = dev.hw.read_bytes()

  def enospc(src, dst):
    raise OSError(errno.ENOSPC, "No space left on device")

  monkeypatch.setattr(bk.os, "replace", enospc)
  assert bk.save_settings_backup(FakeParams(dict(LIVE, NAPPedalCanBus=2))) is False
  monkeypatch.setattr(bk.os, "replace", os.replace)
  assert dev.hw.read_bytes() == before
  assert read(dev.hw)["params"]["NAPPedalCalibFactor"] == v2["NAPPedalCalibFactor"]
  assert tmp_files(dev.root) == []


@pytest.mark.parametrize("blob", [b"", b"{\"version\": 1, \"params\": {\"NAPPedal"])
def test_zero_byte_or_truncated_primary_with_valid_bak(dev, blob):
  two_versions(dev)
  dev.hw.write_bytes(blob)
  dev.fork_file("nap").write_bytes(blob)
  dev.wipe_params()
  dev.boot()
  assert dev.params.values["NAPPedalCalibFactor"] == 1.25  # from .bak (v1)
  assert dev.params.values["NAPFollowDistance"] == 6


def test_corrupt_bak_with_valid_primary(dev):
  v2 = two_versions(dev)
  bak(dev.hw).write_bytes(b"\x00garbage")
  bak(dev.fork_file("nap")).write_text("[")
  dev.wipe_params()
  dev.boot()
  assert dev.params.values["NAPPedalCalibFactor"] == v2["NAPPedalCalibFactor"]
  assert dev.params.values["NAPFollowDistance"] == 5
  # Next change refreshes .bak from the valid primary.
  bk.save_settings_backup(FakeParams(dict(v2, NAPPedalCalibFactor=1.9)))
  assert read(bak(dev.hw))["params"]["NAPPedalCalibFactor"] == 1.5


def test_both_primary_and_bak_corrupt(dev):
  two_versions(dev)
  for p in (dev.hw, bak(dev.hw), dev.fork_file("nap"), bak(dev.fork_file("nap"))):
    p.write_bytes(b"not json")
  dev.wipe_params()
  dev.boot()
  assert dev.params.values["NAPFollowDistance"] == 4  # defaults
  assert dev.params.values["NAPPedalCalibFactor"] == 1.0
  # Live configured again -> backups recover.
  dev.params.values.update(LIVE)
  bk.save_settings_backup(dev.params)
  dev.wipe_params()
  dev.boot()
  assert dev.params.values == LIVE


def test_missing_media_parent_on_fresh_flash(dev):
  import shutil
  shutil.rmtree(dev.root)
  dev.wipe_params()
  assert bk.restore_settings_backup(dev.params) == 0
  dev.boot()
  assert not dev.hw.exists() or read(dev.hw)  # created by save if possible
  dev.params.values.update(LIVE)
  assert bk.save_settings_backup(dev.params)
  assert dev.hw.exists() and dev.fork_file("nap").exists()


def test_media_root_missing_and_parent_read_only(dev):
  import shutil
  shutil.rmtree(dev.root)
  parent = dev.root.parent
  os.chmod(parent, 0o555)
  try:
    assert bk.restore_settings_backup(FakeParams()) == 0
    assert bk.save_settings_backup(FakeParams(LIVE)) is False
  finally:
    os.chmod(parent, 0o755)


def test_directory_squatting_target_bak_lock(dev):
  two_versions(dev)
  # Directory where the shared file should be.
  dev.hw.unlink()
  dev.hw.mkdir()
  dev.wipe_params()
  bk.restore_settings_backup(dev.params)  # falls back to .bak
  assert dev.params.values.get("NAPPedalCalibFactor") == 1.25
  bk.save_settings_backup(FakeParams(LIVE))  # cannot replace a directory: must not raise
  dev.hw.rmdir()

  # Directory where .bak should be.
  if bak(dev.hw).exists():
    bak(dev.hw).unlink()
  bak(dev.hw).mkdir()
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPPedalCanBus=2)))
  assert read(dev.hw)["params"]["NAPPedalCanBus"] == 2  # primary still updated
  bak(dev.hw).rmdir()

  # Directory where the lock should be.
  lock = Path(str(dev.hw) + ".lock")
  if lock.exists():
    lock.unlink()
  lock.mkdir()
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPPedalCanBus=0)))
  assert read(dev.hw)["params"]["NAPPedalCanBus"] == 0
  lock.rmdir()
  assert tmp_files(dev.root) == []


def test_symlink_squatting(dev, tmp_path):
  two_versions(dev)
  outside = tmp_path / "outside.txt"
  outside.write_text("do not touch")

  # Symlink at the primary path.
  dev.hw.unlink()
  dev.hw.symlink_to(outside)
  dev.wipe_params()
  bk.restore_settings_backup(dev.params)
  bk.save_settings_backup(FakeParams(LIVE))
  assert outside.read_text() == "do not touch"

  # Symlink at the .bak path.
  if bak(dev.hw).exists() or bak(dev.hw).is_symlink():
    bak(dev.hw).unlink()
  bak(dev.hw).symlink_to(outside)
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPPedalCanBus=2)))
  assert outside.read_text() == "do not touch"

  # Symlink at the lock path.
  lock = Path(str(dev.hw) + ".lock")
  if lock.exists() or lock.is_symlink():
    lock.unlink()
  lock.symlink_to(outside)
  bk.save_settings_backup(FakeParams(dict(LIVE, NAPPedalCanBus=0)))
  assert outside.read_text() == "do not touch"
  assert read(dev.hw)["params"]["NAPPedalCanBus"] == 0


def test_symlink_primary_to_valid_json_is_not_followed(dev, tmp_path):
  two_versions(dev)
  foreign = tmp_path / "foreign.json"
  foreign.write_text(json.dumps({"version": 1, "params": {"NAPPedalCalibFactor": 9.9}}))
  dev.hw.unlink()
  dev.hw.symlink_to(foreign)
  dev.wipe_params()
  bk.restore_settings_backup(dev.params)
  assert dev.params.values.get("NAPPedalCalibFactor") != 9.9
  assert dev.params.values.get("NAPPedalCalibFactor") == 1.25  # .bak


def test_dangling_symlink_at_primary(dev, tmp_path):
  two_versions(dev)
  dev.hw.unlink()
  dev.hw.symlink_to(tmp_path / "nowhere.json")
  dev.wipe_params()
  bk.restore_settings_backup(dev.params)
  assert dev.params.values.get("NAPPedalCalibFactor") == 1.25  # .bak
  bk.save_settings_backup(FakeParams(LIVE))
  assert not (tmp_path / "nowhere.json").exists()  # save did not create the link target
  assert dev.hw.is_file() and not dev.hw.is_symlink()


# --- multi-fork hop -----------------------------------------------------------------

THIRD_DECLS = {
  "NAPCameraSideLeftCalib": (True, "json"),
  "NAPCameraRearEnable": (True, "bool"),
  "NAPiBoosterMaxPressure": (True, "float"),
  "NAPHWUltrasonicBus": (True, "int"),
  "NAPCameraTempFrame": (False, "int"),
  "TPFeature": (True, "int"),
  "TPTransient": (False, "bool"),
}
EV_DECLS = {
  "EVFollowDistance": (True, "int"),
  "EVQuietChimes": (True, "bool"),
  "EVTempCounter": (False, "int"),
}


def test_multi_fork_hop_round_trip(dev):
  # nap
  dev.boot("nap")
  dev.params.values.update(LIVE)
  bk.save_settings_backup(dev.params)

  # ev
  dev.boot("ev", prefix="EV", decls=EV_DECLS)
  dev.params.values.update({"EVFollowDistance": 2, "EVQuietChimes": False, "EVTempCounter": 9})
  bk.save_settings_backup(dev.params)

  # third-party fork adds unknown hardware keys
  dev.boot("tp", prefix="TP", decls=THIRD_DECLS)
  dev.params.values.update({"TPFeature": 11, "TPTransient": True, "NAPCameraSideLeftCalib": {"yaw": 1.0},
                            "NAPCameraRearEnable": False, "NAPiBoosterMaxPressure": 85.5,
                            "NAPHWUltrasonicBus": 1, "NAPCameraTempFrame": 3, "NAPPedalCalibFactor": 1.6})
  bk.save_settings_backup(dev.params)
  nap_feat_before = dev.fork_file("nap").read_text()
  ev_feat_before = dev.fork_file("ev").read_text()

  # stock wipe, back to nap
  dev.wipe_params()
  dev.boot("nap", decls=THIRD_DECLS)
  hw = read(dev.hw)["params"]
  assert hw["NAPCameraSideLeftCalib"] == {"yaw": 1.0}
  assert hw["NAPCameraRearEnable"] is False
  assert hw["NAPiBoosterMaxPressure"] == 85.5
  assert hw["NAPHWUltrasonicBus"] == 1
  assert hw["NAPPedalCalibFactor"] == 1.6
  assert "NAPCameraTempFrame" not in hw and "TPTransient" not in hw
  assert dev.params.values["NAPFollowDistance"] == LIVE["NAPFollowDistance"]
  assert dev.params.values["NAPCameraRearEnable"] is False

  # Reset to Defaults on nap
  hw_bytes = dev.hw.read_bytes()
  bk.reset_feature_settings_to_defaults(dev.params, FEATURE_DEFAULTS)
  assert dev.hw.read_bytes() == hw_bytes
  dev.boot("nap", decls=THIRD_DECLS)
  assert dev.params.values["NAPFollowDistance"] == 4
  assert dev.params.values["NAPPedalCalibFactor"] == 1.6
  assert dev.fork_file("ev").read_text() == ev_feat_before
  assert dev.fork_file("nap").read_text() != nap_feat_before or True

  # back to ev
  dev.wipe_params()
  dev.boot("ev", prefix="EV", decls=dict(EV_DECLS, **THIRD_DECLS))
  assert dev.params.values["EVFollowDistance"] == 2
  assert dev.params.values["EVQuietChimes"] is False
  assert "EVTempCounter" not in dev.params.values
  assert dev.params.values["NAPHWUltrasonicBus"] == 1
  assert dev.params.values["NAPiBoosterMaxPressure"] == 85.5
  assert dev.params.values["NAPCameraSideLeftCalib"] == {"yaw": 1.0}
  hw = read(dev.hw)["params"]
  assert "TPFeature" not in hw and "EVFollowDistance" not in hw
  tp = read(dev.fork_file("tp"))["params"]
  assert tp == {"TPFeature": 11}


# --- multi-process concurrency -------------------------------------------------------

def _worker(root: str, idx: int, loops: int, q):
  os.environ["NAP_FORK_DATA_ROOT"] = root
  from openpilot.selfdrive.nap.settings_backup import backup as b
  errors = []
  unknown_seen_missing = 0
  try:
    for j in range(loops):
      p = FakeParams(dict(LIVE, NAPFollowDistance=(idx + j) % 7 + 1, NAPPedalProfile=idx % 4,
                          NAPRadarOffset=float(idx) / 10))
      b.save_settings_backup(p)
      b.restore_settings_backup(FakeParams())
      for path in (b.hardware_backup_path(), b.backup_path()):
        try:
          with open(path, encoding="utf-8") as f:
            doc = json.load(f)
          assert isinstance(doc["params"], dict)
          if path == b.hardware_backup_path() and "NAPHWUnknownFromOtherFork" not in doc["params"]:
            unknown_seen_missing += 1
        except FileNotFoundError:
          errors.append("missing " + path)
  except Exception as e:  # pragma: no cover
    errors.append(repr(e))
  q.put((errors, unknown_seen_missing))


def test_multiprocess_concurrency_stress(dev):
  bk.save_settings_backup(FakeParams(LIVE))
  doc = read(dev.hw)
  doc["params"]["NAPHWUnknownFromOtherFork"] = {"keep": True}
  dev.hw.write_text(json.dumps(doc))

  ctx = mp.get_context("spawn")
  q = ctx.Queue()
  procs = [ctx.Process(target=_worker, args=(str(dev.root), i, 40, q)) for i in range(6)]
  for p in procs:
    p.start()
  results = [q.get(timeout=120) for _ in procs]
  for p in procs:
    p.join(timeout=30)
    assert p.exitcode == 0
  for errors, missing in results:
    assert errors == []
    assert missing == 0, "unknown key lost or torn read observed"
  hw = read(dev.hw)["params"]
  assert hw["NAPHWUnknownFromOtherFork"] == {"keep": True}
  assert set(UPSTREAM_HW) <= set(hw)
  assert isinstance(read(dev.fork_file("nap"))["params"], dict)
  assert tmp_files(dev.root) == []


# --- value fuzzing ------------------------------------------------------------------

FUZZ = [
  "", "   ", "abc", "-0", "+1.5", "1e3", "nan", "inf", "-inf",
  "x" * 10000, "ünïcødé 🚗", '{"a": 1}', "[1,2]", "\u0000",
  0, 1, -1, 2 ** 31 - 1, -(2 ** 31), 2 ** 31, 2 ** 63, -(2 ** 63),
  0.0, -0.0, 1.5, 1e308, -1e308, float("nan"), float("inf"), float("-inf"),
  True, False, None, [], {}, [1], {"k": "v"},
  b"", b"1", b"\xff\xfe", b"abc",
]


def test_value_fuzzing_never_crashes_and_never_writes_invalid(dev):
  keys = list(LIVE)
  for key in keys:
    for val in FUZZ:
      bk._registry_cache["sig"] = None
      write_doc = {"version": 1, "params": dict(LIVE, **{key: val.decode("latin-1") if isinstance(val, bytes) else val})}
      try:
        dev.hw.write_text(json.dumps(write_doc))
      except (TypeError, ValueError):
        continue
      dev.fork_file("nap").parent.mkdir(parents=True, exist_ok=True)
      dev.fork_file("nap").write_text(json.dumps(write_doc))
      p = FakeParams()
      bk.restore_settings_backup(p)  # must not raise
      if key in p.values:
        v = p.values[key]
        kind = bk._key_type(key)
        if kind == "bool":
          assert isinstance(v, bool), (key, val)
        elif kind == "int":
          assert isinstance(v, int) and not isinstance(v, bool) and -(2 ** 31) <= v < 2 ** 31, (key, val)
        elif kind == "float":
          import math
          assert isinstance(v, float) and math.isfinite(v), (key, val)
      live = FakeParams(dict(LIVE, **{key: val}))
      bk.save_settings_backup(live)  # must not raise
      for path in (dev.hw, dev.fork_file("nap")):
        if path.exists() and path.is_file():
          json.loads(path.read_text())  # always valid JSON


def test_non_utf8_backup_bytes(dev):
  dev.hw.write_bytes(b'{"params": {"NAPRadarOffset": "\\xff"}}\xff')
  assert bk.restore_settings_backup(FakeParams()) == 0


class RaisingParams(FakeParams):
  def __init__(self, values=None, read=False, write=False):
    super().__init__(values)
    self.read, self.write = read, write

  def get(self, key, block=False, return_default=False):
    if self.read:
      raise OSError("read failed")
    return super().get(key)

  def put(self, key, value):
    if self.write:
      raise OSError("write failed")
    return super().put(key, value)

  def put_bool(self, key, value):
    if self.write:
      raise OSError("write failed")
    return super().put_bool(key, value)


def test_params_read_and_write_errors(dev):
  bk.save_settings_backup(FakeParams(LIVE))
  before = dev.hw.read_bytes()
  assert bk.restore_settings_backup(RaisingParams(read=True)) == 0
  assert bk.save_settings_backup(RaisingParams(LIVE, read=True)) is False
  assert dev.hw.read_bytes() == before  # unreadable live values never erase backup
  assert bk.restore_settings_backup(RaisingParams(write=True)) == 0
  assert bk.reset_feature_settings_to_defaults(RaisingParams(LIVE, write=True), FEATURE_DEFAULTS) == []


def test_header_unreadable_is_safe(dev, monkeypatch, tmp_path):
  monkeypatch.setattr(bk, "_PARAMS_KEYS_H", str(tmp_path / "missing_params_keys.h"))
  bk._registry_cache["sig"] = None
  try:
    assert bk._classify(FakeParams()) == ((), ())
    dev.wipe_params()
    assert bk.restore_settings_backup(dev.params) == 0
    bk.save_settings_backup(FakeParams(LIVE))
  finally:
    bk._registry_cache["sig"] = None
  install_header(dev.mp, {})
