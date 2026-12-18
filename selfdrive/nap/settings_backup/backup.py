"""Fork-safe settings backup and restore for NAP and NAP-based forks.

Why this exists
---------------
All NAP-based forks keep their settings in the same live /data/params folder.
Switching to a fork that does not know a key (or to stock openpilot), or
reinstalling, can wipe those values, so pedal calibration, radar setup and
driving preferences get lost.

This module keeps two backups on the user-data partition, which survives fork
switches and reinstalls:

  /data/media/0/car_hardware_backup.json      shared car hardware, one file for
                                              ALL forks on the device
  /data/media/0/<FORK_ID>/settings_backup.json  this fork's own feature settings

The shared hardware file is always read-merge-written: keys this fork does not
know (for example extra hardware keys added by a newer downstream fork) are kept
untouched. Each file keeps a .bak copy of its last good version.

Boot restore only fills keys that are missing from /data/params; it never
overwrites a value that is already there. Nothing in this module raises into
its caller: failures are logged and reported through the return value.
See README.md in this folder for the convention downstream forks follow.
"""
from __future__ import annotations

import contextlib
import json
import logging
import math
import os
import re
import threading
import time
from typing import Any

try:
  from openpilot.common.swaglog import cloudlog
except Exception:  # logging must never stop settings backup from working
  cloudlog = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Fork identity. A downstream fork changes ONLY this value (lowercase letters,
# digits, '-' or '_'), which moves its feature backup to
# /data/media/0/<FORK_ID>/settings_backup.json, and lists its own namespaced
# feature keys in FORK_FEATURE_KEYS below. The shared hardware file is the same
# for every fork.
# ---------------------------------------------------------------------------
FORK_ID = "nap"

BACKUP_VERSION = 1
BACKUP_FILENAME = "settings_backup.json"
HARDWARE_BACKUP_FILENAME = "car_hardware_backup.json"
BAK_SUFFIX = ".bak"

# Largest backup file read (a real backup is a few KB). Bigger files are ignored.
MAX_BACKUP_BYTES = 1 << 20
# How long to wait for another process that is saving the same file.
LOCK_TIMEOUT_S = 2.0

# Test / desktop overrides (never needed on the device).
_DATA_ROOT_ENV = "NAP_FORK_DATA_ROOT"

_FORK_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_-]*$")
# A downstream fork's extra hardware key: a NAP* name of reasonable length.
_HW_KEY_RE = re.compile(r"^NAP[A-Za-z0-9_]{1,60}$")

# Shared car-hardware keys. Every NAP-based fork keeps these on the standard
# NAP* names so pedal / radar / iBooster / Pre-AP setup carries across forks.
SHARED_HARDWARE_NAP_KEYS: tuple[str, ...] = (
  # Comma Pedal
  "NAPPedalEnabled",
  "NAPPedalCanBus",
  "NAPPedalProfile",
  "NAPPedalCalibDone",
  "NAPPedalCalibFactor",
  "NAPPedalCalibMax",
  "NAPPedalCalibMin",
  "NAPPedalCalibZero",
  # Radar (incl. nosecone mounting and lateral offset)
  "NAPRadarEnabled",
  "NAPRadarBehindNosecone",
  "NAPRadarOffset",
  # iBooster / braking
  "NAPiBoosterEnabled",
  "NAPBrakeFactor",
  # Vehicle identification
  "NAPForcePreAP",
)

# This fork's feature / driving / UI settings. Upstream NAP keeps them on NAP*
# names; a downstream fork lists its own (namespaced) feature keys here instead.
FORK_FEATURE_KEYS: tuple[str, ...] = (
  "NAPAdaptiveAccel",
  "NAPFollowDistance",
)

# Extra shared hardware keys added by a downstream fork (for example EPAS, radar
# VIN or HUD keys). Upstream NAP leaves this empty: it never restores or changes
# such keys, but always keeps them in car_hardware_backup.json for the fork that
# owns them. A downstream fork lists its extra hardware keys here to restore them.
EXTRA_SHARED_HARDWARE_KEYS: tuple[str, ...] = ()

# Runtime-only NAP keys that must never be backed up or restored
# (NAPScriptRunning is CLEAR_ON_MANAGER_START and only set while a NAP script runs).
TRANSIENT_NAP_KEYS: frozenset[str] = frozenset({
  "NAPScriptRunning",
})

ALL_BACKED_UP_KEYS: tuple[str, ...] = SHARED_HARDWARE_NAP_KEYS + FORK_FEATURE_KEYS

# Declared types, matching common/params_keys.h.
_BOOL_KEYS = frozenset({
  "NAPPedalEnabled", "NAPPedalCalibDone",
  "NAPRadarEnabled", "NAPRadarBehindNosecone",
  "NAPiBoosterEnabled", "NAPForcePreAP",
  "NAPAdaptiveAccel",
})
_INT_KEYS = frozenset({
  "NAPPedalCanBus", "NAPPedalProfile",
  "NAPFollowDistance",
})
_FLOAT_KEYS = frozenset({
  "NAPPedalCalibFactor", "NAPPedalCalibMax", "NAPPedalCalibMin", "NAPPedalCalibZero",
  "NAPRadarOffset", "NAPBrakeFactor",
})

_TRUE_STRINGS = frozenset({"1", "true"})
_FALSE_STRINGS = frozenset({"0", "false"})

# Guards saves from different threads of this process (UI callbacks, deferred ticks).
_save_lock = threading.RLock()


class _Invalid:
  def __repr__(self) -> str:
    return "INVALID"


INVALID = _Invalid()


def _warn(msg: str) -> None:
  with contextlib.suppress(Exception):
    cloudlog.warning(f"settings_backup: {msg}")


# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------

def _valid_fork_id(fork_id: Any) -> str | None:
  if isinstance(fork_id, str) and _FORK_ID_RE.match(fork_id):
    return fork_id
  _warn(f"invalid FORK_ID {fork_id!r}; per-fork feature backup disabled")
  return None


def media_root() -> str:
  """User-data partition root that holds the backups."""
  env = os.environ.get(_DATA_ROOT_ENV)
  if env:
    return env
  if os.path.isdir("/data/media/0"):
    return "/data/media/0"
  return os.path.join(os.path.expanduser("~"), ".comma", "media", "0")


def fork_data_dir(fork_id: str | None = None) -> str:
  """Return this fork's persistent folder (/data/media/0/<FORK_ID> on device)."""
  fid = fork_id or FORK_ID
  if not (isinstance(fid, str) and _FORK_ID_RE.match(fid)):
    raise ValueError(f"invalid FORK_ID {fid!r}")
  return os.path.join(media_root(), fid)


def backup_path(fork_id: str | None = None) -> str:
  """Return the path of this fork's feature settings backup JSON."""
  return os.path.join(fork_data_dir(fork_id), BACKUP_FILENAME)


def hardware_backup_path() -> str:
  """Return the path of the shared car-hardware backup JSON."""
  return os.path.join(media_root(), HARDWARE_BACKUP_FILENAME)


# ---------------------------------------------------------------------------
# Value validation
# ---------------------------------------------------------------------------

def _key_type(key: str) -> str | None:
  if key in _BOOL_KEYS:
    return "bool"
  if key in _INT_KEYS:
    return "int"
  if key in _FLOAT_KEYS:
    return "float"
  return None


def _hardware_keys() -> tuple[str, ...]:
  extra = tuple(k for k in EXTRA_SHARED_HARDWARE_KEYS
                if isinstance(k, str) and _HW_KEY_RE.match(k) and k not in SHARED_HARDWARE_NAP_KEYS
                and k not in FORK_FEATURE_KEYS and k not in TRANSIENT_NAP_KEYS)
  return SHARED_HARDWARE_NAP_KEYS + extra


def _normalize(key: str, value: Any) -> Any:
  """Return value converted to key's declared type, or INVALID.

  Accepts the JSON types a backup may hold and the string forms raw param files
  use. Rejects None, NaN/Infinity, unparsable strings and (for known keys)
  containers, so a bad value is skipped instead of being turned into something
  else. Downstream fork keys keep their JSON type, including JSON objects/lists.
  """
  if value is None:
    return INVALID
  if _key_type(key) is not None and isinstance(value, (dict, list, tuple, set)):
    return INVALID
  if isinstance(value, bytes):
    try:
      value = value.decode("utf-8")
    except UnicodeDecodeError:
      return INVALID
  kind = _key_type(key)
  if kind is None:
    # Downstream fork key: keep its JSON type as-is.
    if isinstance(value, bool):
      return value
    if isinstance(value, int):
      return value
    if isinstance(value, float):
      return value if math.isfinite(value) else INVALID
    if isinstance(value, str):
      return value
    if isinstance(value, (dict, list)):
      return value  # JSON-typed param
    return INVALID
  try:
    if kind == "bool":
      if isinstance(value, bool):
        return value
      if isinstance(value, int) and value in (0, 1):
        return bool(value)
      if isinstance(value, str):
        s = value.strip().lower()
        if s in _TRUE_STRINGS:
          return True
        if s in _FALSE_STRINGS:
          return False
      return INVALID
    if kind == "int":
      if isinstance(value, bool):
        return INVALID
      if isinstance(value, int):
        return value if -(2 ** 31) <= value < 2 ** 31 else INVALID
      if isinstance(value, float):
        if not math.isfinite(value) or not value.is_integer():
          return INVALID
        n = int(value)
      elif isinstance(value, str):
        s = value.strip()
        try:
          n = int(s)
        except ValueError:
          f = float(s)
          if not math.isfinite(f) or not f.is_integer():
            return INVALID
          n = int(f)
      else:
        return INVALID
      return n if -(2 ** 31) <= n < 2 ** 31 else INVALID
    if kind == "float":
      if isinstance(value, bool) or not isinstance(value, (int, float, str)):
        return INVALID
      f = float(value.strip()) if isinstance(value, str) else float(value)
      return f if math.isfinite(f) else INVALID
  except (TypeError, ValueError, OverflowError):
    return INVALID
  return INVALID


def _read_live(params, key: str) -> Any:
  """Return the live value of key, None if unset, or INVALID if unreadable/bad."""
  try:
    val = params.get(key)
  except Exception:
    return INVALID
  if val is None:
    return None
  return _normalize(key, val)


def _write_param(params, key: str, value: Any) -> None:
  if _key_type(key) == "bool" or isinstance(value, bool):
    params.put_bool(key, value)
  else:
    params.put(key, value)


# ---------------------------------------------------------------------------
# File IO
# ---------------------------------------------------------------------------

def _read_doc(path: str) -> dict[str, Any] | None:
  """Read a backup document. Returns None if missing, unreadable or invalid."""
  try:
    if not os.path.isfile(path):
      if os.path.lexists(path):
        _warn(f"ignoring backup {path}: not a regular file")
      return None
    with open(path, "rb") as f:
      raw = f.read(MAX_BACKUP_BYTES + 1)
    if len(raw) > MAX_BACKUP_BYTES:
      _warn(f"ignoring oversized backup {path}")
      return None
    data = json.loads(raw.decode("utf-8"))
  except FileNotFoundError:
    return None
  except (OSError, ValueError, RecursionError, MemoryError) as e:
    _warn(f"ignoring unreadable backup {path}: {type(e).__name__}")
    return None
  if not isinstance(data, dict) or not isinstance(data.get("params"), dict):
    _warn(f"ignoring malformed backup {path}")
    return None
  return data


def _fsync_dir(path: str) -> None:
  try:
    fd = os.open(path, os.O_RDONLY)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)
  except OSError:
    pass


def _write_file_atomic(path: str, data: bytes) -> None:
  """Write data to a unique temp file, fsync it, rename over path, fsync dir."""
  parent = os.path.dirname(path) or "."
  tmp = os.path.join(parent, f".{os.path.basename(path)}.{os.getpid()}.{threading.get_ident()}.{time.monotonic_ns()}.tmp")
  try:
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
    with os.fdopen(fd, "wb") as f:
      f.write(data)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  except BaseException:
    with contextlib.suppress(OSError):
      os.unlink(tmp)
    raise
  _fsync_dir(parent)


def _encode(doc: dict[str, Any]) -> bytes | None:
  try:
    return (json.dumps(doc, indent=2, sort_keys=True, allow_nan=False) + "\n").encode("utf-8")
  except (TypeError, ValueError):
    # An unknown key holds something that strict JSON cannot store (e.g. NaN
    # written by another tool). Keep it rather than dropping it.
    try:
      return (json.dumps(doc, indent=2, sort_keys=True) + "\n").encode("utf-8")
    except (TypeError, ValueError) as e:
      _warn(f"cannot encode backup: {type(e).__name__}")
      return None


@contextlib.contextmanager
def _file_lock(path: str):
  """Best-effort cross-process lock for read-merge-write of one backup file."""
  lock_fd = None
  try:
    import fcntl
    lock_fd = os.open(path + ".lock", os.O_RDWR | os.O_CREAT, 0o644)
    deadline = time.monotonic() + LOCK_TIMEOUT_S
    while True:
      try:
        fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        break
      except OSError:
        if time.monotonic() >= deadline:
          _warn(f"lock timeout for {path}; continuing without lock")
          break
        time.sleep(0.02)
  except Exception:
    if lock_fd is not None:
      with contextlib.suppress(OSError):
        os.close(lock_fd)
    lock_fd = None
  try:
    yield
  finally:
    if lock_fd is not None:
      with contextlib.suppress(OSError):
        os.close(lock_fd)  # releases the flock


def _write_doc(path: str, doc: dict[str, Any], previous_raw: bytes | None) -> bool:
  """Atomically write doc; keep the previous good content as path + .bak."""
  data = _encode(doc)
  if data is None:
    return False
  try:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    if previous_raw is not None:
      try:
        _write_file_atomic(path + BAK_SUFFIX, previous_raw)
      except OSError as e:
        _warn(f"could not update {path}{BAK_SUFFIX}: {type(e).__name__}: {e}")
    _write_file_atomic(path, data)
    return True
  except OSError as e:
    _warn(f"could not write {path}: {type(e).__name__}: {e}")
    return False


def _read_raw_if_valid(path: str) -> bytes | None:
  if _read_doc(path) is None:
    return None
  try:
    with open(path, "rb") as f:
      return f.read(MAX_BACKUP_BYTES + 1)
  except OSError:
    return None


# ---------------------------------------------------------------------------
# Save
# ---------------------------------------------------------------------------

def _snapshot(params, keys) -> dict[str, Any]:
  """Live values of keys that are set and valid."""
  snap: dict[str, Any] = {}
  for key in keys:
    val = _read_live(params, key)
    if val is not None and val is not INVALID:
      snap[key] = val
  return snap


def _merge_write(path: str, live: dict[str, Any], owned: set[str], meta: dict[str, Any]) -> bool:
  """Read-merge-write: update owned keys that are set live, keep every other key."""
  with _file_lock(path):
    existing = _read_doc(path)
    previous_raw = _read_raw_if_valid(path) if existing is not None else None
    base = existing
    if base is None:
      # Primary missing or corrupt: carry forward whatever the .bak still holds,
      # so unknown keys written by another fork are not lost.
      base = _read_doc(path + BAK_SUFFIX)
    doc: dict[str, Any] = dict(base) if base is not None else {}
    merged: dict[str, Any] = dict(doc.get("params") or {}) if isinstance(doc.get("params"), dict) else {}
    for key in owned:
      if key in live:
        merged[key] = live[key]
    doc.update(meta)
    doc["params"] = merged
    if existing is not None and existing == doc:
      return False
    return _write_doc(path, doc, previous_raw)


def save_settings_backup(params, *, hardware: bool = True) -> bool:
  """Mirror live settings to the shared hardware file and this fork's feature file.

  Shared hardware keys go to /data/media/0/car_hardware_backup.json by
  read-merge-write, so keys written by other forks are preserved. Feature keys
  go to /data/media/0/<FORK_ID>/settings_backup.json, also merged so keys from a
  newer version of the same fork survive. A key that is unset live never
  removes its backed-up value. Pass hardware=False to leave the shared hardware
  file untouched (used by Reset to Defaults).

  Never raises. Returns True if either file was written.
  """
  if params is None:
    return False
  wrote = False
  try:
    with _save_lock:
      if hardware:
        hw_keys = _hardware_keys()
        live = _snapshot(params, hw_keys)
        wrote |= _merge_write(hardware_backup_path(), live, set(hw_keys), {"version": BACKUP_VERSION})
      if _valid_fork_id(FORK_ID) is not None:
        live = _snapshot(params, FORK_FEATURE_KEYS)
        wrote |= _merge_write(backup_path(), live, set(FORK_FEATURE_KEYS),
                              {"version": BACKUP_VERSION, "fork_id": FORK_ID})
  except Exception as e:
    _warn(f"save failed: {type(e).__name__}: {e}")
  return wrote


# ---------------------------------------------------------------------------
# Restore
# ---------------------------------------------------------------------------

def _lookup(docs: list[dict[str, Any] | None], key: str) -> Any:
  """First valid value for key across docs in priority order, else None."""
  for doc in docs:
    if doc is None:
      continue
    saved = doc["params"]
    if key not in saved:
      continue
    val = _normalize(key, saved[key])
    if val is not INVALID:
      return val
  return None


def restore_settings_backup(params) -> int:
  """Restore missing shared-hardware and feature keys from the backups.

  Call at boot AFTER params.clear_all(CLEAR_ON_MANAGER_START) and BEFORE unset
  params are filled with their defaults.

  Hardware keys: /data/media/0/car_hardware_backup.json, then its .bak, then
  legacy hardware keys in this fork's settings_backup.json, then its .bak.
  Feature keys: this fork's settings_backup.json, then its .bak.
  Each key is resolved on its own, so one bad value never blocks the others.
  Keys already present in /data/params are never overwritten.

  Never raises. Returns the number of keys restored.
  """
  if params is None:
    return 0
  restored = 0
  try:
    fork_ok = _valid_fork_id(FORK_ID) is not None
    fork_docs = [_read_doc(backup_path()), _read_doc(backup_path() + BAK_SUFFIX)] if fork_ok else []
    hw_path = hardware_backup_path()
    hw_docs = [_read_doc(hw_path), _read_doc(hw_path + BAK_SUFFIX)] + fork_docs

    plan = [(k, hw_docs) for k in _hardware_keys()] + [(k, fork_docs) for k in FORK_FEATURE_KEYS]
    for key, docs in plan:
      try:
        if params.get(key) is not None:
          continue  # live value wins
      except Exception:
        continue  # unknown/unreadable key: never overwrite
      val = _lookup(docs, key)
      if val is None:
        continue
      try:
        _write_param(params, key, val)
        restored += 1
      except Exception as e:
        _warn(f"could not restore {key}: {type(e).__name__}")
  except Exception as e:
    _warn(f"restore failed: {type(e).__name__}: {e}")
  return restored


# ---------------------------------------------------------------------------
# Reset to Defaults
# ---------------------------------------------------------------------------

def reset_feature_settings_to_defaults(params, defaults: dict[str, Any]) -> list[str]:
  """Reset-to-Defaults: reset FORK_FEATURE_KEYS, keep SHARED_HARDWARE_NAP_KEYS.

  Car hardware setup (pedal calibration, pedal bus, radar, iBooster, Pre-AP) is
  left untouched so a reset does not force the owner to recalibrate, and
  car_hardware_backup.json is not touched. The per-fork feature backup is
  rewritten so the reset values stick across the next boot.

  Never raises. Returns the list of keys that were reset.
  """
  reset: list[str] = []
  if params is None or not isinstance(defaults, dict):
    return reset
  try:
    shared = set(_hardware_keys())
    feature = set(FORK_FEATURE_KEYS)
    for key, default in defaults.items():
      if key in shared or key not in feature:
        continue
      val = _normalize(key, default)
      if val is INVALID:
        continue
      try:
        _write_param(params, key, val)
        reset.append(key)
      except Exception as e:
        _warn(f"could not reset {key}: {type(e).__name__}")
    save_settings_backup(params, hardware=False)
  except Exception as e:
    _warn(f"reset failed: {type(e).__name__}: {e}")
  return reset
