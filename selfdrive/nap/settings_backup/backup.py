"""Fork-safe settings backup and restore for NAP and NAP-based forks.

Why this exists
---------------
All NAP-based forks keep their settings in the same live /data/params folder.
Switching to a fork that does not know a key (or reinstalling) can wipe those
values, so pedal calibration, radar setup and driving preferences get lost.

This module keeps a per-fork mirror of the settings on the user-data partition,
which survives fork switches and reinstalls:

    /data/media/0/<FORK_ID>/settings_backup.json

Two kinds of keys are mirrored:

  * SHARED_HARDWARE_NAP_KEYS - car hardware setup (pedal, radar, iBooster,
    Pre-AP). These stay on the standard NAP* names in every NAP-based fork, so
    any fork can restore them after another fork wiped /data/params.
  * FORK_FEATURE_KEYS - this fork's own feature / driving / UI settings.

Boot restore only fills keys that are missing from /data/params; it never
overwrites a value that is already there. See README.md in this folder for the
convention downstream forks follow.
"""
from __future__ import annotations

import json
import os
import re
import tempfile
from typing import Any

# ---------------------------------------------------------------------------
# Fork identity. A downstream fork changes ONLY this value (lowercase letters,
# digits, '-' or '_'), which moves its backup to /data/media/0/<FORK_ID>/, and
# adds its own namespaced feature keys to FORK_FEATURE_KEYS below.
# ---------------------------------------------------------------------------
FORK_ID = "nap"

BACKUP_VERSION = 1
BACKUP_FILENAME = "settings_backup.json"

# Test / desktop overrides (never needed on the device).
_DATA_ROOT_ENV = "NAP_FORK_DATA_ROOT"
_BACKUP_PATH_ENV = "NAP_SETTINGS_BACKUP_PATH"

_FORK_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_-]*$")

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

# Runtime-only NAP keys that must never be backed up or restored
# (NAPScriptRunning is CLEAR_ON_MANAGER_START and only set while a NAP script runs).
TRANSIENT_NAP_KEYS: frozenset[str] = frozenset({
  "NAPScriptRunning",
})

ALL_BACKED_UP_KEYS: tuple[str, ...] = SHARED_HARDWARE_NAP_KEYS + FORK_FEATURE_KEYS

# Declared types, matching common/params_keys.h. Used to decode raw param files
# and to write restored values back with the right type.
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


def _valid_fork_id(fork_id: str) -> str:
  if not isinstance(fork_id, str) or not _FORK_ID_RE.match(fork_id):
    raise ValueError(f"invalid FORK_ID {fork_id!r}: use lowercase letters, digits, '-' or '_'")
  return fork_id


def media_root() -> str:
  """User-data partition root that holds the per-fork folders."""
  env = os.environ.get(_DATA_ROOT_ENV)
  if env:
    return env
  if os.path.isdir("/data/media/0"):
    return "/data/media/0"
  return os.path.join(os.path.expanduser("~"), ".comma", "media", "0")


def fork_data_dir(fork_id: str | None = None) -> str:
  """Return this fork's persistent folder (/data/media/0/<FORK_ID> on device)."""
  return os.path.join(media_root(), _valid_fork_id(fork_id or FORK_ID))


def backup_path(fork_id: str | None = None) -> str:
  """Return the path of this fork's settings backup JSON."""
  env = os.environ.get(_BACKUP_PATH_ENV)
  if env and fork_id is None:
    return env
  return os.path.join(fork_data_dir(fork_id), BACKUP_FILENAME)


def _to_bool(value: Any) -> bool:
  if isinstance(value, bool):
    return value
  if isinstance(value, (int, float)):
    return value != 0
  return str(value).strip().lower() not in ("", "0", "false")


def _coerce(key: str, value: Any) -> Any:
  if key in _BOOL_KEYS:
    if isinstance(value, bytes):
      value = value.decode("utf-8", errors="replace")
    return _to_bool(value)
  if isinstance(value, bytes):
    value = value.decode("utf-8", errors="replace")
  if key in _INT_KEYS:
    return int(float(value))
  if key in _FLOAT_KEYS:
    return float(value)
  return str(value)


def _read_param(params, key: str) -> Any:
  """Return the stored value of key, or None when it is not set."""
  try:
    val = params.get(key)
  except Exception:
    return None
  if val is None:
    return None
  try:
    return _coerce(key, val)
  except (TypeError, ValueError):
    return None


def _write_param(params, key: str, value: Any) -> None:
  val = _coerce(key, value)
  if key in _BOOL_KEYS:
    params.put_bool(key, val)
  else:
    params.put(key, val)


def _is_set(params, key: str) -> bool:
  try:
    return params.get(key) is not None
  except Exception:
    # Unreadable / unknown key: treat as present so restore never overwrites it.
    return True


def _read_backup_file(path: str) -> dict[str, Any] | None:
  try:
    with open(path, encoding="utf-8") as f:
      data = json.load(f)
  except (OSError, ValueError):
    return None
  if not isinstance(data, dict) or not isinstance(data.get("params"), dict):
    return None
  return data


def _atomic_write_json(path: str, payload: dict[str, Any]) -> bool:
  parent = os.path.dirname(path) or "."
  try:
    os.makedirs(parent, exist_ok=True)
  except OSError:
    return False
  tmp_path = None
  try:
    fd, tmp_path = tempfile.mkstemp(prefix=".settings_backup_", suffix=".tmp", dir=parent)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
      json.dump(payload, f, indent=2, sort_keys=True)
      f.write("\n")
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp_path, path)
    try:
      dir_fd = os.open(parent, os.O_RDONLY)
      try:
        os.fsync(dir_fd)
      finally:
        os.close(dir_fd)
    except OSError:
      pass
    return True
  except OSError:
    if tmp_path:
      try:
        os.unlink(tmp_path)
      except OSError:
        pass
    return False


def restore_settings_backup(params, path: str | None = None) -> int:
  """Restore missing shared-hardware and fork-feature keys from this fork's backup.

  Call at boot AFTER params.clear_all(CLEAR_ON_MANAGER_START) and BEFORE unset
  params are filled with their defaults. Only keys that are currently missing
  from /data/params are written, so live values are never clobbered. Keys not in
  SHARED_HARDWARE_NAP_KEYS / FORK_FEATURE_KEYS are ignored even if present in
  the file.

  Returns the number of keys restored.
  """
  if params is None:
    return 0
  data = _read_backup_file(path or backup_path())
  if data is None:
    return 0

  allowed = set(ALL_BACKED_UP_KEYS)
  restored = 0
  for key, value in data["params"].items():
    if key not in allowed or value is None:
      continue
    if _is_set(params, key):
      continue
    try:
      _write_param(params, key, value)
      restored += 1
    except Exception:
      pass
  return restored


def save_settings_backup(params, path: str | None = None, *, force: bool = False) -> bool:
  """Mirror current shared-hardware and fork-feature settings to this fork's backup.

  Writes only inside this fork's folder (/data/media/0/<FORK_ID>/), atomically
  (temp file + fsync + rename), and skips the write when nothing changed unless
  force=True, to keep flash wear low.

  Returns True if the file was written, False if unchanged or on error.
  """
  if params is None:
    return False
  target = path or backup_path()
  snapshot: dict[str, Any] = {}
  for key in ALL_BACKED_UP_KEYS:
    val = _read_param(params, key)
    if val is not None:
      snapshot[key] = val

  if not force:
    existing = _read_backup_file(target)
    if existing is not None and existing.get("params") == snapshot and existing.get("fork_id") == FORK_ID:
      return False

  payload = {
    "version": BACKUP_VERSION,
    "fork_id": FORK_ID,
    "params": snapshot,
  }
  return _atomic_write_json(target, payload)


def reset_feature_settings_to_defaults(params, defaults: dict[str, Any], path: str | None = None) -> list[str]:
  """Reset-to-Defaults: reset FORK_FEATURE_KEYS, keep SHARED_HARDWARE_NAP_KEYS.

  Car hardware setup (pedal calibration, pedal bus, radar, iBooster, Pre-AP) is
  left untouched so a reset does not force the owner to recalibrate. The backup
  is then rewritten so the reset values stick across the next boot.

  Returns the list of keys that were reset.
  """
  if params is None:
    return []
  shared = set(SHARED_HARDWARE_NAP_KEYS)
  feature = set(FORK_FEATURE_KEYS)
  reset: list[str] = []
  for key, default in defaults.items():
    if key in shared or key not in feature:
      continue
    try:
      _write_param(params, key, default)
      reset.append(key)
    except Exception:
      pass
  save_settings_backup(params, path=path, force=True)
  return reset
