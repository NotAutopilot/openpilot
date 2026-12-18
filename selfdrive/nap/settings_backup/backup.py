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
import stat
import threading
import time
from typing import Any

try:
  from openpilot.common.swaglog import cloudlog
except Exception:  # logging must never stop settings backup from working
  cloudlog = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Fork identity. A downstream fork changes ONLY these two lines:
#   FORK_ID         lowercase letters, digits, '-' or '_'; its feature backup is
#                   /data/media/0/<FORK_ID>/settings_backup.json
#   FORK_KEY_PREFIX prefix of its own persistent feature keys (e.g. "EV")
# The shared hardware file is the same for every fork.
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

# Fork key prefix. A downstream fork sets FORK_ID and FORK_KEY_PREFIX only,
# e.g. FORK_ID = "ev", FORK_KEY_PREFIX = "EV".
FORK_KEY_PREFIX = "NAP"

# Shared car-hardware keys: registered PERSISTENT keys starting with one of these
# prefixes. Every NAP-based fork keeps them on the standard NAP* names so pedal /
# radar / camera / iBooster / EPAS / HUD setup carries across forks. NAPHW* is the
# catch-all prefix for any future shared hardware.
SHARED_HARDWARE_PREFIXES: tuple[str, ...] = (
  "NAPPedal", "NAPRadar", "NAPiBooster", "NAPCamera", "NAPEPAS", "NAPHUD", "NAPHW",
)

# Shared hardware keys whose names do not use a hardware prefix.
LEGACY_SHARED_HARDWARE_KEYS: tuple[str, ...] = ("NAPBrakeFactor", "NAPForcePreAP")

# Optional overrides (empty by default). Extra keys are still only used when they
# are registered and PERSISTENT.
EXTRA_SHARED_HARDWARE_KEYS: tuple[str, ...] = ()
EXTRA_FORK_FEATURE_KEYS: tuple[str, ...] = ()
EXCLUDED_KEYS: tuple[str, ...] = ()

# Declared params: common/params_keys.h ships with the source tree on the device.
_PARAMS_KEYS_H = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "common", "params_keys.h")
_DECL_RE = re.compile(r'\{\s*"([A-Za-z0-9_]+)"\s*,\s*\{\s*([^,}]+?)\s*,\s*([A-Z]+)')
_RUNTIME_TYPES = {0: "str", 1: "bool", 2: "int", 3: "float", 4: "time", 5: "json", 6: "bytes"}
_HEADER_TYPES = {"STRING": "str", "BOOL": "bool", "INT": "int", "FLOAT": "float",
                 "TIME": "time", "JSON": "json", "BYTES": "bytes"}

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

# key -> (persistent, type). Rebuilt when the params header changes or the set of
# registered runtime keys changes.
_registry_cache: dict[str, Any] = {"sig": None, "keys": {}}


def _header_declarations() -> tuple[dict[str, tuple[bool, str]], tuple | None]:
  try:
    st = os.stat(_PARAMS_KEYS_H)
    with open(_PARAMS_KEYS_H, encoding="utf-8", errors="replace") as f:
      text = f.read()
  except OSError:
    return {}, None
  decls = {}
  for m in _DECL_RE.finditer(text):
    decls[m.group(1)] = ("PERSISTENT" in m.group(2), _HEADER_TYPES.get(m.group(3), "str"))
  return decls, (st.st_mtime_ns, st.st_size)


def _registry(params) -> dict[str, tuple[bool, str]]:
  """Declared keys with persistence and type.

  Types come from the runtime Params (get_type) when available. Persistence flags
  are not exposed by the Python Params API on this version, so they come from
  common/params_keys.h, which is the same table the binary was built from. Only
  keys the runtime Params reports through all_keys() are used when available.
  """
  decls, sig = _header_declarations()
  runtime_keys = None
  try:
    runtime_keys = {k.decode() if isinstance(k, bytes) else str(k) for k in params.all_keys()}
  except Exception:
    runtime_keys = None
  cache_sig = (sig, frozenset(runtime_keys) if runtime_keys is not None else None)
  if _registry_cache["sig"] == cache_sig and sig is not None:
    reg = dict(_registry_cache["keys"])
  else:
    reg = dict(decls)
    if runtime_keys is not None:
      reg = {k: v for k, v in reg.items() if k in runtime_keys}
    _registry_cache["sig"] = cache_sig
    _registry_cache["keys"] = dict(reg)
  get_type = getattr(params, "get_type", None)
  if callable(get_type):
    for key in list(reg):
      try:
        t = _RUNTIME_TYPES.get(int(get_type(key)))
      except Exception:
        t = None
      if t is not None:
        reg[key] = (reg[key][0], t)
  _registry_cache["keys"] = dict(reg)
  return reg


def _classify(params) -> tuple[tuple[str, ...], tuple[str, ...]]:
  """Return (shared hardware keys, fork feature keys) discovered from declared params."""
  reg = _registry(params)
  prefixes = tuple(p for p in SHARED_HARDWARE_PREFIXES if isinstance(p, str) and p)
  legacy = set(LEGACY_SHARED_HARDWARE_KEYS) | set(EXTRA_SHARED_HARDWARE_KEYS)
  excluded = set(EXCLUDED_KEYS)
  shared, feature = [], []
  for key in sorted(reg):
    persistent = reg[key][0]
    if not persistent:
      continue  # transient keys (e.g. CLEAR_ON_MANAGER_START) are never backed up
    if key.startswith(prefixes) or key in legacy:
      shared.append(key)  # hardware wins over the fork prefix
    elif key in excluded:
      continue
    elif (isinstance(FORK_KEY_PREFIX, str) and FORK_KEY_PREFIX and key.startswith(FORK_KEY_PREFIX)) \
            or key in EXTRA_FORK_FEATURE_KEYS:
      feature.append(key)
  return tuple(shared), tuple(feature)


def _key_type(key: str) -> str | None:
  t = _registry_cache["keys"].get(key)
  return t[1] if t is not None else None


def _normalize(key: str, value: Any) -> Any:
  """Return value converted to key's declared type, or INVALID.

  Accepts the JSON types a backup may hold and the string forms raw param files
  use. Rejects None, NaN/Infinity, unparsable strings and (for known keys)
  containers, so a bad value is skipped instead of being turned into something
  else. Downstream fork keys keep their JSON type, including JSON objects/lists.
  """
  if value is None:
    return INVALID
  kind0 = _key_type(key)
  if kind0 is not None and kind0 != "json" and isinstance(value, (dict, list, tuple, set)):
    return INVALID
  if isinstance(value, bytes):
    try:
      value = value.decode("utf-8")
    except UnicodeDecodeError:
      return INVALID
  kind = _key_type(key)
  if kind in (None, "json"):
    # Downstream fork key: keep its JSON type as-is.
    if isinstance(value, bool):
      return value
    if isinstance(value, int):
      return value
    if isinstance(value, float):
      return value if math.isfinite(value) else INVALID
    if isinstance(value, str):
      return value
    if isinstance(value, (dict, list)) and kind == "json":
      return value
    if kind == "json" and isinstance(value, str):
      return value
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
    if kind in ("str", "bytes"):
      # BYTES params are kept only when they are valid UTF-8 text.
      return value if isinstance(value, str) else INVALID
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
  if _key_type(key) == "bytes" and isinstance(value, str):
    value = value.encode("utf-8")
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
    if not os.path.lexists(path):
      return None
    # Never follow symlinks: a backup path must be a regular file itself.
    if not stat.S_ISREG(os.lstat(path).st_mode):
      _warn(f"ignoring backup {path}: not a regular file")
      return None
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, "rb") as f:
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
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o644)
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
    lock_fd = os.open(path + ".lock", os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o644)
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
        hw_keys, feature_keys = _classify(params)
        live = _snapshot(params, hw_keys)
        wrote |= _merge_write(hardware_backup_path(), live, set(hw_keys), {"version": BACKUP_VERSION})
      if _valid_fork_id(FORK_ID) is not None:
        _, feature_keys = _classify(params)
        live = _snapshot(params, feature_keys)
        wrote |= _merge_write(backup_path(), live, set(feature_keys),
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

    hw_keys, feature_keys = _classify(params)
    plan = [(k, hw_docs) for k in hw_keys] + [(k, fork_docs) for k in feature_keys]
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
  """Reset-to-Defaults: reset the discovered fork feature keys, keep shared hardware keys.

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
    hw_keys, feature_keys = _classify(params)
    shared = set(hw_keys)
    feature = set(feature_keys)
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
