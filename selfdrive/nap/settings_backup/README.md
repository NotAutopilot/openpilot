# Fork-safe settings backup & restore

NAP-based forks all share one live settings folder (`/data/params`). Switching
to a fork that does not declare a key (or to stock openpilot), or reinstalling,
can wipe those values, and pedal calibration, radar setup and driving
preferences are lost.

This module keeps backups on the user-data partition, which survives fork
switches and reinstalls.

## Two-file layout

| File | Scope | Contents |
| --- | --- | --- |
| `/data/media/0/car_hardware_backup.json` | One file for **all** forks on the device | Shared car-hardware keys |
| `/data/media/0/<FORK_ID>/settings_backup.json` | One folder per fork | That fork's feature settings |

Each file keeps a `.bak` copy of its previous good version. Both files use the
same JSON shape:

```json
{"version": 1, "params": {"NAPPedalCanBus": 2}}
```

## Which keys are backed up (prefix auto-detection)

Keys are discovered automatically from the declared params, so no key lists
need to be maintained. The declared keys and their types come from the runtime
`Params` (`all_keys()`, `get_type()`). The persistence flags are not exposed
by the Python `Params` API in this version, so they are read from
`common/params_keys.h`, the same table the binary is built from. If the runtime
metadata is unavailable, the header alone is used.

1. **Transient keys are skipped.** Any declared key without the `PERSISTENT`
   flag (for example `NAPScriptRunning`, which is `CLEAR_ON_MANAGER_START`) is
   never backed up or restored.
2. **Shared hardware keys** go to `car_hardware_backup.json`. These are
   persistent keys that start with one of `SHARED_HARDWARE_PREFIXES`, or are in
   `LEGACY_SHARED_HARDWARE_KEYS` or `EXTRA_SHARED_HARDWARE_KEYS`:
   - `NAPPedal*`: Comma Pedal enable, bus, profile and calibration
   - `NAPRadar*`: radar enable, nosecone mounting, offset, donor VIN
   - `NAPiBooster*`: iBooster
   - `NAPCamera*`: future side-left, side-right and rear cameras, whether as
     separate keys (`NAPCameraSideLeftCalib`, `NAPCameraRearEnable`) or one
     `NAPCameraConfig` JSON
   - `NAPEPAS*`, `NAPHUD*`
   - `NAPHW*`: catch-all prefix for any future shared hardware
   - legacy names without a hardware prefix: `NAPBrakeFactor`, `NAPForcePreAP`
3. **Fork feature keys** go to `/data/media/0/<FORK_ID>/settings_backup.json`.
   These are persistent keys that start with `FORK_KEY_PREFIX` (or are in
   `EXTRA_FORK_FEATURE_KEYS`), are not shared hardware keys, and are not in
   `EXCLUDED_KEYS`.
4. **Hardware wins over the fork prefix.** In upstream NAP,
   `FORK_KEY_PREFIX = "NAP"`, so `NAPPedal*` and `NAPCamera*` also start with
   the fork prefix, but they are matched as hardware first and never land in the
   feature file.

On upstream `nap-release` this resolves to 14 shared hardware keys and 2 NAP
feature keys (`NAPAdaptiveAccel`, `NAPFollowDistance`).

## Rules that keep forks compatible

- **Read-merge-write.** Saving the shared hardware file reads it first, updates
  only the hardware keys this fork knows and that are set live, and writes
  everything else back unchanged. Keys written by a newer or downstream fork,
  and extra top-level fields, are never stripped. The per-fork feature file is
  merged the same way.
- **A key that is unset live never deletes its backup.**
- **Live `/data/params` always wins.** Restore only fills keys that are missing.
  The next save then copies the live values into the backups.
- If the shared hardware file is missing or corrupt, restore falls back to its
  `.bak`, then to hardware keys in this fork's `settings_backup.json` (the
  earlier single-file layout), then to that file's `.bak`. Feature keys fall
  back from the fork file to its `.bak`. Each key is resolved on its own and
  checked against its declared type, so one bad value never blocks the others.
- Corrupt, truncated, oversized or non-regular files, bad value types,
  `NaN`/`Infinity`, and filesystem errors (read-only, permission denied, disk
  full) are logged and skipped. They never stop boot or the Settings UI.
- Writes are atomic: a unique temp file (pid + thread), `fsync`, `os.replace`,
  then `fsync` of the folder. A cross-process lock serializes read-merge-write.
  A file is only rewritten when its content changes.

## When it runs

- **Boot (`manager_init`)**: after `clear_all(CLEAR_ON_MANAGER_START)` and before
  defaults are filled, `restore_settings_backup()` restores missing keys. After
  defaults are filled, `save_settings_backup()` updates both backups.
- **Settings UI (comma 3X and comma four)**: every NAP setting change saves the
  backups again. On comma four the save runs on the next UI frame, because its
  widgets call their callbacks before writing the param.
- **Driving -> parked**: manager saves again, which also catches values written
  by scripts such as pedal calibration.
- **Reset to Defaults (comma 3X)**: resets only the discovered fork feature
  keys. Shared hardware keys and `car_hardware_backup.json` are left untouched,
  and the per-fork feature backup is rewritten so the reset sticks after reboot.

## Setup for downstream forks: 2 lines

At the top of `selfdrive/nap/settings_backup/backup.py`, change:

```python
FORK_ID = "ev"          # feature backup folder: /data/media/0/ev/
FORK_KEY_PREFIX = "EV"  # your fork's own persistent feature keys
```

Then follow the convention:

1. **Keep shared car hardware on the standard `NAP*` keys**, using one of the
   hardware prefixes above (use `NAPHW*` for new hardware that fits no other
   prefix). Hardware keys outside those prefixes can be listed in
   `EXTRA_SHARED_HARDWARE_KEYS`.
2. **Namespace fork-specific feature keys** with your own prefix (for example
   `EV*`) instead of reusing or repurposing `NAP*` feature keys. Feature keys
   outside your prefix can be listed in `EXTRA_FORK_FEATURE_KEYS`, and feature
   keys that should not be backed up can be listed in `EXCLUDED_KEYS`.
3. **Mirror features to your own folder via `FORK_ID`.** Never write another
   fork's folder, and never remove keys you do not know from
   `car_hardware_backup.json`.

## Tests

```bash
pytest -o addopts="" --noconftest selfdrive/nap/settings_backup/tests
```
