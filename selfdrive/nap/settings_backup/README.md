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
| `/data/media/0/car_hardware_backup.json` | One file for **all** forks on the device | Shared car-hardware keys (`SHARED_HARDWARE_NAP_KEYS`) |
| `/data/media/0/<FORK_ID>/settings_backup.json` | One folder per fork | That fork's feature settings (`FORK_FEATURE_KEYS`) |

`FORK_ID` is set at the top of `backup.py` (upstream NAP uses `"nap"`).
Each file keeps a `.bak` copy of its previous good version.

- `SHARED_HARDWARE_NAP_KEYS` (14): Comma Pedal enable/bus/profile/calibration,
  radar enable/behind nosecone/lateral offset, iBooster enable, brake factor,
  Force Pre-AP.
- `FORK_FEATURE_KEYS` (2): `NAPAdaptiveAccel`, `NAPFollowDistance`.
- `NAPScriptRunning` is runtime-only and is never backed up.

Both files use the same JSON shape:

```json
{"version": 1, "params": {"NAPPedalCanBus": 2}}
```

## Rules that keep forks compatible

- **Read-merge-write.** Saving the shared hardware file reads it first, updates
  only the hardware keys this fork knows and that are set live, and writes
  everything else back unchanged. Extra hardware keys written by a newer or
  downstream fork (for example EPAS, radar VIN or HUD keys) and extra top-level
  fields are never stripped. The per-fork feature file is merged the same way.
- **A key that is unset live never deletes its backup.**
- **Live `/data/params` always wins.** Restore only fills keys that are missing.
  The next save then copies the live values into the backups.
- If the shared hardware file is missing or corrupt, restore falls back to its
  `.bak`, then to hardware keys in this fork's `settings_backup.json` (the
  earlier single-file layout), then to that file's `.bak`. Feature keys fall
  back from the fork file to its `.bak`. Each key is resolved on its own, so one
  bad value never blocks the others.
- Corrupt, truncated, oversized or wrongly shaped files, bad value types,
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
- **Reset to Defaults (comma 3X)**: resets only `FORK_FEATURE_KEYS`.
  `SHARED_HARDWARE_NAP_KEYS` and `car_hardware_backup.json` are left untouched,
  and the per-fork feature backup is rewritten so the reset sticks after reboot.

## Convention for downstream fork authors

1. **Keep shared car hardware on the standard `NAP*` keys.** Pedal, radar,
   EPAS, iBooster, Pre-AP, VIN, nosecone and HUD setup stay on the same `NAP*`
   names in every fork. List any new shared hardware key in
   `EXTRA_SHARED_HARDWARE_KEYS` so your fork restores it too.
2. **Namespace fork-specific feature keys.** Give your fork's own feature,
   driving and UI settings their own prefix (for example `MYFORK*`) instead of
   reusing or repurposing `NAP*` feature keys, and list them in
   `FORK_FEATURE_KEYS`.
3. **Mirror features to your own folder via `FORK_ID`.** Set `FORK_ID` to your
   fork's short name so your feature backup lives in
   `/data/media/0/<fork>/settings_backup.json`. Never write another fork's
   folder, and never remove keys you do not know from
   `car_hardware_backup.json`.

## Tests

```bash
pytest -o addopts="" --noconftest selfdrive/nap/settings_backup/tests
```
