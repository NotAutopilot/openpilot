# Fork-safe settings backup & restore

NAP-based forks all share one live settings folder (`/data/params`). When the
device switches to a fork that does not declare a key, or is reinstalled, those
values can be wiped, and pedal calibration, radar setup and driving preferences
are lost.

This module keeps a mirror of the settings in a per-fork folder on the user-data
partition, which survives fork switches and reinstalls:

```
/data/media/0/<FORK_ID>/settings_backup.json
```

`FORK_ID` is set at the top of `backup.py` (upstream NAP uses `"nap"`).

## What is backed up

| List | Meaning |
| --- | --- |
| `SHARED_HARDWARE_NAP_KEYS` | Car hardware setup shared by every NAP-based fork: Comma Pedal enable/bus/profile/calibration, radar enable/nosecone/offset, iBooster enable, brake factor, Force Pre-AP. Always kept on the standard `NAP*` names. |
| `FORK_FEATURE_KEYS` | This fork's own feature, driving and UI settings (upstream NAP: `NAPAdaptiveAccel`, `NAPFollowDistance`). |

`NAPScriptRunning` is runtime-only (`CLEAR_ON_MANAGER_START`) and is never backed up.

## When it runs

- **Boot (`manager_init`)**: after `clear_all(CLEAR_ON_MANAGER_START)` and before
  unset params get their defaults, `restore_settings_backup()` writes back any
  backed-up key that is *missing* from `/data/params`. Keys that still have a
  live value are never overwritten. After defaults are filled,
  `save_settings_backup()` refreshes the mirror (and creates it on first boot).
- **Settings UI (comma 3X and comma four)**: every NAP setting change mirrors
  the settings again.
- **Onroad -> offroad**: manager mirrors again, which also catches values
  written by scripts such as pedal calibration.
- **Reset to Defaults (comma 3X)**: resets only `FORK_FEATURE_KEYS`;
  `SHARED_HARDWARE_NAP_KEYS` are kept, and the backup is rewritten so the reset
  sticks on the next boot.

Writes are atomic (temp file + `fsync` + rename) and skipped when nothing
changed. A fork only ever writes inside its own `/data/media/0/<FORK_ID>/` folder.

## Convention for downstream fork authors

1. **Keep shared car hardware on the standard `NAP*` keys.** Pedal, radar,
   EPAS, iBooster, Pre-AP, VIN, nosecone and HUD setup stay on the same `NAP*`
   names in every fork, so hardware setup carries across fork switches. List any
   new shared hardware key in `SHARED_HARDWARE_NAP_KEYS`.
2. **Namespace fork-specific feature keys.** Give your fork's own feature,
   driving and UI settings their own prefix (for example `MYFORK*`) instead of
   reusing or repurposing `NAP*` feature keys, and list them in
   `FORK_FEATURE_KEYS`.
3. **Mirror to your own folder via `FORK_ID`.** Set `FORK_ID` to your fork's
   short name so your backup lives in `/data/media/0/<fork>/settings_backup.json`
   and never touches another fork's folder.

## Tests

```bash
pytest -o addopts="" --noconftest selfdrive/nap/settings_backup/tests
```
