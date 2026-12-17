"""Shared NAP settings content.

Constants and user-facing text used by the NAP settings panels. Both UI trees
import from here so the safety-critical instruction strings (EPAS flash,
calibration, restore) have a single source.
"""
from opendbc.car.tesla.preap.nap_params import NAPParamKeys
from opendbc.car.tesla.preap.sp.platform import is_preap_ui_platform


HANDS_ON_PAUSE = "TeslaPreapHandsOnPause"
COOPERATIVE_STEERING = "TeslaPreapCooperativeSteering"


DEFAULTS = {
  NAPParamKeys.ADAPTIVE_ACCEL: True,
  NAPParamKeys.PEDAL_ENABLED: False,
  NAPParamKeys.PEDAL_CAN_BUS: 2,
  NAPParamKeys.PEDAL_CALIB_DONE: False,
  NAPParamKeys.RADAR_ENABLED: False,
  NAPParamKeys.RADAR_HUD: False,
  NAPParamKeys.RADAR_IGNORE_HW_FAIL: False,
  NAPParamKeys.RADAR_OFFSET: 0.0,
  NAPParamKeys.RADAR_DONOR_VIN: "",
  NAPParamKeys.RADAR_EPAS_TYPE: 0,
  NAPParamKeys.RADAR_POSITION: 0,
  NAPParamKeys.IBOOSTER_ENABLED: False,
  NAPParamKeys.BRAKE_FACTOR: 1.0,
  NAPParamKeys.FORCE_PRE_AP: False,
  NAPParamKeys.ENABLED: False,
  HANDS_ON_PAUSE: False,
  COOPERATIVE_STEERING: False,
  "TeslaPreapHandsOnLevel": 2,
}

# Preset values for float/int params exposed as multiple-button selectors.
BRAKE_FACTOR_PRESETS = [0.5, 1.0, 1.5, 2.0]
PEDAL_CAN_BUS_VALUES = [0, 2]
HANDS_ON_LEVELS = [2, 3]

# Radar lateral offset bounds (meters). Added to radar yRel in
# radar_interface.py. Negative = shift toward left; positive = toward right.
# ~0.27 is typical for the 3D-printed factory-location mount.
RADAR_OFFSET_MIN = -2.0
RADAR_OFFSET_MAX = 2.0


CALIBRATE_PEDAL_INSTRUCTIONS = """\
Keep the car ON for calibration.

1. Stop the vehicle and disengage assistance.
2. Select Neutral and hold the brake.
3. Release the accelerator.
4. Check that the pedal connector is seated.
5. Select the pedal's CAN bus below.

Start pauses driving assistance. Cancel stops calibration.
Settings are saved only after calibration succeeds.

When finished, turn the car off to Exit,
or choose Restart device. No automatic restart."""



CALIBRATE_RADAR_INSTRUCTIONS = """\
NAP Radar Calibrator

This script displays filtered radar points to help align the Bosch radar.

PRECONDITIONS:
  1. Vehicle must be safely parked
  2. Radar must be properly mounted and connected
  3. Place a calibration target 3-10m ahead, centered on the vehicle axis

The calibration display will show:
  - Radar points within 2.5-14.5m ahead
  - Lateral offset from center
  - Adjust radar aim until target shows ~0.0m lateral

Press START when ready to begin."""


TEST_RADAR_INSTRUCTIONS = """\
NAP Radar Test

This script displays live radar data for testing and verification.

The test will show:
  - All detected radar points
  - Distance and relative velocity
  - Track status and confidence

This is useful for:
  - Verifying radar installation
  - Checking radar alignment
  - Debugging radar issues

Press START to begin the radar test."""


FLASH_EPAS_INSTRUCTIONS = """\
EPAS Firmware Flash

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on.)

WARNING: This will modify your steering system firmware!

POWER REQUIREMENTS:
  - 12V battery must be healthy and at a normal charge
  - Do NOT start the flash if the car has been sitting cold
    with marginal voltage
  - Power loss DURING the flash will brick the EPAS module

RISKS:
  - Incorrect firmware can disable power steering
  - Interrupted flash can brick the EPAS module
  - This modification may void warranties

Only proceed if you:
  - Fully understand the implications
  - Have backup EPAS firmware available
  - Are comfortable with the risks involved

Press START only if you accept these risks."""


BACKUP_EPAS_INSTRUCTIONS = """\
EPAS Firmware Backup

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on. If the car
   is not on, the script will time out.)

This action only reads the stock EPAS firmware and saves it.
No flashing or firmware modifications are performed.

Run this before any Flash operation so you have a local backup.

PRECONDITIONS:
  - Stable 12V power
  - Do not power-cycle during extraction

Press START to extract the EPAS firmware backup."""


RESTORE_EPAS_INSTRUCTIONS = """\
EPAS Firmware Restore

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on.)

WARNING: This will reflash your steering system firmware!

POWER REQUIREMENTS:
  - 12V battery must be healthy and at a normal charge
  - Do NOT start the restore if the car has been sitting cold
    with marginal voltage
  - Power loss DURING the restore will brick the EPAS module

This operation:
  - Uses the extracted stock EPAS firmware image
  - May take several minutes to complete
  - Should NOT be interrupted once started

RISKS:
  - Interrupted flash can brick the EPAS module
  - Incorrect image can disable power steering

Only proceed if you:
  - Need to return to stock EPAS firmware
  - Understand and accept the risks

Press START only if you accept these risks."""


ACKNOWLEDGMENTS_INTRO = "Special thanks to the following members. This project wouldn't be possible without you:"

ACKNOWLEDGMENTS_NAMES = [
  "Boggyver and the Tinkla Project",
  "Lukas Loetkolben",
  "Johnmr1",
  "SeriouslySerious",
  "Pod042",
  "1FrostlySlime",
]


def acknowledgments_html() -> str:
  """Render the acknowledgments block as HTML for HtmlRenderer."""
  names_html = "<br>".join(f"<b>{n}</b>" for n in ACKNOWLEDGMENTS_NAMES)
  return f"<p>{ACKNOWLEDGMENTS_INTRO}</p><p>{names_html}</p>"


def acknowledgments_text() -> str:
  """Render the acknowledgments block as plain text."""
  bullets = "\n".join(f"  {n}" for n in ACKNOWLEDGMENTS_NAMES)
  return f"{ACKNOWLEDGMENTS_INTRO}\n\n{bullets}"


def find_preset_index(presets: list, value, default: int = 0) -> int:
  """Find the closest matching preset index for a given value."""
  try:
    return presets.index(value)
  except ValueError:
    return min(range(len(presets)), key=lambda i: abs(presets[i] - value))


def development_settings_available() -> bool:
  from openpilot.selfdrive.ui.ui_state import ui_state
  if ui_state.CP_SP is None or not ui_state.CP_SP.madsHandsOnPauseAvailable:
    return False
  bundle = ui_state.params.get("CarPlatformBundle")
  return is_preap_ui_platform(bundle.get("platform", "") if isinstance(bundle, dict) else "", ui_state.CP)


def development_settings_enabled() -> bool:
  from openpilot.selfdrive.ui.ui_state import ui_state
  return ui_state.is_offroad() and development_settings_available()


def clear_conflicting_steering_modes() -> None:
  """After the warning, match the boot fallback without choosing a mode for the driver."""
  from openpilot.selfdrive.ui.ui_state import ui_state
  params = ui_state.params
  if params.get_bool(HANDS_ON_PAUSE) and params.get_bool(COOPERATIVE_STEERING):
    params.put_bool(COOPERATIVE_STEERING, False, block=True)
    params.put_bool(HANDS_ON_PAUSE, False, block=True)


def set_steering_mode(key: str, checked: bool) -> bool:
  from openpilot.selfdrive.ui.ui_state import ui_state
  params = ui_state.params
  other = HANDS_ON_PAUSE if key == COOPERATIVE_STEERING else COOPERATIVE_STEERING
  if development_settings_enabled() and not (checked and params.get_bool(other)):
    # Finish the off write before another tap can enable the other mode.
    params.put_bool(key, checked, block=True)
  return params.get_bool(key)


def pedal_calibration_entry_block_reason() -> str | None:
  """Pedal-only exception: parked offroad, or ignition-on stationary/disengaged."""
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.sunnypilot.selfdrive.car.tesla.preap.tools.safety import pedal_calibration_entry_reason
  sm = ui_state.sm
  car_fresh = bool(sm.alive.get("carState") and sm.valid.get("carState") and sm.seen.get("carState"))
  v_ego = float(sm["carState"].vEgo) if car_fresh else 1e9
  return pedal_calibration_entry_reason(
    offroad=ui_state.is_offroad(),
    engaged=bool(ui_state.engaged),
    car_state_fresh=car_fresh,
    v_ego=v_ego,
  )


def pedal_calibration_entry_enabled() -> bool:
  """True when Calibrate Pedal may open the in-process wizard.

  Engaged or moving stay blocked. Waiting for vehicle state still opens
  the wizard so Start can show the reason instead of hiding the entry.
  """
  reason = pedal_calibration_entry_block_reason()
  if reason is None:
    return True
  return "waiting" in reason

