"""Whether a Pre-AP car may command steering and accel."""

from openpilot.common.params import Params

PREAP_FINGERPRINT = "TESLA_MODEL_S_PREAP"
NAP_TRAINING_VERSION = "1"  # Bump when the safety review needs fresh consent.


def training_enabled(params: Params) -> bool:
  # Read the revision first so a legacy true flag cannot race a new acceptance.
  return params.get("NAPTrainingVersion") == NAP_TRAINING_VERSION and params.get_bool("NAPEnabled")


def accept_training(params: Params) -> None:
  """Persist local consent before activating NAP. Blocking writes need readback."""
  if params.get("NAPTrainingVersion") != NAP_TRAINING_VERSION:
    # An upgrade can leave NAPEnabled set without a matching revision.
    if params.get("NAPEnabled") is not False:
      params.put_bool("NAPEnabled", False, block=True)
      if params.get("NAPEnabled") is not False:
        raise OSError("Could not clear previous NAP enablement")

    params.put("NAPTrainingVersion", NAP_TRAINING_VERSION, block=True)
    if params.get("NAPTrainingVersion") != NAP_TRAINING_VERSION:
      raise OSError("Could not save NAP training acceptance")

  params.put_bool("NAPEnabled", True, block=True)
  if not training_enabled(params):
    params.put_bool("NAPEnabled", False, block=True)
    raise OSError("Could not enable NAP")


def preap_controls_allowed(car_fingerprint: str, nap_enabled: bool) -> bool:
  """Pre-AP stays passive until Enable NAP training is accepted."""
  if car_fingerprint != PREAP_FINGERPRINT:
    return True
  return bool(nap_enabled)


def controls_passive(car_fingerprint: str, nap_enabled: bool, openpilot_enabled: bool,
                     has_controller: bool, dashcam_only: bool) -> bool:
  """Passive when openpilot is off, there is no controller, or Pre-AP training is not accepted."""
  allowed = preap_controls_allowed(car_fingerprint, nap_enabled)
  controller_available = has_controller and openpilot_enabled and allowed and not dashcam_only
  return (not controller_available) or dashcam_only
