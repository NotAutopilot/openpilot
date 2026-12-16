"""Whether a Pre-AP car may command steering and accel."""

PREAP_FINGERPRINT = "TESLA_MODEL_S_PREAP"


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
