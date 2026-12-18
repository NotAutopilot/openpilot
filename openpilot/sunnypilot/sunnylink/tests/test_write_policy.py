from openpilot.sunnypilot.sunnylink.write_policy import (
  DEVICE_OWNED_IDENTITY_KEYS,
  evaluate_ordered_writes,
  evaluate_param_write,
)


PREAP = {"tesla_preap": True, "tesla_preap_independent_brake": True}
PREAP_COUPLED = {"tesla_preap": True, "tesla_preap_independent_brake": False}
MODERN = {"tesla_preap": False}


def test_next_drive_brake_mode():
  assert evaluate_param_write("MadsSteeringMode", 1, PREAP).allow
  assert not evaluate_param_write("MadsSteeringMode", 1, PREAP_COUPLED).allow
  assert not evaluate_param_write("MadsSteeringMode", 9, PREAP).allow


def test_rejects_hardware_and_hidden_preap_keys():
  for key in ("NAPPedalEnabled", "NAPRadarOffset", "NAPForcePreAP", "NAPEnabled", "NAPTrainingVersion", "NAPPedalCalibFactor",
              "NAPAdaptiveAccel", "NAPBrakeFactor", "NAPScriptRunning", "NAPEpasRiskAccepted"):
    assert not evaluate_param_write(key, 1, PREAP).allow
  for key in ("TeslaCoopSteering", "TeslaMadsScreenButton", "Mads", "MadsMainCruiseAllowed", "MadsUnifiedEngagementMode"):
    assert not evaluate_param_write(key, True, PREAP).allow


def test_modern_tesla_unchanged_for_coop_and_mads():
  assert evaluate_param_write("TeslaCoopSteering", True, MODERN).allow
  assert evaluate_param_write("Mads", True, MODERN, mads_required=False).allow
  assert not evaluate_param_write("Mads", False, MODERN, mads_required=True).allow


def test_modern_steering_mode_allowed():
  assert evaluate_param_write("MadsSteeringMode", 1, MODERN).allow


def test_preap_steering_requires_local_consent():
  for caps in (PREAP, PREAP_COUPLED, MODERN, None):
    for value in (True, False):
      decision = evaluate_param_write("TeslaPreapCooperativeSteering", value, caps)
      assert not decision.allow
      assert decision.reason == "local_only"
    for key in ("TeslaPreapHandsOnPause", "TeslaPreapHandsOnLevel", "TeslaPreapHandsOnMigrated"):
      decision = evaluate_param_write(key, 1, caps)
      assert not decision.allow
      assert decision.reason == "retired_key"


def test_hardware_rejected_on_modern_and_preap():
  for caps in (PREAP, MODERN):
    assert not evaluate_param_write("NAPRadarOffset", 0.1, caps).allow
    assert not evaluate_param_write("NAPPedalEnabled", True, caps).allow


def test_stale_follow_distance_does_not_block_supported_writes():
  results = evaluate_ordered_writes(
    [("NAPFollowDistance", 4), ("MadsSteeringMode", 1), ("LongitudinalPersonality", 2)],
    PREAP,
  )
  assert not results[0][2].allow
  assert results[0][2].reason == "retired_key"
  assert results[1][2].allow
  assert results[2][2].allow


def test_coupled_cap_rejects_brake_in_batch():
  results = evaluate_ordered_writes(
    [("MadsSteeringMode", 1), ("LongitudinalPersonality", 2)],
    PREAP_COUPLED,
  )
  assert not results[0][2].allow
  assert results[0][2].reason == "brake_mode_not_independent"
  assert results[1][2].allow


def test_device_owned_identity_keys_are_rejected():
  for key in DEVICE_OWNED_IDENTITY_KEYS:
    decision = evaluate_param_write(key, b"spoof", PREAP)
    assert not decision.allow, key
    assert decision.reason == "device_owned_identity"


def test_read_only_status_keys_are_local_only():
  for key in ("tesla_preap_active_mode", "tesla_preap_longitudinal_path",
              "tesla_preap_pedal_health", "tesla_preap_radar_health"):
    assert not evaluate_param_write(key, "ok", PREAP).allow


def test_retired_keys_are_refused():
  for key in ("NAPFollowDistance", "NAPLateralEngagementMode", "NAPLateralEngagementModeMigrated"):
    for caps in (PREAP, PREAP_COUPLED, MODERN, None):
      decision = evaluate_param_write(key, 1, caps)
      assert not decision.allow
      assert decision.reason == "retired_key"
