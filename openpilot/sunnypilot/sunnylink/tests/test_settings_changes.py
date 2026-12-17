"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Per-bug regression tests for the Raylib-vs-schema parity audit. Each test
isolates one of the gating bugs that the design-overhaul branch fixes so a
future regression is loud and obvious. These tests are intentionally narrow
and additive — they do not replace the broader test_settings_schema.py.
"""
from __future__ import annotations

import importlib
import json
import os
from pathlib import Path
from typing import Any

from openpilot.common.parameterized import parameterized

from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import (
  DEFINITION_PATH,
  TORQUE_VERSIONS_PATH,
  _build_torque_options,
  _load_torque_versions,
  generate_schema,
)
from openpilot.common.test import OpenpilotTestCase


SCHEMA_VALIDATOR_PATH = os.path.join(os.path.dirname(DEFINITION_PATH), "settings_ui.schema.json")


def _walk_items(schema: dict[str, Any]):
  """Yield every item dict from the schema."""
  def _yield(item: dict[str, Any]):
    yield item
    for sub in item.get("sub_items", []):
      yield from _yield(sub)

  for panel in schema.get("panels", []):
    for section in panel.get("sections", []):
      for item in section.get("items", []):
        yield from _yield(item)
      for sp in section.get("sub_panels", []):
        for item in sp.get("items", []):
          yield from _yield(item)
    for item in panel.get("items", []):
      yield from _yield(item)
    for sp in panel.get("sub_panels", []):
      for item in sp.get("items", []):
        yield from _yield(item)
  for brand in schema.get("vehicle_settings", {}).values():
    items = brand.get("items", []) if isinstance(brand, dict) else brand
    for item in items:
      yield from _yield(item)


def _find_item(schema: dict[str, Any], key: str) -> dict[str, Any] | None:
  for item in _walk_items(schema):
    if item.get("key") == key:
      return item
  return None


def _find_section(schema: dict[str, Any], panel_id: str, section_id: str) -> dict[str, Any] | None:
  for panel in schema.get("panels", []):
    if panel.get("id") != panel_id:
      continue
    for section in panel.get("sections", []):
      if section.get("id") == section_id:
        return section
  return None


def _flatten_rule_types(rules: list[dict[str, Any]] | None) -> set[str]:
  out: set[str] = set()

  def _walk(rule: dict[str, Any]) -> None:
    out.add(rule.get("type", ""))
    if rule.get("type") == "not" and "condition" in rule:
      _walk(rule["condition"])
    elif rule.get("type") in ("any", "all"):
      for c in rule.get("conditions", []):
        _walk(c)

  for rule in rules or []:
    _walk(rule)
  return out


def _references_capability_field(rules: list[dict[str, Any]] | None, field: str) -> bool:
  found = False

  def _walk(rule: dict[str, Any]) -> None:
    nonlocal found
    if rule.get("type") == "capability" and rule.get("field") == field:
      found = True
    elif rule.get("type") == "not" and "condition" in rule:
      _walk(rule["condition"])
    elif rule.get("type") in ("any", "all"):
      for c in rule.get("conditions", []):
        _walk(c)

  for rule in rules or []:
    _walk(rule)
  return found


def schema():
  return generate_schema()


class TestMadsBrandGates(OpenpilotTestCase):
  def test_mads_main_cruise_has_brand_gate(self, schema):
    """MadsMainCruiseAllowed must gate on brand and tesla_has_vehicle_bus."""
    item = _find_item(schema, "MadsMainCruiseAllowed")
    assert item is not None
    assert _references_capability_field(item.get("enablement"), "brand")
    assert _references_capability_field(item.get("enablement"), "tesla_has_vehicle_bus")

  def test_mads_unified_engagement_has_brand_gate(self, schema):
    """MadsUnifiedEngagementMode must mirror MadsMainCruiseAllowed brand-gate."""
    item = _find_item(schema, "MadsUnifiedEngagementMode")
    assert item is not None
    assert _references_capability_field(item.get("enablement"), "brand")
    assert _references_capability_field(item.get("enablement"), "tesla_has_vehicle_bus")


class TestTestManeuversSection(OpenpilotTestCase):
  def test_lateral_maneuver_mode_in_test_maneuvers(self, schema):
    section = _find_section(schema, "developer", "test_maneuvers")
    assert section is not None, "developer.test_maneuvers section missing"
    keys = {item["key"] for item in section.get("items", [])}
    assert "LateralManeuverMode" in keys
    assert "LongitudinalManeuverMode" in keys

  def test_test_maneuvers_section_requires_attestation(self, schema):
    section = _find_section(schema, "developer", "test_maneuvers")
    assert section is not None
    assert section.get("attestation_required") is True

  def test_test_maneuvers_section_visibility_gate(self, schema):
    section = _find_section(schema, "developer", "test_maneuvers")
    assert section is not None
    visibility = section.get("visibility")
    assert visibility, "test_maneuvers must have visibility gate"
    vis_refs = json.dumps(visibility)
    assert "is_development" in vis_refs
    assert "is_sp_release" in vis_refs
    enablement = section.get("enablement") or []
    enable_refs = json.dumps(enablement)
    assert "ShowAdvancedControls" in enable_refs, \
      "test_maneuvers must gate ShowAdvancedControls via enablement"


class TestValidator(OpenpilotTestCase):
  def test_validator_accepts_real_json(self):
    """settings_ui.json validates against settings_ui.schema.json."""
    try:
      jsonschema = importlib.import_module("jsonschema")
    except ImportError:
      self.skipTest("jsonschema not installed")
    with open(DEFINITION_PATH) as f:
      data = json.load(f)
    with open(SCHEMA_VALIDATOR_PATH) as f:
      validator = json.load(f)
    jsonschema.validate(instance=data, schema=validator)


class TestTorqueOptionGeneration(OpenpilotTestCase):
  def test_torque_versions_match_generated_options(self, schema):
    versions = _load_torque_versions()
    assert versions, "latcontrol_torque_versions.json must have at least one version"
    expected = _build_torque_options(versions)
    item = _find_item(schema, "TorqueControlTune")
    assert item is not None, "TorqueControlTune item must be present"
    assert item.get("options") == expected

  def test_torque_versions_path_resolves(self):
    assert os.path.exists(TORQUE_VERSIONS_PATH), (
      f"latcontrol_torque_versions.json not found at {TORQUE_VERSIONS_PATH}"
    )


class TestReleaseBranchGates(OpenpilotTestCase):
  @parameterized.expand([
    "EnableGithubRunner",
    "QuickBootToggle",
  ], names=["key"])
  def test_sp_dev_items_gate_on_is_sp_release(self, schema, key):
    """sunnypilot dev items must hide on sunnypilot release branches (is_sp_release gate)."""
    item = _find_item(schema, key)
    assert item is not None, f"{key} not found in schema"
    rules = (item.get("visibility") or []) + (item.get("enablement") or [])
    assert _references_capability_field(rules, "is_sp_release"), f"{key} missing is_sp_release gate"


class TestSpuriousOffroadGatesDropped(OpenpilotTestCase):
  def test_disengage_on_accelerator_has_no_offroad_only(self, schema):
    item = _find_item(schema, "DisengageOnAccelerator")
    assert item is not None
    assert "offroad_only" not in _flatten_rule_types(item.get("enablement"))


class TestNotEngagedReplacement(OpenpilotTestCase):
  @parameterized.expand([
    "AlphaLongitudinalEnabled",
    "ToyotaEnforceStockLongitudinal",
    "ToyotaStopAndGoHack",
    "ToyotaEnhancedBsm",
    "ToyotaTSS2Smooth",
  ], names=["key"])
  def test_offroad_only_replaced_with_not_engaged(self, schema, key):
    """These items should use not_engaged, not offroad_only."""
    item = _find_item(schema, key)
    assert item is not None, f"{key} not found"
    rule_types = _flatten_rule_types(item.get("enablement"))
    assert "offroad_only" not in rule_types, f"{key} still uses offroad_only"
    assert "not_engaged" in rule_types, f"{key} missing not_engaged"


class TestTeslaPreAPSettings(OpenpilotTestCase):
  def test_preap_vehicle_keys_present(self, schema):
    vs = schema["vehicle_settings"]["tesla"]
    keys = {item["key"] for item in vs.get("items", [])}
    assert _find_item(schema, "NAPFollowDistance") is None
    assert _find_item(schema, "LongitudinalPersonality") is not None
    assert "NAPPedalEnabled" in keys
    assert "NAPPedalCanBus" in keys
    assert "NAPRadarEnabled" in keys
    assert "NAPRadarBehindNosecone" in keys
    assert "tesla_preap_longitudinal_path" in keys
    assert "tesla_preap_pedal_health" in keys
    assert "tesla_preap_radar_health" in keys
    assert "tesla_preap_active_mode" not in keys
    assert "MadsSteeringMode" not in keys
    assert "NAPRadarOffset" not in keys
    assert "NAPAdaptiveAccel" not in keys
    assert "NAPForcePreAP" not in keys
    assert "NAPPedalProfile" not in keys
    assert "NAPBrakeFactor" not in keys
    assert "calibrate_pedal" not in keys
    assert "flash_epas" not in keys
    assert "diagnose_radar" not in keys

  def test_preap_hardware_needs_cycle(self, schema):
    for key in ("NAPPedalEnabled", "NAPPedalCanBus", "NAPRadarEnabled", "NAPRadarBehindNosecone"):
      item = _find_item(schema, key)
      assert item is not None, key
      assert item.get("needs_onroad_cycle") is True
      assert "offroad_only" in _flatten_rule_types(item.get("enablement"))
    assert _find_item(schema, "NAPRadarOffset") is None

  def test_hands_on_and_retired_settings_excluded_from_backup_and_restore(self):
    from openpilot.sunnypilot.sunnylink.backups.manager import BackupManagerSP

    manager = BackupManagerSP()
    manager.params.put_bool("TeslaPreapCooperativeSteering", False, block=True)
    manager.params.put_bool("TeslaPreapHandsOnPause", False, block=True)
    manager.params.put("TeslaPreapHandsOnLevel", 2, block=True)
    manager.params.put_bool("TeslaPreapHandsOnMigrated", False, block=True)
    manager.params.put("LongitudinalPersonality", 0, block=True)
    # A device upgraded from the seven-distance picker may still have its file.
    old_distance = Path(manager.params.get_param_path("NAPFollowDistance"))
    old_distance.write_bytes(b"4")
    backup = manager._collect_config_data()
    assert "TeslaPreapCooperativeSteering" not in backup
    assert "TeslaPreapHandsOnPause" not in backup
    assert "TeslaPreapHandsOnLevel" not in backup
    assert "TeslaPreapHandsOnMigrated" not in backup
    assert "NAPFollowDistance" not in backup
    assert "LongitudinalPersonality" in backup

    # Older backups can contain retired or local-only keys in any casing.
    manager._apply_config({
      "teslapreapcooperativesteering": "MQ==",
      "TeslaPreapHandsOnPause": "MQ==",
      "teslapreaphandsonlevel": "Mw==",
      "TeslaPreapHandsOnMigrated": "MQ==",
      "napfollowdistance": "NQ==",
      "LongitudinalPersonality": "Mg==",
    })
    assert manager.params.get("TeslaPreapCooperativeSteering") is False
    assert manager.params.get("TeslaPreapHandsOnPause") is False
    assert manager.params.get("TeslaPreapHandsOnLevel") == 2
    assert manager.params.get("TeslaPreapHandsOnMigrated") is False
    assert old_distance.read_bytes() == b"4"
    assert manager.params.get("LongitudinalPersonality") == 2

  def test_tools_are_not_schema_keys(self, schema):
    from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import collect_all_keys
    keys = collect_all_keys(schema)
    for tool in ("calibrate_pedal", "calibrate_radar", "diagnose_radar", "test_radar",
                 "flash_epas", "extract_epas", "restore_epas", "run_script"):
      assert tool not in keys

  def test_coop_and_mads_screen_hidden_on_preap(self, schema):
    vs = schema["vehicle_settings"]["tesla"]
    coop = next(item for item in vs.get("items", []) if item["key"] == "TeslaCoopSteering")
    vis = str(coop.get("visibility"))
    assert "tesla_preap" in vis
    assert "not" in vis
    screen = next(item for item in vs.get("items", []) if item["key"] == "TeslaMadsScreenButton")
    screen_vis = str(screen.get("visibility"))
    assert "tesla_preap" in screen_vis
    assert "not" in screen_vis

  def test_mads_parent_visible_but_blocked_on_preap(self, schema):
    item = _find_item(schema, "Mads")
    assert item is not None
    vis = item.get("visibility") or []
    assert vis == [] or "not_tesla_preap" not in json.dumps(vis)
    enablement = json.dumps(item.get("enablement") or [])
    assert "tesla_preap" not in enablement
    assert "offroad_only" in _flatten_rule_types(item.get("enablement"))

  def test_mads_steering_mode_only_in_steering(self, schema):
    vs_keys = {item["key"] for item in schema["vehicle_settings"]["tesla"].get("items", [])}
    assert "MadsSteeringMode" not in vs_keys
    item = _find_item(schema, "MadsSteeringMode")
    assert item is not None
    vis = json.dumps(item.get("visibility"))
    assert "tesla_preap_independent_brake" in vis
    assert "tesla_preap" in vis
    assert "not" in vis
    assert '"type": "any"' in vis or "'type': 'any'" in vis or '"any"' in vis
    assert item.get("needs_onroad_cycle") is True
    assert "offroad_only" not in _flatten_rule_types(item.get("enablement"))

  def test_mads_settings_reachable_when_preap(self, schema):
    section = _find_section(schema, "steering", "mads")
    assert section is not None
    sp = next(s for s in section["sub_panels"] if s["id"] == "mads_settings")
    cond = json.dumps(sp.get("trigger_condition"))
    assert "tesla_preap" in cond
    assert "Mads" in cond
    keys = [item["key"] for item in sp["items"]]
    assert "MadsSteeringMode" in keys

  def test_mads_full_platforms_excludes_preap_key(self):
    import yaml
    macros = yaml.safe_load((Path(__file__).resolve().parents[1] / "settings_ui_src" / "_macros.yaml").read_text())["macros"]
    full = json.dumps(macros["mads_full_platforms"])
    limited = json.dumps(macros["mads_limited_platforms"])
    assert "tesla_has_vehicle_bus" in full
    assert "tesla_preap" not in full
    assert "tesla_has_vehicle_bus" in limited
    assert "tesla_preap" not in limited



  def test_preap_readonly_status_info_widgets(self, schema):
    vs = schema["vehicle_settings"]["tesla"]
    items = {item["key"]: item for item in vs.get("items", [])}
    for key in ("tesla_preap_longitudinal_path",
                "tesla_preap_pedal_health", "tesla_preap_radar_health"):
      item = items[key]
      assert item["widget"] == "info"
      assert item.get("blocked") is True
      vis = json.dumps(item.get("visibility"))
      assert "tesla_preap" in vis
