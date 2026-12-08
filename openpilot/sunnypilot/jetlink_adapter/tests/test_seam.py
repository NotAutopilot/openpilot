"""Jetlink's own checks against this fork's adapter and both model runners."""
from pathlib import Path

import pytest

from openpilot.sunnypilot import jetlink_adapter
from jetlink.openpilot.testing import check_adapter, check_fallback, check_seam

ROOT = Path(__file__).resolve().parents[4]
MODELD = (
  ROOT / "openpilot/selfdrive/modeld/modeld.py",
  ROOT / "openpilot/sunnypilot/modeld_v2/modeld.py",
)


@pytest.fixture(autouse=True)
def params_root(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  (tmp_path / "d").mkdir()
  # the adapter reads the file, not libparams, and a trailing NUL is not an int
  (tmp_path / "d" / "JetlinkLink").write_bytes(b"0")


def test_modeld_seams():
  for path in MODELD:
    problems = check_seam(path)
    assert problems == [], problems


def test_fallback_matches_link_off():
  problems = check_fallback(jetlink_adapter._Off(), link_on=jetlink_adapter.link_on)
  assert problems == [], problems


def test_chestnut_cable_yields_the_port(tmp_path, monkeypatch):
  monkeypatch.setattr("openpilot.common.hardware.usb.usb_host_connected", lambda: False)
  (tmp_path / "d" / "JetlinkLink").write_bytes(b"1")
  assert jetlink_adapter.chestnut_cable(True) is False
  (tmp_path / "d" / "JetlinkLink").write_bytes(b"0")
  assert jetlink_adapter.chestnut_cable(True) is True
  monkeypatch.setattr("openpilot.common.hardware.usb.usb_host_connected", lambda: True)
  assert jetlink_adapter.chestnut_cable(True) is False


def test_adapter_contract():
  problems = check_adapter(jetlink_adapter)
  assert problems == [], problems
