import struct
from unittest.mock import Mock

import pytest

from openpilot.sunnypilot.system.controllers import input as hid
from openpilot.sunnypilot.system.controllers.profiles import PROFILES, ZERO2_BUTTONS, default_buttons

ADDRESS = "01:23:45:67:89:AB"


def report(*events, stamp=100):
  return b"".join(hid._EVENT.pack(stamp, 0, *e) for e in (*events, (0, 0, 0)))


@pytest.fixture
def device(monkeypatch):
  monkeypatch.setattr(hid, "time", Mock(monotonic=Mock(return_value=100.1)))
  monkeypatch.setattr(hid, "os", Mock(read=Mock(side_effect=BlockingIOError)))
  monkeypatch.setattr(hid, "_open", Mock(return_value=42))
  monkeypatch.setattr(hid, "_get", lambda fd, nr, size: bytes(size))
  return hid.ControllerInput()


def test_templates():
  assert set(PROFILES) == {"zero2", "xbox", "ps4", "ps5", "generic"}
  zero = default_buttons("zero2")
  assert {zero[f"key:{n}"] for n in (46, 32, 18, 33, 34, 35, 23, 36, 37, 50, 49, 24)} == set(ZERO2_BUTTONS)
  assert zero["key:304"] == "B"
  assert default_buttons("xbox")["key:304"] == "A"
  assert default_buttons("ps4")["key:307"] == "Y"
  assert default_buttons("generic")["key:310"] == "L"


def test_requires_bluetooth_identity_and_controller_keys(monkeypatch):
  info = {2: struct.pack("HHHH", 5, 0, 0, 0), 8: ADDRESS.lower().encode() + b"\0", 0x21: (1 << 304).to_bytes(96, "little")}
  monkeypatch.setattr(hid, "_get", lambda fd, nr, size: info[nr])
  assert hid._matches(1, ADDRESS)
  assert not hid._matches(1, ADDRESS[::-1])
  info[0x21] = (1 << 272).to_bytes(96, "little")  # mouse
  assert not hid._matches(1, ADDRESS)
  info[0x21] = (1 << 34).to_bytes(96, "little")
  assert hid._matches(1, ADDRESS)
  info[2] = struct.pack("HHHH", 3, 0, 0, 0)  # USB
  assert not hid._matches(1, ADDRESS)


def test_exclusive_grab_required(monkeypatch):
  monkeypatch.setattr(hid, "glob", Mock(glob=Mock(return_value=["event0"])))
  monkeypatch.setattr(hid, "os", Mock(open=Mock(return_value=42), O_RDONLY=0, O_NONBLOCK=1, O_NOFOLLOW=2))
  monkeypatch.setattr(hid, "_matches", lambda fd, address: True)
  monkeypatch.setattr(hid, "fcntl", Mock(ioctl=Mock(side_effect=OSError)))
  assert hid._open(ADDRESS) is None
  hid.os.close.assert_called_once_with(42)


def test_invalid_or_changed_identity(device):
  for address, profile in (("", "zero2"), ("00:01", "zero2"), (ADDRESS, "unknown")):
    assert not device.poll(address, profile)
  hid._open.assert_not_called()
  device.poll(ADDRESS, "zero2")
  assert device.connected
  device.poll("", "zero2")
  assert not device.connected
  hid.os.close.assert_called_once_with(42)


def test_neutral_before_first_action(device, monkeypatch):
  monkeypatch.setattr(hid, "_get", lambda fd, nr, size: b"\x01" if nr == 0x18 else bytes(size))
  assert not device.poll(ADDRESS, "zero2")
  hid.os.read.side_effect = [report((1, 34, 1)), BlockingIOError]
  assert not device.poll(ADDRESS, "zero2")
  monkeypatch.setattr(hid, "_get", lambda fd, nr, size: bytes(size))
  hid.os.read.side_effect = [report((1, 34, 0)), BlockingIOError, report((1, 34, 1), (1, 34, 2), (1, 34, 1))]
  assert not device.poll(ADDRESS, "zero2")
  assert device.poll(ADDRESS, "zero2") == [hid.Press("key:34", "A")]


def test_debounce_and_release(device):
  device.poll(ADDRESS, "zero2")
  hid.os.read.side_effect = [report((1, 34, 1), (1, 34, 0), (1, 34, 1)), report((1, 34, 1), stamp=101), report((1, 34, 0), (1, 34, 1), stamp=101)]
  assert device.poll(ADDRESS, "zero2") == [hid.Press("key:34", "A")]
  hid.time.monotonic.return_value = 101.1
  assert not device.poll(ADDRESS, "zero2")
  assert device.poll(ADDRESS, "zero2") == [hid.Press("key:34", "A")]


def test_hat_requires_neutral_and_tracks_edge(device, monkeypatch):
  info = {0x18: bytes(96), 0x23: (1 << 16).to_bytes(8, "little"), 0x50: struct.pack("6i", -1, -1, 1, 0, 0, 0)}
  monkeypatch.setattr(hid, "_get", lambda fd, nr, size: info[nr])
  assert not device.poll(ADDRESS, "ps4")
  info[0x50] = struct.pack("6i", 0, -1, 1, 0, 0, 0)
  hid.os.read.side_effect = [report((3, 16, 0)), BlockingIOError, report((3, 16, -1), (3, 16, -1)), report((3, 16, 1))]
  assert not device.poll(ADDRESS, "ps4")
  assert device.poll(ADDRESS, "ps4") == [hid.Press("axis:16:-1", "LEFT")]
  assert device.poll(ADDRESS, "ps4") == [hid.Press("axis:16:1", "RIGHT")]


def test_learning_overrides_template_and_resets_state(device):
  device.poll(ADDRESS, "generic")
  hid.os.read.side_effect = [report((1, 289, 1)), BlockingIOError, report((1, 289, 1), (1, 304, 1))]
  assert device.poll(ADDRESS, "generic") == [hid.Press("key:289", "")]
  learned = {"key:289": "A"}
  assert not device.poll(ADDRESS, "generic", learned)
  assert device.poll(ADDRESS, "generic", learned) == [hid.Press("key:289", "A"), hid.Press("key:304", "")]


@pytest.mark.parametrize("data", [report((1, 34, 1), (0, 3, 0)), report((1, 34, 1), stamp=99), report((1, 34, 1), stamp=101), b"x", b"", OSError])
def test_dropped_stale_and_failed_reads_close(device, data):
  device.poll(ADDRESS, "zero2")
  hid.os.read.side_effect = [data]
  assert not device.poll(ADDRESS, "zero2")
  assert not device.connected


def test_incomplete_report_expires(device):
  device.poll(ADDRESS, "zero2")
  hid.os.read.side_effect = [hid._EVENT.pack(100, 0, 1, 34, 1)]
  assert not device.poll(ADDRESS, "zero2")
  hid.time.monotonic.return_value = 101.1
  assert not device.poll(ADDRESS, "zero2")
  assert not device.connected


def test_zero2_switch_mode_preserves_learning():
  from openpilot.sunnypilot.system.controllers.profiles import zero2_switch_keys
  keys = zero2_switch_keys({"axis:0:-1": "LEFT", "key:299": "R"})
  assert keys["key:306"] == "Y" and keys["key:312"] == "SELECT"
  assert keys["key:308"] == "L" and keys["key:299"] == "R" and "key:309" not in keys
  assert keys["axis:0:-1"] == "LEFT"


def test_preserves_edge_stamp_across_split_report(device):
  device.poll(ADDRESS, "zero2")
  hid.os.read.side_effect = [hid._EVENT.pack(100, 12345, 1, 34, 1), hid._EVENT.pack(100, 90000, 0, 0, 0)]
  assert not device.poll(ADDRESS, "zero2")
  press, = device.poll(ADDRESS, "zero2")
  assert press.stamp == pytest.approx(100.012345, abs=1e-8)


def test_held_until_release_or_disconnect(device):
  device.poll(ADDRESS, "zero2")
  hid.os.read.side_effect = [report((1, 34, 1)), report((1, 34, 0)), report((1, 34, 1), stamp=100), b""]
  device.poll(ADDRESS, "zero2")
  assert device.held("key:34") and not device.held("key:35")
  device.poll(ADDRESS, "zero2")
  assert not device.held("key:34")
  device.poll(ADDRESS, "zero2")
  assert device.held("key:34")
  device.poll(ADDRESS, "zero2")
  assert not device.held("key:34")
