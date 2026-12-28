from unittest.mock import MagicMock

import pytest
from jeepney import DBusAddress, HeaderFields, MessageType, new_method_call

from openpilot.sunnypilot.system.ble.controllers import (AGENT_IFACE, AGENT_PATH, CONNECT_INTERVAL, DEVICE_IFACE, DEVICES, HID_UUIDS,
                                                        PAIR_SECONDS, REQUEST, SCAN_SECONDS, STATUS, ControllerPairing)

ADAPTER = "/org/bluez/hci0"
DEVICE = ADAPTER + "/dev_00_11_22_33_44_55"
MAC = "00:11:22:33:44:55"


class Rig:
  def __init__(self):
    self.params = {"ControllersEnabled": True, "IsOffroad": True, "ControllerSetupAllowed": True}
    params = MagicMock()
    params.get = self.params.get
    params.get_bool = self.params.get
    params.put = lambda k, value, **kwargs: self.params.update({k: value})
    params.remove = self.params.pop
    self.calls = []
    self.device = {"Address": MAC, "Name": "Zero 2", "Class": 0x0508}
    self.pairing = ControllerPairing(params, self.call, self.call)
    self.pairing.reader = MagicMock()

  def call(self, message):
    message.header.serial = 42
    message.serialise()
    self.calls.append(message.header.fields[HeaderFields.member])
    return True

  def step(self, now=0, action=""):
    if action:
      self.params[REQUEST] = {"action": action, "address": MAC}
    objects = {DEVICE: {DEVICE_IFACE: {k: ("", v) for k, v in self.device.items()}}}
    self.pairing.reconcile(ADAPTER, objects, now)
    return self.params[STATUS]["state"]

  def start(self):
    assert self.step(action="scan") == "scanning"
    assert self.params[STATUS]["devices"] == {MAC: "Zero 2"}
    assert self.step(action="pair") == "pairing"
    assert self.calls == ["StartDiscovery", "StopDiscovery", "RegisterAgent", "Pair"]

  def finish(self, uuid):
    self.device.update(Paired=True, ServicesResolved=True, Connected=True, UUIDs=[uuid])
    assert self.step() == "confirming"
    assert DEVICES not in self.params and "Set" not in self.calls
    self.pairing.reader.poll.return_value = [MagicMock(raw="key:304")]
    assert self.pairing.poll_confirmation(0)
    self.pairing.reader.poll.assert_called_once_with(MAC, "generic")
    assert self.step() == "idle"
    assert self.calls[-2:] == ["Set", "UnregisterAgent"]
    assert self.params[DEVICES] == {MAC: "Zero 2"}
    self.device["Trusted"] = True
    self.step()
    assert self.params[STATUS]["connected"] == [MAC]


@pytest.mark.parametrize("uuid", sorted(HID_UUIDS))
def test_enroll_reconnect_and_forget(uuid):
  rig = Rig()
  rig.start()
  rig.finish(uuid)
  rig.device["Connected"] = False
  rig.step(1)
  rig.step(2)
  assert rig.calls.count("Connect") == 1
  rig.step(1 + CONNECT_INTERVAL)
  assert rig.calls.count("Connect") == 2
  rig.params["ControllerConfig"] = {"address": MAC, "profiles": {MAC: {"profile": "zero2"}}}
  assert rig.step(action="forget") == "idle"
  assert rig.calls[-1] == "RemoveDevice"
  assert rig.params["ControllerConfig"] == {"address": "", "profiles": {}}
  assert rig.params[DEVICES] == {}


def test_agent_only_authorizes_selected_device_in_parked_pairing_window():
  rig = Rig()
  rig.start()

  def authorize(path, now=0):
    msg = new_method_call(DBusAddress(AGENT_PATH, ":1.42", AGENT_IFACE), "RequestAuthorization", "o", (path,))
    msg.header.serial = 12
    msg.header.fields[HeaderFields.sender] = ":1.5"
    return rig.pairing.agent_reply(msg, now).header.message_type

  assert authorize(DEVICE) == MessageType.method_return
  assert authorize(DEVICE + "0") == MessageType.error
  assert authorize(DEVICE, PAIR_SECONDS) == MessageType.error
  rig.params["IsOffroad"] = False
  assert authorize(DEVICE) == MessageType.error
  assert rig.step() == "idle"
  assert rig.calls[-3:] == ["CancelPairing", "RemoveDevice", "UnregisterAgent"]
  rig.step(action="scan")
  assert rig.calls.count("StartDiscovery") == 1


def test_reject_non_hid_after_service_discovery():
  rig = Rig()
  rig.start()
  rig.device.update(Paired=True, ServicesResolved=True, UUIDs=["unknown"])
  assert rig.step() == "error"
  assert DEVICES not in rig.params
  assert "Set" not in rig.calls


def test_no_direct_pair_or_late_enrollment():
  rig = Rig()
  assert rig.step(action="pair") == "error"
  assert not rig.calls
  assert rig.step(action="scan") == "scanning"
  assert rig.step(SCAN_SECONDS, "pair") == "error"
  assert rig.calls == ["StartDiscovery", "StopDiscovery"]


def test_pair_timeout():
  rig = Rig()
  rig.start()
  assert rig.step(PAIR_SECONDS) == "error"
  assert rig.calls[-3:] == ["CancelPairing", "RemoveDevice", "UnregisterAgent"]
  assert DEVICES not in rig.params


def test_disable_disconnects_without_removing_bond():
  rig = Rig()
  rig.start()
  rig.finish(next(iter(HID_UUIDS)))
  rig.params["ControllersEnabled"] = False
  rig.step()
  assert rig.calls[-1] == "Disconnect"
  assert rig.params[STATUS]["connected"] == []
  assert rig.params[DEVICES] == {MAC: "Zero 2"}

def test_confirmation_requires_fresh_key_before_timeout():
  rig = Rig()
  rig.start()
  rig.device.update(Paired=True, ServicesResolved=True, Connected=True, UUIDs=list(HID_UUIDS))
  assert rig.step() == "confirming"
  rig.pairing.reader.poll.return_value = [MagicMock(raw="axis:0:1")]
  assert not rig.pairing.poll_confirmation(1)
  assert rig.step(1) == "confirming"
  assert rig.step(PAIR_SECONDS) == "error"
  assert "Set" not in rig.calls and "RemoveDevice" in rig.calls
  assert not rig.pairing.confirming


def test_expired_scan_request_is_dropped():
  rig = Rig()
  rig.params[REQUEST] = {"action": "scan", "expires_at": 1}
  assert rig.step(2) == "error"
  assert REQUEST not in rig.params and not rig.calls


def test_classic_reconnect_after_sdp_and_retry_without_input_node():
  rig = Rig()
  rig.start()
  rig.pairing.reader.connected = False
  rig.device.update(Paired=True, ServicesResolved=False, Connected=False, UUIDs=list(HID_UUIDS))
  assert rig.step(1) == "pairing"
  assert rig.calls.count("Connect") == 1
  rig.device.update(Connected=True, ServicesResolved=True)
  assert rig.step(2) == "confirming"
  assert rig.calls.count("Connect") == 1
  for now in (6, 11, 16, 21):
    assert rig.step(now) == "confirming"
  assert rig.calls.count("Connect") == 3
  assert "Set" not in rig.calls
  assert rig.step(2 + PAIR_SECONDS) == "error"
  assert "RemoveDevice" in rig.calls


def test_ignition_ends_setup_even_while_offroad():
  rig = Rig()
  rig.start()
  rig.params["ControllerSetupAllowed"] = False
  assert rig.step() == "idle"
  assert "RemoveDevice" in rig.calls and DEVICES not in rig.params
