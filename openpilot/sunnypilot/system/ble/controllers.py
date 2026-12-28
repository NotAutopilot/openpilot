"""Outbound Bluetooth HID enrollment on the phone manager's system bus connection."""
import re
from collections.abc import Callable

from jeepney import DBusAddress, HeaderFields, Message, new_error, new_method_call, new_method_return
from jeepney.wrappers import Properties

from openpilot.sunnypilot.system.controllers.input import ControllerInput

BLUEZ = "org.bluez"
ADAPTER_IFACE = "org.bluez.Adapter1"
DEVICE_IFACE = "org.bluez.Device1"
AGENT_IFACE = "org.bluez.Agent1"
AGENT_PATH = "/sunnypilot/controller_agent"
AGENT_MANAGER = DBusAddress("/org/bluez", BLUEZ, "org.bluez.AgentManager1")
HID_UUIDS = {"00001124-0000-1000-8000-00805f9b34fb", "00001812-0000-1000-8000-00805f9b34fb"}
SCAN_SECONDS = 45
PAIR_SECONDS = 30
CONNECT_INTERVAL = 15
REQUEST = "ControllerPairRequest"
STATUS = "ControllerPairStatus"
DEVICES = "ControllerDevices"


def address(props: dict) -> str:
  mac = props.get("Address", "").upper()
  return mac if re.fullmatch(r"(?:[0-9A-F]{2}:){5}[0-9A-F]{2}", mac) else ""


def hid(props: dict) -> bool:
  return any(uuid.lower() in HID_UUIDS for uuid in props.get("UUIDs", ()))


def candidate(props: dict) -> bool:
  # Some classic controllers publish their HID service only after SDP discovery.
  return hid(props) or (props.get("Class", 0) & 0x1f00) == 0x0500 or (props.get("Appearance", 0) >> 6) == 15


def label(props: dict) -> str:
  name = props.get("Name") or props.get("Alias") or ""
  return "".join(c for c in name if c.isprintable()).strip()[:48] or address(props)


def device_call(path: str, method: str) -> Message:
  return new_method_call(DBusAddress(path, BLUEZ, DEVICE_IFACE), method)


class ControllerPairing:
  def __init__(self, params, call: Callable, send: Callable):
    self.params = params
    self.call = call
    self.send = send
    saved = params.get(DEVICES)
    self.saved = saved if isinstance(saved, dict) else {}
    self.scanning = False
    self.deadline = 0.0
    self.target = ""
    self.reader = ControllerInput()
    self.confirming = ""
    self.confirmed = False
    self.connect_attempts = 0
    self.connect_after = 0.0
    self.error = ""
    self.candidates: dict[str, str] = {}
    self.retry: dict[str, float] = {}
    self.status: dict | None = None

  def owns(self, path: str, ifaces: dict) -> bool:
    mac = ifaces.get(DEVICE_IFACE, {}).get("Address", ("s", ""))[1]
    return path == self.target or mac.upper() in self.saved

  def agent_reply(self, msg: Message, now: float) -> Message:
    method = msg.header.fields[HeaderFields.member]
    if method in ("Release", "Cancel"):
      return new_method_return(msg)
    if (self.target and msg.body and msg.body[0] == self.target and now < self.deadline and self._allowed() and
        (method == "RequestAuthorization" or (method == "AuthorizeService" and msg.body[1].lower() in HID_UUIDS))):
      return new_method_return(msg)
    return new_error(msg, "org.bluez.Error.Rejected")

  def _allowed(self) -> bool:
    return self.params.get_bool("ControllersEnabled") and self.params.get_bool("IsOffroad") and self.params.get_bool("ControllerSetupAllowed")

  def poll_confirmation(self, now: float) -> bool:
    if not self.confirming or not self._allowed() or now >= self.deadline:
      return False
    presses = self.reader.poll(self.confirming, "generic")
    self.confirmed = len(presses) == 1 and presses[0].raw.startswith("key:")
    return self.confirmed

  def _publish(self, connected: list[str]):
    state = "error" if self.error else "pairing" if self.target else "scanning" if self.scanning else "idle"
    if self.confirming and not self.error:
      state = "confirming"
    status = {"state": state, "error": self.error, "devices": self.candidates, "connected": sorted(connected)}
    if self.status != status:
      self.params.put(STATUS, status)
      self.status = status

  def _stop(self, adapter: DBusAddress, error: str = "", *, enrolled: bool = False):
    self.reader.close()
    self.confirming = ""
    self.confirmed = False
    self.connect_attempts = 0
    self.connect_after = 0.0
    if self.scanning:
      self.send(new_method_call(adapter, "StopDiscovery"))
    if self.target:
      if not enrolled:
        self.send(device_call(self.target, "CancelPairing"))
        self.send(new_method_call(adapter, "RemoveDevice", "o", (self.target,)))
      self.send(new_method_call(AGENT_MANAGER, "UnregisterAgent", "o", (AGENT_PATH,)))
    self.target = ""
    self.scanning = False
    self.candidates = {}
    self.error = error

  def unavailable(self):
    if self.params.get_bool("ControllersEnabled"):
      self.error = "Bluetooth adapter unavailable"
      self._publish([])

  def reset(self, adapter: str):
    self._stop(DBusAddress(adapter, BLUEZ, ADAPTER_IFACE))
    self.retry.clear()
    if self.status is not None or self.params.get(STATUS):
      self._publish([])

  def _request(self, request: dict, adapter: DBusAddress, devices: dict, now: float):
    action, mac = request.get("action"), request.get("address", "")
    if action == "cancel" or not isinstance(mac, str) or not self._allowed():
      self._stop(adapter)
      return
    expiry = request.get("expires_at")
    if expiry is not None and (not isinstance(expiry, int | float) or not now < expiry):
      self._stop(adapter, "Request expired. Try again.")
      return
    paths = {address(props): path for path, props in devices.items() if address(props)}
    if action == "scan":
      self._stop(adapter)
      if self.call(new_method_call(adapter, "StartDiscovery")) is None:
        self.error = "Could not start Bluetooth discovery"
      else:
        self.scanning = True
        self.deadline = now + SCAN_SECONDS
    elif action == "pair":
      path = paths.get(mac)
      if (not self.scanning or now >= self.deadline or not path or mac not in self.candidates or
          devices[path].get("Paired") or not candidate(devices[path])):
        self._stop(adapter, "Controller unavailable. Scan again.")
        return
      self._stop(adapter)
      # Pairable stays false. It gates incoming requests, not Device1.Pair initiated by this application.
      if self.call(new_method_call(AGENT_MANAGER, "RegisterAgent", "os", (AGENT_PATH, "NoInputNoOutput"))) is None:
        self.error = "Could not start pairing"
        return
      self.target = path
      self.deadline = now + PAIR_SECONDS
      if not self._allowed() or not self.send(device_call(path, "Pair")):
        self._stop(adapter, "Could not start pairing")
    elif action == "forget" and mac in self.saved:
      self._stop(adapter)
      if mac in paths and self.call(new_method_call(adapter, "RemoveDevice", "o", (paths[mac],))) is None:
        self.error = "Could not remove controller"
        return
      self.saved.pop(mac)
      self.params.put(DEVICES, self.saved, block=True)
      self.retry.pop(mac, None)
      config = self.params.get("ControllerConfig")
      if not isinstance(config, dict):
        return
      if isinstance(config.get("profiles"), dict):
        config["profiles"].pop(mac, None)
      if config.get("address") == mac:
        config["address"] = ""
      self.params.put("ControllerConfig", config, block=True)

  def _advance(self, adapter: DBusAddress, devices: dict, now: float):
    if not self._allowed():
      self._stop(adapter)
    elif now >= self.deadline:
      self._stop(adapter, "Pairing timed out" if self.target else "Scan timed out")
    elif self.scanning:
      self.candidates = {address(p): label(p) for p in devices.values()
                         if address(p) and address(p) not in self.saved and not p.get("Paired") and candidate(p)}
    elif self.target:
      props = devices.get(self.target, {})
      if self.confirming and (address(props) != self.confirming or not props.get("Paired")):
        self._stop(adapter, "Controller disconnected")
        return
      if not props.get("Paired"):
        return
      mac = address(props)
      # Classic controllers can drop the SDP link after bonding. Even a live
      # ACL link does not mean the HID profile has opened an input device.
      if not props.get("Connected"):
        self.reader.close()
        self.confirmed = False
      if (mac and mac not in self.saved and hid(props) and not self.reader.connected and
          self.connect_attempts < 3 and now >= self.connect_after):
        self.send(device_call(self.target, "Connect"))
        self.connect_attempts += 1
        self.connect_after = now + 5
      if not props.get("ServicesResolved"):
        return
      if not mac or not hid(props) or mac in self.saved:
        self._stop(adapter, "Device is not a new HID controller")
        return
      if not props.get("Connected"):
        return
      if not self.confirming:
        self.confirming = mac
        self.deadline = now + PAIR_SECONDS
        return
      if not self.confirmed:
        return
      trust = Properties(DBusAddress(self.target, BLUEZ, DEVICE_IFACE)).set("Trusted", "b", True)
      if self.call(trust) is None or not self._allowed():
        self._stop(adapter, "Could not trust controller")
        return
      props["Trusted"] = True
      self.saved[mac] = label(props)
      self.params.put(DEVICES, self.saved, block=True)
      self._stop(adapter, enrolled=True)

  def reconcile(self, adapter_path: str, objects: dict, now: float):
    if self.error == "Bluetooth adapter unavailable":
      self.error = ""
    adapter = DBusAddress(adapter_path, BLUEZ, ADAPTER_IFACE)
    devices = {path: {key: variant[1] for key, variant in ifaces[DEVICE_IFACE].items()}
               for path, ifaces in objects.items() if path.startswith(adapter_path + "/") and DEVICE_IFACE in ifaces}
    request = self.params.get(REQUEST)
    if isinstance(request, dict):
      self._request(request, adapter, devices, now)
      if self.params.get(REQUEST) == request:
        self.params.remove(REQUEST)
    if self.scanning or self.target:
      self._advance(adapter, devices, now)

    enabled = self.params.get_bool("ControllersEnabled")
    connected = []
    for path, props in devices.items():
      mac = address(props)
      if mac not in self.saved:
        continue
      if not enabled or not props.get("Paired") or not props.get("Trusted") or not hid(props):
        if props.get("Connected") and (not enabled or props.get("ServicesResolved")):
          self.send(device_call(path, "Disconnect"))
      elif props.get("Connected"):
        connected.append(mac)
        self.retry.pop(mac, None)
      elif not self.scanning and not self.target and now >= self.retry.get(mac, 0):
        self.send(device_call(path, "Connect"))
        self.retry[mac] = now + CONNECT_INTERVAL
    if enabled or self.status is not None:
      self._publish(connected)
