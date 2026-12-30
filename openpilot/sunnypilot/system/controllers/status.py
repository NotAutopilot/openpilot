"""Connection state of the selected controller, for the status icons."""


def controller_indicator(params) -> str:
  """"hidden" with controllers off or none selected, "connected" when its buttons can work, otherwise "waiting"."""
  if not params.get_bool("ControllersEnabled"):
    return "hidden"
  config, devices, status = (params.get(key) for key in ("ControllerConfig", "ControllerDevices", "ControllerPairStatus"))
  address = config.get("address") if isinstance(config, dict) else None
  if not address or not isinstance(devices, dict) or address not in devices:
    return "hidden"
  connected = status.get("connected") if isinstance(status, dict) else None
  return "connected" if isinstance(connected, list) and address in connected else "waiting"
