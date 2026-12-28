"""One pending Pre-AP indicator request. Only the wheel can confirm a lane change."""
import math
from dataclasses import dataclass

from openpilot.common.hardware import AGNOS
from openpilot.common.params import Params

DELAY = 2.0
FRESH = 0.25
FEEDBACK_TIMEOUT = 1.0


class ControllerSignalReader:
  def __init__(self, CP, params):
    self.memory = None
    if AGNOS and CP.carFingerprint == "TESLA_MODEL_S_PREAP" and params.get_bool("ControllersEnabled"):
      self.memory = Params("/dev/shm/params")

  def read(self, sm):
    if self.memory is None:
      return None
    try:
      data = self.memory.get("ControllerSignal")
      if isinstance(data, dict) and (not sm.all_alive(["carState", "carControl"]) or not sm.all_valid(["carState", "carControl"])):
        # Consume the press without accepting it when vehicle data recovers.
        return {"id": data.get("id")}
      return data
    except (ValueError, OSError):
      return None


@dataclass(frozen=True)
class Request:
  seq: int
  side: str
  started: float

  @staticmethod
  def parse(data, now):
    if not isinstance(data, dict):
      return None
    seq, side = data.get("id"), data.get("direction")
    start, stamp = data.get("started"), data.get("time")
    if type(seq) is not int or seq <= 0 or side not in ("left", "right", "cancel"):
      return None
    if not all(type(t) in (float, int) and 0 <= t <= now for t in (start, stamp)) or not start <= stamp or now - stamp > FRESH:
      return None
    return Request(seq, side, start)


class ControllerSignal:
  def __init__(self):
    self.request: Request | None = None
    self.last_seq = 0
    self.last_frame = -math.inf
    self.signaled_at: float | None = None
    self.last_feedback = None
    self.ignore_lamp_until = -math.inf

  def clear(self, now):
    if self.signaled_at is not None:
      # The body controller may return the last flash after cancellation.
      self.ignore_lamp_until = now + 1.5
    self.request = None
    self.signaled_at = None
    self.last_feedback = None

  def update(self, data, now, cs, eligible, idle):
    """Return a direction only on the frame the delay expires."""
    event = Request.parse(data, now)
    new_press = event is not None and event.seq > self.last_seq
    if isinstance(data, dict) and type(data.get("id")) is int:
      self.last_seq = max(self.last_seq, data["id"])
    continuous = 0 < now - self.last_frame <= FRESH
    self.last_frame = now

    if self.request is not None:
      if not continuous or event != self.request:
        self.clear(now)
        return None
    elif not (new_press and idle and event.side != "cancel" and now - event.started <= FRESH):
      return None

    left = event.side == "left"
    lamp, opposite = (cs.leftBlinker, cs.rightBlinker) if left else (cs.rightBlinker, cs.leftBlinker)
    blocked = cs.leftBlindspot if left else cs.rightBlindspot
    if (not eligible or cs.turnSignalStalkState or cs.brakePressed or blocked or opposite or
        not math.isfinite(cs.steeringTorque) or not math.isfinite(cs.vEgo)):
      self.clear(now)
      return None

    if self.signaled_at is None:
      if lamp or now < self.ignore_lamp_until:
        self.clear(now)
        return None
      self.request = event
      if now - event.started >= DELAY:
        self.signaled_at = now
        return event.side
    else:
      if now - (self.last_feedback or self.signaled_at) > FEEDBACK_TIMEOUT:
        self.clear(now)
      elif lamp:
        self.last_feedback = now
    return None
