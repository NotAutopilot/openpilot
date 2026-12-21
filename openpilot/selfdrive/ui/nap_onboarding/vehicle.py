"""Read the current UI frame; a snapshot is not permission for a later action."""
from __future__ import annotations

from dataclasses import dataclass
from time import monotonic
from typing import TYPE_CHECKING

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.selfdrive.car.preap_enable import PREAP_FINGERPRINT

if TYPE_CHECKING:
  from openpilot.selfdrive.ui.ui_state import UIState

Gear = structs.CarState.GearShifter


@dataclass(frozen=True, slots=True)
class Vehicle:
  reason: str
  gear: structs.CarState.GearShifter = Gear.unknown
  brake_held: bool = False
  # EPAS_sysStatus reports operating state, not the firmware patch. Neither
  # a fault-free rack nor a software version in carFw proves it was applied.
  epas: str = "NAP can't verify the EPAS patch here."

  @property
  def parked(self) -> bool:
    return self.gear == Gear.park

  @property
  def neutral(self) -> bool:
    return self.gear == Gear.neutral


def _fresh(sm, name: str, max_age: float = 0.1) -> bool:
  return sm.seen[name] and sm.alive[name] and sm.valid[name] and 0 <= monotonic() - sm.recv_time[name] <= max_age


def read_position(ui_state: UIState) -> Vehicle:
  """Opening the guide only needs fresh stationary Park, not a completed fingerprint."""
  if not ui_state.started:
    return Vehicle("Press the brake to turn on the car.")
  sm = ui_state.sm
  cs = sm["carState"]
  if not _fresh(sm, "carState") or not cs.canValid or cs.canTimeout:
    return Vehicle("Waiting for live vehicle data.")
  # Pre-AP standstill describes cruise mode, not whether the car is parked.
  if cs.vEgoRaw != 0 or not abs(cs.vEgo) < 0.1:
    return Vehicle("Stop and shift to Park.")
  if cs.gearShifter == Gear.park:
    return Vehicle("", Gear.park, cs.brakePressed)
  if cs.gearShifter == Gear.neutral:
    return Vehicle("Shift to Park to enable NAP.", Gear.neutral, cs.brakePressed)
  return Vehicle("Shift to Park.")


def read_vehicle(ui_state: UIState) -> Vehicle:
  """Require full current-drive checks before practice, calibration or activation."""
  sm = ui_state.sm
  if not (ui_state.started and _fresh(sm, "deviceState", 1.5) and _fresh(sm, "pandaStates", 0.5) and
          any(p.pandaType != log.PandaState.PandaType.unknown and (p.ignitionCan or p.ignitionLine) for p in sm["pandaStates"])):
    return Vehicle("Press the brake to turn on the car.")

  # UIState.CP is persistent across drives. Use card's live publication
  # (every 50 seconds), including when NAP is passive or manually selected.
  if not _fresh(sm, "carParams", 60) or not 0 < sm["deviceState"].startedMonoTime <= sm.logMonoTime["carParams"]:
    return Vehicle("Waiting for vehicle identification.")
  cp = sm["carParams"]
  if cp.carFingerprint != PREAP_FINGERPRINT or cp.notCar:
    return Vehicle("A Pre-AP Model S is required.")

  cs = sm["carState"]
  if not (_fresh(sm, "can") and len(sm["can"])):
    return Vehicle("Waiting for live vehicle data.")
  if not (_fresh(sm, "selfdriveState") and _fresh(sm, "selfdriveStateSP")):
    return Vehicle("Waiting for driving assist status.")
  if ui_state.engaged:
    return Vehicle("Disengage driving assist first.")
  if cs.steerFaultPermanent or cs.steerFaultTemporary:
    return Vehicle("Resolve the steering fault first.", epas="Steering fault. EPAS patch unverified.")

  return read_position(ui_state)
