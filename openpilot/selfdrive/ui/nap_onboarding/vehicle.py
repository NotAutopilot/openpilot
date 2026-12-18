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


def read_vehicle(ui_state: UIState) -> Vehicle:
  sm = ui_state.sm
  now = monotonic()

  def fresh(name: str, max_age: float = 0.1) -> bool:
    return sm.seen[name] and sm.alive[name] and sm.valid[name] and 0 <= now - sm.recv_time[name] <= max_age

  if not (ui_state.started and fresh("deviceState", 1.5) and fresh("pandaStates", 0.5) and
          any(p.pandaType != log.PandaState.PandaType.unknown and (p.ignitionCan or p.ignitionLine) for p in sm["pandaStates"])):
    return Vehicle("Press the brake to turn on the car.")

  # UIState.CP is persistent across drives. Use card's live publication
  # (every 50 seconds), including when NAP is passive or manually selected.
  if not fresh("carParams", 60) or not 0 < sm["deviceState"].startedMonoTime <= sm.logMonoTime["carParams"]:
    return Vehicle("Waiting for vehicle identification.")
  cp = sm["carParams"]
  if cp.carFingerprint != PREAP_FINGERPRINT or cp.notCar:
    return Vehicle("A Pre-AP Model S is required.")

  cs = sm["carState"]
  if not (fresh("can") and len(sm["can"]) and fresh("carState") and cs.canValid and not cs.canTimeout):
    return Vehicle("Waiting for live vehicle data.")
  if not (fresh("selfdriveState") and fresh("selfdriveStateSP")):
    return Vehicle("Waiting for driving assist status.")
  if ui_state.engaged:
    return Vehicle("Disengage driving assist first.")
  if cs.steerFaultPermanent or cs.steerFaultTemporary:
    return Vehicle("Resolve the steering fault first.", epas="Steering fault. EPAS patch unverified.")

  # On Pre-AP, standstill is a cruise mode, not an indication of Park.
  # Require zero measured speed and allow only filter residue in vEgo.
  if cs.vEgoRaw != 0 or not abs(cs.vEgo) < 0.1:
    return Vehicle("Stop and shift to Park.")
  if cs.gearShifter == Gear.park:
    return Vehicle("", Gear.park, cs.brakePressed)
  if cs.gearShifter == Gear.neutral:
    return Vehicle("Shift to Park to enable NAP.", Gear.neutral, cs.brakePressed)
  return Vehicle("Shift to Park.")
