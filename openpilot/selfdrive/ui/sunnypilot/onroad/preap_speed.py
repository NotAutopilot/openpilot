"""Pedal Pre-AP set-speed selection for the onroad HUD.

``carState.vCruiseCluster`` is kph: 255 is unset and 0 is a real MAX. Longitudinal
is active only with a fresh ``carControl.longActive``, fresh pedal authority, and
no override. A fresh lower ``sccVision``, ``sccMap``, or ``speedLimitAssist``
``vTarget`` is temporary: it is shown in front of the saved MAX and does not
replace it.
"""

from dataclasses import dataclass
import math

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.selfdrive.car.preap_enable import PREAP_FINGERPRINT
from openpilot.selfdrive.ui.ui_state import UIStatus

# Same literal the onroad and Mici HUDs use, so the glyph matches those boxes.
HUD_KPH_TO_MPH = 0.621371
UNSET_KPH = 255.0
UNSET_TEXT = "\u2013"

_SOURCE = custom.LongitudinalPlanSP.LongitudinalPlanSource
_SOURCE_NAMES = {
  0: "cruise",
  1: "sccVision",
  2: "sccMap",
  3: "speedLimitAssist",
}
_DYNAMIC_SOURCES = frozenset({"sccVision", "sccMap", "speedLimitAssist"})
_SOURCE_MEMBERS = tuple((name, getattr(_SOURCE, name)) for name in _SOURCE_NAMES.values())


@dataclass(frozen=True, slots=True)
class SpeedInputs:
  pedal_preap: bool
  saved_kph: float
  metric: bool
  long_active: bool
  long_control_fresh: bool
  pedal_authority: bool
  car_state_fresh: bool
  gas_override: bool
  plan_fresh: bool
  plan_source: object
  plan_v_target_ms: float


@dataclass(frozen=True, slots=True)
class SpeedDisplay:
  """What the set-speed slot shows. ``applies`` false means leave the stock HUD alone."""

  applies: bool
  prominent: str
  saved_text: str
  grey: bool
  dynamic: bool

  def caption(self, max_label: str) -> str:
    if self.dynamic and self.saved_text:
      return f"{max_label} {self.saved_text}"
    return max_label


_UNCHANGED = SpeedDisplay(applies=False, prominent="", saved_text="", grey=False, dynamic=False)


def is_pedal_preap(cp) -> bool:
  """True only for pedal Pre-AP. No-pedal, stock Tesla, and other brands stay out."""
  if cp is None:
    return False
  return (
    getattr(cp, "brand", None) == "tesla"
    and getattr(cp, "carFingerprint", None) == PREAP_FINGERPRINT
    and bool(getattr(cp, "openpilotLongitudinalControl", False))
    and not bool(getattr(cp, "pcmCruise", True))
  )


def source_name(source: object) -> str:
  if isinstance(source, str):
    return source.rsplit(".", 1)[-1]
  if isinstance(source, int) and not isinstance(source, bool):
    return _SOURCE_NAMES.get(source, "")
  for name, member in _SOURCE_MEMBERS:
    if source == member:
      return name
  return str(source).strip().strip("<>").rsplit(".", 1)[-1]


def _saved_is_set(kph: float) -> bool:
  return math.isfinite(kph) and 0.0 <= kph < UNSET_KPH


def _to_display(kph: float, metric: bool) -> float:
  return kph if metric else kph * HUD_KPH_TO_MPH


def _target_kph(v_target_ms: float) -> float | None:
  if not math.isfinite(v_target_ms) or v_target_ms < 0.0:
    return None
  kph = v_target_ms * CV.MS_TO_KPH
  if not math.isfinite(kph) or kph < 0.0 or kph >= UNSET_KPH:
    return None
  return kph


def select_preap_speed(inputs: SpeedInputs) -> SpeedDisplay:
  if not inputs.pedal_preap:
    return _UNCHANGED

  active = inputs.long_control_fresh and inputs.long_active and inputs.car_state_fresh and inputs.pedal_authority and not inputs.gas_override
  if not _saved_is_set(inputs.saved_kph):
    return SpeedDisplay(applies=True, prominent=UNSET_TEXT, saved_text="", grey=not active, dynamic=False)

  saved = round(_to_display(inputs.saved_kph, inputs.metric))
  saved_text = str(saved)
  if active and inputs.plan_fresh and source_name(inputs.plan_source) in _DYNAMIC_SOURCES:
    target_kph = _target_kph(inputs.plan_v_target_ms)
    if target_kph is not None:
      target = round(_to_display(target_kph, inputs.metric))
      if target < saved:
        return SpeedDisplay(applies=True, prominent=str(target), saved_text=saved_text, grey=False, dynamic=True)

  return SpeedDisplay(applies=True, prominent=saved_text, saved_text=saved_text, grey=not active, dynamic=False)


def _received(state, sm, service: str) -> bool:
  return sm.recv_frame.get(service, 0) > state.started_frame


def _fresh(state, sm, service: str) -> bool:
  return _received(state, sm, service) and bool(sm.alive.get(service, False)) and bool(sm.valid.get(service, False))


def read_preap_speed(state) -> SpeedDisplay:
  """Read the published signals. A missing or stale message is not longitudinal authority."""
  if not is_pedal_preap(getattr(state, "CP", None)):
    return _UNCHANGED

  sm = state.sm
  car_state = sm["carState"]
  car_control = sm["carControl"]
  plan = sm["longitudinalPlanSP"]
  car_seen = _received(state, sm, "carState")
  return select_preap_speed(
    SpeedInputs(
      pedal_preap=True,
      saved_kph=float(car_state.vCruiseCluster) if car_seen else UNSET_KPH,
      metric=bool(getattr(state, "is_metric", True)),
      long_active=bool(car_control.longActive),
      long_control_fresh=_fresh(state, sm, "carControl"),
      pedal_authority=bool(car_state.pedalLongActive),
      car_state_fresh=_fresh(state, sm, "carState"),
      gas_override=bool(car_control.cruiseControl.override) or state.status == UIStatus.OVERRIDE,
      plan_fresh=_fresh(state, sm, "longitudinalPlanSP"),
      plan_source=plan.longitudinalPlanSource,
      plan_v_target_ms=float(plan.vTarget),
    )
  )
