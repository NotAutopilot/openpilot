import math

from opendbc.car import structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons

ButtonType = structs.CarState.ButtonEvent.Type

# Echo filter windows: suppress auto-cancel echoes from spoofed stalk messages
CANCEL_ECHO_WINDOW_MS = 600
SPOOF_ECHO_WINDOW_MS = 300

PEDAL_DOUBLE_PULL_MAX_MS = 400
PEDAL_HOLD_MS = 250
PEDAL_STALK_MAX_GAP_MS = 200
PEDAL_MAX_SPEED_KPH = 145.0


class PreAPEngagement:
  """Pre-AP engagement FSM: double-pull detection, target speed, brake override, CC spoof flags."""

  def __init__(self, double_pull_enabled, double_pull_window_ms):
    self.enableDoublePull = double_pull_enabled
    self.double_pull_window_ms = double_pull_window_ms

    self.cruiseEnabled = False
    self.enableLongControl = False
    self.enableJustCC = False
    self.pending_enable = False

    self.stalk_pull_time_ms = 0
    self.prev_stalk_pull_time_ms = -1000
    self._first_pull_ns = 0
    self._second_pull_ns: int | None = None
    self._last_pedal_sample_ns: int | None = None
    # IDLE permits a new press, a soft detent permits only its deep step.
    # After an untrusted transition, require fresh neutral before adjusting.
    self._detent_from: int | None = CruiseButtons.IDLE

    self.pedal_speed_kph = 0.0
    self.target_speed_initialized = False
    self.longCtrlEvent = None
    self.pedal_unavailable = False

    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False
    self.preap_last_cc_spoof_ms = 0
    self.pending_cancel_at_ms = 0

    self.preap_brake_pressed_prev = False
    self.last_stalk_non_cancel_ms = -10000
    self.prev_steering_disengage = False

  def cancel_pending_pull(self) -> None:
    """Discard both the first-pull window and any unresolved second pull."""
    self.pending_enable = False
    self.stalk_pull_time_ms = 0
    self.prev_stalk_pull_time_ms = -1000
    self.pending_cancel_at_ms = 0
    self._first_pull_ns = 0
    self._second_pull_ns = None

  def drop_pedal_longitudinal(self) -> None:
    """Revoke pedal requests without clearing lateral or the saved MAX."""
    self.cancel_pending_pull()
    self._detent_from = None
    self._drop_longitudinal_keep_lateral()

  def reset_pedal_speed(self) -> None:
    """Revoke pending and active pedal requests before forgetting MAX."""
    self.drop_pedal_longitudinal()
    self.pedal_speed_kph = 0.0
    self.target_speed_initialized = False

  def _drop_longitudinal_keep_lateral(self):
    was_long_active = self.enableLongControl
    if self.cruiseEnabled:
      self.enableLongControl = False
      self.enableJustCC = True
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"

  def _clear_pedal_unavailable(self):
    self.pedal_unavailable = False

  def handle_pedal_unavailable(self):
    """Drop pedal longitudinal, keep lateral, and latch a publishable fault."""
    self.pedal_unavailable = True
    self.reset_pedal_speed()

  def handle_steering_disengage(self, steering_disengage):
    """A wheel takeover cancels control and gestures, not the saved MAX."""
    if steering_disengage and not self.prev_steering_disengage:
      self._disengage()
      self._detent_from = None
    self.prev_steering_disengage = steering_disengage

  def _disengage(self) -> None:
    if self.enableLongControl:
      self.longCtrlEvent = "pccDisabled"
    self.cruiseEnabled = False
    self.enableLongControl = False
    self.enableJustCC = False
    self.cancel_pending_pull()
    self._clear_pedal_unavailable()

  def process_buttons(self, cruise_buttons, prev_cruise_buttons, curr_time_ms,
                      v_ego, speed_units, use_pedal, pedal_long_allowed,
                      long_control_allowed, real_brake_pressed, di_cruise_state="OFF", *,
                      pedal_input_valid: bool = True, stalk_sample_ns: int | None = None):
    # These stock CC intents are consumed once by StockCCSpoofer.
    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False
    self.preap_brake_pressed_prev = real_brake_pressed

    if use_pedal:
      if real_brake_pressed:
        self.drop_pedal_longitudinal()
      sample_ns = curr_time_ms * 1_000_000 if stalk_sample_ns is None else stalk_sample_ns
      valid = pedal_input_valid and not self.prev_steering_disengage and math.isfinite(v_ego) and speed_units in ("KPH", "MPH")
      # A host no-entry condition blocks new requests, not MAX adjustments
      # during already-active pedal cruise.
      usable = pedal_long_allowed and not real_brake_pressed
      can_enter = usable and long_control_allowed
      can_adjust = usable and (long_control_allowed or self.enableLongControl)
      if not can_enter:
        self.cancel_pending_pull()
      if not can_adjust:
        self._detent_from = None
      if self._accept_pedal_sample(sample_ns, cruise_buttons != prev_cruise_buttons, valid):
        self._process_pedal_stalk(cruise_buttons, prev_cruise_buttons, sample_ns, v_ego, speed_units, can_enter, can_adjust)
      else:
        cancel_release = cruise_buttons == CruiseButtons.IDLE and prev_cruise_buttons == CruiseButtons.CANCEL
        if cruise_buttons != CruiseButtons.CANCEL and not cancel_release:
          return []
    else:
      if cruise_buttons == CruiseButtons.MAIN and prev_cruise_buttons != CruiseButtons.MAIN:
        # A pull coincident with takeover must not undo the disengagement
        # or publish a setCruise press. The physical lever still tracks MAIN.
        if self.prev_steering_disengage:
          return []
        self._handle_stock_pull(curr_time_ms, long_control_allowed, di_cruise_state)
      if self.pending_enable and curr_time_ms - self.stalk_pull_time_ms > self.double_pull_window_ms:
        self.pending_enable = False

    if cruise_buttons != prev_cruise_buttons:
      return [self._make_button_event(cruise_buttons, prev_cruise_buttons, curr_time_ms, use_pedal)]
    return []

  def _accept_pedal_sample(self, sample_ns: int, changed: bool, valid: bool) -> bool:
    # The CAN parser repeats the last lever value between messages. Only
    # advancing samples can start, extend or resolve a gesture.
    last_ns = self._last_pedal_sample_ns
    fresh = last_ns is None or sample_ns > last_ns
    if fresh:
      self._last_pedal_sample_ns = sample_ns
    if not valid or (not fresh and changed) or (last_ns is not None and sample_ns < last_ns):
      self.cancel_pending_pull()
      self._detent_from = None
      return False
    if self._second_pull_ns is not None and last_ns is not None and sample_ns - last_ns > PEDAL_STALK_MAX_GAP_MS * 1_000_000:
      self.cancel_pending_pull()
    return fresh

  def _process_pedal_stalk(self, button, previous, sample_ns, v_ego, speed_units, can_enter, can_adjust):
    if button not in (CruiseButtons.MAIN, CruiseButtons.IDLE):
      self.cancel_pending_pull()
      if can_adjust and button != previous:
        self._adjust_pedal_speed(button, previous, v_ego, speed_units)
      return

    self._detent_from = CruiseButtons.IDLE if button == CruiseButtons.IDLE else None
    if self._second_pull_ns is not None:
      if previous != CruiseButtons.MAIN:
        self.cancel_pending_pull()
        return
      held = sample_ns - self._second_pull_ns >= PEDAL_HOLD_MS * 1_000_000
      if held or button == CruiseButtons.IDLE:
        self._enable_pedal(v_ego, speed_units, capture=held or not self.target_speed_initialized)
      return

    window_ms = min(self.double_pull_window_ms, PEDAL_DOUBLE_PULL_MAX_MS)
    if self.pending_enable and sample_ns - self._first_pull_ns >= window_ms * 1_000_000:
      self.cancel_pending_pull()
    if button != CruiseButtons.MAIN or previous == CruiseButtons.MAIN:
      return

    self.cruiseEnabled = True
    if can_enter and not self.enableDoublePull:
      self._enable_pedal(v_ego, speed_units, capture=True)
      return

    self._drop_longitudinal_keep_lateral()
    if not can_enter:
      return
    if self.pending_enable and previous == CruiseButtons.IDLE:
      self.pending_enable = False
      self._second_pull_ns = sample_ns
    else:
      self.pending_enable = True
      self._first_pull_ns = sample_ns

  def _enable_pedal(self, v_ego, speed_units, *, capture: bool) -> None:
    self.cancel_pending_pull()
    if capture:
      self._set_pedal_speed(self._capture_target_speed(v_ego, speed_units))
    self._clear_pedal_unavailable()
    self.enableLongControl = True
    self.enableJustCC = False
    if self.enableDoublePull:
      self.longCtrlEvent = "pccEnabled"

  def _set_pedal_speed(self, speed_kph: float) -> None:
    self.pedal_speed_kph = min(max(speed_kph, 0.0), PEDAL_MAX_SPEED_KPH)
    self.target_speed_initialized = True

  def _adjust_pedal_speed(self, button, previous, v_ego, speed_units):
    # A deep press may pass through the soft detent in both directions.
    # Credit only the remaining four units on the way in, none on return.
    origin = self._detent_from
    self._detent_from = None
    if previous != origin:
      return
    if CruiseButtons.is_accel(button):
      direction, first = 1, CruiseButtons.RES_ACCEL
    elif CruiseButtons.is_decel(button):
      direction, first = -1, CruiseButtons.DECEL_SET
    else:
      return
    if previous == CruiseButtons.IDLE:
      steps = 1 if button == first else 5
      if steps == 1:
        self._detent_from = button
    elif previous == first and button != first:
      steps = 4
    else:
      return
    unit_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
    base = self.pedal_speed_kph if self.target_speed_initialized else self._capture_target_speed(v_ego, speed_units)
    self._set_pedal_speed(base + direction * steps * unit_kph)

  def check_can_engage(self, door_open, gear_shifter, seatbelt_unlatched):
    """Check engagement prerequisites. Resets state if blocked."""
    in_drive = gear_shifter == structs.CarState.GearShifter.drive
    can_engage = not door_open and in_drive and not seatbelt_unlatched
    if not in_drive and self.target_speed_initialized:
      self.reset_pedal_speed()
    if not can_engage and self.cruiseEnabled:
      carlog.debug("ENGAGE BLOCKED: door=%s gear=%s seatbelt=%s", door_open, gear_shifter, seatbelt_unlatched)
      self.cruiseEnabled = False
      self.enableLongControl = False
      self.enableJustCC = False
      self.pending_enable = False
      self._second_pull_ns = None
      self._clear_pedal_unavailable()
    return can_engage

  def _handle_stock_pull(self, curr_time_ms, long_control_allowed, di_cruise_state):
    if not self.enableDoublePull:
      self.cruiseEnabled = True
      self.pending_enable = False
      self.enableLongControl = long_control_allowed
      self.enableJustCC = not long_control_allowed
      if di_cruise_state == "STANDBY":
        self.preap_cc_engage_needed = True
        self.preap_last_cc_spoof_ms = curr_time_ms
      return

    self.prev_stalk_pull_time_ms = self.stalk_pull_time_ms
    self.stalk_pull_time_ms = curr_time_ms
    double_pull = (self.stalk_pull_time_ms - self.prev_stalk_pull_time_ms) < self.double_pull_window_ms

    if double_pull:
      self.pending_cancel_at_ms = 0
      carlog.debug("STALK double-pull (dt=%dms)", self.stalk_pull_time_ms - self.prev_stalk_pull_time_ms)
      self.cruiseEnabled = True
      self.pending_enable = False
      self.enableLongControl = long_control_allowed
      self.enableJustCC = not long_control_allowed
      # DI may still read ENABLED while the first pull's cancel is in
      # flight. The spoofer ends retries when DI confirms ENABLED.
      self.preap_cc_engage_needed = True
      self.preap_last_cc_spoof_ms = curr_time_ms
    else:
      carlog.debug("STALK first pull — lateral only (window=%dms)", self.double_pull_window_ms)
      was_long_active = self.enableLongControl
      self.cruiseEnabled = True
      self.enableLongControl = False
      self.enableJustCC = True
      self.pending_enable = True
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"
      # No-pedal: the driver's physical MAIN pull engages stock CC at the DI
      # whenever it's armed (STANDBY → ENABLED on the same pull). Fire the
      # cancel immediately so unintended CC engagement is killed within ~100 ms
      # (CANCEL_DELAY_FRAMES + frame slot alignment in the spoofer). A
      # subsequent second pull within the window will set engage_needed and
      # the spoofer will re-engage via SET_ACCEL — visible briefly as a
      # cancel-then-engage flicker, which is the safety-favoring tradeoff.
      self.preap_cc_cancel_needed = True
      self.preap_last_cc_spoof_ms = curr_time_ms

  def _make_button_event(self, cruise_buttons, prev_cruise_buttons, curr_time_ms, use_pedal):
    be = structs.CarState.ButtonEvent()
    be.pressed = cruise_buttons != CruiseButtons.IDLE
    state = cruise_buttons if be.pressed else prev_cruise_buttons

    if state == CruiseButtons.MAIN:
      be.type = ButtonType.setCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms

    elif state == CruiseButtons.CANCEL:
      # Pedal mode must honor physical CANCEL immediately, even after
      # a pull or detent. Only stock cruise applies the echo windows.
      is_echo = not use_pedal and (
        (self.cruiseEnabled and (curr_time_ms - self.last_stalk_non_cancel_ms) < CANCEL_ECHO_WINDOW_MS)
        or ((curr_time_ms - self.preap_last_cc_spoof_ms) < SPOOF_ECHO_WINDOW_MS)
      )
      if not is_echo:
        carlog.debug("STALK CANCEL — disabling all control")
        be.type = ButtonType.cancel
        self._disengage()
      else:
        be.type = ButtonType.unknown

    elif CruiseButtons.is_accel(state):
      be.type = ButtonType.accelCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms

    elif CruiseButtons.is_decel(state):
      be.type = ButtonType.decelCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms

    else:
      be.type = ButtonType.unknown

    return be

  @staticmethod
  def _capture_target_speed(v_ego, speed_units):
    speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
    current_speed_kph = int(v_ego * CV.MS_TO_KPH / speed_uom_kph + 0.5) * speed_uom_kph
    return max(current_speed_kph, 0.0)
