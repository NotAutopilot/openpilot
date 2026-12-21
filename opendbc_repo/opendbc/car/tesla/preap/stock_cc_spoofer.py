"""Stock-CC stalk spoofer.

Translates engagement-FSM stalk intent (CS.preap_cc_cancel_needed,
CS.preap_cc_engage_needed) into 0x45 STW_ACTN_RQ CAN frames the Tesla DI obeys.
Owns the cancel-pending and ENGAGING state machines, the DI-cruiseState edge
events for teslaCCEngaged/Disengaged, and the cadence/timing of spoof TX.

Independent of pedal mode: runs every carcontroller tick. The pedal-control
side and this module communicate exclusively through CarState flags so
neither has to reach into the other's state.
"""
from opendbc.car.carlog import carlog
from opendbc.car.tesla.values import CruiseButtons


# Phases
_PHASE_IDLE = 0
_PHASE_ENGAGING = 1

# Delay between cancel-pending becoming true and CANCEL hitting the bus.
# Lets pedal mode (when engaging) establish control before the DI drops.
CANCEL_DELAY_FRAMES = 10  # 100 ms at 100 Hz

# Max time to keep retrying SET_ACCEL before giving up. The DI may stay in
# STANDBY (e.g. below min cruise speed) and never accept the engage.
CC_ENGAGE_TIMEOUT_FRAMES = 50  # 500 ms at 100 Hz


class StockCCSpoofer:
  """10 Hz stalk requests, with immediate cancellation on a hard exit."""

  def __init__(self):
    self.cc_engage_phase = _PHASE_IDLE
    self.cc_engage_start_frame = 0
    self.cancel_pending = False
    self.cancel_frame = -1_000_000
    self.abort_frame = None
    self.last_abort_send = None
    self.prev_di_cc_engaged = False
    self.pcc_event = None

  def update(self, CS, frame, tesla_can, can_bus_party, *, allow_set=True):
    can_sends = []
    di_state = getattr(CS, "di_cruise_state", "OFF")
    cancel = getattr(CS, "preap_cc_cancel_needed", False)
    engage = getattr(CS, "preap_cc_engage_needed", False)
    CS.preap_cc_cancel_needed = False
    CS.preap_cc_engage_needed = False

    # Unlike the normal first-pull cancel, a takeover has no handoff delay.
    # Watch for a late DI response to a SET already on the bus. A new
    # explicit engagement can supersede the watch only after DI is inactive.
    inactive = di_state in ("OFF", "STANDBY")
    if getattr(CS, "preap_cc_abort_needed", False):
      CS.preap_cc_abort_needed = False
      self.cc_engage_phase = _PHASE_IDLE
      self.cancel_pending = False
      self.abort_frame = frame
      self.last_abort_send = None
    elif self.abort_frame is not None and self.last_abort_send is not None and inactive:
      if engage or cancel or frame - self.abort_frame >= CC_ENGAGE_TIMEOUT_FRAMES:
        self.abort_frame = None

    if self.abort_frame is not None:
      running = di_state in ("ENABLED", "OVERRIDE", "STANDSTILL")
      if self.last_abort_send is None or (running and frame - self.last_abort_send >= 10):
        sent = self._send(CS, tesla_can, can_bus_party, CruiseButtons.CANCEL)
        if sent is not None:
          can_sends.append(sent)
          self.last_abort_send = frame
    elif cancel:
      if not self.cancel_pending:
        self.cancel_frame = frame
      self.cancel_pending = True
      self.cc_engage_phase = _PHASE_IDLE
    elif engage and self.cc_engage_phase == _PHASE_IDLE:
      self.cc_engage_phase = _PHASE_ENGAGING
      self.cc_engage_start_frame = frame
      carlog.debug("StockCC: ENGAGING (di=%s)", di_state)

    cancel_ready = (frame - self.cancel_frame) >= CANCEL_DELAY_FRAMES
    if self.cancel_pending:
      if cancel_ready and frame % 10 == 0:
        sent = self._send(CS, tesla_can, can_bus_party, CruiseButtons.CANCEL)
        if sent is not None:
          can_sends.append(sent)
          self.cancel_pending = False
    elif self.cc_engage_phase == _PHASE_ENGAGING and frame % 10 == 0:
      timed_out = (frame - self.cc_engage_start_frame) >= CC_ENGAGE_TIMEOUT_FRAMES
      if timed_out:
        carlog.warning("StockCC: engage timeout after %d frames",
                       frame - self.cc_engage_start_frame)
        self.cc_engage_phase = _PHASE_IDLE
      elif di_state == "ENABLED":
        carlog.debug("StockCC: ENABLED — exiting ENGAGING")
        self.cc_engage_phase = _PHASE_IDLE
      elif allow_set:
        sent = self._send(CS, tesla_can, can_bus_party, CruiseButtons.SET_ACCEL)
        if sent is not None:
          can_sends.append(sent)

    # --- Edge events for teslaCCEngaged / teslaCCDisengaged ---
    di_cc_engaged = di_state == "ENABLED"
    if di_cc_engaged and not self.prev_di_cc_engaged:
      self.pcc_event = "teslaCCEngaged"
    elif not di_cc_engaged and self.prev_di_cc_engaged:
      self.pcc_event = "teslaCCDisengaged"
    else:
      self.pcc_event = None
    self.prev_di_cc_engaged = di_cc_engaged

    return can_sends

  def _send(self, CS, tesla_can, can_bus_party, button):
    msg_stw = getattr(CS, "msg_stw_actn_req", None)
    if msg_stw is None:
      return None
    counter = (int(msg_stw.get("MC_STW_ACTN_RQ", 0)) + 1) % 16
    return tesla_can.create_action_request(button, can_bus_party, counter, msg_stw)
