import math
import time

from openpilot.selfdrive.controls.lib.controller_signal import ControllerSignal

from opendbc.car.tesla.preap.sp.platform import preap_cooperative_steering
from opendbc.car.tesla.values import STEER_THRESHOLD
from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

# Time the lane change stays armed waiting for steering input.
LANE_CHANGE_ARM_TIME = 7.0

# A controller press must light the indicator within this time.
SIGNAL_FEEDBACK_TIME = 1.0

# Cap on how many same-direction lane changes can be queued from repeated taps.
MAX_QUEUED_LANE_CHANGES = 3

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

DESIRES = {
  LaneChangeDirection.none: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.none,
    LaneChangeState.laneChangeFinishing: log.Desire.none,
  },
  LaneChangeDirection.left: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeLeft,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeLeft,
  },
  LaneChangeDirection.right: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeRight,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeRight,
  },
}


class DesireHelper:
  def __init__(self, CP=None):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.keep_pulse_timer = 0.0
    self.prev_one_blinker = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none

    self.arm_timer = 0.0
    self.signals_remaining = math.ceil(LANE_CHANGE_ARM_TIME)

    # Lever history is independent of lane-change state. Resetting it would
    # turn a held lever into a second tap.
    self.controller = ControllerSignal()
    self._controller_change = False
    self._lamp_seen = False
    self.signal_request = TurnDirection.none
    self.prev_turn_lever = 0
    self.prev_lamp_lever = 0
    self._nudge_released = False

    # Includes the lane change currently armed or in progress.
    self.queued_changes = 0
    self.lane_changes_remaining = 0

    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none
    # Pre-AP drives its own indicator, so it keeps a stalk-latched state machine
    # and takes only the start decision from sunnypilot's auto lane change.
    self._preap = CP is not None and CP.carFingerprint == "TESLA_MODEL_S_PREAP"
    self._cooperative = self._preap and preap_cooperative_steering(CP)
    self.turn_frames = 0
    self.turn_repulse = 98

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def _reset(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.arm_timer = 0.0
    self.queued_changes = 0
    self.lane_changes_remaining = 0

  def _update_preap(self, carstate, lateral_active, lane_change_prob, left_edge_detected, right_edge_detected, controller_signal, now):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # The press signal is debounced. A correction already in progress when
    # we arm must not become consent a few frames later.
    released = not carstate.steeringPressed and abs(carstate.steeringTorque) <= STEER_THRESHOLD

    # The indicator lamp stays on while openpilot drives it, so driver taps
    # must be detected from the physical lever. The lever is a level signal and
    # remains asserted long enough to survive conflated carState reads.
    lever = carstate.turnSignalStalkState
    left_tap = lever == 1 and self.prev_turn_lever != 1
    right_tap = lever == 2 and self.prev_turn_lever != 2
    self.prev_turn_lever = lever

    # A controller press is a lever tap. The physical lever and hazards win.
    can_change = not below_lane_change_speed and self.alc.lane_change_set_timer != AutoLaneChangeMode.OFF
    echo_window = now < self.controller.ignore_lamp_until
    tap = self.controller.tap(controller_signal, now)
    if not lateral_active or lever or (carstate.leftBlinker and carstate.rightBlinker):
      tap = None
    if self.controller.side is not None:
      if tap == self.controller.side and can_change:
        self.controller.side = None
      elif tap == self.controller.side:
        tap = None
      elif tap or lever or not lateral_active or self.controller.turn_finished(carstate):
        self.controller.ended(now)
        tap = None
    elif self.lane_change_state == LaneChangeState.off and not echo_window and (
        (tap == "left" and carstate.rightBlinker) or (tap == "right" and carstate.leftBlinker)):
      tap = None  # the lever is latched the other way
    left_tap |= tap == "left"
    right_tap |= tap == "right"
    side = tap if tap in ("left", "right") and self.lane_change_state == LaneChangeState.off else None
    if side and not can_change:
      # Too slow for a lane change, or lane changes are off: only signal.
      self.controller.hold(side)
      side = None

    matches_lever = (lever == 1 and carstate.leftBlinker) or (lever == 2 and carstate.rightBlinker)

    if self.lane_change_direction == LaneChangeDirection.left:
      same_direction_tap, opposite_direction_tap = left_tap, right_tap
    elif self.lane_change_direction == LaneChangeDirection.right:
      same_direction_tap, opposite_direction_tap = right_tap, left_tap
    else:
      same_direction_tap, opposite_direction_tap = False, False

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self._reset()
    else:
      just_cancelled = False
      if self.lane_change_state != LaneChangeState.off:
        # A deliberate countersteer withdraws the whole request, including
        # queued changes. The controller still yields as the model recenters.
        opposing = self._cooperative and self.steering_pressed and (
          (self.lane_change_direction == LaneChangeDirection.left and carstate.steeringTorque < -1.0) or
          (self.lane_change_direction == LaneChangeDirection.right and carstate.steeringTorque > 1.0)
        )
        if opposite_direction_tap or opposing or tap == "cancel":
          self._reset()
          just_cancelled = True
        elif same_direction_tap:
          self.queued_changes = min(self.queued_changes + 1, MAX_QUEUED_LANE_CHANGES)

      # LaneChangeState.off
      manual_edge = (matches_lever and lever != self.prev_lamp_lever) if echo_window else not self.prev_one_blinker
      manual = one_blinker and manual_edge and not below_lane_change_speed and self.controller.side is None
      if not just_cancelled and self.lane_change_state == LaneChangeState.off and (manual or side):
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_ll_prob = 1.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = getattr(LaneChangeDirection, side) if side else self.get_lane_change_direction(carstate)
        # Start a fresh arming window. The first tap queues one change.
        self.arm_timer = 0.0
        self.queued_changes = 1
        self._nudge_released = released
        self._controller_change = side is not None
        self._lamp_seen = False

      # LaneChangeState.preLaneChange
      elif self.lane_change_state == LaneChangeState.preLaneChange:
        torque_applied = self._nudge_released and self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied)
        # The lever lights the lamp itself. After a controller press, never
        # move before the car confirms that it is signaling.
        left = self.lane_change_direction == LaneChangeDirection.left
        self._lamp_seen |= one_blinker and carstate.leftBlinker == left
        signaling = self._lamp_seen or not self._controller_change

        # A blocked or wrong-direction press is spent, not deferred consent.
        if carstate.steeringPressed:
          self._nudge_released &= not signaling
        elif released:
          self._nudge_released = True

        self.arm_timer += DT_MDL

        if below_lane_change_speed:
          self._reset()
          if self._controller_change:
            # Slowing for a turn. Keep signaling, as the latched lever would.
            self._controller_change = False
            self.controller.hold("left" if left else "right")
        elif signaling and (torque_applied or self.alc.auto_lane_change_allowed) and not self.alc.lane_change_blocked:
          self.lane_change_state = LaneChangeState.laneChangeStarting
        elif self.arm_timer > (LANE_CHANGE_ARM_TIME if signaling else SIGNAL_FEEDBACK_TIME):
          # Window expired without starting — cancel everything.
          self._reset()

      # LaneChangeState.laneChangeStarting
      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        # fade out over .5s
        self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)

        # 98% certainty
        if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
          self.lane_change_state = LaneChangeState.laneChangeFinishing

      # LaneChangeState.laneChangeFinishing
      elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
        # fade in laneline over 1s
        self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)

        if self.lane_change_ll_prob > 0.99:
          # One change just completed.
          self.queued_changes = max(self.queued_changes - 1, 0)
          if self.queued_changes > 0:
            # More queued: keep the same direction and signal on, re-arm a fresh
            # window and wait for the next wheel nudge. The auto timer only
            # starts the first change.
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_ll_prob = 1.0
            self.arm_timer = 0.0
            self._nudge_released = released
          else:
            # Nothing left — full reset so the toast clears and no ALC re-arms.
            self._reset()

    if self._controller_change and self.lane_change_state == LaneChangeState.off:
      self._controller_change = False
      self.controller.ended(now)
    self.signal_request = {"left": TurnDirection.turnLeft, "right": TurnDirection.turnRight}.get(self.controller.side, TurnDirection.none)

    # Retain the existing metadata even though the stock alert text no longer
    # displays the countdown or queue depth.
    if self.lane_change_state == LaneChangeState.preLaneChange:
      self.signals_remaining = max(math.ceil(LANE_CHANGE_ARM_TIME - self.arm_timer), 0)
    else:
      self.signals_remaining = math.ceil(LANE_CHANGE_ARM_TIME)
    self.lane_changes_remaining = max(self.queued_changes - 1, 0)

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    self.prev_one_blinker = one_blinker
    self.prev_lamp_lever = lever if matches_lever and one_blinker else 0

    self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]

    # Send keep pulse once per second during LaneChangeState.preLaneChange
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none

  def _update_sp(self, carstate, lateral_active, lane_change_prob, left_edge_detected, right_edge_detected):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied)

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or self.alc.auto_lane_change_allowed) and not self.alc.lane_change_blocked:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False,
             *, controller_signal=None, now=None):
    self.alc.update_params()
    self.lane_turn_controller.update_params()

    # Only count steering presses that start after engaging.
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=carstate.vEgo)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()

    if self._preap:
      now = time.monotonic() if now is None else now
      self._update_preap(carstate, lateral_active, lane_change_prob, left_edge_detected, right_edge_detected, controller_signal, now)
      # A last flash of an ended request is not a turn.
      if now < self.controller.ignore_lamp_until and not carstate.turnSignalStalkState and self.lane_turn_direction != self.signal_request:
        self.lane_turn_direction = TurnDirection.none
    else:
      self._update_sp(carstate, lateral_active, lane_change_prob, left_edge_detected, right_edge_detected)

    if self.lane_turn_direction != TurnDirection.none:
      self.turn_frames += 1
      self.desire = TURN_DESIRES[self.lane_turn_direction] if self.turn_frames % self.turn_repulse else log.Desire.none
    else:
      self.turn_frames = 0

    self.alc.update_state()
