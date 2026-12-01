import time

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5
_XNOR_ALC_PARAM_POLL_S = 1.0


class DesireHelper:
  def __init__(self, params=None):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.desire = log.Desire.none

    # Restore the 0.11.1/Unity ALC contract at the model lane-change state owner.
    # A valid indicator request may auto-start after TinklaAlcDelay without
    # requiring synthetic steering torque from CarState. The Hybrid preference
    # must not disable automatic lane changes.
    self._params = params if params is not None else Params()
    self._xnor_alc_enabled = False
    self._xnor_alc_delay_s = 2.0
    self._xnor_last_param_poll_t = -1e9
    self._xnor_pre_lane_change_start_t = None
    # One automatic ALC command may cross exactly one lane. After a completed
    # change, require both indicators to be fully off before another ALC can arm.
    self._xnor_alc_rearm_required = False

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def _poll_xnor_alc_params(self):
    now = time.monotonic()
    if now - self._xnor_last_param_poll_t < _XNOR_ALC_PARAM_POLL_S:
      return

    self._xnor_last_param_poll_t = now

    try:
      self._xnor_alc_enabled = self._params.get_bool("TinklaEnableALC")
    except (UnknownKeyName, OSError):
      self._xnor_alc_enabled = False

    try:
      raw_delay = self._params.get("TinklaAlcDelay", return_default=True)
      self._xnor_alc_delay_s = float(raw_delay if raw_delay is not None else 2.0)
    except (UnknownKeyName, OSError, TypeError, ValueError):
      self._xnor_alc_delay_s = 2.0
    self._xnor_alc_delay_s = max(0.0, min(self._xnor_alc_delay_s, 10.0))

  def update(self, carstate, lateral_active, lane_change_prob):
    self._poll_xnor_alc_params()

    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # A completed automatic lane change is one-shot. Do not let a held or
    # virtual Tesla blinker immediately re-arm a second lane change; only a
    # fully released indicator clears the latch for a fresh command.
    if self._xnor_alc_rearm_required and not one_blinker:
      self._xnor_alc_rearm_required = False

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
      self._xnor_pre_lane_change_start_t = None
    else:
      if (self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker
          and not self._xnor_alc_rearm_required and not below_lane_change_speed):
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        self._xnor_pre_lane_change_start_t = time.monotonic()
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Preserve the original comfort-tap direction after the physical blinker
        # pulse ends. A short Tesla tap is expected to finish before ALC delay.
        if one_blinker:
          self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = carstate.steeringPressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        # 0.11.1/Unity parity: TinklaEnableALC allows preLaneChange to start
        # automatically after the configured delay in every Tesla mode.
        # Manual steering torque remains an immediate trigger.
        auto_start = bool(
          self._xnor_alc_enabled
          and self._xnor_pre_lane_change_start_t is not None
          and (time.monotonic() - self._xnor_pre_lane_change_start_t) >= self._xnor_alc_delay_s
        )

        # Automatic ALC owns the remembered comfort tap through the configured
        # delay regardless of the Hybrid preference.
        auto_tap_latched = bool(
          self._xnor_alc_enabled
          and self._xnor_pre_lane_change_start_t is not None
        )

        if below_lane_change_speed or (not one_blinker and not auto_tap_latched):
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
          self._xnor_pre_lane_change_start_t = None
        elif (torque_applied or auto_start) and not blindspot_detected:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0
          self._xnor_pre_lane_change_start_t = None

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if self._xnor_alc_enabled:
            # Automatic ALC is one command -> one lane. Even if Tesla's
            # physical/virtual blinker is still visible, end the maneuver and
            # wait for a full indicator release before accepting another one.
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
            self._xnor_pre_lane_change_start_t = None
            self._xnor_alc_rearm_required = True
          elif one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
            self._xnor_pre_lane_change_start_t = time.monotonic()
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
            self._xnor_pre_lane_change_start_t = None

    self.prev_one_blinker = one_blinker and lateral_active

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
