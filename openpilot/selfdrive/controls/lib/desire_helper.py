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

    # Restore the 0.11.1/Unity non-Hybrid ALC contract at the model lane-change
    # state owner. A valid indicator request may auto-start after TinklaAlcDelay
    # without requiring synthetic steering torque from CarState.
    #
    # Hybrid remains separate: it continues to use its existing native/EPAS
    # handover path and never receives this automatic transition.
    self._params = params if params is not None else Params()
    self._xnor_alc_enabled = False
    self._xnor_alc_delay_s = 2.0
    self._xnor_hybrid_native_ap = False
    self._xnor_last_param_poll_t = -1e9
    self._xnor_pre_lane_change_start_t = None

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

    try:
      self._xnor_hybrid_native_ap = (
        self._params.get_bool("TinklaHybridNativeAP")
        and not self._params.get_bool("TinklaAutopilotDisabled")
      )
    except (UnknownKeyName, OSError):
      self._xnor_hybrid_native_ap = False

  def update(self, carstate, lateral_active, lane_change_prob):
    self._poll_xnor_alc_params()

    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
      self._xnor_pre_lane_change_start_t = None
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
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

        # 0.11.1/Unity parity: in non-Hybrid mode, TinklaEnableALC allows
        # preLaneChange to start automatically after the configured delay.
        # Manual steering torque remains an immediate trigger. Hybrid is
        # deliberately excluded so its native/EPAS handover contract is unchanged.
        auto_start = bool(
          self._xnor_alc_enabled
          and not self._xnor_hybrid_native_ap
          and self._xnor_pre_lane_change_start_t is not None
          and (time.monotonic() - self._xnor_pre_lane_change_start_t) >= self._xnor_alc_delay_s
        )

        # Non-Hybrid automatic ALC owns the remembered comfort tap through the
        # configured delay. Native/Hybrid and manual lane changes still require
        # a live blinker, matching their existing 0.11.2 contract.
        auto_tap_latched = bool(
          self._xnor_alc_enabled
          and not self._xnor_hybrid_native_ap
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
          if one_blinker:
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
