#!/usr/bin/env python3
import math
import os
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MIN = -1.2
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5

# XNOR 0.11.1 V230 Dynamic Experimental Control compatibility.
_DEC_SLOW_DOWN_BP_KPH = [0., 10., 20., 30., 40., 50., 55., 60.]
_DEC_SLOW_DOWN_DIST_M = [32., 46., 64., 86., 108., 130., 145., 165.]
_DEC_ENTER_URGENCY = 0.24
_DEC_EXIT_URGENCY = 0.12
_DEC_CLEAR_FRAMES = 10
_DEC_STANDSTILL_FRAMES = 3
# A stationary Tesla can otherwise keep DEC blended after the model has already
# released a visual stop. Require several consecutive, independently safe model
# frames before letting ACC/MPC recovery resume. This is not a traffic-light
# classifier and never creates a go decision on its own.
_DEC_STANDSTILL_RELEASE_FRAMES = 3
_DEC_STANDSTILL_RELEASE_MIN_ACCEL_MS2 = 0.12
_DEC_STANDSTILL_RELEASE_MIN_MODEL_3S_MS = 1.0
_DEC_STANDSTILL_RELEASE_MAX_EGO_MS = 0.8

# XNOR 0.11.1 V232 visual-stop release assist.
_RELEASE_STOP_MIN_FRAMES = 5
_RELEASE_BOOST_FRAMES = 16
_RELEASE_BOOST_FLOOR_MS2 = 0.45
_RELEASE_MAX_EGO_MS = 2.5
_RELEASE_MIN_MODEL_3S_MS = 1.0
_RELEASE_MIN_MODEL_GAIN_MS = 0.5
_RELEASE_MIN_CRUISE_MARGIN_MS = 1.0

# XNOR low-speed sharp-turn anticipation.
# This is deliberately separate from DEC: DEC decides when E2E longitudinal
# participates, while this guard converts the model's future path geometry into
# a bounded speed/accel ceiling for tight low-speed turns.
_LOW_SPEED_TURN_MIN_EGO_MS = 3.0
_LOW_SPEED_TURN_MAX_EGO_MS = 18.0
_LOW_SPEED_TURN_MAX_LOOKAHEAD_M = 55.0
_LOW_SPEED_TURN_MIN_LOOKAHEAD_M = 2.5
_LOW_SPEED_TURN_LOOKAHEAD_S = 4.5
_LOW_SPEED_TURN_MIN_STEER_DEG = 38.0
_LOW_SPEED_TURN_MIN_YAW_RAD = math.radians(12.0)
_LOW_SPEED_TURN_CONFIRM_FRAMES = 3
_LOW_SPEED_TURN_RELEASE_FRAMES = 8
_LOW_SPEED_TURN_MIN_TARGET_MS = 3.5
_LOW_SPEED_TURN_MAX_DECEL_MS2 = -2.4
_LOW_SPEED_TURN_MAX_ACCEL_MS2 = 0.35
# Match the restored 0.11.1 legacy Tesla VM lateral-jerk envelope (~3.6 m/s^3).
_LOW_SPEED_TURN_VM_JERK_MS3 = 3.6
# Do not let a short curvature-gradient spike drag the whole corner target far
# below the sustained-radius speed. Jerk may trim, not dominate, the target.
_LOW_SPEED_TURN_MAX_JERK_SPEED_DROP_MS = 2.5 * CV.MPH_TO_MS
# A single tighter model sample is retained only as a looser hard backstop.
_LOW_SPEED_TURN_PEAK_BACKSTOP_LAT_ACCEL_MS2 = 2.35


class XnorDynamicExperimentalControl:
  """0.11.1 XNOR DEC behavior adapted to the 0.11.2 planner candidates."""

  def __init__(self, CP):
    self.CP = CP
    self.mode = "acc"
    self.reason = "init"
    self.urgency = 0.0
    self.endpoint_x = float("inf")
    self.expected_distance = 0.0
    self.trajectory_valid = False
    self.standstill_count = 0
    self.clear_count = 0
    self.standstill_release_count = 0
    self.standstill_release_model_3s_v = 0.0
    self.standstill_release_model_accel = 0.0

  def enabled(self):
    forced = os.path.exists("/data/xnor_enable_dec")
    disabled = os.path.exists("/data/xnor_disable_dec")
    return (forced or getattr(self.CP, "brand", "") == "tesla") and not disabled

  @staticmethod
  def _model_slowdown_urgency(model_msg, v_ego_kph):
    endpoint_x = float("inf")
    expected_distance = float(np.interp(v_ego_kph, _DEC_SLOW_DOWN_BP_KPH, _DEC_SLOW_DOWN_DIST_M))
    trajectory_valid = len(model_msg.position.x) == ModelConstants.IDX_N
    if not trajectory_valid or expected_distance <= 0.1:
      return 0.0, endpoint_x, expected_distance, trajectory_valid

    endpoint_x = float(model_msg.position.x[-1])
    urgency = 0.0
    if endpoint_x < expected_distance:
      shortage_ratio = max(0.0, (expected_distance - endpoint_x) / expected_distance)
      urgency = min(1.0, shortage_ratio * 2.0)
      if endpoint_x < expected_distance * 0.3:
        urgency = min(1.0, urgency * 2.0)
      if v_ego_kph > 25.0:
        urgency = min(1.0, urgency * (1.0 + (v_ego_kph - 25.0) / 80.0))
    return urgency, endpoint_x, expected_distance, trajectory_valid

  def update(self, sm, fcw, e2e_should_stop):
    experimental = bool(sm["selfdriveState"].experimentalMode)
    active = experimental and self.enabled()

    if sm["carState"].standstill:
      self.standstill_count = min(20, self.standstill_count + 1)
    else:
      self.standstill_count = max(0, self.standstill_count - 1)

    model_msg = sm["modelV2"]
    raw_urgency, self.endpoint_x, self.expected_distance, self.trajectory_valid = self._model_slowdown_urgency(
      model_msg, float(sm["carState"].vEgo) * 3.6,
    )
    alpha = 0.45 if raw_urgency > self.urgency else 0.18
    self.urgency += alpha * (raw_urgency - self.urgency)

    # Standstill release is deliberately based on the model's own go intent,
    # not on colour/light heuristics. DEC may stop vetoing that intent only
    # after consecutive forward-plan frames and with the existing safety gates.
    model_3s_v = 0.0
    if len(model_msg.velocity.x) == ModelConstants.IDX_N:
      model_3s_v = float(np.interp(3.0, ModelConstants.T_IDXS, model_msg.velocity.x))
    model_accel = float(model_msg.action.desiredAcceleration)
    lead_present = bool(sm["radarState"].leadOne.present)
    brake_pressed = bool(getattr(sm["carState"], "brakePressed", False))
    gas_pressed = bool(getattr(sm["carState"], "gasPressed", False))
    force_slow_decel = bool(getattr(sm["controlsState"], "forceDecel", False))
    release_candidate = bool(
      sm["carState"].standstill
      and not bool(e2e_should_stop)
      and not bool(fcw)
      and not lead_present
      and not brake_pressed
      and not gas_pressed
      and not force_slow_decel
      and float(sm["carState"].vEgo) <= _DEC_STANDSTILL_RELEASE_MAX_EGO_MS
      and model_accel >= _DEC_STANDSTILL_RELEASE_MIN_ACCEL_MS2
      and model_3s_v >= _DEC_STANDSTILL_RELEASE_MIN_MODEL_3S_MS
    )
    if release_candidate:
      self.standstill_release_count = min(_DEC_STANDSTILL_RELEASE_FRAMES, self.standstill_release_count + 1)
    else:
      self.standstill_release_count = 0
    self.standstill_release_model_3s_v = model_3s_v
    self.standstill_release_model_accel = model_accel
    standstill_release_confirmed = self.standstill_release_count >= _DEC_STANDSTILL_RELEASE_FRAMES

    if not active:
      self.mode = "blended" if experimental else "acc"
      self.reason = "dec_disabled" if experimental else "experimental_off"
      self.clear_count = 0
      return self.mode

    if bool(fcw):
      requested_mode, reason = "blended", "fcw"
    elif bool(e2e_should_stop):
      requested_mode, reason = "blended", "model_should_stop"
    elif standstill_release_confirmed:
      # The model has already made the go decision. Stop DEC's standstill latch
      # from continuing to veto it; MPC/cruise still provide the actual request.
      requested_mode, reason = "acc", "standstill_model_release"
    elif self.standstill_count > _DEC_STANDSTILL_FRAMES:
      requested_mode, reason = "blended", "standstill"
    elif self.urgency >= _DEC_ENTER_URGENCY:
      requested_mode, reason = "blended", "model_slowdown"
    elif self.mode == "blended" and self.urgency > _DEC_EXIT_URGENCY:
      requested_mode, reason = "blended", "slowdown_hysteresis"
    else:
      requested_mode, reason = "acc", "cruise_recovery"

    release_override = reason == "standstill_model_release"
    if requested_mode == "acc" and self.mode == "blended" and not release_override:
      self.clear_count += 1
      if self.clear_count < _DEC_CLEAR_FRAMES:
        requested_mode, reason = "blended", "clear_hysteresis"
    else:
      self.clear_count = 0

    old_mode = self.mode
    self.mode = requested_mode
    self.reason = reason
    if self.mode != old_mode:
      lead = bool(sm["radarState"].leadOne.present)
      cloudlog.info(
        f"[XNOR_V230_DEC] transition={old_mode}->{self.mode} reason={self.reason} "
        + f"urgency={self.urgency:.3f} endpoint={self.endpoint_x:.1f} expected={self.expected_distance:.1f} "
        + f"ego_kph={float(sm['carState'].vEgo) * 3.6:.1f} lead={int(lead)} "
        + f"release={self.standstill_release_count}/{_DEC_STANDSTILL_RELEASE_FRAMES} "
        + f"model_a={self.standstill_release_model_accel:.3f} model3s_v={self.standstill_release_model_3s_v:.2f}"
      )
    return self.mode


class XnorLowSpeedSharpTurnGuard:
  """Predictively constrain low-speed sharp turns from the model's future path.

  The guard is intentionally deterministic and bounded. It does not try to
  classify junctions or traffic controls; it only acts when the model itself
  predicts a sustained, high-curvature path with a meaningful heading change.
  """

  def __init__(self, CP):
    self.CP = CP
    self.active = False
    self.confirm_frames = 0
    self.release_frames = 0
    self.target_speed = 0.0
    self.turn_distance = 0.0
    self.peak_curvature = 0.0
    self.raw_peak_curvature = 0.0
    self.required_steer_deg = 0.0
    self.yaw_excursion_rad = 0.0
    self.curvature_gradient = 0.0
    self.guard_accel = 0.0
    self.reason = "idle"

  def _clear(self):
    self.active = False
    self.confirm_frames = 0
    self.release_frames = 0
    self.target_speed = 0.0
    self.turn_distance = 0.0
    self.peak_curvature = 0.0
    self.raw_peak_curvature = 0.0
    self.required_steer_deg = 0.0
    self.yaw_excursion_rad = 0.0
    self.curvature_gradient = 0.0
    self.guard_accel = 0.0
    self.reason = "idle"

  def _geometry(self, model_msg, v_ego):
    if (len(model_msg.position.x) != ModelConstants.IDX_N
        or len(model_msg.position.y) != ModelConstants.IDX_N
        or len(model_msg.orientation.z) != ModelConstants.IDX_N):
      return None

    x = np.asarray(model_msg.position.x, dtype=float)
    y = np.asarray(model_msg.position.y, dtype=float)
    yaw = np.unwrap(np.asarray(model_msg.orientation.z, dtype=float))
    if not (np.all(np.isfinite(x)) and np.all(np.isfinite(y)) and np.all(np.isfinite(yaw))):
      return None

    dx = np.diff(x)
    dy = np.diff(y)
    ds = np.hypot(dx, dy)
    if len(ds) < 3:
      return None

    s = np.concatenate(([0.0], np.cumsum(ds)))
    s_mid = s[:-1] + 0.5 * ds
    dyaw = np.diff(yaw)
    # orientation.z is already unwrapped above; keep a final wrap guard for
    # pathological +/-pi crossings in a model output.
    dyaw = (dyaw + math.pi) % (2.0 * math.pi) - math.pi
    kappa = np.abs(dyaw) / np.maximum(ds, 0.35)

    # Reject one-segment noise. A real bend persists across adjacent model
    # samples, while a single yaw spike should not create a braking request.
    kappa_smooth = np.copy(kappa)
    for i in range(1, len(kappa) - 1):
      kappa_smooth[i] = float(np.median(kappa[i - 1:i + 2]))

    lookahead_m = min(
      float(_LOW_SPEED_TURN_MAX_LOOKAHEAD_M),
      max(18.0, float(v_ego) * float(_LOW_SPEED_TURN_LOOKAHEAD_S) + 4.0),
    )
    valid = (
      (ds >= 0.35)
      & (s_mid >= float(_LOW_SPEED_TURN_MIN_LOOKAHEAD_M))
      & (s_mid <= float(lookahead_m))
    )
    idxs = np.flatnonzero(valid)
    if len(idxs) < 3:
      return None

    peak_idx = int(idxs[np.argmax(kappa_smooth[idxs])])
    raw_peak_kappa = float(kappa_smooth[peak_idx])
    if raw_peak_kappa <= 1e-4:
      return None

    # Use sustained curvature for the actual speed target. The previous version
    # sized the entire manoeuvre around one tightest sample, which was effective
    # but over-conservative when the model briefly pinched the path at the apex.
    # The 85th percentile still tracks genuinely tight turns while ignoring a
    # lone high-curvature outlier.
    sustained_kappa = float(np.percentile(kappa_smooth[idxs], 85.0))
    peak_kappa = max(1e-4, min(raw_peak_kappa, sustained_kappa))

    steer_ratio = max(0.1, float(getattr(self.CP, "steerRatio", 15.0) or 15.0))
    wheelbase = max(0.1, float(getattr(self.CP, "wheelbase", 2.96) or 2.96))
    required_steer_deg = math.degrees(math.atan(wheelbase * peak_kappa)) * steer_ratio

    point_mask = s <= float(lookahead_m)
    if not np.any(point_mask):
      return None
    yaw_excursion = float(np.max(np.abs(yaw[point_mask] - yaw[0])))

    if (required_steer_deg < float(_LOW_SPEED_TURN_MIN_STEER_DEG)
        or yaw_excursion < float(_LOW_SPEED_TURN_MIN_YAW_RAD)):
      return None

    min_kappa_for_steer = math.tan(
      math.radians(float(_LOW_SPEED_TURN_MIN_STEER_DEG) / steer_ratio)
    ) / wheelbase
    entry_kappa = max(float(min_kappa_for_steer), 0.65 * peak_kappa)
    entry_idxs = idxs[kappa_smooth[idxs] >= entry_kappa]
    turn_distance = float(s_mid[int(entry_idxs[0])]) if len(entry_idxs) else float(s_mid[peak_idx])

    # Approximate spatial curvature gradient. Combined with the restored 0.11.1
    # lateral-jerk envelope this produces a speed ceiling for abrupt turn-in,
    # not just a constant-radius lateral-acceleration ceiling.
    grad_values = []
    for i in range(1, len(kappa_smooth)):
      ds_mid = float(s_mid[i] - s_mid[i - 1])
      if ds_mid <= 0.2 or s_mid[i] > float(lookahead_m):
        continue
      if s_mid[i] < float(_LOW_SPEED_TURN_MIN_LOOKAHEAD_M):
        continue
      grad_values.append(abs(float(kappa_smooth[i] - kappa_smooth[i - 1])) / ds_mid)
    curvature_gradient = float(np.percentile(grad_values, 75.0)) if grad_values else 0.0

    # Sharper steering requests still get a calmer target, but the first
    # version was deliberately very conservative. These values remain well
    # below the planner/VM lateral-acceleration ceiling while avoiding an
    # unnecessary crawl through ordinary tight junctions.
    comfort_lat_accel = float(np.interp(
      required_steer_deg,
      [float(_LOW_SPEED_TURN_MIN_STEER_DEG), 70.0, 120.0, 180.0],
      [2.05, 1.90, 1.70, 1.55],
    ))
    v_lat = math.sqrt(max(0.1, comfort_lat_accel) / peak_kappa)

    # Retain the raw peak as a safety backstop, but at a deliberately looser
    # lateral-accel target so one apex/path spike cannot own the whole turn.
    v_peak_backstop = math.sqrt(
      float(_LOW_SPEED_TURN_PEAK_BACKSTOP_LAT_ACCEL_MS2) / raw_peak_kappa
    )
    v_lat = min(float(v_lat), float(v_peak_backstop))

    v_jerk = float("inf")
    if curvature_gradient > 1e-5:
      raw_v_jerk = (float(_LOW_SPEED_TURN_VM_JERK_MS3) / curvature_gradient) ** (1.0 / 3.0)
      v_jerk = max(
        float(raw_v_jerk),
        float(v_lat) - float(_LOW_SPEED_TURN_MAX_JERK_SPEED_DROP_MS),
      )

    target_speed = max(
      float(_LOW_SPEED_TURN_MIN_TARGET_MS),
      min(float(v_lat), float(v_jerk)),
    )
    return (target_speed, turn_distance, peak_kappa, raw_peak_kappa,
            required_steer_deg, yaw_excursion, curvature_gradient)

  def update(self, model_msg, v_ego, enabled, driver_override=False):
    if (not bool(enabled)
        or bool(driver_override)
        or float(v_ego) < float(_LOW_SPEED_TURN_MIN_EGO_MS)
        or float(v_ego) > float(_LOW_SPEED_TURN_MAX_EGO_MS)):
      self._clear()
      return None

    geometry = self._geometry(model_msg, float(v_ego))
    if geometry is None:
      self.confirm_frames = 0
      if not self.active:
        self._clear()
        return None

      # Briefly taper an established guard instead of dropping a legitimate
      # turn request on one noisy model frame.
      self.release_frames += 1
      if self.release_frames > int(_LOW_SPEED_TURN_RELEASE_FRAMES):
        self._clear()
        return None
      taper = max(0.0, 1.0 - (self.release_frames / float(_LOW_SPEED_TURN_RELEASE_FRAMES)))
      self.guard_accel = min(float(_LOW_SPEED_TURN_MAX_ACCEL_MS2), float(self.guard_accel) * taper)
      self.reason = "release_hysteresis"
      return float(self.guard_accel)

    self.release_frames = 0
    self.confirm_frames = min(int(_LOW_SPEED_TURN_CONFIRM_FRAMES), self.confirm_frames + 1)
    (target_speed, turn_distance, peak_kappa, raw_peak_kappa, required_steer_deg,
     yaw_excursion, curvature_gradient) = geometry

    self.target_speed = float(target_speed)
    self.turn_distance = float(turn_distance)
    self.peak_curvature = float(peak_kappa)
    self.raw_peak_curvature = float(raw_peak_kappa)
    self.required_steer_deg = float(required_steer_deg)
    self.yaw_excursion_rad = float(yaw_excursion)
    self.curvature_gradient = float(curvature_gradient)

    if self.confirm_frames < int(_LOW_SPEED_TURN_CONFIRM_FRAMES) and not self.active:
      self.reason = "confirming"
      return None

    self.active = True
    self.reason = "sharp_turn"

    # Aim to be at target speed just before the high-curvature section. The
    # guard is a ceiling only: existing E2E/MPC braking may always ask for more.
    braking_distance = max(3.0, float(turn_distance) - 2.0)
    if float(v_ego) > (float(target_speed) + 0.2):
      required_accel = (
        float(target_speed) ** 2 - float(v_ego) ** 2
      ) / (2.0 * braking_distance)
    else:
      # Already at/below the calculated turn speed: permit only a gentle
      # approach acceleration so cruise cannot surge into the bend.
      required_accel = max(0.0, (float(target_speed) - float(v_ego)) / 1.5)

    self.guard_accel = float(np.clip(
      required_accel,
      float(_LOW_SPEED_TURN_MAX_DECEL_MS2),
      float(_LOW_SPEED_TURN_MAX_ACCEL_MS2),
    ))
    return float(self.guard_accel)


# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]

def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py

def get_cruise_accel(e2e, v_cruise, v_ego, a_cruise_prev, angle_steers, CP, dt, accel_coast, allow_throttle):
  max_accel = ACCEL_MAX if e2e else get_max_accel(v_ego)

  if not e2e:
    a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
    a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
    a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))
    max_accel = min(max_accel, a_x_allowed)
    if not allow_throttle:
      clipped_accel_coast = max(accel_coast, ACCEL_MIN)
      coast_limit = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [max_accel, clipped_accel_coast])
      max_accel = min(max_accel, coast_limit)

  target_accel = np.clip(v_cruise - v_ego, A_CRUISE_MIN, max_accel)
  if not e2e:
    j_cruise = np.interp(v_ego, A_CRUISE_MAX_BP, J_CRUISE_VALS)
    target_accel = float(np.clip(target_accel, a_cruise_prev - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = 0.0
    self.output_a_target = 0.0
    self.output_should_stop = False

    # Restore the 0.11.1 XNOR planner behavior that the 0.11.2 migration dropped.
    self._xnor_dec = XnorDynamicExperimentalControl(CP)
    self._xnor_dec_diag_frames = 0
    # LS2 parity deliberately bypasses XNOR DEC/release shaping. CTM V2
    # authority uses the proven 0.11.1 DEC + V232 stop-release behavior:
    # ACC recovers road speed when E2E is unnecessarily conservative, while
    # blended mode still lets the remote model own slowdowns/stops.
    try:
      from openpilot.jetlink_authority import enabled as _ls2_authority_enabled
      self._xnor_ls2_session = bool(_ls2_authority_enabled())
    except Exception:
      self._xnor_ls2_session = False
    try:
      from openpilot.jetlink_v2_authority import enabled as _v2_authority_enabled
      self._xnor_v2_session = bool(_v2_authority_enabled())
    except Exception:
      self._xnor_v2_session = False
    self._xnor_ls2_diag_frames = 0
    self._xnor_v2_diag_frames = 0
    self._xnor_release_prev_e2e_stop = False
    self._xnor_release_stop_frames = 0
    self._xnor_release_boost_frames = 0
    self._xnor_release_diag_frames = 0
    self._xnor_low_speed_turn = XnorLowSpeedSharpTurnGuard(CP)
    self._xnor_low_speed_turn_diag_frames = 0
    self._xnor_v220_diag = (
      getattr(CP, "brand", "") == "tesla"
      and os.path.exists("/data/xnor_enable_long_owner_shadow_bench")
      and not os.path.exists("/data/xnor_disable_long_owner_shadow_bench")
    )
    self._xnor_v220_diag_frames = 0

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  @staticmethod
  def parse_model(model_msg):
    if (len(model_msg.position.x) == ModelConstants.IDX_N and
        len(model_msg.velocity.x) == ModelConstants.IDX_N and
        len(model_msg.acceleration.x) == ModelConstants.IDX_N):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x)
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x)
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
    return x, v, a

  def _xnor_mpc_should_stop(self, action_t, v_ego, a_target):
    if getattr(self.CP, "brand", "") != "tesla" or not self.CP.openpilotLongitudinalControl:
      return should_stop(v_ego, a_target)

    deprecated = getattr(self.CP, "deprecated", None)
    threshold = float(getattr(deprecated, "vEgoStopping", 0.0) or 0.1) if deprecated is not None else 0.1
    if len(self.v_desired_trajectory) != len(CONTROL_N_T_IDX):
      return False
    v_target = float(np.interp(action_t, CONTROL_N_T_IDX, self.v_desired_trajectory))
    v_target_1sec = float(np.interp(action_t + 1.0, CONTROL_N_T_IDX, self.v_desired_trajectory))
    return bool(v_target < threshold and v_target_1sec < threshold)

  def update(self, sm):
    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    force_slow_decel = bool(sm['controlsState'].forceDecel)
    if force_slow_decel:
      v_cruise = 0.0

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    throttle_probs = sm['modelV2'].meta.disengagePredictions.gasPressProbs
    throttle_prob = throttle_probs[1] if len(throttle_probs) > 1 else 1.0
    self.allow_throttle = throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.a_desired = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=sm['selfdriveState'].personality)
    self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    tesla_follow_carstate = sm['carState'] if self.CP.brand == "tesla" else None
    self.mpc.update(sm['radarState'], personality=sm['selfdriveState'].personality, carstate=tesla_follow_carstate)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.a_desired

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = self._xnor_mpc_should_stop(action_t, v_ego, output_a_target_mpc)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    experimental_mode = bool(sm['selfdriveState'].experimentalMode)
    ls2_parity_active = bool(self._xnor_ls2_session and sm['modelV2'].big)
    v2_authority_active = bool(self._xnor_v2_session and sm['modelV2'].big)
    # Only LS2 is a strict planner-parity session. CTM V2 is qualified to use
    # the 0.11.1 DEC/release shaping restored in this planner.
    jetlink_parity_active = bool(ls2_parity_active)
    dec_active = bool(experimental_mode and self._xnor_dec.enabled() and not jetlink_parity_active)
    if dec_active:
      dec_mode = self._xnor_dec.update(sm, self.fcw, output_should_stop_e2e)
    else:
      dec_mode = "blended" if experimental_mode else "acc"
      if jetlink_parity_active:
        self._xnor_dec.mode = "blended"
        self._xnor_dec.reason = "v2_authority_bypass" if v2_authority_active else "ls2_parity_bypass"
        self._xnor_release_boost_frames = 0

    # 0.11.1 DEC contract: DEC changes whether E2E participates, not the
    # cruise acceleration envelope. While DEC is active, retain the 0.11.1 ACC
    # shaping (speed-dependent max accel, turn/lateral cap, coast/throttle cap,
    # and cruise jerk limiting). LS2 parity and DEC-disabled sessions keep the
    # native 0.11.2 Experimental cruise path unchanged.
    dec_cruise_shaped = bool(dec_active)
    self.a_cruise = get_cruise_accel(experimental_mode and not dec_cruise_shaped, v_cruise, v_ego,
                                     self.a_cruise, steer_angle_without_offset, self.CP, self.dt,
                                     accel_coast, self.allow_throttle)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    # 0.11.1 DEC contract: in ACC mode, E2E must not veto normal cruise/lead
    # recovery. In blended mode (or when DEC is disabled), E2E participates.
    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    if experimental_mode and (jetlink_parity_active or not self._xnor_dec.enabled() or dec_mode == "blended"):
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(stop for _, _, stop in candidates)

    # V232 release assist from 0.11.1, bounded by BOTH 0.11.2 base candidates.
    model_x, model_v, _ = self.parse_model(sm['modelV2'])
    model_3s_v = float(np.interp(3.0, T_IDXS_MPC, model_v))
    if jetlink_parity_active:
      # Do not let V232 state accumulate behind a remote-model bypass and then
      # fire on the first small-model fallback frame.
      prev_e2e_stop = False
      stop_dwell_frames = 0
      release_edge = False
      self._xnor_release_prev_e2e_stop = False
      self._xnor_release_stop_frames = 0
      self._xnor_release_boost_frames = 0
    else:
      prev_e2e_stop = bool(self._xnor_release_prev_e2e_stop)
      stop_dwell_frames = int(self._xnor_release_stop_frames)
      release_edge = bool(prev_e2e_stop and not bool(output_should_stop_e2e)
                          and stop_dwell_frames >= int(_RELEASE_STOP_MIN_FRAMES))

      if bool(output_should_stop_e2e):
        self._xnor_release_stop_frames = min(10000, stop_dwell_frames + 1)
      else:
        self._xnor_release_stop_frames = 0
      self._xnor_release_prev_e2e_stop = bool(output_should_stop_e2e)

    brake_pressed = bool(getattr(sm['carState'], 'brakePressed', False))
    gas_pressed = bool(getattr(sm['carState'], 'gasPressed', False))
    lead_present = bool(sm['radarState'].leadOne.present)
    release_forward = bool(model_3s_v >= max(float(_RELEASE_MIN_MODEL_3S_MS),
                                             float(v_ego) + float(_RELEASE_MIN_MODEL_GAIN_MS)))
    release_room = bool(float(v_cruise) >= float(v_ego) + float(_RELEASE_MIN_CRUISE_MARGIN_MS))

    if (release_edge and experimental_mode and self._xnor_dec.enabled() and not jetlink_parity_active
        and float(v_ego) <= float(_RELEASE_MAX_EGO_MS)
        and not lead_present and not bool(self.fcw)
        and not brake_pressed and not gas_pressed and not force_slow_decel
        and not bool(output_should_stop_mpc) and release_forward and release_room):
      self._xnor_release_boost_frames = int(_RELEASE_BOOST_FRAMES)
      cloudlog.info(
        f"[XNOR_V232_RELEASE] edge=1 action=arm dwell={stop_dwell_frames} "
        + f"ego={v_ego:.2f} model3s_v={model_3s_v:.2f} cruise={v_cruise:.2f}"
      )

    release_cancel = bool(
      bool(output_should_stop_e2e) or bool(output_should_stop_mpc) or lead_present or bool(self.fcw)
      or brake_pressed or gas_pressed or force_slow_decel
      or float(v_ego) > float(_RELEASE_MAX_EGO_MS) or not release_room
    )
    if self._xnor_release_boost_frames > 0:
      if release_cancel:
        self._xnor_release_boost_frames = 0
      else:
        # Exact 0.11.1 V232 behavior: the short release floor is bounded by
        # MPC's already-computed positive request. The surrounding release gates
        # still require no lead/FCW/pedal/stop and forward model/cruise room.
        mpc_positive = max(0.0, float(output_a_target_mpc))
        release_floor = min(float(_RELEASE_BOOST_FLOOR_MS2), mpc_positive)
        if release_floor > float(output_a_target):
          output_a_target = float(release_floor)
        self._xnor_release_boost_frames -= 1

    turn_guard_enabled = bool(
      experimental_mode
      and getattr(self.CP, "brand", "") == "tesla"
      and not jetlink_parity_active
    )
    turn_guard_a = self._xnor_low_speed_turn.update(
      sm['modelV2'],
      float(v_ego),
      turn_guard_enabled,
      driver_override=bool(brake_pressed or gas_pressed),
    )
    if turn_guard_a is not None:
      output_a_target = min(float(output_a_target), float(turn_guard_a))

    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    if self._xnor_low_speed_turn.active:
      self._xnor_low_speed_turn_diag_frames += 1
      if self._xnor_low_speed_turn_diag_frames % 20 == 0:
        radius_m = 1.0 / max(1e-5, float(self._xnor_low_speed_turn.peak_curvature))
        raw_radius_m = 1.0 / max(1e-5, float(self._xnor_low_speed_turn.raw_peak_curvature))
        cloudlog.info(
          f"[XNOR_LOW_SPEED_TURN] reason={self._xnor_low_speed_turn.reason} "
          + f"ego={v_ego:.2f} target={self._xnor_low_speed_turn.target_speed:.2f} "
          + f"dist={self._xnor_low_speed_turn.turn_distance:.1f} radius={radius_m:.1f} "
          + f"rawRadius={raw_radius_m:.1f} "
          + f"steerReq={self._xnor_low_speed_turn.required_steer_deg:.1f} "
          + f"yawDeg={math.degrees(self._xnor_low_speed_turn.yaw_excursion_rad):.1f} "
          + f"kGrad={self._xnor_low_speed_turn.curvature_gradient:.5f} "
          + f"guard_a={self._xnor_low_speed_turn.guard_accel:.3f} final_a={float(self.output_a_target):.3f}"
        )
    else:
      self._xnor_low_speed_turn_diag_frames = 0

    if dec_active:
      self._xnor_dec_diag_frames += 1
      if self._xnor_dec_diag_frames % 20 == 0:
        cloudlog.info(
          f"[XNOR_V230_DEC] mode={self._xnor_dec.mode} reason={self._xnor_dec.reason} "
          + f"lead={int(lead_present)} ego={v_ego:.2f} cruiseCap={v_cruise:.2f} "
          + f"urgency={self._xnor_dec.urgency:.3f} endpoint={self._xnor_dec.endpoint_x:.1f} "
          + f"expected={self._xnor_dec.expected_distance:.1f} "
          + f"standstillRelease={self._xnor_dec.standstill_release_count}/{_DEC_STANDSTILL_RELEASE_FRAMES} "
          + f"e2e_a={float(output_a_target_e2e):.3f} mpc_a={float(output_a_target_mpc):.3f} "
          + f"cruise_a={float(self.a_cruise):.3f} shaped={int(dec_cruise_shaped)} "
          + f"final_a={float(self.output_a_target):.3f}"
        )

    if ls2_parity_active:
      self._xnor_ls2_diag_frames += 1
      if self._xnor_ls2_diag_frames % 20 == 0:
        cloudlog.info(
          "[XNOR_LS2_PARITY] dec=bypassed release=bypassed "
          + f"e2e_a={float(output_a_target_e2e):.3f} mpc_a={float(output_a_target_mpc):.3f} "
          + f"cruise_a={float(self.a_cruise):.3f} shaped={int(dec_cruise_shaped)} "
          + f"final_a={float(self.output_a_target):.3f}"
        )

    if v2_authority_active:
      self._xnor_v2_diag_frames += 1
      if self._xnor_v2_diag_frames % 20 == 0:
        cloudlog.info(
          f"[XNOR_V2_AUTHORITY] dec={self._xnor_dec.mode} release={self._xnor_release_boost_frames} "
          + f"e2e_a={float(output_a_target_e2e):.3f} mpc_a={float(output_a_target_mpc):.3f} "
          + f"cruise_a={float(self.a_cruise):.3f} final_a={float(self.output_a_target):.3f}"
        )

    if self._xnor_v220_diag:
      self._xnor_v220_diag_frames += 1
      if self._xnor_v220_diag_frames % 20 == 0:
        preview_x = float(np.interp(3.0, T_IDXS_MPC, model_x))
        cloudlog.info(
          f"[XNOR_V220_PLANNER_SHADOW] experimental={int(experimental_mode)} "
          + f"lead={int(lead_present)} ego={v_ego:.2f} cruiseCap={v_cruise:.2f} "
          + f"model3s_x={preview_x:.2f} model3s_v={model_3s_v:.2f} "
          + f"e2e_a={float(output_a_target_e2e):.3f} mpc_a={float(output_a_target_mpc):.3f} "
          + f"final_a={float(self.output_a_target):.3f} "
          + f"e2e_stop={int(bool(output_should_stop_e2e))} mpc_stop={int(bool(output_should_stop_mpc))} "
          + f"final_stop={int(bool(self.output_should_stop))}"
        )

    self.a_desired = float(self.output_a_target)
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime / 1e9) - sm.logMonoTime['modelV2']
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    pm.send('longitudinalPlan', plan_send)
