#!/usr/bin/env python3
"""Static integration guard for the live XNOR 0.11.2 active-parity paths."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ActiveParityContract(unittest.TestCase):
  def test_v229_priming_and_v241_autoresume_are_in_active_opendbc(self):
    ctrl = (ROOT / "opendbc_repo/opendbc/car/tesla/carcontroller.py").read_text()
    safety = (ROOT / "opendbc_repo/opendbc/safety/modes/tesla_legacy.h").read_text()

    self.assertIn("_V229_PRIME_ACCEL = (-1.4, 1.8)", ctrl)
    self.assertIn("_V229_PRIME_JERK = (-0.46, 0.476)", ctrl)
    self.assertIn('mode = "priming"', ctrl)
    self.assertIn("def _v241_auto_resume_stalk", ctrl)
    self.assertIn("BTN_UP1", ctrl)
    self.assertIn("def _v279_manual_target_mph", ctrl)

    self.assertIn("const bool priming =", safety)
    self.assertIn("!long_allowed && !neutral && !priming", safety)
    for decoder in (
      "TESLA_LEGACY_V229_PRIME_ACCEL_RAW_MIN",
      "TESLA_LEGACY_V229_PRIME_JERK_MIN_RAW",
      "tesla_legacy_das_raw_set_speed",
      "tesla_legacy_das_raw_jerk_min",
      "tesla_legacy_das_raw_jerk_max",
    ):
      self.assertIn(decoder, safety)
    self.assertIn("TESLA_LEGACY_V229_UNOWNED_DI_CANCEL_US", safety)
    self.assertIn("original_das_control_aeb_event == 1", safety)

  def test_v234_runtime_rearm_is_connected(self):
    controls = (ROOT / "openpilot/selfdrive/controls/controlsd.py").read_text()
    for marker in (
      "_xnor_tesla_brake_long_cancelled",
      "_xnor_tesla_brake_last_press_ms",
      "TinklaAutoResumeACC",
      "XNOR_V234_AUTORESUME",
      ">= 1000",
    ):
      self.assertIn(marker, controls)
    # Auto Resume ACC now applies to both Hybrid and normal Tesla OP-long and
    # is intentionally independent of ExperimentalMode.
    latch_start = controls.index("tesla_op_long_brake_latch =")
    latch = controls[latch_start:latch_start + 2200]
    self.assertIn("self.CP.openpilotLongitudinalControl", latch)
    self.assertNotIn("self.CP.pcmCruise", latch)
    self.assertNotIn("_xnor_experimental_mode", latch)

  def test_v279_live_ui_writes_only_the_manual_param(self):
    ui = (ROOT / "openpilot/selfdrive/ui/onroad/manual_speed_limit.py").read_text()
    hud = (ROOT / "openpilot/selfdrive/ui/onroad/hud_renderer.py").read_text()
    params = (ROOT / "openpilot/common/params_keys.h").read_text()

    self.assertIn('PARAM = "XNORManualSpeedLimitMph"', ui)
    self.assertIn("CONFIRM_SECONDS = 3.0", ui)
    self.assertIn("self._params.put(PARAM, int(value))", ui)
    self.assertNotIn("sendcan", ui)
    self.assertNotIn("CANPacker", ui)
    self.assertIn("ManualSpeedLimitBar", hud)
    self.assertIn("self._manual_speed_limit_bar.render", hud)

    mici_hud = (ROOT / "openpilot/selfdrive/ui/mici/onroad/hud_renderer.py").read_text()
    mici_road = (ROOT / "openpilot/selfdrive/ui/mici/onroad/augmented_road_view.py").read_text()
    self.assertIn("ManualSpeedLimitBar", mici_hud)
    self.assertIn("self._manual_speed_limit_bar.render", mici_hud)
    self.assertIn("manual_speed_limit_contains", mici_hud)
    self.assertIn("manual_speed_limit_contains(mouse_pos)", mici_road)
    self.assertIn('"XNORManualSpeedLimitMph"', params)


  def test_v229_prime_is_preengagement_and_v231_sync_matches_0111(self):
    ctrl = (ROOT / "opendbc_repo/opendbc/car/tesla/carcontroller.py").read_text()

    prime_start = ctrl.index("def _v229_stopgo_long(")
    prime_end = ctrl.index("def update(", prime_start)
    prime = ctrl[prime_start:prime_end]
    self.assertIn("op_enabled = bool(CC.enabled)", prime)
    self.assertIn('mode = "priming"', prime)
    self.assertIn("preengage_prime=", prime)
    # 0.11.1 parity: priming is the final disengaged branch and does not require OP engagement.
    self.assertIn('else:\n      mode = "priming"', prime)

    sync_start = ctrl.index("if (not manual_active) and bool(self._v229_owner_now)")
    sync_end = ctrl.index("elif bool(self._v229_owner_now):", sync_start)
    sync = ctrl[sync_start:sync_end]
    # 0.11.1 V231 was bidirectional. Correct the target source rather than masking UP pulses.
    self.assertIn("BTN_UP2", sync)
    self.assertIn("BTN_UP1", sync)
    self.assertIn("BTN_DOWN2", sync)
    self.assertIn("BTN_DOWN1", sync)
    self.assertNotIn("blocked_upward_auto", sync)

    manual_start = ctrl.index("def _v279_manual_cruise_sync")
    manual_end = ctrl.index("def _speed_limit_sync", manual_start)
    manual = ctrl[manual_start:manual_end]
    self.assertIn("BTN_UP2", manual)
    self.assertIn("BTN_UP1", manual)
    self.assertIn("BTN_DOWN2", manual)
    self.assertIn("BTN_DOWN1", manual)

  def test_0111_v202_v231_card_bridge_is_restored(self):
    card = (ROOT / "openpilot/selfdrive/car/card.py").read_text()

    # 0.11.1 V202/V231 contract: VCruiseHelper keeps the driver's base speed,
    # while a fresh V229/LONG posted-limit target becomes the published planner
    # ceiling. This is what made 40/50/60/70 transitions bidirectional without
    # permanently collapsing the base set speed while following a lead.
    for marker in (
      "base_kph = float(self.v_cruise_helper.v_cruise_kph)",
      "self.CI.CS._xnor_op_base_set_speed_ms",
      'v229_owner = bool(getattr(getattr(self.CI, "CC", None), "_v229_owner_now", False))',
      '"v231_setsync_target_ms"',
      '"v231_setsync_mono_ms"',
      "0 <= now_ms - setsync_time <= 700",
      "CS.vCruise = min(145.0, max(0.0, effective_kph))",
      "CS.vCruiseCluster = CS.vCruise",
    ):
      self.assertIn(marker, card)

    # Do not solve this by changing the global Experimental initial speed.
    cruise = (ROOT / "openpilot/selfdrive/car/cruise.py").read_text()
    self.assertIn("V_CRUISE_INITIAL_EXPERIMENTAL_MODE = 105", cruise)
    self.assertNotIn("tesla_set_ms", cruise)

  def test_0111_hybrid_vcruise_and_legacy_di_contracts_are_restored(self):
    cruise = (ROOT / "openpilot/selfdrive/car/cruise.py").read_text()
    state = (ROOT / "opendbc_repo/opendbc/car/tesla/carstate.py").read_text()
    dbc = (ROOT / "opendbc_repo/opendbc/dbc/tesla_can.dbc").read_text()
    interface = (ROOT / "opendbc_repo/opendbc/car/tesla/interface.py").read_text()

    for marker in (
      "self.xnor_hybrid_op_longitudinal = bool(",
      'CP.brand == "tesla"',
      "CP.openpilotLongitudinalControl",
      "CP.pcmCruise",
      "if not self.CP.pcmCruise or self.xnor_hybrid_op_longitudinal:",
      "if self.CP.pcmCruise and not self.xnor_hybrid_op_longitudinal:",
    ):
      self.assertIn(marker, cruise)

    for marker in (
      'di_state.get("XNOR_DI_cruiseSetLegacy"',
      'di_state.get("XNOR_DI_digitalSpeedLegacy"',
      "_cruise_set_scale",
      "abs((2.0 * a) - b)",
      "abs((2.0 * a) - v_u)",
    ):
      self.assertIn(marker, state)

    self.assertIn('SG_ XNOR_DI_digitalSpeedLegacy : 32|8@1+ (1,0)', dbc)
    self.assertIn('SG_ XNOR_DI_cruiseSetLegacy : 48|8@1+ (1,0)', dbc)

    self.assertIn('p.get_bool("TinklaIgnoreStockAeb")', interface)
    self.assertIn("ret.deprecated.vEgoStopping = 0.1", interface)
    self.assertIn("ret.deprecated.vEgoStarting = 0.1", interface)
    self.assertIn("ret.deprecated.stoppingDecelRate = 0.3", interface)

  def test_0111_legacy_hud_overlay_wire_behavior_is_restored(self):
    ctrl = (ROOT / "opendbc_repo/opendbc/car/tesla/carcontroller.py").read_text()
    teslacan = (ROOT / "opendbc_repo/opendbc/car/tesla/teslacan_legacy.py").read_text()
    safety = (ROOT / "opendbc_repo/opendbc/safety/modes/tesla_legacy.h").read_text()

    self.assertIn("_ALLOW_LEGACY_HUD_WARNING_OVERLAY = True", ctrl)
    self.assertIn('"DAS_lssState": 4', teslacan)
    self.assertNotIn('"DAS_csaState": 2', teslacan)
    # Safety overlay masks/cadence remain the proven 0.11.1 values.
    self.assertIn("{0x399, 2, 0, 8, 500000U, 0x00F8031FU, 0xFF3FFFF0U", safety)
    self.assertIn("{0x389, 2, 0, 8, 500000U, 0x00F0FF3CU, 0xFFFF3FFFU", safety)

  def test_0111_steering_and_fallback_toggle_behavior_is_restored(self):
    ctrl = (ROOT / "opendbc_repo/opendbc/car/tesla/carcontroller.py").read_text()
    values = (ROOT / "opendbc_repo/opendbc/car/tesla/values.py").read_text()
    safety = (ROOT / "opendbc_repo/opendbc/safety/modes/tesla_legacy.h").read_text()

    self.assertIn("from opendbc.car.lateral import apply_std_steer_angle_limits", ctrl)
    self.assertIn("apply_std_steer_angle_limits(", ctrl)
    self.assertNotIn("apply_steer_angle_limits_vm(", ctrl)
    self.assertIn("CarControllerParams.LEGACY_ANGLE_LIMITS", ctrl)

    self.assertIn("ANGLE_LIMITS: AngleSteeringLimitsVM", values)
    self.assertIn("LEGACY_ANGLE_LIMITS: AngleSteeringLimits", values)
    self.assertIn("([0., 5., 15.], [11.5, 11.0, 4.6])", values)
    self.assertIn("([0., 5., 15.], [11.5, 11.5, 6.2])", values)
    self.assertIn("_UNITY_2B9_OVERLAY_TEMPLATE = True", ctrl)
    self.assertIn("_GTW_TX_AUTOPILOT2_BUS2 = True", ctrl)

    # Panda retains the same independent VM safety backstop used in 0.11.1.
    self.assertIn("steer_angle_cmd_checks_vm", safety)
    self.assertIn(".steer_ratio = 16.5f", safety)
    self.assertIn(".wheelbase = 2.96f", safety)

  def test_0111_dec_release_and_stopping_behavior_are_restored(self):
    planner = (ROOT / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
    longcontrol = (ROOT / "openpilot/selfdrive/controls/lib/longcontrol.py").read_text()

    for marker in (
      "class XnorDynamicExperimentalControl:",
      "_DEC_ENTER_URGENCY = 0.24",
      "_DEC_EXIT_URGENCY = 0.12",
      "model_should_stop",
      "cruise_recovery",
      "XNOR_V230_DEC",
      "_RELEASE_BOOST_FLOOR_MS2 = 0.45",
      "XNOR_V232_RELEASE",
      "def _xnor_mpc_should_stop(",
      'getattr(deprecated, "vEgoStopping"',
      "v_target_1sec",
      "_xnor_v220_diag",
    ):
      self.assertIn(marker, planner)

    self.assertIn("mpc_positive = max(0.0, float(output_a_target_mpc))", planner)
    self.assertIn("release_floor = min(float(_RELEASE_BOOST_FLOOR_MS2), mpc_positive)", planner)
    self.assertNotIn("release_ceiling = max(0.0, min(float(output_a_target_mpc), float(self.a_cruise)))", planner)

    self.assertIn("_xnor_stopping_decel_rate", longcontrol)
    self.assertIn('getattr(deprecated, "stoppingDecelRate"', longcontrol)
    self.assertIn("output_accel -= self._xnor_stopping_decel_rate * DT_CTRL", longcontrol)




  def test_0111_dec_cruise_shaping_and_tesla_hud_speed_are_restored(self):
    planner = (ROOT / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
    hud = (ROOT / "openpilot/selfdrive/ui/onroad/hud_renderer.py").read_text()
    mici_hud = (ROOT / "openpilot/selfdrive/ui/mici/onroad/hud_renderer.py").read_text()

    # DEC-active Tesla sessions use the 0.11.1 ACC envelope even though
    # Experimental Mode is enabled. LS2/DEC-disabled paths keep native 0.11.2.
    self.assertIn("dec_cruise_shaped = bool(dec_active)", planner)
    self.assertIn("get_cruise_accel(experimental_mode and not dec_cruise_shaped", planner)
    self.assertIn("max_accel = ACCEL_MAX if e2e else get_max_accel(v_ego)", planner)
    self.assertIn("a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))", planner)
    self.assertIn("target_accel = float(np.clip(target_accel, a_cruise_prev - j_cruise * dt, a_cruise_prev + j_cruise * dt))", planner)

    for source in (hud, mici_hud):
      self.assertIn('live_cp = sm["carParams"]', source)
      self.assertIn("tesla_set_ms = float(car_state.cruiseState.speedCluster)", source)
      self.assertIn("v_ego = car_state.vEgo if is_tesla else", source)

  def test_tesla_typed_settings_and_live_hud_sources_are_used(self):
    panel = (ROOT / "openpilot/selfdrive/ui/layouts/settings/tesla.py").read_text()
    hud = (ROOT / "openpilot/selfdrive/ui/onroad/hud_renderer.py").read_text()
    mici_hud = (ROOT / "openpilot/selfdrive/ui/mici/onroad/hud_renderer.py").read_text()
    desire = (ROOT / "openpilot/selfdrive/controls/lib/desire_helper.py").read_text()

    for key in (
      "TinklaFollowDistance",
      "TinklaHandsOnLevel",
      "TinklaRadarOffset",
      "TinklaSpeedLimitOffset",
      "TinklaAlcDelay",
    ):
      self.assertIn(f'self._params.put("{key}", float(', panel)

    for source in (hud, mici_hud):
      self.assertIn('live_cp = sm["carParams"]', source)
      self.assertIn("tesla_set_ms = float(car_state.cruiseState.speedCluster)", source)
      self.assertIn("v_ego = car_state.vEgo if is_tesla else", source)

    self.assertIn("auto_tap_latched = bool(", desire)
    self.assertIn("if one_blinker:", desire)
    self.assertIn("if below_lane_change_speed or (not one_blinker and not auto_tap_latched):", desire)
    self.assertNotIn("_xnor_hybrid_native_ap", desire)
    self.assertNotIn('get_bool("TinklaHybridNativeAP")', desire)

  def test_final_0111_tesla_settings_are_live_controls_not_read_only_rows(self):
    panel = (ROOT / "openpilot/selfdrive/ui/layouts/settings/tesla.py").read_text()

    for key in (
      "TinklaAdjustAccWithSpeedLimit",
      "VisionSpeedLimitDetection",
      "TinklaSpeedLimitUseRelative",
      "TinklaEnableALC",
      "TinklaUseTeslaRadarUpsideDown",
      "TinklaTeslaRadarIgnoreSGUError",
      "TinklaIgnoreStockAeb",
      "TinklaAutopilotDisabled",
      "TinklaHybridNativeAP",
      "TinklaAutosteer247Test",
      "XnorTeslaVirtualTorqueBlending",
      "TinklaDisableStartStopSounds",
      "TinklaDisablePromptSounds",
    ):
      self.assertIn(key, panel)
    self.assertIn("toggle_item(", panel)
    # The settings table passes mutual-exclusion keys positionally into _toggle().
    # Lock both directions of the final 0.11.1 contract without depending on call syntax.
    self.assertIn('"TinklaAutopilotDisabled", "TinklaHybridNativeAP"', panel)
    self.assertIn('"TinklaHybridNativeAP", "TinklaAutopilotDisabled"', panel)
    self.assertIn("if state and exclusive_key is not None:", panel)
    self.assertIn("self._params.put_bool(exclusive_key, False)", panel)

    for key in (
      "TinklaFollowDistance",
      "TinklaHandsOnLevel",
      "TinklaRadarOffset",
      "TinklaSpeedLimitOffset",
      "TinklaAlcDelay",
    ):
      self.assertIn(key, panel)
    self.assertIn("MultiOptionDialog", panel)

    self.assertNotIn("Saved preference only", panel)
    self.assertNotIn("Independent lateral engagement and auto-resume are not active", panel)


  def test_final_0111_v275_shadow_predicate_is_preserved(self):
    processes = (ROOT / "openpilot/system/manager/process_config.py").read_text()
    start = processes.index("def tesla_v275_shadow(")
    end = processes.index("\ndef ", start + 10)
    predicate = processes[start:end]
    self.assertIn('getattr(CP, "brand", "") == "tesla"', predicate)
    self.assertIn('not params.get_bool("VisionSpeedLimitDetection")', predicate)
    self.assertIn('os.path.isfile("/data/V275_Shadow/ENABLED")', predicate)


  def test_0111_post_update_behavior_is_restored_in_0112_lifecycle(self):
    ctrl = (ROOT / "opendbc_repo/opendbc/car/tesla/carcontroller.py").read_text()
    state = (ROOT / "opendbc_repo/opendbc/car/tesla/carstate.py").read_text()

    # 0.11.1 CarInterface.post_update ran HSO with latActive, actuators and the
    # CarState frame. 0.11.2 has no post_update hook, so CarController must run
    # the unchanged state machine before its lateral-authority decision.
    for marker in (
      "CS.hso_controller.update_stat(",
      'bool(getattr(CC, "latActive", False))',
      'int(getattr(CS, "_param_frame", self.frame))',
    ):
      self.assertIn(marker, ctrl)

    # The same 0.11.1 post_update kept the last valid modelV2 lane/path sample
    # for the legacy IC lane overlay.
    for marker in (
      "self.ic_model_data = None",
      '"lane_probs": tuple(float(v) for v in model_v2.laneLineProbs)',
      '"position_x": tuple(float(v) for v in model_v2.position.x)',
      '"position_y": tuple(float(v) for v in model_v2.position.y)',
    ):
      self.assertIn(marker, state)

    # ALC uses the delayed steering nudge after preLaneChange in every Tesla
    # mode. The saved Hybrid preference must not suppress the ALC trigger.
    for marker in (
      "def _apply_legacy_alc_engagement_nudge",
      'getattr(self, "alca_need_engagement", False)',
      "ret.steeringPressed = True",
      "ret.steeringTorque = 2.0",
      "ret.steeringTorque = -2.0",
    ):
      self.assertIn(marker, state)
    nudge_start = state.index("def _apply_legacy_alc_engagement_nudge")
    nudge_end = state.index("def _update_native_alc_state", nudge_start)
    self.assertNotIn("self.hybrid_native_ap", state[nudge_start:nudge_end])

  def test_0111_di_prime_and_set_transition_support_are_pinned(self):
    ctrl = (ROOT / "opendbc_repo/opendbc/car/tesla/carcontroller.py").read_text()
    state = (ROOT / "opendbc_repo/opendbc/car/tesla/carstate.py").read_text()
    safety = (ROOT / "opendbc_repo/opendbc/safety/modes/tesla_legacy.h").read_text()

    # Paired GTW MITM was enabled in the working 0.11.1 tree. Both halves must
    # stay together or DI/AP availability changes before OP engagement.
    self.assertIn("_GTW_TX_AUTOPILOT2_BUS2 = True", ctrl)
    self.assertIn("#define TESLA_LEGACY_MITM_BLOCK_STOCK_GTW 1", safety)

    # Hold the real legacy DI SET through transient DI state transitions; this
    # is what prevents a transient decode from becoming a bogus V231 target.
    self.assertIn('trusted_cruise_set = str(src).startswith(("DI_cruiseSet", "XNOR_DI_cruiseSetLegacy"))', state)
    self.assertIn("self._last_valid_stock_cruise_set_speed_ms", state)
    self.assertIn("self._cruise_set_hold_src", state)

    # Pre-engagement V229 priming remains independent of CC.enabled.
    prime_start = ctrl.index("def _v229_stopgo_long(")
    prime_end = ctrl.index("def update(", prime_start)
    prime = ctrl[prime_start:prime_end]
    self.assertIn('else:\n      mode = "priming"', prime)
    self.assertIn("set_kph = _V229_ACC_STATE_ON, 0.0".replace("set_kph = ", "acc_state, set_kph = "), prime)


if __name__ == "__main__":
  unittest.main(verbosity=2)
