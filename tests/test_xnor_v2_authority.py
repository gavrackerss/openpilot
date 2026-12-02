#!/usr/bin/env python3
"""Regression guards for the exact Cinque Terre V2 authority candidate."""
from __future__ import annotations

import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
AUTHORITY_PATH = ROOT / "openpilot/jetlink_v2_authority.py"
SPEC = importlib.util.spec_from_file_location("xnvr_v2_authority", AUTHORITY_PATH)
v2 = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(v2)


def valid_spec():
  return SimpleNamespace(
    sha256=v2.MODEL_SHA,
    nbytes=v2.MODEL_NBYTES,
    frame_skip=4,
    stateful=False,
    model_hw=v2.MODEL_HW,
    input_shapes={
      "img": (1, 12, 128, 256),
      "big_img": (1, 12, 128, 256),
      "desire_pulse": (1, 33, 8),
      "traffic_convention": (1, 2),
      "action_t": (1, 2),
      "features_buffer": (1, 32, 32, 512),
    },
    packed_nelem=12,
    output_shapes={"outputs": (1, v2.OUTPUT_NELEM)},
    hidden_range=(2066, 18450),
    reply_nelem=v2.REPLY_NELEM,
    warped_nbytes=2 * 6 * 128 * 256,
    output_slices={name: slice(0, 1) for name in v2.REQUIRED_HEADS},
  )


class V2AuthorityContract(unittest.TestCase):
  def test_exact_clarity_v2_identity(self):
    self.assertEqual(v2.MODEL_SHA, "09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec")
    self.assertEqual(v2.MODEL_NBYTES, 766_040_736)
    self.assertEqual(v2.MODEL_REF, "37bfa1413edcdc2e8844984b83727c33f81d8f46")
    self.assertEqual(v2.MODEL_HW, (128, 256))
    self.assertEqual(v2.REPLY_NELEM, 2068)

  def test_exact_queued_contract_accepts_and_mutations_fail_closed(self):
    base = valid_spec()
    v2.validate_spec(base)
    changes = {
      "sha256": "0" * 64,
      "nbytes": v2.MODEL_NBYTES + 1,
      "frame_skip": 1,
      "stateful": True,
      "model_hw": (256, 512),
      "packed_nelem": 11,
      "reply_nelem": 18452,
      "warped_nbytes": 1,
    }
    for field, value in changes.items():
      with self.subTest(field=field):
        spec = valid_spec()
        setattr(spec, field, value)
        with self.assertRaises(ValueError):
          v2.validate_spec(spec)

  def test_manual_markers_are_both_required_and_parked_test_blocks(self):
    old = v2.ARM, v2.QUALIFIED, v2.PARKED_TEST
    try:
      with TemporaryDirectory() as td:
        root = Path(td)
        v2.ARM = root / "V2_AUTHORITY_ENABLED"
        v2.QUALIFIED = root / "V2_AUTHORITY_QUALIFIED"
        v2.PARKED_TEST = root / "CTM_PARKED_TEST_ENABLED"
        self.assertFalse(v2.enabled())
        v2.ARM.touch()
        self.assertFalse(v2.enabled())
        v2.QUALIFIED.touch()
        self.assertTrue(v2.enabled())
        v2.PARKED_TEST.touch()
        self.assertFalse(v2.enabled())
    finally:
      v2.ARM, v2.QUALIFIED, v2.PARKED_TEST = old

  def test_native_warp_preserves_jetlink_start_wait_overlap(self):
    native = (ROOT / "openpilot/jetlink_native_authority.py").read_text()
    start_at = native.index("  def start(self, frame: int, big_frame: int, tfm, big_tfm) -> None:")
    wait_at = native.index("  def wait(self) -> None:", start_at)
    start_block = native[start_at:wait_at]
    wait_block = native[wait_at:native.index("\ndef attach_native", wait_at)]
    self.assertIn("self._start_tensors(", start_block)
    self.assertNotIn(".numpy()", start_block)
    self.assertIn("value = warped.numpy()", wait_block)
    self.assertIn("self._pending_warp", native)

  def test_v2_uses_48ms_hold_without_changing_jetlink_default(self):
    model_state = (ROOT / "jetlink/openpilot/model_state.py").read_text()
    native = (ROOT / "openpilot/jetlink_v2_native_authority.py").read_text()
    self.assertIn("HOLD_FRAME = 0.046", model_state)
    self.assertIn("V2_HOLD_FRAME_S = 0.048", native)
    self.assertIn("class V2JetlinkModelState(JetlinkModelState):", native)
    self.assertIn("return bool(V2_HOLD_FRAME_S) and self.client.last_output is not None", native)
    self.assertIn("return V2_HOLD_FRAME_S - (time.perf_counter() - frame.t0)", native)
    self.assertIn("return V2JetlinkModelState(", native)
    self.assertIn("HOLDS_IN_A_ROW = 5", model_state)
    self.assertIn("HOLDS_ALLOWED = 20", model_state)
    self.assertIn("HOLD_WINDOW = 10.0", model_state)
    self.assertIn("PROVING_FRAMES = 20", model_state)
    self.assertIn("SETTLING_FRAMES = 3", model_state)

  def test_v2_allows_one_proving_hold_without_changing_shared_policy(self):
    model_state = (ROOT / "jetlink/openpilot/model_state.py").read_text()
    native = (ROOT / "openpilot/jetlink_v2_native_authority.py").read_text()

    # Shared/LS2 proving remains zero-tolerance.
    self.assertIn("if self._frame_id <= PROVING_FRAMES:", model_state)
    self.assertIn("return f'held frame {self._frame_id} of the first {PROVING_FRAMES}'", model_state)

    # CTM V2 alone permits exactly one normal-tail hold during frames 4-20.
    self.assertIn("self._v2_proving_holds = 0", native)
    self.assertIn("self._v2_proving_holds += 1", native)
    self.assertIn("if self._v2_proving_holds <= 1:", native)
    self.assertIn("return f'held {self._v2_proving_holds} frames in the first {PROVING_FRAMES}'", native)

    # Steady-state protections remain the shared values.
    self.assertIn("if self._holds_in_a_row >= HOLDS_IN_A_ROW:", native)
    self.assertIn("if len(self._holds) > HOLDS_ALLOWED:", native)
    self.assertIn("HOLD_WINDOW", native)

  def test_v2_mid_drive_recovery_shadow_proves_before_authority(self):
    native = (ROOT / "openpilot/jetlink_v2_native_authority.py").read_text()
    adapter = (ROOT / "openpilot/jetlink_authority.py").read_text()

    self.assertIn('VERSION = "ctm-v2-native-authority-candidate-3"', native)
    self.assertIn("V2_RECOVERY_PROVE_FRAMES = 20", native)
    self.assertIn("class V2RecoveringJoiningModelState(JoiningModelState):", native)
    self.assertIn("recovery_engaged=_Control.engaged", native)
    self.assertIn("self._v2_ever_active", native)
    self.assertIn("shadow.prepare(bufs, transforms, shadow_inputs)", native)
    self.assertIn("shadow.send(False)", native)
    self.assertIn("result = self._small.run(bufs, transforms, inputs, after_enqueue)", native)
    self.assertIn("fresh = shadow.shadow_finish()", native)
    self.assertIn("if self._v2_shadow_good >= V2_RECOVERY_PROVE_FRAMES:", native)
    self.assertIn("self._v2_shadow_ready = True", native)
    self.assertIn("self._v2_promote_shadow(proved=True)", native)
    self.assertIn("return V2RecoveringJoiningModelState(", native)
    self.assertIn("_prepare_small_reset(small_model)", native)

    # Recovery must distinguish a genuinely engaged/fresh control state from
    # the base joiner's fail-closed in_control=True result on stale messages.
    self.assertIn("def engaged() -> bool:", adapter)
    self.assertIn("sm.all_alive(services) and sm.all_valid(services)", adapter)

  def test_v2_shadow_never_returns_remote_output_before_promotion(self):
    native = (ROOT / "openpilot/jetlink_v2_native_authority.py").read_text()
    shadow_start = native.index("    def _v2_run_shadow(")
    shadow_end = native.index("    def run(", shadow_start)
    shadow = native[shadow_start:shadow_end]

    # Remote prepare/send overlaps local inference, but the current frame is
    # always published from resident QCOM. Promotion is only a next-frame flag.
    self.assertIn("shadow.prepare(", shadow)
    self.assertIn("shadow.send(False)", shadow)
    self.assertIn("result = self._small.run(", shadow)
    self.assertIn("shadow.shadow_finish()", shadow)
    self.assertIn("self._v2_shadow_ready = True", shadow)
    self.assertIn("return result", shadow)
    self.assertNotIn("return shadow", shadow)

  def test_native_path_reuses_clarity_face_and_exact_v2_engine(self):
    native = (ROOT / "openpilot/jetlink_v2_native_authority.py").read_text()
    self.assertIn("ModelConstants as V2ModelConstants", native)
    self.assertIn("constants=V2ModelConstants", native)
    self.assertIn("MODEL_SHA", native)
    self.assertIn("MODEL_NBYTES", native)
    self.assertIn("fetch=True", native)
    self.assertIn("ref=MODEL_REF", native)
    self.assertIn("NativeModeldWarp", native)
    self.assertIn("JetlinkModelState", native)
    self.assertIn("JoiningModelState", native)
    self.assertIn('name="XNOR-CTM-V2-TensorG6"', native)

  def test_modeld_selects_one_remote_authority_and_conflict_fails_closed(self):
    modeld = (ROOT / "openpilot/selfdrive/modeld/modeld.py").read_text()
    self.assertIn("from openpilot import jetlink_v2_authority as _v2_authority", modeld)
    self.assertIn("ls2_enabled and v2_enabled", modeld)
    self.assertIn("retaining local stock model", modeld)
    self.assertIn("selected_authority.attach(", modeld)
    self.assertIn("jetlink_authority = selected_authority", modeld)
    self.assertIn("remote_jetlink", modeld)
    self.assertIn('action_fn = getattr(model, "get_action_from_model", get_action_from_model)', modeld)

  def test_manager_latches_v2_to_stock_modeld(self):
    manager = (ROOT / "openpilot/system/manager/process_config.py").read_text()
    self.assertIn("V2_AUTHORITY_ENABLED", manager)
    self.assertIn("V2_AUTHORITY_QUALIFIED", manager)
    self.assertIn("def jetlink_v2_requested", manager)
    self.assertIn("def jetlink_remote_requested", manager)
    self.assertIn("ls2 = jetlink_ls2_requested(started)", manager)
    self.assertIn("v2 = jetlink_v2_requested(started)", manager)
    self.assertIn("if jetlink_remote_requested(started):", manager)
    self.assertIn("return jetlink_remote_requested(started) or not is_tinygrad_model", manager)

  def test_v2_uses_dec_and_stop_release_while_ls2_keeps_parity_bypass(self):
    planner = (ROOT / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
    self.assertIn("self._xnor_v2_session", planner)
    self.assertIn("v2_authority_active = bool(self._xnor_v2_session and sm['modelV2'].big)", planner)
    self.assertIn("jetlink_parity_active = bool(ls2_parity_active)", planner)
    self.assertIn("dec_active = bool(experimental_mode and self._xnor_dec.enabled() and not jetlink_parity_active)", planner)
    self.assertIn("release_edge and experimental_mode and self._xnor_dec.enabled() and not jetlink_parity_active", planner)
    self.assertIn("[XNOR_V232_RELEASE]", planner)
    self.assertIn("[XNOR_V2_AUTHORITY] dec={self._xnor_dec.mode} release={self._xnor_release_boost_frames}", planner)
    self.assertNotIn("[XNOR_V2_AUTHORITY] dec=bypassed release=bypassed", planner)
    self.assertIn("dec_cruise_shaped = bool(dec_active)", planner)
    self.assertIn("get_cruise_accel(experimental_mode and not dec_cruise_shaped", planner)

  def test_tesla_huds_use_live_vego_and_never_fall_back_to_65mph_experimental_default(self):
    for rel in (
      "openpilot/selfdrive/ui/onroad/hud_renderer.py",
      "openpilot/selfdrive/ui/mici/onroad/hud_renderer.py",
    ):
      hud = (ROOT / rel).read_text()
      self.assertIn('live_cp = sm["carParams"]', hud)
      self.assertIn("v_ego = car_state.vEgo if is_tesla else", hud)
      self.assertIn("tesla_set_ms = float(car_state.cruiseState.speedCluster)", hud)

  def test_live_source_never_creates_authority_markers(self):
    paths = [
      ROOT / "openpilot/jetlink_v2_authority.py",
      ROOT / "openpilot/jetlink_v2_native_authority.py",
      ROOT / "openpilot/selfdrive/modeld/modeld.py",
      ROOT / "openpilot/system/manager/process_config.py",
    ]
    source = "\n".join(path.read_text() for path in paths)
    self.assertNotIn('touch("V2_AUTHORITY_ENABLED"', source)
    self.assertNotIn('touch("V2_AUTHORITY_QUALIFIED"', source)
    self.assertNotIn("V2_AUTHORITY_ENABLED.write", source)
    self.assertNotIn("V2_AUTHORITY_QUALIFIED.write", source)

  def test_legacy_ctm_authority_identity_cannot_authorise_v2(self):
    legacy = (ROOT / "migration/jetlink_adapters_legacy/jetlink_ctm_authority_gate.py").read_text()
    self.assertIn("e8d821733be15ebe9e27498bc27ad8bbbd741980ece37d77f377294010b8ff28", legacy)
    self.assertNotEqual(v2.MODEL_SHA, "e8d821733be15ebe9e27498bc27ad8bbbd741980ece37d77f377294010b8ff28")
    self.assertNotIn("CTM_AUTHORITY_QUALIFIED", AUTHORITY_PATH.read_text())


if __name__ == "__main__":
  unittest.main(verbosity=2)
