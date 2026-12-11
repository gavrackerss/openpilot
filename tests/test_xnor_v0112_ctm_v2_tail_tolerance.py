#!/usr/bin/env python3
"""Regression coverage for CTM V2 tail tolerance and asynchronous hot recovery."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
AUTHORITY = ROOT / "openpilot/jetlink_v2_native_authority.py"
MODEL_STATE = ROOT / "jetlink/openpilot/model_state.py"
CLIENT = ROOT / "jetlink/client.py"
JETLINK_INIT = ROOT / "jetlink/__init__.py"
JETLINK_PROTOCOL = ROOT / "jetlink/protocol.py"
JETLINK_AHEAD = ROOT / "jetlink/openpilot/ahead.py"
MODEL_D = ROOT / "openpilot/selfdrive/modeld/modeld.py"
NATIVE_AUTHORITY = ROOT / "openpilot/jetlink_native_authority.py"
JETLINK_AUTHORITY = ROOT / "openpilot/jetlink_authority.py"
CAMERA_VIEW = ROOT / "openpilot/selfdrive/ui/onroad/cameraview.py"

SPEC = importlib.util.spec_from_file_location("xnvr_ctm_v2_authority", AUTHORITY)
authority_module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(authority_module)


class CtmV2TailTolerance(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.authority = AUTHORITY.read_text()
    cls.model_state = MODEL_STATE.read_text()
    cls.client = CLIENT.read_text()
    cls.jetlink_init = JETLINK_INIT.read_text()
    cls.jetlink_protocol = JETLINK_PROTOCOL.read_text()
    cls.jetlink_ahead = JETLINK_AHEAD.read_text()
    cls.modeld = MODEL_D.read_text()
    cls.native_authority = NATIVE_AUTHORITY.read_text()
    cls.jetlink_authority = JETLINK_AUTHORITY.read_text()
    cls.camera_view = CAMERA_VIEW.read_text()

  def test_live_ctm_uses_camera_safe_46ms_budget(self):
    self.assertEqual(authority_module.V2_HOLD_FRAME_S, 0.046)

  def test_ctm_live_rolling_hold_limit_is_runtime_specific(self):
    self.assertEqual(authority_module.V2_LIVE_HOLDS_ALLOWED, 40)
    self.assertIn("len(self._holds) > V2_LIVE_HOLDS_ALLOWED", self.authority)
    self.assertIn("self._holds_in_a_row >= HOLDS_IN_A_ROW", self.authority)

  def test_initial_proving_keeps_bounded_tail_tolerance(self):
    self.assertEqual(authority_module.V2_PROVING_MAX_POST_SETTLE_HOLDS, 3)
    self.assertEqual(authority_module.V2_PROVING_MAX_CONSECUTIVE_HOLDS, 2)

  def test_live_hold_limits_are_imported(self):
    self.assertIn("HOLDS_ALLOWED,", self.authority)
    self.assertIn("HOLDS_IN_A_ROW,", self.authority)

  def test_live_stale_output_policy_is_separate_from_transport_deadline(self):
    self.assertIn("self._holds_in_a_row >= HOLDS_IN_A_ROW", self.authority)
    self.assertIn("len(self._holds) > V2_LIVE_HOLDS_ALLOWED", self.authority)
    self.assertIn("oldest in-flight request reaches the existing 200 ms link deadline", self.authority)

  def test_ctm_never_promotes_without_reusable_output(self):
    self.assertIn("blocked unprimed CTM authority", self.authority)
    self.assertIn("big.client.last_output is None", self.authority)
    self.assertIn("promotion attempted before a proved reusable CTM output existed", self.authority)

  def test_every_fresh_ctm_session_shadow_proves_before_authority(self):
    self.assertIn("control_fresh_enough = self._v2_engaged_and_fresh() or not self._in_control", self.authority)
    self.assertIn("self._v2_start_shadow()", self.authority)
    self.assertNotIn("self._v2_promote_shadow(proved=False)", self.authority)

  def test_jetlink_0104_early_preload_is_preferred_with_pipeline_fallback(self):
    self.assertIn('__version__ = \'0.10.4\'', self.jetlink_init)
    self.assertIn("class _AheadAdapter:", self.authority)
    self.assertIn("cameras = jetlink_ahead.prepare", self.authority)
    self.assertIn("def enable_live_ahead(state) -> None:", self.authority)
    self.assertIn("state.ahead = _ahead(", self.authority)
    self.assertIn("enable_live_ahead(big)", self.authority)
    self.assertIn("Keep early preload OFF during shadow proof", self.authority)
    self.assertIn("if self.ahead is not None:", self.authority)
    self.assertIn("return super().run(bufs, transforms, inputs, after_enqueue)", self.authority)
    self.assertIn("early frame preload unavailable; using one-frame CTM pipeline fallback", self.authority)
    self.assertIn("Pipeline live CTM authority one model frame behind.", self.authority)

  def test_live_pipeline_bounds_reply_age(self):
    self.assertEqual(authority_module.V2_PIPELINE_MAX_FRAME_LAG, 2)
    self.assertIn("lag_frames = max(0, self._frame_id - latest.frame_id)", self.authority)
    self.assertIn("reply lag {lag_frames} frames in live CTM pipeline", self.authority)

  def test_pipeline_fallback_never_waits_for_current_reply(self):
    self.assertIn("Never wait for this frame.", self.authority)
    self.assertIn("self.client.drain()", self.authority)
    self.assertIn("CTM V2 live pipeline has no reusable output", self.authority)
    self.assertNotIn("infer_end(", self.authority)

  def test_jetlink_0104_frame_preload_protocol_is_present(self):
    self.assertIn("FRAME_PART = 20", self.jetlink_protocol)
    self.assertIn("FRAME_PRELOADED = 1 << 3", self.jetlink_protocol)
    self.assertIn("def send_frame_part(", self.client)
    self.assertIn("self.frame_parts = bool(resp.get('frame_parts'))", self.client)
    self.assertIn("class AheadWarp(", self.jetlink_ahead)

  def test_ctm_logs_pixel_preload_capability(self):
    self.assertIn("frame_parts=%s frames_ahead=%s", self.authority)
    self.assertIn("Jetlink 0.10.4 early frame preload active", self.authority)

  def test_hot_recovery_has_separate_async_envelope(self):
    self.assertEqual(authority_module.V2_RECOVERY_MIN_FRESH_FRAMES, 20)
    self.assertEqual(authority_module.V2_RECOVERY_WINDOW_FRAMES, 30)
    self.assertEqual(authority_module.V2_RECOVERY_FINAL_FRESH_FRAMES, 5)
    self.assertEqual(authority_module.V2_RECOVERY_MAX_BAD_REPLIES, 8)
    self.assertEqual(authority_module.V2_RECOVERY_MAX_CONSECUTIVE_BAD_REPLIES, 4)
    self.assertEqual(authority_module.V2_RECOVERY_REPLY_DEADLINE_S, 0.150)
    self.assertEqual(authority_module.V2_RECOVERY_SERVER_MAX_US, 38_000)
    self.assertIn("self.client.drain()", self.authority)
    self.assertIn("self.client.take_reply_events()", self.authority)
    self.assertNotIn("infer_end(frame.seq, hold=", self.authority)

  def test_recovery_reply_envelope(self):
    self.assertTrue(authority_module._v2_recovery_reply_healthy(0.100, 35_000))
    self.assertTrue(authority_module._v2_recovery_reply_healthy(0.150, 38_000))
    self.assertFalse(authority_module._v2_recovery_reply_healthy(0.151, 35_000))
    self.assertFalse(authority_module._v2_recovery_reply_healthy(0.100, 38_001))

  def test_twenty_healthy_with_five_healthy_at_end_promotes(self):
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=24,
      fresh_frames=20,
      final_fresh_frames=5,
      bad_replies=4,
      consecutive_bad_replies=0,
    )
    self.assertEqual(status, "promote")
    self.assertIsNone(reason)

  def test_unhealthy_reply_does_not_destroy_accumulated_healthy_count(self):
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=21,
      fresh_frames=20,
      final_fresh_frames=0,
      bad_replies=1,
      consecutive_bad_replies=1,
    )
    self.assertEqual(status, "wait")
    self.assertIsNone(reason)

    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=26,
      fresh_frames=25,
      final_fresh_frames=5,
      bad_replies=1,
      consecutive_bad_replies=0,
    )
    self.assertEqual(status, "promote")
    self.assertIsNone(reason)

  def test_five_consecutive_unhealthy_replies_reject(self):
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=10,
      fresh_frames=5,
      final_fresh_frames=0,
      bad_replies=5,
      consecutive_bad_replies=5,
    )
    self.assertEqual(status, "reject")
    self.assertEqual(reason, "consecutive unhealthy recovery replies")

  def test_nine_total_unhealthy_replies_reject(self):
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=25,
      fresh_frames=16,
      final_fresh_frames=1,
      bad_replies=9,
      consecutive_bad_replies=1,
    )
    self.assertEqual(status, "reject")
    self.assertEqual(reason, "too many unhealthy recovery replies")

  def test_window_exhaustion_rejects_without_final_healthy_streak(self):
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=30,
      fresh_frames=22,
      final_fresh_frames=4,
      bad_replies=8,
      consecutive_bad_replies=0,
    )
    self.assertEqual(status, "reject")
    self.assertIn("recovery proof window exhausted", reason)

  def test_reply_metadata_support_is_nonblocking_and_session_scoped(self):
    self.assertIn("class ReplyEvent(NamedTuple)", self.client)
    self.assertIn("self._reply_events: deque[ReplyEvent]", self.client)
    self.assertIn("def take_reply_events(self) -> list[ReplyEvent]:", self.client)
    self.assertIn("self._reply_events.clear()", self.client)
    self.assertIn("self._reply_events.append(ReplyEvent(", self.client)

  def test_recovery_counts_lost_frames_as_unhealthy_and_bounds_backlog(self):
    self.assertIn("self._v2_shadow_frames_lost_seen = self.client.frames_lost", self.authority)
    self.assertIn("results = [False] * lost", self.authority)
    self.assertIn("recovery lost %d inference frame(s); counting as unhealthy", self.authority)
    self.assertNotIn('raise RuntimeError(f"CTM V2 recovery lost', self.authority)
    self.assertIn("recovery reply backlog ({shadow.client.unanswered} unanswered)", self.authority)


  def test_ui_reuses_camera_clients_instead_of_leaking_msgq_readers(self):
    self.assertIn("self._clients = {stream: VisionIpcClient", self.camera_view)
    self.assertIn("self._target_client = self._clients[stream_type]", self.camera_view)
    self.assertIn("for client in self._clients.values():", self.camera_view)
    self.assertNotIn("self._target_client = VisionIpcClient(self._name, stream_type", self.camera_view)

  def test_hot_recovery_reuses_native_qcom_warp(self):
    self.assertIn("def run_from_warped(self, warped: Tensor, inputs:", self.modeld)
    self.assertIn("return self._run_policy_from_warped(warped)", self.modeld)
    self.assertIn("def take_local_warp(self):", self.native_authority)
    self.assertIn("self._local_warp = warped", self.native_authority)
    self.assertIn("def run_from_warped(self, warped, inputs, after_enqueue=None):", self.jetlink_authority)
    self.assertIn("shared_warp = shadow.warp.take_local_warp()", self.authority)
    self.assertIn("self._small.run_from_warped(shared_warp, inputs, after_enqueue)", self.authority)

  def test_normal_resident_qcom_path_still_owns_its_warp(self):
    self.assertIn("warped = self.warp(", self.modeld)
    self.assertIn("return self._run_policy_from_warped(warped)", self.modeld)

  def test_shared_steady_state_limits_remain_unchanged(self):
    self.assertIn("HOLDS_IN_A_ROW = 5", self.model_state)
    self.assertIn("HOLDS_ALLOWED = 20", self.model_state)
    self.assertIn("HOLD_WINDOW = 10.0", self.model_state)


if __name__ == "__main__":
  unittest.main(verbosity=2)
