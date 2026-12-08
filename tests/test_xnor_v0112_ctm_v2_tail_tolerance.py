#!/usr/bin/env python3
"""Regression coverage for CTM V2 bounded tail-frame tolerance and hot recovery."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
AUTHORITY = ROOT / "openpilot/jetlink_v2_native_authority.py"
MODEL_STATE = ROOT / "jetlink/openpilot/model_state.py"

SPEC = importlib.util.spec_from_file_location("xnvr_ctm_v2_authority", AUTHORITY)
authority_module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(authority_module)


class CtmV2TailTolerance(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.authority = AUTHORITY.read_text()
    cls.model_state = MODEL_STATE.read_text()

  def test_ctm_hold_deadline_is_not_relaxed(self):
    self.assertEqual(authority_module.V2_HOLD_FRAME_S, 0.048)

  def test_initial_proving_limits_remain_unchanged(self):
    self.assertEqual(authority_module.V2_PROVING_MAX_POST_SETTLE_HOLDS, 3)
    self.assertEqual(authority_module.V2_PROVING_MAX_CONSECUTIVE_HOLDS, 2)
    self.assertIn("self._holds_in_a_row > V2_PROVING_MAX_CONSECUTIVE_HOLDS", self.authority)
    self.assertIn("self._v2_proving_holds > V2_PROVING_MAX_POST_SETTLE_HOLDS", self.authority)

  def test_hot_recovery_uses_bounded_nonconsecutive_proof(self):
    self.assertEqual(authority_module.V2_RECOVERY_MIN_FRESH_FRAMES, 20)
    self.assertEqual(authority_module.V2_RECOVERY_WINDOW_FRAMES, 30)
    self.assertEqual(authority_module.V2_RECOVERY_FINAL_FRESH_FRAMES, 5)
    self.assertEqual(authority_module.V2_RECOVERY_MAX_POST_SETTLE_HOLDS, 8)
    self.assertEqual(authority_module.V2_RECOVERY_MAX_CONSECUTIVE_HOLDS, 4)
    self.assertIn("self._v2_shadow_fresh += 1", self.authority)
    self.assertIn("self._v2_shadow_final_fresh = 0", self.authority)
    self.assertNotIn("self._v2_shadow_good", self.authority)

  def test_twenty_fresh_with_five_fresh_at_end_promotes(self):
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=24,
      fresh_frames=20,
      final_fresh_frames=5,
      holds=4,
      consecutive_holds=0,
    )
    self.assertEqual(status, "promote")
    self.assertIsNone(reason)

  def test_single_tail_does_not_destroy_accumulated_fresh_count(self):
    # The status helper receives cumulative fresh frames. A tail only resets
    # the final-fresh streak in the runtime; it does not erase fresh_frames.
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=21,
      fresh_frames=20,
      final_fresh_frames=0,
      holds=1,
      consecutive_holds=1,
    )
    self.assertEqual(status, "wait")
    self.assertIsNone(reason)

    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=26,
      fresh_frames=25,
      final_fresh_frames=5,
      holds=1,
      consecutive_holds=0,
    )
    self.assertEqual(status, "promote")
    self.assertIsNone(reason)

  def test_five_consecutive_late_frames_reject(self):
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=10,
      fresh_frames=5,
      final_fresh_frames=0,
      holds=5,
      consecutive_holds=5,
    )
    self.assertEqual(status, "reject")
    self.assertEqual(reason, "consecutive late recovery frames")

  def test_nine_total_late_frames_reject(self):
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=25,
      fresh_frames=16,
      final_fresh_frames=1,
      holds=9,
      consecutive_holds=1,
    )
    self.assertEqual(status, "reject")
    self.assertEqual(reason, "too many late recovery frames")

  def test_window_exhaustion_rejects_without_final_fresh_streak(self):
    status, reason = authority_module._v2_recovery_status(
      post_settle_frames=30,
      fresh_frames=22,
      final_fresh_frames=4,
      holds=8,
      consecutive_holds=0,
    )
    self.assertEqual(status, "reject")
    self.assertIn("recovery proof window exhausted", reason)

  def test_shared_steady_state_limits_remain_unchanged(self):
    self.assertIn("HOLDS_IN_A_ROW = 5", self.model_state)
    self.assertIn("HOLDS_ALLOWED = 20", self.model_state)
    self.assertIn("HOLD_WINDOW = 10.0", self.model_state)


if __name__ == "__main__":
  unittest.main(verbosity=2)
