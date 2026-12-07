#!/usr/bin/env python3
"""Source-contract tests for CTM V2 bounded tail-frame tolerance."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
AUTHORITY = ROOT / "openpilot/jetlink_v2_native_authority.py"
MODEL_STATE = ROOT / "jetlink/openpilot/model_state.py"


class CtmV2TailTolerance(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.authority = AUTHORITY.read_text()
    cls.model_state = MODEL_STATE.read_text()

  def test_ctm_hold_deadline_is_not_relaxed(self):
    self.assertIn("V2_HOLD_FRAME_S = 0.048", self.authority)

  def test_initial_proving_allows_only_bounded_tail_holds(self):
    self.assertIn("V2_PROVING_MAX_POST_SETTLE_HOLDS = 3", self.authority)
    self.assertIn("V2_PROVING_MAX_CONSECUTIVE_HOLDS = 2", self.authority)
    self.assertIn("self._holds_in_a_row > V2_PROVING_MAX_CONSECUTIVE_HOLDS", self.authority)
    self.assertIn("self._v2_proving_holds > V2_PROVING_MAX_POST_SETTLE_HOLDS", self.authority)

  def test_hot_recovery_allows_only_bounded_tail_holds(self):
    self.assertIn("V2_RECOVERY_MAX_POST_SETTLE_HOLDS = 3", self.authority)
    self.assertIn("V2_RECOVERY_MAX_CONSECUTIVE_HOLDS = 2", self.authority)
    self.assertIn("self._v2_shadow_consecutive_holds > V2_RECOVERY_MAX_CONSECUTIVE_HOLDS", self.authority)
    self.assertIn("self._v2_shadow_post_settle_holds > V2_RECOVERY_MAX_POST_SETTLE_HOLDS", self.authority)
    self.assertIn('self._v2_fail_shadow(BEHIND, "consecutive late recovery frames")', self.authority)
    self.assertIn('self._v2_fail_shadow(BEHIND, "too many late recovery frames")', self.authority)

  def test_recovery_still_requires_twenty_fresh_frames(self):
    self.assertIn("V2_RECOVERY_PROVE_FRAMES = 20", self.authority)
    self.assertIn("self._v2_shadow_good = 0", self.authority)
    self.assertIn("self._v2_shadow_good >= V2_RECOVERY_PROVE_FRAMES", self.authority)

  def test_shared_steady_state_limits_remain_unchanged(self):
    self.assertIn("HOLDS_IN_A_ROW = 5", self.model_state)
    self.assertIn("HOLDS_ALLOWED = 20", self.model_state)
    self.assertIn("HOLD_WINDOW = 10.0", self.model_state)


if __name__ == "__main__":
  unittest.main(verbosity=2)
