#!/usr/bin/env python3
"""Regression guards for LS2 using the field-tuned CTM hold policy."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
LS2 = ROOT / "openpilot/jetlink_native_authority.py"
CTM = ROOT / "openpilot/jetlink_v2_native_authority.py"


def constant(source: str, name: str) -> str:
  match = re.search(rf"^{name}\s*=\s*([^#\n]+)", source, re.MULTILINE)
  if match is None:
    raise AssertionError(f"missing {name}")
  return match.group(1).strip()


class LS2CTMHoldPolicy(unittest.TestCase):
  def test_ls2_policy_matches_ctm_v2(self):
    ls2 = LS2.read_text()
    ctm = CTM.read_text()
    pairs = (
      ("LS2_HOLD_FRAME_S", "V2_HOLD_FRAME_S"),
      ("LS2_PROVING_MAX_POST_SETTLE_HOLDS", "V2_PROVING_MAX_POST_SETTLE_HOLDS"),
      ("LS2_PROVING_MAX_CONSECUTIVE_HOLDS", "V2_PROVING_MAX_CONSECUTIVE_HOLDS"),
      ("LS2_LIVE_HOLDS_ALLOWED", "V2_LIVE_HOLDS_ALLOWED"),
      ("LS2_PIPELINE_MAX_FRAME_LAG", "V2_PIPELINE_MAX_FRAME_LAG"),
    )
    for ls2_name, ctm_name in pairs:
      with self.subTest(ls2=ls2_name, ctm=ctm_name):
        self.assertEqual(constant(ls2, ls2_name), constant(ctm, ctm_name))

  def test_ls2_has_bounded_proving_and_live_guards(self):
    source = LS2.read_text()
    self.assertIn("class LS2JetlinkModelState(JetlinkModelState):", source)
    self.assertIn("self._ls2_proving_holds += 1", source)
    self.assertIn("self._holds_in_a_row > LS2_PROVING_MAX_CONSECUTIVE_HOLDS", source)
    self.assertIn("self._ls2_proving_holds > LS2_PROVING_MAX_POST_SETTLE_HOLDS", source)
    self.assertIn("self._holds_in_a_row >= HOLDS_IN_A_ROW", source)
    self.assertIn("len(self._holds) > LS2_LIVE_HOLDS_ALLOWED", source)
    self.assertIn("return LS2JetlinkModelState(", source)

  def test_ls2_pipeline_primes_then_reuses_finite_output(self):
    source = LS2.read_text()
    self.assertIn("if self.client.last_output is None:", source)
    self.assertIn("return super().run(bufs, transforms, inputs, after_enqueue)", source)
    self.assertIn("events = self.client.take_reply_events()", source)
    self.assertIn("self.client.drain()", source)
    self.assertIn("events.extend(self.client.take_reply_events())", source)
    self.assertIn("outputs = self._outputs(self.client.last_output)", source)
    self.assertIn("reply lag {lag_frames} frames in live LS2 pipeline", source)
    self.assertIn("self.client.unanswered", source)


if __name__ == "__main__":
  unittest.main(verbosity=2)
