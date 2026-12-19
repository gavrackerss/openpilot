#!/usr/bin/env python3
"""Regression coverage for CTM V2 recovery after field-observed Jetlink churn."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from openpilot.jetlink_v2_native_authority import (
  V2_RECOVERY_FINAL_HEALTHY_CYCLES,
  V2_RECOVERY_MAX_BAD_CYCLES,
  V2_RECOVERY_MAX_CONSECUTIVE_BAD_CYCLES,
  V2_RECOVERY_MIN_HEALTHY_CYCLES,
  V2_RECOVERY_WINDOW_FRAMES,
  _v2_preload_ready,
  _v2_recovery_cycle_healthy,
  _v2_recovery_reply_healthy,
  _v2_recovery_status,
)


SOURCE = ROOT / "openpilot/jetlink_v2_native_authority.py"


class _Ahead:
  def __init__(self, *, timing=None, used=0, off=None):
    self.timing = timing
    self.used = used
    self._off = off

  def off(self):
    return self._off


class JetlinkV2Recovery(unittest.TestCase):
  def test_preload_must_finish_calibration_and_supply_a_frame(self):
    self.assertFalse(_v2_preload_ready(None))
    self.assertFalse(_v2_preload_ready(_Ahead(timing=None, used=0)))
    self.assertFalse(_v2_preload_ready(_Ahead(timing=object(), used=0)))
    self.assertFalse(_v2_preload_ready(_Ahead(timing=object(), used=1, off="unsafe rows")))
    self.assertTrue(_v2_preload_ready(_Ahead(timing=object(), used=1)))

  def test_empty_or_backlogged_cycle_breaks_recovery_streak(self):
    self.assertFalse(_v2_recovery_cycle_healthy([], 0))
    self.assertFalse(_v2_recovery_cycle_healthy([True], 2))
    self.assertFalse(_v2_recovery_cycle_healthy([True, False], 1))
    self.assertTrue(_v2_recovery_cycle_healthy([True], 1))
    self.assertTrue(_v2_recovery_cycle_healthy([True, True], 0))

  def test_reply_envelope_is_authority_shaped(self):
    self.assertTrue(_v2_recovery_reply_healthy(0.074, 37_999))
    self.assertFalse(_v2_recovery_reply_healthy(0.076, 37_000))
    self.assertFalse(_v2_recovery_reply_healthy(0.050, 38_001))

  def test_recovery_requires_durable_final_cycle_streak(self):
    status, _ = _v2_recovery_status(
      V2_RECOVERY_MIN_HEALTHY_CYCLES,
      V2_RECOVERY_MIN_HEALTHY_CYCLES,
      V2_RECOVERY_FINAL_HEALTHY_CYCLES - 1,
      0,
      0,
    )
    self.assertEqual(status, "wait")

    status, reason = _v2_recovery_status(
      V2_RECOVERY_MIN_HEALTHY_CYCLES,
      V2_RECOVERY_MIN_HEALTHY_CYCLES,
      V2_RECOVERY_FINAL_HEALTHY_CYCLES,
      0,
      0,
    )
    self.assertEqual((status, reason), ("promote", None))

  def test_recovery_rejects_bad_cycle_bursts_and_exhaustion(self):
    status, _ = _v2_recovery_status(20, 10, 0, 2, V2_RECOVERY_MAX_CONSECUTIVE_BAD_CYCLES + 1)
    self.assertEqual(status, "reject")
    status, _ = _v2_recovery_status(20, 10, 0, V2_RECOVERY_MAX_BAD_CYCLES + 1, 0)
    self.assertEqual(status, "reject")
    status, reason = _v2_recovery_status(V2_RECOVERY_WINDOW_FRAMES, 10, 0, 2, 0)
    self.assertEqual(status, "reject")
    self.assertIn("window exhausted", reason)

  def test_retired_pixel_session_is_explicitly_closed(self):
    source = SOURCE.read_text()
    start = source.index("    def _close_retired(self, retired, why: str) -> None:")
    end = source.index("\n    def _v2_start_shadow", start)
    close_retired = source[start:end]
    self.assertIn("retired.close()", close_retired)
    self.assertNotIn("if not getattr", close_retired)

  def test_failure_streak_resets_only_after_stable_authority(self):
    source = SOURCE.read_text()
    self.assertIn("time.monotonic() - self._v2_promoted_at >= V2_FAILURE_STREAK_RESET_S", source)
    self.assertIn("self._failures = 0", source)


if __name__ == "__main__":
  unittest.main(verbosity=2)
