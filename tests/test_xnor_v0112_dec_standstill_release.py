#!/usr/bin/env python3
"""Source-contract tests for Tesla DEC standstill release."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
PLANNER = ROOT / "openpilot/selfdrive/controls/lib/longitudinal_planner.py"


class TeslaDecStandstillRelease(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.source = PLANNER.read_text()

  def test_release_requires_consecutive_model_go_frames(self):
    self.assertIn("_DEC_STANDSTILL_RELEASE_FRAMES = 3", self.source)
    self.assertIn("self.standstill_release_count + 1", self.source)
    self.assertIn("standstill_release_confirmed = self.standstill_release_count >= _DEC_STANDSTILL_RELEASE_FRAMES", self.source)

  def test_release_is_model_driven_not_light_colour_override(self):
    self.assertIn("not bool(e2e_should_stop)", self.source)
    self.assertIn("model_accel >= _DEC_STANDSTILL_RELEASE_MIN_ACCEL_MS2", self.source)
    self.assertIn("model_3s_v >= _DEC_STANDSTILL_RELEASE_MIN_MODEL_3S_MS", self.source)
    self.assertNotIn("green_light", self.source)
    self.assertNotIn("greenArrow", self.source)

  def test_release_keeps_safety_gates(self):
    for gate in (
      "not bool(fcw)",
      "not lead_present",
      "not brake_pressed",
      "not gas_pressed",
      "not force_slow_decel",
    ):
      with self.subTest(gate=gate):
        self.assertIn(gate, self.source)

  def test_confirmed_release_bypasses_only_dec_hysteresis(self):
    self.assertIn('requested_mode, reason = "acc", "standstill_model_release"', self.source)
    self.assertIn('release_override = reason == "standstill_model_release"', self.source)
    self.assertIn('and not release_override', self.source)
    self.assertIn("MPC/cruise still provide the actual request", self.source)


if __name__ == "__main__":
  unittest.main(verbosity=2)
