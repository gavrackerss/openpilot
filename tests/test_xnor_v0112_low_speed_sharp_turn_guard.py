#!/usr/bin/env python3
"""Source-contract tests for XNOR low-speed sharp-turn anticipation."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
PLANNER = ROOT / "openpilot/selfdrive/controls/lib/longitudinal_planner.py"


class XnorLowSpeedSharpTurnGuardContract(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.source = PLANNER.read_text()

  def test_guard_is_low_speed_and_experimental_only(self):
    self.assertIn("_LOW_SPEED_TURN_MAX_EGO_MS = 18.0", self.source)
    self.assertIn("experimental_mode", self.source)
    self.assertIn('getattr(self.CP, "brand", "") == "tesla"', self.source)
    self.assertIn("and not jetlink_parity_active", self.source)

  def test_guard_requires_sustained_sharp_model_geometry(self):
    self.assertIn("_LOW_SPEED_TURN_MIN_STEER_DEG = 38.0", self.source)
    self.assertIn("_LOW_SPEED_TURN_MIN_YAW_RAD = math.radians(12.0)", self.source)
    self.assertIn("_LOW_SPEED_TURN_CONFIRM_FRAMES = 3", self.source)
    self.assertIn("np.median(kappa[i - 1:i + 2])", self.source)

  def test_guard_uses_vehicle_geometry_and_0111_jerk_envelope(self):
    self.assertIn('getattr(self.CP, "steerRatio", 15.0)', self.source)
    self.assertIn('getattr(self.CP, "wheelbase", 2.96)', self.source)
    self.assertIn("math.degrees(math.atan(wheelbase * peak_kappa)) * steer_ratio", self.source)
    self.assertIn("_LOW_SPEED_TURN_VM_JERK_MS3 = 3.6", self.source)
    self.assertIn("(float(_LOW_SPEED_TURN_VM_JERK_MS3) / curvature_gradient) ** (1.0 / 3.0)", self.source)

  def test_guard_uses_sustained_curvature_not_single_peak(self):
    self.assertIn("np.percentile(kappa_smooth[idxs], 85.0)", self.source)
    self.assertIn("_LOW_SPEED_TURN_PEAK_BACKSTOP_LAT_ACCEL_MS2 = 2.35", self.source)
    self.assertIn("v_peak_backstop", self.source)

  def test_jerk_can_only_trim_target_by_bounded_amount(self):
    self.assertIn("_LOW_SPEED_TURN_MAX_JERK_SPEED_DROP_MS = 2.5 * CV.MPH_TO_MS", self.source)
    self.assertIn("float(v_lat) - float(_LOW_SPEED_TURN_MAX_JERK_SPEED_DROP_MS)", self.source)

  def test_comfort_targets_are_less_conservative_but_bounded(self):
    self.assertIn("[2.05, 1.90, 1.70, 1.55]", self.source)

  def test_guard_is_bounded_and_only_reduces_existing_request(self):
    self.assertIn("_LOW_SPEED_TURN_MAX_DECEL_MS2 = -2.4", self.source)
    self.assertIn("_LOW_SPEED_TURN_MAX_ACCEL_MS2 = 0.35", self.source)
    self.assertIn("output_a_target = min(float(output_a_target), float(turn_guard_a))", self.source)

  def test_driver_override_and_model_noise_fail_open(self):
    self.assertIn("driver_override=bool(brake_pressed or gas_pressed)", self.source)
    self.assertIn("_LOW_SPEED_TURN_RELEASE_FRAMES = 8", self.source)
    self.assertIn('self.reason = "release_hysteresis"', self.source)

  def test_diagnostic_is_present(self):
    self.assertIn("[XNOR_LOW_SPEED_TURN]", self.source)
    self.assertIn("rawRadius=", self.source)


if __name__ == "__main__":
  unittest.main(verbosity=2)
