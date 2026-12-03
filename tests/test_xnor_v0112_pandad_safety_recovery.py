#!/usr/bin/env python3
"""Source-contract coverage for pandad heartbeat fail-safe recovery."""

from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
HEADER = (ROOT / "openpilot/selfdrive/pandad/pandad.h").read_text()
SAFETY = (ROOT / "openpilot/selfdrive/pandad/panda_safety.cc").read_text()
PANDAD = (ROOT / "openpilot/selfdrive/pandad/pandad.cc").read_text()


def function_body(source: str, signature: str) -> str:
  start = source.index(signature)
  brace = source.index("{", start)
  depth = 0
  for i in range(brace, len(source)):
    if source[i] == "{":
      depth += 1
    elif source[i] == "}":
      depth -= 1
      if depth == 0:
        return source[brace:i + 1]
  raise AssertionError(f"unterminated function: {signature}")


class PandadSafetyRecoveryContract(unittest.TestCase):
  def test_requires_stable_healthy_samples(self):
    self.assertIn("SAFETY_RECOVERY_HEALTHY_SAMPLES = 5", HEADER)

    body = function_body(SAFETY, "void PandaSafety::observePandaStates")
    self.assertIn("if (engaged || heartbeat_lost || !all_comms_healthy)", body)
    self.assertIn("recovery_healthy_samples_ = 0;", body)
    self.assertIn("recovery_healthy_samples_++", body)
    self.assertIn("recovery_healthy_samples_ >= SAFETY_RECOVERY_HEALTHY_SAMPLES", body)

  def test_only_recovers_from_firmware_fail_safe_modes(self):
    body = function_body(SAFETY, "void PandaSafety::observePandaStates")
    self.assertIn("actual == cereal::CarParams::SafetyModel::SILENT", body)
    self.assertIn("actual == cereal::CarParams::SafetyModel::NO_OUTPUT", body)
    self.assertIn("!expected_fail_safe && actual_fail_safe", body)

    # RX-check failures remain safety faults; this recovery path must not mask them.
    self.assertNotIn("safety_rx_checks_invalid", body.lower())
    self.assertNotIn("safetyRxChecksInvalid", body)

  def test_recovery_reuses_validated_carparams_path(self):
    observe = function_body(SAFETY, "void PandaSafety::observePandaStates")
    configure = function_body(SAFETY, "void PandaSafety::configureSafetyMode")

    self.assertIn("safety_configured_ = false;", observe)
    self.assertNotIn("set_safety_model", observe)
    self.assertNotRegex(observe.lower(), r"\\bcontrols_allowed\\s*=")

    self.assertIn("fetchCarParams()", configure)
    self.assertIn("setSafetyMode(car_params)", configure)

  def test_observes_raw_silent_before_pandad_converts_to_no_output(self):
    observe_call = PANDAD.index("panda_safety.observePandaStates")
    silent_conversion = PANDAD.index(
      "health.safety_mode_pkt == (uint8_t)(cereal::CarParams::SafetyModel::SILENT)"
    )
    self.assertLess(observe_call, silent_conversion)

  def test_expected_safety_model_and_param_are_cached(self):
    set_mode = function_body(SAFETY, "void PandaSafety::setSafetyMode")
    self.assertIn("expected_safety_models_.push_back(safety_model)", set_mode)
    self.assertIn("expected_safety_params_.push_back(safety_param)", set_mode)


if __name__ == "__main__":
  unittest.main(verbosity=2)
