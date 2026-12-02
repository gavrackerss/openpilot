#!/usr/bin/env python3
"""Regression tests for final-0.11.1 Tesla follow-distance parity."""
from pathlib import Path
from types import SimpleNamespace
import unittest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  get_T_FOLLOW,
  get_t_follow_from_carstate,
)


class TeslaFollowDistanceParity(unittest.TestCase):
  def test_all_legacy_stalk_positions_match_0111(self):
    for follow_distance_s in range(7):
      with self.subTest(followDistanceS=follow_distance_s):
        carstate = SimpleNamespace(followDistanceS=follow_distance_s)
        expected = 0.7 + float(follow_distance_s) * 0.2
        self.assertAlmostEqual(
          get_t_follow_from_carstate(carstate, log.LongitudinalPersonality.standard),
          expected,
          places=7,
        )

  def test_sna_or_missing_value_falls_back_to_native_personality(self):
    for carstate in (None, SimpleNamespace(), SimpleNamespace(followDistanceS=255),
                     SimpleNamespace(followDistanceS=-1), SimpleNamespace(followDistanceS=7)):
      with self.subTest(carstate=carstate):
        self.assertAlmostEqual(
          get_t_follow_from_carstate(carstate, log.LongitudinalPersonality.standard),
          get_T_FOLLOW(log.LongitudinalPersonality.standard),
          places=7,
        )

  def test_planner_only_passes_carstate_for_tesla(self):
    planner = (Path(__file__).resolve().parents[1] / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
    self.assertIn('tesla_follow_carstate = sm[\'carState\'] if self.CP.brand == "tesla" else None', planner)
    self.assertIn("carstate=tesla_follow_carstate", planner)

  def test_invalid_value_falls_back_to_native_personality(self):
    carstate = SimpleNamespace(followDistanceS="not-a-number")
    self.assertAlmostEqual(
      get_t_follow_from_carstate(carstate, log.LongitudinalPersonality.aggressive),
      get_T_FOLLOW(log.LongitudinalPersonality.aggressive),
      places=7,
    )


if __name__ == "__main__":
  unittest.main(verbosity=2)
