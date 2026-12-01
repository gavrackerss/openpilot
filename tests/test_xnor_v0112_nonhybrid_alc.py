#!/usr/bin/env python3
"""Regression coverage for restored Tesla automatic lane changes in all modes."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_helper import (
  DesireHelper,
  LaneChangeDirection,
  LaneChangeState,
)


class FakeParams:
  def __init__(self, *, enable_alc=True, alc_delay=2.0, hybrid=False, autopilot_disabled=False):
    self.values = {
      "TinklaEnableALC": bool(enable_alc),
      "TinklaAlcDelay": float(alc_delay),
      "TinklaHybridNativeAP": bool(hybrid),
      "TinklaAutopilotDisabled": bool(autopilot_disabled),
    }

  def get_bool(self, key, block=False):
    return bool(self.values[key])

  def get(self, key, block=False, return_default=False):
    return self.values.get(key)


def car_state(*, speed_mph=50.0, left=True, right=False, steering_pressed=False,
              steering_torque=0.0, left_blindspot=False, right_blindspot=False):
  return SimpleNamespace(
    vEgo=float(speed_mph) * CV.MPH_TO_MS,
    leftBlinker=bool(left),
    rightBlinker=bool(right),
    steeringPressed=bool(steering_pressed),
    steeringTorque=float(steering_torque),
    leftBlindspot=bool(left_blindspot),
    rightBlindspot=bool(right_blindspot),
  )


class AutomaticLaneChangeAllModes(unittest.TestCase):
  def test_indicator_auto_starts_after_configured_delay(self):
    dh = DesireHelper(params=FakeParams(enable_alc=True, alc_delay=2.0, hybrid=False))
    cs = car_state()

    with patch("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic") as monotonic:
      monotonic.return_value = 0.0
      dh.update(cs, True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.left)

      monotonic.return_value = 1.99
      dh.update(cs, True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)

      monotonic.return_value = 2.01
      dh.update(cs, True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)

  def test_comfort_tap_can_end_before_delay_and_direction_is_preserved(self):
    dh = DesireHelper(params=FakeParams(enable_alc=True, alc_delay=0.5, hybrid=False))

    with patch("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic") as monotonic:
      monotonic.return_value = 0.0
      dh.update(car_state(left=True, right=False), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.left)

      # Tesla comfort-tap pulse ends before the configured delay.
      monotonic.return_value = 0.2
      dh.update(car_state(left=False, right=False), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.left)

      monotonic.return_value = 0.51
      dh.update(car_state(left=False, right=False), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.left)

  def test_right_comfort_tap_preserves_right_direction(self):
    dh = DesireHelper(params=FakeParams(enable_alc=True, alc_delay=0.5, hybrid=False))

    with patch("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic") as monotonic:
      monotonic.return_value = 0.0
      dh.update(car_state(left=False, right=True), True, 1.0)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.right)

      monotonic.return_value = 0.6
      dh.update(car_state(left=False, right=False), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.right)

  def test_manual_torque_still_starts_immediately(self):
    dh = DesireHelper(params=FakeParams(enable_alc=True, alc_delay=2.0, hybrid=False))

    with patch("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic") as monotonic:
      monotonic.return_value = 0.0
      dh.update(car_state(), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)

      monotonic.return_value = 0.1
      dh.update(car_state(steering_pressed=True, steering_torque=2.0), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)

  def test_hybrid_flag_does_not_disable_auto_start(self):
    dh = DesireHelper(params=FakeParams(enable_alc=True, alc_delay=0.5, hybrid=True))

    with patch("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic") as monotonic:
      monotonic.return_value = 0.0
      dh.update(car_state(), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)

      monotonic.return_value = 0.51
      dh.update(car_state(), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)

  def test_hybrid_flag_preserves_comfort_tap_until_auto_start(self):
    dh = DesireHelper(params=FakeParams(enable_alc=True, alc_delay=0.5, hybrid=True))

    with patch("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic") as monotonic:
      monotonic.return_value = 0.0
      dh.update(car_state(left=False, right=True), True, 1.0)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.right)

      monotonic.return_value = 0.2
      dh.update(car_state(left=False, right=False), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.right)

      monotonic.return_value = 0.51
      dh.update(car_state(left=False, right=False), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.right)

  def test_disabled_alc_does_not_auto_start(self):
    dh = DesireHelper(params=FakeParams(enable_alc=False, alc_delay=0.1, hybrid=False))

    with patch("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic") as monotonic:
      monotonic.return_value = 0.0
      dh.update(car_state(), True, 1.0)

      monotonic.return_value = 1.0
      dh.update(car_state(), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)

  def test_blindspot_blocks_auto_start(self):
    dh = DesireHelper(params=FakeParams(enable_alc=True, alc_delay=0.1, hybrid=False))
    cs = car_state(left_blindspot=True)

    with patch("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic") as monotonic:
      monotonic.return_value = 0.0
      dh.update(cs, True, 1.0)

      monotonic.return_value = 1.0
      dh.update(cs, True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)

  def test_below_minimum_speed_does_not_enter_lane_change(self):
    dh = DesireHelper(params=FakeParams(enable_alc=True, alc_delay=0.0, hybrid=False))

    with patch("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic") as monotonic:
      monotonic.return_value = 0.0
      dh.update(car_state(speed_mph=19.0), True, 1.0)
      self.assertEqual(dh.lane_change_state, LaneChangeState.off)


if __name__ == "__main__":
  unittest.main(verbosity=2)
