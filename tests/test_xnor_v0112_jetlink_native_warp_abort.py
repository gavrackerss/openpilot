#!/usr/bin/env python3
"""Regression coverage for Jetlink native-warp cleanup on aborted prepare."""

import unittest

import numpy as np

from jetlink.openpilot.model_state import JetlinkModelState


class FakeLog:
  def exception(self, *args, **kwargs):
    pass


class FakeBuf:
  def __init__(self, size=64):
    self.data = bytearray(size)


class FakeWarp:
  def __init__(self):
    self.pending = False
    self.starts = 0
    self.waits = 0
    self.output = np.zeros((2, 6, 128, 256), dtype=np.uint8)

  def start(self, *args):
    if self.pending:
      raise RuntimeError("started twice without wait")
    self.pending = True
    self.starts += 1

  def wait(self):
    if not self.pending:
      raise RuntimeError("wait without start")
    self.pending = False
    self.waits += 1


class FailingDrain:
  def drain(self):
    raise ConnectionError("simulated Jetlink loss during prepare")


class HealthyDrain:
  def drain(self):
    pass


def state_with(warp, client):
  state = JetlinkModelState.__new__(JetlinkModelState)
  state.warp = warp
  state.client = client
  state._log = FakeLog()
  state.log_telemetry = lambda: None
  state.npy = {
    "desire": np.zeros(8, dtype=np.float32),
    "traffic_convention": np.zeros(2, dtype=np.float32),
    "action_t": np.zeros(1, dtype=np.float32),
  }
  state.prev_desire = np.zeros(8, dtype=np.float32)
  state._frame = None
  return state


class JetlinkNativeWarpAbort(unittest.TestCase):
  def setUp(self):
    self.bufs = {"img": FakeBuf(), "big_img": FakeBuf()}
    self.transforms = {
      "img": np.eye(3, dtype=np.float32),
      "big_img": np.eye(3, dtype=np.float32),
    }
    self.inputs = {
      "desire_pulse": np.zeros(8, dtype=np.float32),
      "traffic_convention": np.zeros(2, dtype=np.float32),
      "action_t": np.zeros(1, dtype=np.float32),
    }

  def test_prepare_failure_synchronizes_launched_warp_before_fallback(self):
    warp = FakeWarp()
    state = state_with(warp, FailingDrain())

    with self.assertRaisesRegex(ConnectionError, "simulated Jetlink loss"):
      state.prepare(self.bufs, self.transforms, self.inputs)

    self.assertEqual(warp.starts, 1)
    self.assertEqual(warp.waits, 1)
    self.assertFalse(warp.pending)
    self.assertIsNone(state._frame)

    # A later reconnect can immediately launch the same resident native warp.
    state.client = HealthyDrain()
    state.prepare(self.bufs, self.transforms, self.inputs)
    self.assertEqual(warp.starts, 2)
    self.assertEqual(warp.waits, 2)
    self.assertFalse(warp.pending)
    self.assertIsNotNone(state._frame)


if __name__ == "__main__":
  unittest.main(verbosity=2)
