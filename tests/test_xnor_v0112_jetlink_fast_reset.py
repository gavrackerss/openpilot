#!/usr/bin/env python3
"""Regression coverage for bounded Jetlink -> resident-QCOM fallback reset."""
from types import SimpleNamespace
import unittest

import numpy as np

from openpilot import jetlink_authority as authority


class FakeBuffer:
  def __init__(self, size: int):
    self.storage = bytearray([0xA5] * size)
    self.nbytes = size
    self.view_calls = []

  def is_initialized(self):
    return True

  def as_memoryview(self, *, force_zero_copy=False, no_sync=False):
    self.view_calls.append((force_zero_copy, no_sync))
    return memoryview(self.storage)


class FakeTensor:
  def __init__(self, size: int):
    self.buf = FakeBuffer(size)
    self.uop = SimpleNamespace(base=SimpleNamespace(buffer=self.buf))


class FakeSmall:
  def __init__(self):
    sizes = {
      "img_q": 4096,
      "big_img_q": 4096,
      "feat_q": 2048,
      "desire_q": 512,
    }
    self.input_queues = {name: FakeTensor(size) for name, size in sizes.items()}
    self.npy = {
      "tfm": np.ones((3, 3), dtype=np.float32),
      "big_tfm": np.ones((3, 3), dtype=np.float32),
      "prev_feat": np.ones((1, 512), dtype=np.float32),
      "desire": np.ones((8,), dtype=np.float32),
    }
    self.prev_desire = np.ones((8,), dtype=np.float32)
    self.full_frames = {"img": object()}
    self._blob_cache = {("img", 1): object()}


class JetlinkFastFallbackReset(unittest.TestCase):
  def test_prepare_caches_zero_copy_qcom_views_once(self):
    small = FakeSmall()
    prepared = authority._prepare_small_reset(small)

    self.assertEqual(set(prepared), set(authority._SMALL_RESET_QUEUES))
    for name in authority._SMALL_RESET_QUEUES:
      tensor = small.input_queues[name]
      self.assertEqual(tensor.buf.view_calls, [(True, True)])

  def test_reset_zeroes_existing_queue_storage_without_tensor_ops(self):
    small = FakeSmall()
    authority._prepare_small_reset(small)

    # Refill everything after preparation to prove reset mutates the original
    # mapped allocations rather than replacing queue Tensor objects.
    original_tensors = dict(small.input_queues)
    for tensor in small.input_queues.values():
      tensor.buf.storage[:] = bytes([0x5A]) * tensor.buf.nbytes
    for arr in small.npy.values():
      arr.fill(7)
    small.prev_desire.fill(1)

    authority._reset_small(small)

    self.assertEqual(small.input_queues, original_tensors)
    for name, tensor in small.input_queues.items():
      self.assertEqual(tensor.buf.storage, bytearray(tensor.buf.nbytes), name)
      # No extra mapping/synchronization is allowed on the emergency reset.
      self.assertEqual(tensor.buf.view_calls, [(True, True)])
    for name, arr in small.npy.items():
      self.assertTrue(np.all(arr == 0), name)
    self.assertTrue(np.all(small.prev_desire == 0))
    self.assertEqual(small.full_frames, {})
    self.assertEqual(small._blob_cache, {})

  def test_unprepared_0112_reset_fails_closed(self):
    with self.assertRaisesRegex(RuntimeError, "was not prepared"):
      authority._reset_small(FakeSmall())

  def test_missing_history_queue_fails_during_attach_preparation(self):
    small = FakeSmall()
    del small.input_queues["feat_q"]
    with self.assertRaisesRegex(RuntimeError, "history queue missing: feat_q"):
      authority._prepare_small_reset(small)


if __name__ == "__main__":
  unittest.main(verbosity=2)
