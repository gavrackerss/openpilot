#!/usr/bin/env python3
"""Regression coverage for bounded Jetlink -> resident-QCOM fallback reset."""
import ast
from pathlib import Path
from types import SimpleNamespace
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
AUTHORITY_PATH = ROOT / "openpilot/jetlink_authority.py"


class FakeCloudlog:
  def info(self, *args, **kwargs):
    pass

  def warning(self, *args, **kwargs):
    pass

  def error(self, *args, **kwargs):
    pass


def load_reset_functions():
  """Execute the actual reset functions without importing openpilot/numpy.

  The Jetlink source-contract workflow intentionally has no openpilot Python
  dependency setup. Extract only the reset constants/functions from the source
  AST so this functional test remains lightweight while exercising the exact
  implementation shipped in jetlink_authority.py.
  """
  tree = ast.parse(AUTHORITY_PATH.read_text())
  wanted_names = {
    "_SMALL_RESET_QUEUES",
    "_SMALL_RESET_CACHE",
    "_FAST_RESET_BUDGET_MS",
  }
  body = []
  for node in tree.body:
    if isinstance(node, ast.Assign):
      names = {t.id for t in node.targets if isinstance(t, ast.Name)}
      if names & wanted_names:
        body.append(node)
    elif isinstance(node, ast.FunctionDef) and node.name in {"_prepare_small_reset", "_reset_small"}:
      body.append(node)

  module = ast.Module(body=body, type_ignores=[])
  ast.fix_missing_locations(module)
  ns = {"time": time, "cloudlog": FakeCloudlog()}
  exec(compile(module, str(AUTHORITY_PATH), "exec"), ns)
  return ns


RESET = load_reset_functions()


class FakeArray:
  def __init__(self, size: int, value=1):
    self.values = [value] * size

  def fill(self, value):
    self.values[:] = [value] * len(self.values)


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
      "tfm": FakeArray(9),
      "big_tfm": FakeArray(9),
      "prev_feat": FakeArray(512),
      "desire": FakeArray(8),
    }
    self.prev_desire = FakeArray(8)
    self.full_frames = {"img": object()}
    self._blob_cache = {("img", 1): object()}


class JetlinkFastFallbackReset(unittest.TestCase):
  def test_prepare_caches_zero_copy_qcom_views_once(self):
    small = FakeSmall()
    prepared = RESET["_prepare_small_reset"](small)

    self.assertEqual(set(prepared), set(RESET["_SMALL_RESET_QUEUES"]))
    for name in RESET["_SMALL_RESET_QUEUES"]:
      tensor = small.input_queues[name]
      self.assertEqual(tensor.buf.view_calls, [(True, True)])

  def test_reset_zeroes_existing_queue_storage_without_tensor_ops(self):
    small = FakeSmall()
    RESET["_prepare_small_reset"](small)

    # Refill everything after preparation to prove reset mutates the original
    # mapped allocations rather than replacing queue Tensor objects.
    original_tensors = dict(small.input_queues)
    for tensor in small.input_queues.values():
      tensor.buf.storage[:] = bytes([0x5A]) * tensor.buf.nbytes
    for arr in small.npy.values():
      arr.fill(7)
    small.prev_desire.fill(1)

    RESET["_reset_small"](small)

    self.assertEqual(small.input_queues, original_tensors)
    for name, tensor in small.input_queues.items():
      self.assertEqual(tensor.buf.storage, bytearray(tensor.buf.nbytes), name)
      # No extra mapping/synchronization is allowed on the emergency reset.
      self.assertEqual(tensor.buf.view_calls, [(True, True)])
    for name, arr in small.npy.items():
      self.assertTrue(all(v == 0 for v in arr.values), name)
    self.assertTrue(all(v == 0 for v in small.prev_desire.values))
    self.assertEqual(small.full_frames, {})
    self.assertEqual(small._blob_cache, {})

  def test_unprepared_0112_reset_fails_closed(self):
    with self.assertRaisesRegex(RuntimeError, "was not prepared"):
      RESET["_reset_small"](FakeSmall())

  def test_missing_history_queue_fails_during_attach_preparation(self):
    small = FakeSmall()
    del small.input_queues["feat_q"]
    with self.assertRaisesRegex(RuntimeError, "history queue missing: feat_q"):
      RESET["_prepare_small_reset"](small)

  def test_source_has_no_realtime_tensor_realize_reset(self):
    source = AUTHORITY_PATH.read_text()
    self.assertNotIn("tensor.assign(0).realize()", source)
    self.assertIn("view[:] = zeros", source)
    self.assertIn("_FAST_RESET_BUDGET_MS = 50.0", source)


if __name__ == "__main__":
  unittest.main(verbosity=2)
