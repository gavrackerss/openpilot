#!/usr/bin/env python3
"""Regression coverage for Jetlink native-warp cleanup on aborted prepare.

This workflow intentionally has no openpilot/NumPy dependency setup. Extract
and execute the exact prepare() method from the shipped source with lightweight
fakes, mirroring the source-contract style used by the fallback-reset tests.
"""

import ast
import copy
from pathlib import Path
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
LIVE = ROOT / "jetlink/openpilot/model_state.py"


def load_prepare():
  source = LIVE.read_text()
  tree = ast.parse(source)
  cls = next(node for node in tree.body
             if isinstance(node, ast.ClassDef) and node.name == "JetlinkModelState")
  methods = [copy.deepcopy(node) for node in cls.body
             if isinstance(node, ast.FunctionDef) and node.name in ("_start_warp", "prepare")]

  # This isolated test executes only the failure path immediately after
  # client.drain(); annotations and NumPy-dependent scalar packing are never
  # evaluated. Remove annotations so the tiny CI environment needs stdlib only.
  for method in methods:
    method.returns = None
    for arg in method.args.args + method.args.kwonlyargs:
      arg.annotation = None

  harness = ast.ClassDef(
    name="Harness",
    bases=[],
    keywords=[],
    body=methods,
    decorator_list=[],
  )
  module = ast.Module(body=[harness], type_ignores=[])
  ast.fix_missing_locations(module)

  ns = {
    "time": time,
    "_address": lambda _buf: 1,
  }
  exec(compile(module, str(LIVE), "exec"), ns)
  return ns["Harness"]


Harness = load_prepare()


class FakeWarp:
  def __init__(self):
    self.pending = False
    self.starts = 0
    self.waits = 0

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


class FailingClient:
  def drain(self):
    raise ConnectionError("simulated Jetlink loss during prepare")


class JetlinkNativeWarpAbort(unittest.TestCase):
  def test_prepare_failure_synchronizes_launched_warp(self):
    state = Harness()
    state.ahead = None
    state.warp = FakeWarp()
    state.client = FailingClient()

    with self.assertRaisesRegex(ConnectionError, "simulated Jetlink loss"):
      state.prepare(
        {"img": object(), "big_img": object()},
        {"img": object(), "big_img": object()},
        {},
      )

    self.assertEqual(state.warp.starts, 1)
    self.assertEqual(state.warp.waits, 1)
    self.assertFalse(state.warp.pending)

    # Prove a later reconnect can launch the same native warp instead of
    # failing permanently with "started twice without wait()".
    state.warp.start(1, 1, object(), object())
    self.assertEqual(state.warp.starts, 2)
    self.assertTrue(state.warp.pending)
    state.warp.wait()
    self.assertFalse(state.warp.pending)

  def test_live_model_state_keeps_both_warp_entry_points(self):
    source = LIVE.read_text()
    self.assertIn("if hasattr(self.warp, 'start_buffers'):", source)
    self.assertIn("self.warp.start_buffers(bufs, transforms)", source)
    self.assertIn("self.warp.start(_address(bufs['img'])", source)

  def test_cleanup_is_failure_only_and_preserves_normal_wait(self):
    source = LIVE.read_text()
    self.assertIn("except Exception:", source)
    self.assertIn('self._log.exception("jetlink: failed to synchronize aborted camera warp")', source)
    # The active 0.10.4 path has direct waits for verification and the normal
    # current-frame path. Failure uses abort() when available, otherwise the
    # same wait callable without invoking it in the getattr expression.
    prepare = ast.get_source_segment(
      source,
      next(node for node in
           next(n for n in ast.parse(source).body
                if isinstance(n, ast.ClassDef) and n.name == "JetlinkModelState").body
           if isinstance(node, ast.FunctionDef) and node.name == "prepare"),
    )
    self.assertEqual(prepare.count("self.warp.wait()"), 2)
    self.assertIn('getattr(self.warp, "abort", self.warp.wait)()', prepare)
    self.assertIn("if early is None:\n      self.warp.wait()", prepare)


if __name__ == "__main__":
  unittest.main(verbosity=2)
