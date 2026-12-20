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
ARCHIVED = ROOT / "migration/jetlink_legacy/openpilot/model_state.py"


def load_prepare():
  source = LIVE.read_text()
  tree = ast.parse(source)
  cls = next(node for node in tree.body
             if isinstance(node, ast.ClassDef) and node.name == "JetlinkModelState")
  method = copy.deepcopy(next(node for node in cls.body
                              if isinstance(node, ast.FunctionDef) and node.name == "prepare"))

  # This isolated test executes only the failure path immediately after
  # client.drain(); annotations and NumPy-dependent scalar packing are never
  # evaluated. Remove annotations so the tiny CI environment needs stdlib only.
  method.returns = None
  for arg in method.args.args + method.args.kwonlyargs:
    arg.annotation = None

  harness = ast.ClassDef(
    name="Harness",
    bases=[],
    keywords=[],
    body=[method],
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
    state.warp = FakeWarp()
    state.client = FailingClient()
    state.ahead = None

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

  def test_live_and_preserved_model_state_keep_abort_cleanup(self):
    for path in (LIVE, ARCHIVED):
      source = path.read_text()
      self.assertIn('self._log.exception("jetlink: failed to synchronize aborted camera warp")', source)

  def test_cleanup_is_failure_only_and_preserves_normal_wait(self):
    source = LIVE.read_text()
    self.assertIn("except Exception:", source)
    self.assertIn('self._log.exception("jetlink: failed to synchronize aborted camera warp")', source)
    # One wait verifies an early frame, one cleans up an aborted native warp,
    # and one completes the normal non-preloaded path.
    prepare = ast.get_source_segment(
      source,
      next(node for node in
           next(n for n in ast.parse(source).body
                if isinstance(n, ast.ClassDef) and n.name == "JetlinkModelState").body
           if isinstance(node, ast.FunctionDef) and node.name == "prepare"),
    )
    self.assertEqual(prepare.count("self.warp.wait()"), 3)


if __name__ == "__main__":
  unittest.main(verbosity=2)
