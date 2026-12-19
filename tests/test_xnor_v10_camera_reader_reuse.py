"""Prove camera view changes reuse a fixed VisionIPC reader pool."""

from __future__ import annotations

import ast
import copy
from enum import IntEnum
from pathlib import Path
from types import SimpleNamespace as NS
import unittest


ROOT = Path(__file__).resolve().parents[1]
CAMERA_VIEW = ROOT / "openpilot/selfdrive/ui/onroad/cameraview.py"


class VisionStreamType(IntEnum):
  NARROW = 0
  WIDE = 1
  CABIN = 2
  MAP = 3


class FakeClient:
  created = 0

  def __init__(self, name, stream, conflate):
    self.name = name
    self.stream = stream
    self.conflate = conflate
    self.receives = 0
    type(self).created += 1

  def recv(self, timeout_ms=0):
    self.receives += 1


class Widget:
  pass


class FakeUiState:
  def __init__(self):
    self.callbacks = []
    self.onroad = False

  def add_offroad_transition_callback(self, callback):
    self.callbacks.append(callback)

  def is_onroad(self):
    return self.onroad


def load_camera_view():
  tree = ast.parse(CAMERA_VIEW.read_text())
  source_class = next(node for node in tree.body
                      if isinstance(node, ast.ClassDef) and node.name == "CameraView")
  methods = [copy.deepcopy(node) for node in source_class.body
             if isinstance(node, ast.FunctionDef) and node.name in
             ("__init__", "_offroad_transition", "switch_stream", "close")]
  cls = ast.ClassDef(name="CameraView", bases=[ast.Name(id="Widget", ctx=ast.Load())],
                     keywords=[], body=methods, decorator_list=[])
  module = ast.Module(body=[cls], type_ignores=[])
  ast.fix_missing_locations(module)
  ui_state = FakeUiState()
  env = {
    "Widget": Widget,
    "VisionStreamType": VisionStreamType,
    "VisionIpcClient": FakeClient,
    "VisionBuf": object,
    "ui_state": ui_state,
    "cloudlog": NS(debug=lambda *args, **kwargs: None),
    "rl": NS(Color=object),
  }
  exec(compile(module, str(CAMERA_VIEW), "exec"), env)
  return env["CameraView"], ui_state


class CameraReaderReuse(unittest.TestCase):
  def setUp(self):
    FakeClient.created = 0

  def test_switches_and_drive_transition_reuse_fixed_reader_pool(self):
    camera_view, ui_state = load_camera_view()
    view = camera_view("camerad", VisionStreamType.NARROW)

    self.assertEqual(FakeClient.created, len(VisionStreamType))
    original_clients = dict(view._clients)
    self.assertEqual(len(ui_state.callbacks), 1)

    for _ in range(100):
      view.switch_stream(VisionStreamType.WIDE)
      view.switch_stream(VisionStreamType.NARROW)

    self.assertEqual(FakeClient.created, len(VisionStreamType))
    self.assertEqual(view._clients, original_clients)

    view.frame = object()
    ui_state.onroad = True
    view._offroad_transition()
    self.assertIsNone(view.frame)
    self.assertEqual(FakeClient.created, len(VisionStreamType))
    self.assertTrue(all(client.receives == 1 for client in original_clients.values()))

    view.close()
    self.assertEqual(view._clients, {})

  def test_stream_switch_never_constructs_a_reader(self):
    tree = ast.parse(CAMERA_VIEW.read_text())
    camera_view = next(node for node in tree.body
                       if isinstance(node, ast.ClassDef) and node.name == "CameraView")
    switch = next(node for node in camera_view.body
                  if isinstance(node, ast.FunctionDef) and node.name == "switch_stream")
    constructors = [node for node in ast.walk(switch)
                    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                    and node.func.id == "VisionIpcClient"]
    self.assertEqual(constructors, [])


if __name__ == "__main__":
  unittest.main(verbosity=2)
