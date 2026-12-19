import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import json

import numpy as np

from openpilot.jetlink_frame_audit import inspect_frames, recorded_transport, validate_capture


class FrameAudit(unittest.TestCase):
  def test_ls2_recurrent_contract(self):
    from openpilot.jetlink_frame_audit import validate_ls2_states
    pairs={f'state_{i}':f'next_state_{i}' for i in range(3)}
    spec=SimpleNamespace(stateful=True,state_pairs=pairs,input_shapes={n:[1,4,32] for n in pairs},
                         output_shapes={n:[1,4,32] for n in pairs.values()})
    validate_ls2_states(spec)
    for overrides in (dict(stateful=False),dict(state_pairs=dict(list(pairs.items())[:2])),
                      dict(output_shapes={**spec.output_shapes,'next_extra':[1]}),
                      dict(output_shapes={**spec.output_shapes,'next_state_0':[1,4,31]}),
                      dict(input_shapes={**spec.input_shapes,'state_0':[1,0,32]})):
      with self.assertRaises(ValueError):
        validate_ls2_states(SimpleNamespace(**{**vars(spec),**overrides}))

  def test_single_bad_fifth_frame(self):
    baseline = np.tile(np.arange(50.), (64, 1))
    changed = baseline.copy()
    changed[4] = changed[4, ::-1]
    report = inspect_frames(changed, baseline, slice(None))
    self.assertEqual(report["first_below_099"], 4)
    self.assertEqual(report["below_099"], [4])
    self.assertEqual(len(report["frames"]), 64)

  def test_missing_and_nonfinite(self):
    for a in [[], [[np.nan]], [[np.inf]], [[1., 2.]]]:
      with self.assertRaises(ValueError):
        inspect_frames(a, [[1.]], slice(None))

  def test_recorded_transport(self):
    for udp in (False, True):
      client = SimpleNamespace(t=SimpleNamespace(datagrams=udp), deadline=.2, frame_parts=True)
      self.assertEqual(recorded_transport(client), "udp" if udp else "tcp")
      self.assertFalse(client.frame_parts)
      self.assertEqual(client.deadline, .2 if udp else .75)

  def test_capture_identity_and_integrity(self):
    with TemporaryDirectory() as tmp:
      root = Path(tmp)
      (root / "capture.json").write_text(json.dumps({"model_sha256": "ls2", "source": {"frames": 64}}))
      for stem in ("in_warped", "in_packed", "out_link", "out_ref"):
        for i in range(64):
          (root / f"{stem}_{i:03d}.npy").touch()
      validate_capture(root, "ls2", "ls2", 64)
      for engine, count in (("ctm", 64), ("ls2", 32), ("ls2", 65)):
        with self.assertRaises(ValueError):
          validate_capture(root, "ls2", engine, count)
      for name in (".incomplete", ".reference_incomplete", ".replay_incomplete"):
        (root / name).touch()
        with self.assertRaises(ValueError):
          validate_capture(root, "ls2", "ls2", 64)
        (root / name).unlink()
      (root / "out_link_004.npy").rename(root / "out_link_064.npy")
      with self.assertRaises(ValueError):
        validate_capture(root, "ls2", "ls2", 64)

  def test_scalar(self):
    row = inspect_frames([[2.]], [[3.]], slice(None))["frames"][0]
    self.assertIsNone(row["correlation"])
    self.assertEqual(row["max_abs"], 1.)


if __name__ == "__main__":
  unittest.main()
