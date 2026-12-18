import unittest

import numpy as np

from openpilot.jetlink_frame_audit import inspect_frames


class FrameAudit(unittest.TestCase):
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

  def test_scalar(self):
    row = inspect_frames([[2.]], [[3.]], slice(None))["frames"][0]
    self.assertIsNone(row["correlation"])
    self.assertEqual(row["max_abs"], 1.)


if __name__ == "__main__":
  unittest.main()
