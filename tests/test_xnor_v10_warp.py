from types import SimpleNamespace
import unittest

import numpy as np

from openpilot.jetlink_recorded_warp import PackedWarp, RecordedWarp


class TestCapture(unittest.TestCase):
  def setUp(self):
    self.frames = np.zeros((2, 12), dtype=np.uint8)
    self.tfm = np.zeros((2, 3, 3), dtype=np.float32)
    self.output = np.zeros((2, 6, 128, 256), dtype=np.uint8)
    self.calls = []
    self.model = SimpleNamespace(chestnut=False, vision_input_names=('img', 'big_img'), frame_copy_size=12,
                                 frames=self.frames, npy={'tfm': self.tfm}, warp_inputs={'input_frame': self.frames},
                                 copy_inputs=lambda: self.calls.append('copy'), run_warp=self.run_warp)
    self.args = (np.arange(12, dtype=np.uint8), np.full(12, 42, dtype=np.uint8), np.eye(3), 2 * np.eye(3))

  def run_warp(self, input_frame):
    self.assertIs(input_frame, self.frames)
    self.calls.append('warp')
    return SimpleNamespace(numpy=lambda: self.output)

  def test_order_and_snapshot(self):
    snapshot = RecordedWarp(self.model).run_arrays(*self.args)
    self.assertEqual(self.calls, ['copy', 'warp'])
    np.testing.assert_array_equal(self.frames, self.args[:2])
    np.testing.assert_array_equal(self.tfm, self.args[2:])
    self.output.fill(1)
    self.assertFalse(snapshot.any())

  def test_reject_input(self):
    for index, bad in [(0, self.args[0][1:]), (1, np.zeros(12)), (2, np.full((3, 3), np.nan)), (3, np.eye(2))]:
      args = list(self.args)
      args[index] = bad
      with self.assertRaises(ValueError):
        RecordedWarp(self.model).run_arrays(*args)
    self.assertFalse(self.calls)

  def test_packed_lifetime(self):
    warp = PackedWarp(self.model)
    names = self.model.vision_input_names
    args = dict(zip(names, self.args[:2])), dict(zip(names, self.args[2:]))
    warp.start_buffers(*args)
    with self.assertRaises(RuntimeError):
      warp.start_buffers(*args)
    self.assertIsNone(warp.take_local_warp())
    warp.wait()
    np.testing.assert_array_equal(self.frames, self.args[:2])
    np.testing.assert_array_equal(self.tfm, self.args[2:])
    self.assertIsNotNone(warp.take_local_warp())
    self.assertIsNone(warp.take_local_warp())
    with self.assertRaises(RuntimeError):
      warp.wait()
    warp.start_buffers(*args)
    warp.abort()
    self.assertIsNone(warp.take_local_warp())
    warp.start_buffers(*args)
    warp.wait()
    with self.assertRaises(ValueError):
      warp.start_buffers(args[0], dict(args[1], img=np.zeros(2)))
    self.assertIsNone(warp.take_local_warp())
    self.assertEqual(self.calls, ['copy', 'warp'] * 3)

  def test_reject_output(self):
    self.output = self.output[:1]
    with self.assertRaises(ValueError):
      RecordedWarp(self.model).run_arrays(*self.args)


if __name__ == "__main__":
  unittest.main()
