"""Offline capture only. Use the 1.0 packed-input warp without running a policy."""
import numpy as np


class RecordedWarp:
  def __init__(self, model):
    if model.chestnut or tuple(model.vision_input_names) != ("img", "big_img"):
      raise ValueError("Expected native road and wide camera inputs")
    if model.frames.shape != (2, model.frame_copy_size) or model.frames.dtype != np.uint8:
      raise ValueError("Unexpected 1.0 frame layout")
    self.model = model

  def run_arrays(self, frame, big_frame, tfm, big_tfm):
    model = self.model
    for i, (image, matrix) in enumerate(((frame, tfm), (big_frame, big_tfm))):
      image = np.asarray(image)
      matrix = np.asarray(matrix, dtype=np.float32)
      if image.dtype != np.uint8 or image.size != model.frame_copy_size:
        raise ValueError("Incorrect padded NV12 frame size or dtype")
      if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError("Invalid camera transform")
      np.copyto(model.frames[i], image.reshape(-1))
      model.npy["tfm"][i] = matrix
    model.copy_inputs()
    warped = model.run_warp(**model.warp_inputs).numpy()
    if warped.shape != (2, 6, 128, 256) or warped.dtype != np.uint8:
      raise ValueError(f"Unqualified Jetlink layout {warped.shape} {warped.dtype}")
    return warped.copy()


class PackedWarp(RecordedWarp):
  """Offline Jetlink enqueue/wait adapter for the 1.0 packed native warp."""
  def __init__(self, model):
    super().__init__(model)
    self.output = np.empty((2, 6, 128, 256), dtype=np.uint8)
    self._pending = self._local = None

  def start_buffers(self, bufs, transforms):
    if self._pending is not None:
      raise RuntimeError("Warp still in flight")
    self._local = None
    images = [np.frombuffer(bufs[k].data, dtype=np.uint8, count=self.model.frame_copy_size)
              for k in self.model.vision_input_names]
    matrices = np.asarray([transforms[k] for k in self.model.vision_input_names], dtype=np.float32)
    if matrices.shape != (2, 3, 3) or not np.isfinite(matrices).all():
      raise ValueError("Invalid camera transforms")
    for i, image in enumerate(images):
      np.copyto(self.model.frames[i], image)
    self.model.npy['tfm'][:] = matrices
    self.model.copy_inputs()
    self._pending = self.model.run_warp(**self.model.warp_inputs)

  def wait(self):
    pending, self._pending = self._pending, None
    if pending is None:
      raise RuntimeError("No pending warp")
    value = pending.numpy()
    if value.dtype != self.output.dtype or value.shape != self.output.shape:
      raise ValueError("Unexpected Jetlink tensor")
    np.copyto(self.output, value)
    self._local = pending

  def abort(self):
    try:
      if self._pending is not None:
        self.wait()
    finally:
      self._local = None

  def take_local_warp(self):
    result, self._local = self._local, None
    return result
