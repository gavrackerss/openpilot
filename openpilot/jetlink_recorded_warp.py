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
