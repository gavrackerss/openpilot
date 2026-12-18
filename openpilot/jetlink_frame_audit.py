"""Extra frame diagnostics for recorded comparisons. Keep pooled MDN checks independent."""
import numpy as np


def inspect_frames(outputs, references, head):
  if len(outputs) != len(references) or not len(outputs):
    raise ValueError("Expected paired nonempty outputs")
  rows, flagged = [], []
  for i, (left, right) in enumerate(zip(outputs, references, strict=True)):
    a, b = (np.asarray(x[head], dtype=np.float64).reshape(-1) for x in (left, right))
    if a.shape != b.shape or not a.size or not np.isfinite(a).all() or not np.isfinite(b).all():
      raise ValueError(f"Missing, mismatched or non-finite data at frame {i}")
    error = float(np.max(np.abs(a - b)))
    corr = None
    if a.size > 1 and np.ptp(a) and np.ptp(b):
      corr = float(np.corrcoef(a, b)[0, 1])
    # A scalar or flat head has no meaningful correlation. Report the absolute
    # error, leaving its tolerance to the existing small-head judgement.
    if corr is not None and corr < .99:
      flagged.append(i)
    rows.append({"index": i, "correlation": corr, "max_abs": error})
  return {"first_below_099": flagged[0] if flagged else None, "below_099": flagged, "frames": rows}


def recorded_transport(client):
  """Complete frames only. The caller already established the USB connection."""
  client.frame_parts = False
  if client.t.datagrams:
    return "udp"
  client.deadline = max(.75, client.deadline)
  return "tcp"


def validate_capture(directory, model_sha, spec_sha, count):
  """Prevent partial replay, cross-model and mixed-length parity results."""
  import json
  meta = json.loads((directory / "capture.json").read_text())
  if count < 64 or meta["source"]["frames"] != count:
    raise ValueError("Need at least 64 frames matching the capture metadata")
  if spec_sha != model_sha or meta["model_sha256"] != model_sha:
    raise ValueError("Unexpected engine for recorded comparison")
  if any((directory / marker).exists() for marker in (".incomplete", ".reference_incomplete", ".replay_incomplete")):
    raise ValueError("Capture or replay was interrupted")
  for stem in ("in_warped", "in_packed", "out_link", "out_ref"):
    expected = {f"{stem}_{i:03d}.npy" for i in range(count)}
    if {p.name for p in directory.glob(f"{stem}_*.npy")} != expected:
      raise ValueError(f"Non-contiguous or stale {stem} files")
