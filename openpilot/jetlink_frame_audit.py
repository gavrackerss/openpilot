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
