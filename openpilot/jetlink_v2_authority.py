"""Cinque Terre V2 authority candidate for the XNOR Pixel Jetlink path.

This module is deliberately separate from the legacy LS2 authority contract.
It identifies only the exact Clarity-qualified Cinque Terre V2 ONNX and gates
activation behind V2-specific manual markers. It never creates either marker.

The model/runtime combination is not declared qualified by this source file:
V2_AUTHORITY_QUALIFIED is an operator-controlled qualification marker that
must only be present after the external parity/performance gates have passed.
"""
from __future__ import annotations

from pathlib import Path

VERSION = "ctm-v2-authority-candidate-1"
MODEL_SHA = "09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec"
MODEL_NBYTES = 766_040_736
MODEL_REF = "37bfa1413edcdc2e8844984b83727c33f81d8f46"
MODEL_HW = (128, 256)
OUTPUT_NELEM = 18452
HIDDEN_NELEM = 16384
REPLY_NELEM = 2068
PORT = 5599

ARM = Path("/data/jetlink_xnor/V2_AUTHORITY_ENABLED")
QUALIFIED = Path("/data/jetlink_xnor/V2_AUTHORITY_QUALIFIED")
PARKED_TEST = Path("/data/jetlink_xnor/CTM_PARKED_TEST_ENABLED")

REQUIRED_INPUTS = frozenset({
  "img", "big_img", "desire_pulse", "traffic_convention", "action_t", "features_buffer",
})
REQUIRED_HEADS = ("plan", "lead", "lead_prob", "road_edges", "lane_lines", "action")


def enabled() -> bool:
  """Select CTM V2 from Params while retaining its qualification safety gate."""
  from openpilot.jetlink_selection import CTM_V2, enabled as selection_enabled
  return selection_enabled(CTM_V2)


def validate_spec(spec) -> None:
  """Fail closed unless the phone presents the exact queued CTM V2 contract."""
  if spec.sha256 != MODEL_SHA:
    raise ValueError(f"Pixel engine is {spec.sha256}, expected CTM V2 {MODEL_SHA}")
  if int(spec.nbytes) != MODEL_NBYTES:
    raise ValueError(f"CTM V2 source size changed: {spec.nbytes} != {MODEL_NBYTES}")
  if int(spec.frame_skip) != 4:
    raise ValueError(f"CTM V2 frame_skip changed: {spec.frame_skip}")
  if spec.stateful:
    raise ValueError("CTM V2 authority requires the queued graph contract")
  if tuple(spec.model_hw) != MODEL_HW:
    raise ValueError(f"CTM V2 geometry changed: {spec.model_hw}")
  missing = REQUIRED_INPUTS - set(spec.input_shapes)
  if missing:
    raise ValueError(f"CTM V2 engine is missing queued inputs: {sorted(missing)}")
  if int(spec.packed_nelem) != 12:
    raise ValueError(f"CTM V2 packed scalar count changed: {spec.packed_nelem}")
  if tuple(spec.output_shapes.get("outputs", ())) != (1, OUTPUT_NELEM):
    raise ValueError(f"CTM V2 output shape changed: {spec.output_shapes.get('outputs')}")
  hidden = spec.hidden_range
  if hidden is None or hidden[1] - hidden[0] != HIDDEN_NELEM:
    raise ValueError(f"CTM V2 hidden-state slice changed: {hidden}")
  if int(spec.reply_nelem) != REPLY_NELEM:
    raise ValueError(f"CTM V2 reply length changed: {spec.reply_nelem}")
  if int(spec.warped_nbytes) != 2 * 6 * MODEL_HW[0] * MODEL_HW[1]:
    raise ValueError(f"CTM V2 warped byte count changed: {spec.warped_nbytes}")
  missing_heads = [name for name in REQUIRED_HEADS if name not in spec.output_slices]
  if missing_heads:
    raise ValueError(f"CTM V2 output slices are missing required heads: {missing_heads}")


def discover_phone() -> str:
  from openpilot.jetlink_usb_peer import discover_ls2_host
  return discover_ls2_host()


def tether_route_valid() -> bool:
  try:
    discover_phone()
    return True
  except (OSError, ConnectionError, ValueError):
    return False


def attach(small_model, cam_w: int, cam_h: int, *, runner: str = "stock"):
  if not enabled():
    return small_model
  from openpilot.jetlink_v2_native_authority import attach_v2_native
  return attach_v2_native(small_model, cam_w, cam_h, runner=runner)


def handed_over(model) -> bool:
  count = getattr(model, "handovers", None)
  if count is None:
    return False
  previous = getattr(handed_over, "_count", None)
  handed_over._count = count
  return previous is not None and previous != count


def remote_active(model) -> bool:
  return bool(getattr(model, "chestnut", False))
