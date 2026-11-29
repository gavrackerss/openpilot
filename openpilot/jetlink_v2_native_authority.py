#!/usr/bin/env python3
"""Native Jetlink authority adapter for exact Cinque Terre V2.

Camera preprocessing remains on the comma and reuses this checkout's compiled
0.11.2 QCOM warp. The Pixel executes only the CTM V2 policy. Zoompilot's
JetlinkModelState and JoiningModelState own history, timing, holds, demotion
and fallback, matching the Clarity/Zoom architecture.
"""
from __future__ import annotations

import time

VERSION = "ctm-v2-native-authority-candidate-2"
V2_HOLD_FRAME_S = 0.048


def _clarity_v2_model_face():
  """Reproduce Clarity's large-model face instead of generic Stock().model_face()."""
  from jetlink.openpilot.interface import ModelFace
  from openpilot.selfdrive.modeld.constants import ModelConstants
  from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS, LONG_SMOOTH_SECONDS, get_action_from_model
  from openpilot.selfdrive.modeld.parse_model_outputs import Parser
  from openpilot.sunnypilot.modeld_v2.constants import ModelConstants as V2ModelConstants
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

  return ModelFace(
    parser=Parser,
    frame_size=lambda w, h: get_nv12_info(w, h)[3],
    desire_len=ModelConstants.DESIRE_LEN,
    constants=V2ModelConstants,
    lat_smooth_seconds=LAT_SMOOTH_SECONDS,
    long_smooth_seconds=LONG_SMOOTH_SECONDS,
    get_action_from_model=get_action_from_model,
  )


def attach_v2_native(small_model, cam_w: int, cam_h: int, *, runner: str = "stock"):
  """Stage exact CTM V2 with the resident stock QCOM model as fallback."""
  from jetlink.client import JetlinkClient
  from jetlink.openpilot.joining import JoiningModelState
  from jetlink.openpilot.model_state import JetlinkModelState
  from openpilot.common.swaglog import cloudlog
  from openpilot.jetlink_authority import _Small, _Control, _Progress, _reset_small
  from openpilot.jetlink_native_authority import (
    JETLINK_FRAME_FAILURE_S,
    PIXEL_SERVER_TIMEOUT_S,
    NativeModeldWarp,
    _pixel_transport,
  )
  from openpilot.jetlink_v2_authority import (
    MODEL_NBYTES,
    MODEL_REF,
    MODEL_SHA,
    PORT,
    discover_phone,
    validate_spec,
  )

  if runner != "stock":
    raise RuntimeError(f"CTM V2 authority is not qualified for local runner {runner!r}")

  face = _clarity_v2_model_face()
  warp = NativeModeldWarp(small_model)

  def connect(should_stop=None):
    if should_stop is not None and should_stop():
      raise InterruptedError("Zoompilot CTM V2 join stopped")

    host = discover_phone()
    transport = _pixel_transport(host, PORT)
    client = JetlinkClient(
      transport,
      deadline=JETLINK_FRAME_FAILURE_S,
      name="XNOR-CTM-V2-TensorG6",
      want_hidden=False,
    )
    try:
      hello = client.hello(timeout=3.0)
      if not client.t.datagrams:
        raise RuntimeError("CTM V2 Pixel server did not negotiate USB UDP frames")
      spec = client.ensure_engine(
        MODEL_SHA,
        MODEL_NBYTES,
        frame_skip=4,
        build_timeout=PIXEL_SERVER_TIMEOUT_S,
        should_stop=should_stop,
        fetch=True,
        ref=MODEL_REF,
      )
      validate_spec(spec)
      cloudlog.warning(
        "xnor-jetlink-v2: engine ready backend=%s runtime=%s device=%s",
        hello.get("backend"),
        hello.get("runtime_version", hello.get("trt_version")),
        hello.get("device"),
      )
      return client, spec
    except Exception:
      client.close()
      raise

  class V2JetlinkModelState(JetlinkModelState):
    @property
    def _can_hold(self) -> bool:
      return bool(V2_HOLD_FRAME_S) and self.client.last_output is not None

    def _hold_left(self, frame) -> float:
      return V2_HOLD_FRAME_S - (time.perf_counter() - frame.t0)

  def build(client, spec):
    validate_spec(spec)
    return V2JetlinkModelState(
      client,
      spec,
      warp,
      face=face,
      log=cloudlog,
      event=cloudlog.event,
    )

  cloudlog.warning(
    "xnor-jetlink-v2: exact CTM V2 authority candidate staged with %.0f ms hold budget; "
    "resident stock model retained as fallback",
    V2_HOLD_FRAME_S * 1e3,
  )
  return JoiningModelState(
    _Small(small_model, normalize_stock_views=True),
    connect,
    build,
    reset_small=lambda: _reset_small(small_model),
    progress=_Progress(),
    log=cloudlog,
    in_control=_Control.in_control,
    name=lambda sha: "Cinque Terre V2 / Tensor G6 (Jetlink)",
  )
