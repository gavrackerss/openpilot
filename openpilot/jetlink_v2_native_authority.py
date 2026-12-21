"""Native Jetlink authority adapter for exact Cinque Terre V2.

Camera preprocessing remains on the comma and reuses this checkout's compiled
resident 1.0 QCOM warp. The Pixel executes only the CTM V2 policy. Zoompilot's
JetlinkModelState and JoiningModelState own history, timing, holds, demotion
and fallback, matching the Clarity/Zoom architecture.
"""
from __future__ import annotations

import time

VERSION = "ctm-v2-native-authority-candidate-6.6-jetlink-0.10.4"
# CTM's qualified live authority budget. The Pixel normally executes in
# ~31-35 ms, while warp/data/send consume another ~8-11 ms on the comma. A
# 44 ms whole-frame cutoff left only ~33-36 ms to wait for the reply and
# misclassified healthy CTM frames as held. Restore the proven 46 ms envelope.
V2_HOLD_FRAME_S = 0.046
# A held frame is a per-frame wait cutoff, not a link-failure threshold.
# Isolated tails reuse the previous valid output and their late replies are
# drained on the next frame. Keep the bounded tolerance that avoids
# demote/recovery churn while still rejecting sustained lateness.
V2_PROVING_MAX_POST_SETTLE_HOLDS = 3
V2_PROVING_MAX_CONSECUTIVE_HOLDS = 2
# CTM routinely has isolated end-to-end tails even when the Pixel is healthy.
# The shared Jetlink 20-in-10s limit (~10% at 20 Hz) is too sensitive for this
# USB/LiteRT path and causes unnecessary handback/recovery churn. Keep the
# five-consecutive-hold guard, but allow up to 40 isolated holds in 10 s
# (~20% of frames) before declaring CTM persistently behind.
V2_LIVE_HOLDS_ALLOWED = 40
# Pipelined authority normally publishes frame N-1 while frame N is in flight.
# Frame N-2 is tolerated as a transient tail; anything older means the remote
# producer is falling behind even if one reply still arrives every cycle.
V2_PIPELINE_MAX_FRAME_LAG = 2

# Hot recovery runs CTM V2 in shadow beside resident QCOM. Do not judge that
# overlapped workload against the 46 ms live authority budget: shadow replies
# may be drained on the following model frame while QCOM remains authoritative.
# Instead prove a bounded healthy remote path, then apply the 46 ms budget
# immediately when CTM is promoted.
V2_RECOVERY_MIN_HEALTHY_CYCLES = 30
V2_RECOVERY_WINDOW_FRAMES = 50
V2_RECOVERY_FINAL_HEALTHY_CYCLES = 12
V2_RECOVERY_MAX_BAD_CYCLES = 8
V2_RECOVERY_MAX_CONSECUTIVE_BAD_CYCLES = 4
V2_RECOVERY_REPLY_DEADLINE_S = 0.075
# Recovery is asynchronous beside QCOM, so observed reply latency is not a
# live authority deadline. Server execution is still a useful headroom proof:
# normal CTM V2 is ~32-35 ms; >38 ms leaves too little budget for warp/USB.
V2_RECOVERY_SERVER_MAX_US = 38_000
# A recovered session that has remained authoritative for this long has
# demonstrated substantially more than the shadow proof. Clear the inherited
# failure streak then, so one old burst cannot leave healthy Jetlink operation
# carrying a 60-second retry penalty for the rest of the drive.
V2_FAILURE_STREAK_RESET_S = 10.0


def _v2_recovery_reply_healthy(observed_s: float, server_total_us: int) -> bool:
  """Qualification envelope for asynchronous CTM recovery replies."""
  return observed_s <= V2_RECOVERY_REPLY_DEADLINE_S and server_total_us <= V2_RECOVERY_SERVER_MAX_US


def _v2_recovery_cycle_healthy(reply_health: list[bool], unanswered: int) -> bool:
  """A live-shaped recovery cycle has a good reply and no old backlog."""
  return bool(reply_health) and all(reply_health) and unanswered <= 1


def _v2_recovery_status(post_settle_frames: int, healthy_cycles: int, final_healthy_cycles: int,
                        bad_cycles: int, consecutive_bad_cycles: int) -> tuple[str, str | None]:
  """Return wait/promote/reject for the CTM V2 engaged recovery proof."""
  if consecutive_bad_cycles > V2_RECOVERY_MAX_CONSECUTIVE_BAD_CYCLES:
    return "reject", "consecutive unhealthy recovery cycles"
  if bad_cycles > V2_RECOVERY_MAX_BAD_CYCLES:
    return "reject", "too many unhealthy recovery cycles"
  if (healthy_cycles >= V2_RECOVERY_MIN_HEALTHY_CYCLES
      and final_healthy_cycles >= V2_RECOVERY_FINAL_HEALTHY_CYCLES):
    return "promote", None
  if post_settle_frames >= V2_RECOVERY_WINDOW_FRAMES:
    return (
      "reject",
      f"recovery proof window exhausted ({healthy_cycles} healthy cycles, "
      f"{final_healthy_cycles} final healthy, {bad_cycles} unhealthy)",
    )
  return "wait", None


def _v2_preload_ready(ahead) -> bool:
  """Whether AheadWarp has proved it can supply a published camera frame.

  Merely constructing AheadWarp is not enough. It spends its first 48 frames
  measuring sensor row timing, and can later disable itself if that timing is
  unsafe. Treating either state as active preload selects the synchronous
  46 ms path before a single image has gone ahead. The field logs showed that
  exact sequence after recovery: proof passed, then five held frames and a
  handback before calibration could finish.
  """
  return bool(
    ahead is not None
    and ahead.off() is None
    and getattr(ahead, "timing", None) is not None
    and getattr(ahead, "used", 0) > 0
  )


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
  from jetlink.openpilot.joining import BAD_OUTPUT, BEHIND, LEAVING, LOST, JoiningModelState, _ahead
  from jetlink.protocol import NotFinite
  from jetlink.openpilot.model_state import (
    HOLDS_ALLOWED,
    HOLDS_IN_A_ROW,
    HOLD_WINDOW,
    PROVING_FRAMES,
    SETTLING_FRAMES,
    JetlinkModelState,
  )
  from openpilot.common.swaglog import cloudlog
  from openpilot.jetlink_authority import _Small, _Control, _Progress, _prepare_small_reset, _reset_small
  from openpilot.jetlink_native_authority import (
    JETLINK_FRAME_FAILURE_S,
    PIXEL_SERVER_TIMEOUT_S,
    NativeModeldWarp,
    _pixel_transport,
    note_transport_connected,
    note_transport_failed,
    quarantine_udp,
    udp_quarantined,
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

  _prepare_small_reset(small_model)
  face = _clarity_v2_model_face()
  if hasattr(small_model, "packed_input"):
    from openpilot.jetlink_recorded_warp import PackedWarp
    warp = PackedWarp(small_model)
  else:
    warp = NativeModeldWarp(small_model)

  # Jetlink 0.10.4 can warp/send the next camera image before camerad publishes
  # the complete frame. Keep these subscribers for the life of modeld; the
  # AheadWarp is only created after the Pixel advertises frame_parts support.
  from jetlink.openpilot import ahead as jetlink_ahead

  class _AheadAdapter:
    @staticmethod
    def camera_clients():
      from msgq.visionipc import VisionIpcClient
      from openpilot.cereal.visionipc import VisionStreamType

      available = VisionIpcClient.available_streams("camerad", False)
      if not available:
        return None
      kinds = [VisionStreamType.VISION_STREAM_WIDE_ROAD]
      if VisionStreamType.VISION_STREAM_NARROW_ROAD in available:
        kinds.insert(0, VisionStreamType.VISION_STREAM_NARROW_ROAD)
      clients = [VisionIpcClient("camerad", kind, True) for kind in kinds]
      end = time.monotonic() + 5.0
      for client in clients:
        while not client.connect(False):
          if time.monotonic() > end:
            return None
          time.sleep(0.05)
      return clients[0], clients[-1]

  cameras = None if hasattr(warp, "start_buffers") else jetlink_ahead.prepare(_AheadAdapter(), warp, cloudlog)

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
    forced_tcp = udp_quarantined()
    client.allow_datagrams = not forced_tcp
    try:
      hello = client.hello(timeout=3.0)
      if not client.t.datagrams:
        # Full-frame TCP stays on the verified usb0 route. It must still pass
        # CTM's unchanged 75 ms observed / 38 ms server recovery proof before
        # gaining authority, so this does not weaken the timing qualification.
        client.deadline = max(client.deadline, 0.75)
        cloudlog.warning(
          "xnor-jetlink-v2: CTM using full-frame TCP/5599 fallback forced=%s "
          "deadline=%.2fs; unchanged recovery proof still applies",
          forced_tcp,
          client.deadline,
        )
        note_transport_connected(
          transport,
          "tcp",
          "UDP quarantined after a C3X transport failure" if forced_tcp else "Pixel did not offer UDP",
        )
      else:
        note_transport_connected(transport, "udp", "CTM USB datagrams negotiated")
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
        "xnor-jetlink-v2: engine ready backend=%s runtime=%s device=%s transport=%s "
        "frame_parts=%s frames_ahead=%s",
        hello.get("backend"),
        hello.get("runtime_version", hello.get("trt_version")),
        hello.get("device"),
        "udp" if client.t.datagrams else "tcp",
        bool(getattr(client, "frame_parts", False)),
        bool(getattr(client.t, "frames_ahead", False)),
      )
      return client, spec
    except Exception:
      client.close()
      raise

  class V2JetlinkModelState(JetlinkModelState):
    def __init__(self, *args, **kwargs):
      super().__init__(*args, **kwargs)
      self._v2_proving_holds = 0
      self._v2_shadow_frames_lost_seen = self.client.frames_lost
      self._v2_pipeline_fallback_logged = False
      self._v2_preload_live_logged = False

    @property
    def _can_hold(self) -> bool:
      return bool(V2_HOLD_FRAME_S) and self.client.last_output is not None

    def _hold_left(self, frame) -> float:
      return V2_HOLD_FRAME_S - (time.perf_counter() - frame.t0)

    def _note_hold(self, held: bool) -> str | None:
      """Track stale CTM publications without treating one tail as failure.

      Live CTM authority is pipelined and does not synchronously wait for the
      current remote reply. A cycle with no newly completed reply publishes
      the previous parsed CTM output. Demotion remains reserved for sustained
      staleness: strict bounded tolerance while proving, then five consecutive
      stale cycles or a CTM-specific 40-in-10s rolling limit.
      """
      if not held:
        self._holds_in_a_row = 0
        return None

      self.trips.held += 1
      now = time.monotonic()
      self._holds.append(now)
      while self._holds and now - self._holds[0] > HOLD_WINDOW:
        self._holds.popleft()
      self._holds_in_a_row += 1

      if self._frame_id <= SETTLING_FRAMES:
        return None

      if self._frame_id <= PROVING_FRAMES:
        self._v2_proving_holds += 1
        if self._holds_in_a_row > V2_PROVING_MAX_CONSECUTIVE_HOLDS:
          return f'held {self._holds_in_a_row} consecutive frames while proving'
        if self._v2_proving_holds > V2_PROVING_MAX_POST_SETTLE_HOLDS:
          return f'held {self._v2_proving_holds} frames in the first {PROVING_FRAMES}'
        return None

      if self._holds_in_a_row >= HOLDS_IN_A_ROW:
        return f'held {self._holds_in_a_row} frames in a row'
      if len(self._holds) > V2_LIVE_HOLDS_ALLOWED:
        return f'held {len(self._holds)} frames in {HOLD_WINDOW:.0f} s'
      return None

    def run(self, bufs, transforms, inputs, after_enqueue=None):
      # Jetlink 0.10.4's preferred path: the image was warped and sent ahead
      # from camera memory, so the current modeld frame sends only scalar input
      # and can normally receive the same-frame CTM result inside 46 ms.
      if _v2_preload_ready(self.ahead):
        if not self._v2_preload_live_logged:
          self._log.warning(
            "xnor-jetlink-v2: early frame preload calibrated and supplying authority frames"
          )
          self._v2_preload_live_logged = True
        return super().run(bufs, transforms, inputs, after_enqueue)

      if not self._v2_pipeline_fallback_logged:
        if self.ahead is None:
          reason = "unavailable"
        elif self.ahead.off() is not None:
          reason = f"disabled: {self.ahead.off()}"
        elif getattr(self.ahead, "timing", None) is None:
          reason = "calibrating camera row timing"
        else:
          reason = "waiting for its first verified published frame"
        self._log.warning(
          "xnor-jetlink-v2: early frame preload %s; using one-frame CTM pipeline fallback",
          reason,
        )
        self._v2_pipeline_fallback_logged = True

      """Pipeline live CTM authority one model frame behind.

      CTM's healthy end-to-end latency is close enough to modeld's 50 ms
      camera cadence that synchronously waiting 46-48 ms creates frequent
      deadline holds and can still starve camera publication. Once shadow
      proof has primed a valid output, live authority therefore never waits
      for the current remote inference. prepare() drains replies from prior
      requests while the native warp runs, this frame is submitted, then one
      final nonblocking drain takes any reply that completed meanwhile.

      A fresh reply advances CTM output. No fresh reply reuses the previous
      parsed CTM output and counts as a held/stale sample. Five consecutive
      stale cycles or the CTM rolling hold policy still hand authority back to
      QCOM. A genuinely silent peer is abandoned by infer_begin() when the
      oldest in-flight request reaches the existing 200 ms link deadline.
      """
      self.prepare(bufs, transforms, inputs)

      # prepare() has already performed a nonblocking drain while the warp was
      # running. Capture those completed replies before submitting this frame.
      events = self.client.take_reply_events()

      self.send(after_enqueue is not None)
      frame, self._frame = self._frame, None

      if after_enqueue is not None:
        after_enqueue()

      # Never wait for this frame. A very fast response may already be ready;
      # otherwise it will be drained at the start of the next model cycle.
      self.client.drain()
      events.extend(self.client.take_reply_events())

      if self.client.last_output is None:
        raise RuntimeError("CTM V2 live pipeline has no reusable output")

      fresh = bool(events)
      held = self.held = not fresh
      self.behind = self._note_hold(held)

      lag_frames = None
      if events:
        latest = events[-1]
        lag_frames = self._frame_id - latest.frame_id
        if not 0 <= lag_frames <= V2_PIPELINE_MAX_FRAME_LAG:
          # Setting behind alone still publishes this result. The joining
          # wrapper reruns the same camera frame locally on an exception.
          self.behind = f'reply lag {lag_frames} frames in live CTM pipeline'
          raise RuntimeError(self.behind)
        self.trips.record(latest.observed_s, latest.total_us)
      else:
        # Keep trip accounting aligned with model frames. For a stale cycle,
        # record the camera-safe synchronous budget rather than pretending a
        # remote reply was observed.
        self.trips.record(V2_HOLD_FRAME_S, self.client.last_timings[2])

      outputs = self._outputs(self.client.last_output)

      now = time.monotonic()
      log_hold = held and (self.trips.held <= 3 or now - self._last_hold_logged >= 1.0)
      if self._frame_id <= 3 or log_hold:
        if held:
          self._last_hold_logged = now
        gpu_us, queue_us, total_us = self.client.last_timings
        newest_ms = events[-1].observed_s * 1e3 if events else -1.0
        self._log.warning(
          "jetlink: pipeline frame %d local %.1f ms fresh=%d reply %.1f ms%s; "
          "server gpu %.1f queue %.1f total %.1f ms; lag=%s unanswered=%d lost=%d",
          self._frame_id,
          (time.perf_counter() - frame.t0) * 1e3,
          int(fresh),
          newest_ms,
          f", held ({self.trips.held} so far)" if held else "",
          gpu_us / 1e3,
          queue_us / 1e3,
          total_us / 1e3,
          "-" if lag_frames is None else str(lag_frames),
          self.client.unanswered,
          self.client.frames_lost,
        )
      return outputs

    def shadow_finish(self) -> list[bool]:
      """Poll recovery replies without extending the resident QCOM frame.

      prepare() already drains replies that arrived before the next warp. After
      QCOM runs, drain once more with timeout=0. Replies can therefore prove the
      remote path on this frame or the next one, but CTM recovery never waits
      beyond QCOM's own work. JetlinkClient's existing 200 ms unanswered-frame
      guard still abandons a genuinely stalled link.

      Each returned boolean describes a received post-settle recovery reply. A received
      reply is healthy when the server completed within the recovery execution
      envelope and the reply was observed within the bounded latency; a lost
      inference frame contributes False instead of tearing down recovery. The
      joining state separately requires one healthy reply cycle per camera
      cycle, so an empty result can no longer preserve a final healthy streak.
      Live authority still uses
      V2_HOLD_FRAME_S unchanged after promotion.
      """
      frame, self._frame = self._frame, None
      if frame is None:
        raise RuntimeError("CTM V2 shadow finish without a prepared frame")

      self.client.drain()
      lost = max(0, self.client.frames_lost - self._v2_shadow_frames_lost_seen)
      self._v2_shadow_frames_lost_seen = self.client.frames_lost

      events = self.client.take_reply_events()
      if events:
        # Client already finite-checks every reply. Parse the newest output as
        # well before any reply can contribute to an authority recovery.
        self._outputs(self.client.last_output)

      # A dropped UDP inference request is an unhealthy recovery sample, not a
      # reason to destroy an otherwise-live recovery session immediately.
      # The existing bounded proof rejects sustained loss at >8 total or >4
      # consecutive unhealthy samples while allowing an isolated transport
      # loss to be followed by a fresh healthy streak.
      results = [False] * lost
      if lost:
        self._log.warning(
          "xnor-jetlink-v2: recovery lost %d inference frame(s); counting as unhealthy "
          "(lost_total=%d unanswered=%d)",
          lost,
          self.client.frames_lost,
          self.client.unanswered,
        )
      for event in events:
        if event.frame_id <= SETTLING_FRAMES:
          continue
        self.trips.record(event.observed_s, event.total_us)
        healthy = _v2_recovery_reply_healthy(event.observed_s, event.total_us)
        if not healthy:
          self._log.warning(
            "xnor-jetlink-v2: recovery reply outside envelope frame=%d observed=%.1fms "
            "server=%.1fms gpu=%.1fms queue=%.1fms unanswered=%d",
            event.frame_id,
            event.observed_s * 1e3,
            event.total_us / 1e3,
            event.gpu_us / 1e3,
            event.queue_us / 1e3,
            self.client.unanswered,
          )
        results.append(healthy)

      self.held = False
      self.behind = None
      return results

  def build(client, spec):
    validate_spec(spec)
    # Keep early preload OFF during shadow proof: the resident QCOM fallback
    # consumes the exact native warp tensor from shadow.prepare(). AheadWarp
    # intentionally bypasses that current-frame warp when it has a preloaded
    # image, so it is enabled only after CTM itself becomes authoritative.
    return V2JetlinkModelState(
      client,
      spec,
      warp,
      face=face,
      log=cloudlog,
      event=cloudlog.event,
    )

  def enable_live_ahead(state) -> None:
    if not state.client.t.datagrams:
      # TCP fallback sends complete ordered frames. Do not start the separate
      # early-datagram calibration path that cannot be used on this transport.
      return
    if state.ahead is not None:
      return
    img_h, img_w = state.spec.model_hw
    state.ahead = _ahead(cameras, state.client, warp, (img_w * 2, img_h * 2), cloudlog)
    if state.ahead is not None:
      cloudlog.warning("xnor-jetlink-v2: Jetlink 0.10.4 early frame preload active")
    elif getattr(state.client, "frame_parts", False):
      cloudlog.warning("xnor-jetlink-v2: Pixel supports frame preload but comma AheadWarp is unavailable")

  class V2RecoveringJoiningModelState(JoiningModelState):
    """CTM-specific hot recovery while resident QCOM retains authority.

    Initial CTM activation keeps Zoompilot's existing disengaged swap/proving
    contract. Only after CTM has already produced an authoritative frame in
    this modeld session may a later reconnect shadow-prove while OP remains
    engaged. The controlling output stays QCOM until a bounded post-settle
    proof window has enough fresh frames and ends on a fresh streak.
    """

    def __init__(self, *args, recovery_engaged=None, **kwargs):
      self._v2_recovery_engaged = recovery_engaged
      self._v2_ever_active = False
      self._v2_shadow = None
      self._v2_shadow_frames = 0
      self._v2_shadow_healthy_cycles = 0
      self._v2_shadow_final_healthy_cycles = 0
      self._v2_shadow_bad_cycles = 0
      self._v2_shadow_consecutive_bad_cycles = 0
      self._v2_shadow_ready = False
      self._v2_promoted_at = 0.0
      super().__init__(*args, **kwargs)

    def _run_big(self, bufs, transforms, inputs, after_enqueue):
      # A newly built/reconnected Jetlink client has no prior output to hold.
      # Generic Jetlink therefore lets its first inference wait the full 200 ms
      # peer-dead deadline. That is unacceptable inside modeld's 50 ms camera
      # cadence: one lost first request creates a ~250 ms fallback frame and
      # invalid cameraOdometry/locationdTemporaryError. CTM V2 must only become
      # active after shadow proof has produced a reusable parsed output.
      big = self._big
      if big is not None and big.client.last_output is None:
        self._log.error(
          "xnor-jetlink-v2: blocked unprimed CTM authority; QCOM retains control"
        )
        self._demote(LOST)
        return self._small.run(bufs, transforms, inputs, after_enqueue)

      result = super()._run_big(bufs, transforms, inputs, after_enqueue)
      if self._active is not self._small and not self._loading:
        self._v2_ever_active = True
        if (self._v2_promoted_at
            and time.monotonic() - self._v2_promoted_at >= V2_FAILURE_STREAK_RESET_S):
          previous = self._failures
          self._failures = 0
          self._replugged = False
          self._v2_promoted_at = 0.0
          if previous:
            self._log.warning(
              "xnor-jetlink-v2: recovered authority stable for %.0fs; cleared failure streak %d",
              V2_FAILURE_STREAK_RESET_S,
              previous,
            )
      return result

    def _v2_engaged_and_fresh(self) -> bool:
      if not self._v2_ever_active or not self._in_control or self._v2_recovery_engaged is None:
        return False
      try:
        return bool(self._v2_recovery_engaged())
      except Exception:
        return False

    def _close_retired(self, retired, why: str) -> None:
      """Always close a retired Pixel TCP/UDP session before reconnecting.

      Generic Jetlink can retain a live FunctionFS link after a lag handback.
      The Pixel adapter creates a new TCP and negotiated UDP session on every
      connect, so retaining the old one serves no reuse purpose and can leave
      old receive/session state alive until garbage collection.
      """
      client = getattr(retired, "client", None)
      transport = getattr(client, "t", None)
      if why in (LOST, BEHIND) and bool(getattr(transport, "datagrams", False)):
        quarantine_udp(
          f"CTM UDP session retired as {why}; last_send={getattr(transport, 'last_send', {})}",
          transport,
        )
      elif why in (LOST, BEHIND):
        note_transport_failed(
          transport,
          "tcp",
          f"CTM TCP session retired as {why}; last_send={getattr(transport, 'last_send', {})}",
        )
      try:
        getattr(retired, "stop_ahead", lambda: None)()
      except Exception:
        self._log.exception("xnor-jetlink-v2: stopping retired early preload")
      self._leave(retired, LEAVING.get(why, why))
      try:
        retired.close()
      except Exception:
        self._log.exception("xnor-jetlink-v2: closing retired Pixel session")

    def _v2_start_shadow(self) -> None:
      if self._v2_shadow is not None or self._joined is None:
        return

      with self._lock:
        joined, self._joined = self._joined, None
        if joined is not None:
          self._available = False
      if joined is None:
        return

      client, spec = joined
      try:
        shadow = self._build(client, spec)
        shadow.lat_delay = getattr(self._small, "lat_delay", shadow.lat_delay)
      except Exception:
        self._log.exception("xnor-jetlink-v2: recovery shadow build failed; staying on resident QCOM")
        with self._lock:
          self._retired = (client, LOST)
        self._back_off()
        return

      self._v2_shadow = shadow
      self._v2_shadow_frames = 0
      self._v2_shadow_healthy_cycles = 0
      self._v2_shadow_final_healthy_cycles = 0
      self._v2_shadow_bad_cycles = 0
      self._v2_shadow_consecutive_bad_cycles = 0
      self._v2_shadow_ready = False
      self._log.warning(
        "xnor-jetlink-v2: CTM session landed; QCOM retains authority while CTM V2 shadow-proves "
        "(need %d healthy cycles in %d post-settle frames, final %d consecutive; "
        "reply<=%.0fms server<=%.0fms; max unhealthy cycles %d total/%d consecutive)",
        V2_RECOVERY_MIN_HEALTHY_CYCLES,
        V2_RECOVERY_WINDOW_FRAMES,
        V2_RECOVERY_FINAL_HEALTHY_CYCLES,
        V2_RECOVERY_REPLY_DEADLINE_S * 1e3,
        V2_RECOVERY_SERVER_MAX_US / 1e3,
        V2_RECOVERY_MAX_BAD_CYCLES,
        V2_RECOVERY_MAX_CONSECUTIVE_BAD_CYCLES,
      )

    def _v2_fail_shadow(self, why: str, message: str) -> None:
      shadow, self._v2_shadow = self._v2_shadow, None
      self._v2_shadow_ready = False
      self._v2_shadow_frames = 0
      self._v2_shadow_healthy_cycles = 0
      self._v2_shadow_final_healthy_cycles = 0
      self._v2_shadow_bad_cycles = 0
      self._v2_shadow_consecutive_bad_cycles = 0
      if shadow is None:
        return
      self._log.warning("xnor-jetlink-v2: recovery shadow rejected (%s); QCOM remains authoritative", message)
      with self._lock:
        self._retired = (shadow, why)
      self._back_off()

    def _v2_promote_shadow(self, *, proved: bool) -> None:
      big = self._v2_shadow
      if big is None:
        return
      if not proved or big.client.last_output is None:
        self._v2_fail_shadow(
          LOST,
          "promotion attempted before a proved reusable CTM output existed",
        )
        return
      self._v2_shadow = None

      self._v2_shadow_ready = False
      self._big = big
      enable_live_ahead(big)
      self._joined_at = time.monotonic()
      self._v2_promoted_at = self._joined_at
      self._active = big
      self._handovers += 1
      self._loading = not proved

      # The previous shadow frame was fresh and parsed; the first
      # authoritative frame therefore continues an already-warm remote
      # history instead of starting with RESET_QUEUES.
      self._output_at = time.monotonic()
      self._announce = True
      self._record.set()
      self._rejoin.set()
      self._v2_ever_active = True
      self._log.warning(
        "xnor-jetlink-v2: recovery proof passed (%d healthy cycles, final %d consecutive, %d unhealthy); "
        "CTM V2 authority recovered automatically",
        self._v2_shadow_healthy_cycles,
        self._v2_shadow_final_healthy_cycles,
        self._v2_shadow_bad_cycles,
      )

    def _v2_run_shadow(self, bufs, transforms, inputs, after_enqueue):
      shadow = self._v2_shadow
      if shadow is None:
        return self._small.run(bufs, transforms, inputs, after_enqueue)

      # Jetlink mutates desire_pulse in-place. Keep the authoritative local
      # inputs pristine while giving the shadow the same scalar state.
      shadow_inputs = {
        key: value.copy() if hasattr(value, "copy") else value
        for key, value in inputs.items()
      }

      shared_warp = None
      try:
        shadow.prepare(bufs, transforms, shadow_inputs)
        shared_warp = shadow.warp.take_local_warp()
        if shared_warp is None:
          raise RuntimeError("CTM V2 recovery native warp was not reusable")
        shadow.send(False)
      except Exception as exc:
        why = BAD_OUTPUT if isinstance(exc, NotFinite) else LOST
        self._v2_fail_shadow(why, f"prepare/send: {exc}")
        if shared_warp is not None:
          return self._small.run_from_warped(shared_warp, inputs, after_enqueue)
        return self._small.run(bufs, transforms, inputs, after_enqueue)

      # Local QCOM remains the only controlling model throughout recovery
      # proof, but consumes the exact native camera warp already computed for
      # CTM instead of running the same QCOM warp a second time.
      result = self._small.run_from_warped(shared_warp, inputs, after_enqueue)

      try:
        reply_health = shadow.shadow_finish()
      except Exception as exc:
        why = BAD_OUTPUT if isinstance(exc, NotFinite) else LOST
        self._v2_fail_shadow(why, f"finish: {exc}")
        return result

      self._v2_shadow_frames += 1
      if self._v2_shadow_frames <= SETTLING_FRAMES:
        # Cold/reconnect request frames are intentionally ignored by the
        # recovery window. Their replies are filtered by frame_id as well.
        return result

      # Qualify camera cycles, not a cumulative reply count. The old proof did
      # nothing on a cycle with no reply, so five replies separated by empty
      # cycles still looked like a final healthy streak. It could promote with
      # a backlog and then hand back within a second, exactly as the field rlogs
      # showed. One current request may be in flight; anything more is already
      # outside the live one-frame pipeline.
      cycle_healthy = _v2_recovery_cycle_healthy(reply_health, shadow.client.unanswered)
      if cycle_healthy:
        self._v2_shadow_consecutive_bad_cycles = 0
        self._v2_shadow_healthy_cycles += 1
        self._v2_shadow_final_healthy_cycles += 1
      else:
        self._v2_shadow_final_healthy_cycles = 0
        self._v2_shadow_bad_cycles += 1
        self._v2_shadow_consecutive_bad_cycles += 1
        if self._v2_shadow_bad_cycles <= 3 or self._v2_shadow_consecutive_bad_cycles > 2:
          self._log.warning(
            "xnor-jetlink-v2: recovery cycle unhealthy replies=%d good=%d backlog=%d "
            "(bad=%d consecutive=%d)",
            len(reply_health),
            sum(reply_health),
            shadow.client.unanswered,
            self._v2_shadow_bad_cycles,
            self._v2_shadow_consecutive_bad_cycles,
          )

      post_settle_frames = self._v2_shadow_frames - SETTLING_FRAMES
      recovery_status, recovery_reason = _v2_recovery_status(
        post_settle_frames,
        self._v2_shadow_healthy_cycles,
        self._v2_shadow_final_healthy_cycles,
        self._v2_shadow_bad_cycles,
        self._v2_shadow_consecutive_bad_cycles,
      )
      if recovery_status == "reject":
        self._v2_fail_shadow(BEHIND, recovery_reason or "recovery proof rejected")
      elif recovery_status == "promote":
        # Defer the actual model switch until the next run(). This frame's
        # returned output is still QCOM, so modeld's action face and
        # modelV2.big cannot disagree with the output producer.
        self._v2_shadow_ready = True
      return result

    def run(self, bufs, transforms, inputs, after_enqueue=None):
      # Refresh the same fail-closed control state the base joiner uses before
      # deciding whether an engaged recovery proof is permitted.
      if self._ask_in_control is not None:
        self.in_control = self._ask_in_control()

      if self._active is not self._small:
        return super().run(bufs, transforms, inputs, after_enqueue)

      # Every CTM session, including the initial one and a reconnect while
      # disengaged, proves beside QCOM first. This prevents generic _maybe_swap
      # from activating a fresh client whose first missing reply would block
      # modeld for the full 200 ms peer-dead timeout.
      control_fresh_enough = self._v2_engaged_and_fresh() or not self._in_control

      # A proved shadow switches only on the next model frame, so the output
      # producer and action semantics always change together.
      if self._v2_shadow_ready:
        if control_fresh_enough:
          self._v2_promote_shadow(proved=True)
          if self._active is not self._small:
            return super().run(bufs, transforms, inputs, after_enqueue)
        else:
          return self._small.run(bufs, transforms, inputs, after_enqueue)

      if self._v2_shadow is not None:
        if control_fresh_enough:
          return self._v2_run_shadow(bufs, transforms, inputs, after_enqueue)
        # Stale/invalid control state is conservative in_control=True: keep
        # QCOM authoritative and pause proof until fresh control state returns.
        return self._small.run(bufs, transforms, inputs, after_enqueue)

      if control_fresh_enough and self._joined is not None:
        self._v2_start_shadow()
        if self._v2_shadow is not None:
          return self._v2_run_shadow(bufs, transforms, inputs, after_enqueue)

      return super().run(bufs, transforms, inputs, after_enqueue)

    def close(self) -> None:
      shadow, self._v2_shadow = self._v2_shadow, None
      if shadow is not None:
        try:
          shadow.close()
        except Exception:
          self._log.exception("xnor-jetlink-v2: closing recovery shadow")
      super().close()


  cloudlog.warning(
    "xnor-jetlink-v2: CTM V2 + Jetlink 0.10.4 staged with %.0f ms hold budget; early preload preferred, pipeline fallback retained",
    V2_HOLD_FRAME_S * 1e3,
  )
  return V2RecoveringJoiningModelState(
    _Small(small_model, normalize_stock_views=True),
    connect,
    build,
    reset_small=lambda: _reset_small(small_model),
    progress=_Progress(),
    log=cloudlog,
    in_control=_Control.in_control,
    recovery_engaged=_Control.engaged,
    name=lambda sha: "Cinque Terre V2 / Tensor G6 (Jetlink)",
  )
