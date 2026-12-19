#!/usr/bin/env python3
"""XNOR Jetlink V5.9.4: native JetlinkClient + JetlinkModelState, Pixel protocol-v3.

The native Jetlink frame lifecycle, hold accounting, parser, and Zoompilot
joining/demotion logic own timing. This module adds only the Pixel USB-tether
transport adapter and an adapter over the resident 0.11.2 modeld camera warp.
No vehicle control is written here; modeld remains the publisher and the
resident stock model remains the fallback.

Camera preprocessing deliberately stays on the comma and runs the exact
compiled ModelState.warp used by this checkout, matching Zoompilot/Clarity's
architecture. The old V5.8 CPU warp_indices implementation is not used for
authority.

Experimental integration. Real-road Pixel/reference parity must pass before
treating a model/runtime combination as qualified vehicle authority.
"""
from __future__ import annotations

import errno
import socket
import time
from typing import Any

VERSION = '5.9.7-pixel-send-telemetry'
MODEL_W, MODEL_H = 512, 256
PIXEL_SERVER_TIMEOUT_S = 20.0
JETLINK_FRAME_FAILURE_S = 0.20  # Native Jetlink's existing peer-dead limit, NOT a hold budget.

# Match CTM V2's field-tuned stale-frame policy. LS2 has the same Pixel/USB
# timing envelope: one isolated 46 ms cutoff is not proof that the engine is
# persistently behind.
LS2_HOLD_FRAME_S = 0.046
LS2_PROVING_MAX_POST_SETTLE_HOLDS = 3
LS2_PROVING_MAX_CONSECUTIVE_HOLDS = 2
LS2_LIVE_HOLDS_ALLOWED = 40
LS2_PIPELINE_MAX_FRAME_LAG = 2

def _model_spec_checks(spec: Any) -> None:
  """Use the existing V5.9.2 manifest validation, plus native client byte sizes."""
  from openpilot.jetlink_authority import validate_spec, MODEL_HW, REPLY_FLOATS
  from openpilot.jetlink_frame_audit import validate_ls2_states
  validate_ls2_states(spec)
  validate_spec(spec.to_dict())
  if tuple(spec.model_hw) != MODEL_HW:
    raise ValueError(f'Pixel LS2 native model geometry changed: {spec.model_hw}')
  if spec.packed_nelem != 12:
    raise ValueError(f'Pixel LS2 packed scalars changed: {spec.packed_nelem}')
  if spec.reply_nelem != REPLY_FLOATS:
    raise ValueError(f'Pixel LS2 reply changed: {spec.reply_nelem}')
  if spec.warped_nbytes != 2 * 6 * MODEL_HW[0] * MODEL_HW[1]:
    raise ValueError(f'Pixel LS2 warped image byte count changed: {spec.warped_nbytes}')


def _pixel_transport(host: str, port: int):
  """Native TCP framing/receiver, with USB-tether detection and batched UDP.

  TcpTransport's default 'on cable' address is 192.168.60.1 (phone dials
  comma); our existing custom Android app is at 10.169.232.180 over usb0.
  Route verification is repeated by the connector BEFORE constructing this.
  """
  from jetlink import protocol as P
  from jetlink.transport.tcp import TcpTransport, datagrams
  from jetlink.transport.base import LinkError
  from openpilot.jetlink_shadow_bench import udp_sendmmsg

  class PixelUsbTransport(TcpTransport):
    def __init__(self, sock):
      super().__init__(sock)
      self.last_send = {}
      self.send_totals = {
        'frames': 0,
        'stream_bytes': 0,
        'datagrams': 0,
        'calls': 0,
        'errors': 0,
        'einval_retries': 0,
      }

    def on_the_cable(self):
      # Caller checked the current route is usb0. This is a tether, not WiFi.
      return True

    def link_info(self):
      # Custom Android V5.8 expects kind=usb to advertise its UDP frame port.
      # Native Jetlink phone-dialled mode uses kind=cable instead; passing
      # that through here can silently suppress the phone's UDP offer.
      return {'kind': 'usb'}

    def send(self, msg_type: int, seq: int, parts=(), flags: int = 0,
             timeout: float | None = None) -> None:
      # The custom Pixel server receives inference uploads over its negotiated
      # UDP frame channel. Keep the proven Jetlink production packetisation:
      # roughly seven equal application datagrams per ~393 KB inference frame.
      if msg_type == P.Msg.INFER_REQ and self.datagrams:
        self.send_datagrams(msg_type, seq, parts, flags)
        return
      super().send(msg_type, seq, parts, flags, timeout)

    def send_datagrams(self, msg_type: int, seq: int, parts=(), flags: int = 0,
                       wait: bool = True) -> bool:
      """0.10.4-compatible datagram sender for the legacy Pixel USB-tether path.

      Normal inference keeps the proven batched sendmmsg path. Early frame
      preload calls TcpTransport.send_ahead(), which now passes wait=False;
      use non-blocking serial sendmsg there so a full kernel queue skips only
      that preloaded frame instead of tearing down the otherwise healthy link.
      """
      if self._udp is None:
        raise LinkError('Pixel UDP not negotiated')
      udp, token = self._udp

      # Preserve the generic Jetlink piece layout used by the qualified Pixel
      # server. The 1400-byte experiment created hundreds of socket datagrams
      # per frame and can overrun the Android UDP receive queue before a frame
      # is reconstructed. Smaller payloads remain available in the parked
      # benchmark, but production returns to the proven ~7-piece layout.
      pieces = []
      for group in datagrams(self._frame(msg_type, seq, parts, flags), token, seq):
        pieces.append([bytes(group[0]), *group[1:]])

      total = sum(sum(memoryview(part).nbytes for part in group) - P.DATAGRAM_HEADER_SIZE
                  for group in pieces)
      started = time.perf_counter()
      self.last_send = {
        'seq': seq,
        'stream_bytes': total,
        'datagrams': len(pieces),
        'mode': 'sendmmsg',
      }

      if not wait:
        sent = 0
        try:
          for group in pieces:
            expected = sum(memoryview(part).nbytes for part in group)
            actual = udp.sendmsg(group, [], socket.MSG_DONTWAIT)
            if actual != expected:
              raise OSError(errno.EIO, f'short ahead USB datagram: {actual}/{expected}')
            sent += 1
        except BlockingIOError:
          self.last_send.update(sent=sent, calls=sent + 1, mode='sendmsg-ahead-busy')
          self.last_send['send_ms'] = round((time.perf_counter() - started) * 1e3, 3)
          return False
        except OSError as exc:
          self.last_send.update(error=f'{type(exc).__name__}: {exc}', errno=exc.errno,
                                sent=sent, calls=sent + 1, mode='sendmsg-ahead')
          self.send_totals['errors'] += 1
          raise LinkError(f'Pixel USB ahead datagram upload failed: {exc}') from exc

        self.last_send.update(sent=sent, calls=sent, mode='sendmsg-ahead')
        self.last_send['send_ms'] = round((time.perf_counter() - started) * 1e3, 3)
        self.send_totals['frames'] += 1
        self.send_totals['stream_bytes'] += total
        self.send_totals['datagrams'] += sent
        self.send_totals['calls'] += sent
        return True

      try:
        sent, calls = udp_sendmmsg(udp, pieces)
        self.last_send.update(sent=sent, calls=calls)
      except OSError as exc:
        self.last_send.update(error=f'{type(exc).__name__}: {exc}', errno=exc.errno)
        self.send_totals['errors'] += 1
        # Preserve the proven one-off EINVAL recovery from PR #38.
        if exc.errno != errno.EINVAL:
          raise LinkError(f'Pixel USB datagram upload failed: {exc}') from exc
        self.send_totals['einval_retries'] += 1
        try:
          sent = 0
          for group in pieces:
            expected = sum(memoryview(part).nbytes for part in group)
            actual = udp.sendmsg(group, [], socket.MSG_DONTWAIT)
            if actual != expected:
              raise OSError(errno.EIO, f'short serial USB UDP datagram: {actual}/{expected}')
            sent += 1
          self.last_send.update(sent=sent, calls=len(pieces), mode='sendmsg-einval-retry')
        except OSError as retry_exc:
          self.last_send.update(retry_error=f'{type(retry_exc).__name__}: {retry_exc}',
                                retry_errno=retry_exc.errno)
          raise LinkError(
            f'Pixel USB datagram upload failed: sendmmsg EINVAL; serial retry failed: {retry_exc}'
          ) from retry_exc
        from openpilot.common.swaglog import cloudlog
        cloudlog.warning(
          "xnor-jetlink: sendmmsg EINVAL recovered by serial USB UDP retry (%d datagrams)",
          sent,
        )
      except (RuntimeError, ValueError) as exc:
        self.last_send.update(error=f'{type(exc).__name__}: {exc}')
        self.send_totals['errors'] += 1
        raise LinkError(f'Pixel USB datagram upload failed: {exc}') from exc
      finally:
        self.last_send['send_ms'] = round((time.perf_counter() - started) * 1e3, 3)

      if sent != len(pieces):
        self.last_send['error'] = f'partial batch {sent}/{len(pieces)}'
        self.send_totals['errors'] += 1
        raise LinkError(f'Partial Pixel datagram batch: {sent}/{len(pieces)}')

      self.send_totals['frames'] += 1
      self.send_totals['stream_bytes'] += total
      self.send_totals['datagrams'] += sent
      self.send_totals['calls'] += self.last_send.get('calls', 0)
      return True

  return PixelUsbTransport.connect(host, port, timeout=3.0)




class NativeModeldWarp:
  """Run the exact compiled 0.11.2 modeld camera warp used by the resident model.

  Zoompilot/Clarity keep camera preprocessing on the comma and feed the remote
  model the byte output of openpilot's own driving warp. XNOR previously
  reimplemented that step with the V5.8 CPU warp_indices path. This adapter
  deliberately reuses ModelState.warp, its transform tensors, QCOM device and
  NV12 geometry so LS2 receives exactly the same current-frame tensor the
  local 0.11.2 modeld preprocessing would produce.
  """

  def __init__(self, model):
    import numpy as np

    required = ("warp", "WARP_DEV", "input_queues", "npy", "frame_buf_params")
    missing = [name for name in required if not hasattr(model, name)]
    if missing:
      raise RuntimeError(f"Resident ModelState cannot provide native camera warp: {missing}")
    for name in ("img", "big_img"):
      if name not in model.frame_buf_params:
        raise RuntimeError(f"Resident ModelState has no {name} NV12 geometry")
    self._model = model
    self._frame_size = {
      name: int(model.frame_buf_params[name][3]) for name in ("img", "big_img")
    }
    self._blob_cache = {}
    self._pending_warp = None
    self._local_warp = None
    self.output = np.empty((2, 6, 128, 256), dtype=np.uint8)

  def _frame_tensor(self, name: str, address: int):
    from tinygrad.tensor import Tensor

    if not isinstance(address, int) or address <= 0:
      raise ValueError(f"Invalid {name} camera address")
    key = (name, address)
    tensor = self._blob_cache.get(key)
    if tensor is None:
      tensor = Tensor.from_blob(address, (self._frame_size[name],),
                                dtype="uint8", device=self._model.WARP_DEV)
      self._blob_cache[key] = tensor
    return tensor

  def _start_tensors(self, frame_tensor, big_frame_tensor, tfm, big_tfm) -> None:
    """Launch the exact compiled QCOM warp without synchronizing it.

    JetlinkModelState.prepare() intentionally overlaps the camera warp with
    client.drain(), telemetry and scalar-input packing. The previous adapter
    called warped.numpy() inside start(), which serialized that work and
    consumed several milliseconds of the 46 ms whole-frame hold budget.
    """
    import numpy as np
    from openpilot.selfdrive.modeld.compile_modeld import WARP_INPUTS

    if self._pending_warp is not None:
      raise RuntimeError("Native modeld warp started twice without wait()")
    self._local_warp = None

    tfm = np.asarray(tfm, dtype=np.float32)
    big_tfm = np.asarray(big_tfm, dtype=np.float32)
    if tfm.shape != (3, 3) or big_tfm.shape != (3, 3):
      raise ValueError("Invalid modeld camera transform shape")
    if not np.isfinite(tfm).all() or not np.isfinite(big_tfm).all():
      raise ValueError("Non-finite modeld camera transform")

    # These are the exact NPY-backed transform tensors ModelState.run uses.
    self._model.npy["tfm"][:, :] = tfm
    self._model.npy["big_tfm"][:, :] = big_tfm
    self._pending_warp = self._model.warp(
      **{k: self._model.input_queues[k] for k in WARP_INPUTS},
      frame=frame_tensor,
      big_frame=big_frame_tensor,
    )

  def start(self, frame: int, big_frame: int, tfm, big_tfm) -> None:
    # Live modeld gives us QCOM-importable VisionIPC buffer addresses.
    self._start_tensors(
      self._frame_tensor("img", frame),
      self._frame_tensor("big_img", big_frame),
      tfm,
      big_tfm,
    )

  def run_arrays(self, frame, big_frame, tfm, big_tfm):
    """Recorded-parity path: explicitly upload ordinary host NV12 arrays to QCOM."""
    import numpy as np
    from tinygrad.tensor import Tensor

    road = np.ascontiguousarray(frame, dtype=np.uint8).reshape(-1)
    wide = np.ascontiguousarray(big_frame, dtype=np.uint8).reshape(-1)
    if road.size != self._frame_size["img"] or wide.size != self._frame_size["big_img"]:
      raise ValueError(
        f"Recorded NV12 size changed: {road.size}/{wide.size}, expected {self._frame_size['img']}/{self._frame_size['big_img']}"
      )
    self._start_tensors(
      Tensor(road, device=self._model.WARP_DEV).realize(),
      Tensor(wide, device=self._model.WARP_DEV).realize(),
      tfm,
      big_tfm,
    )
    self.wait()
    return self.output

  def wait(self) -> None:
    """Synchronize the launched QCOM warp and copy it to the stable send buffer."""
    import numpy as np

    warped, self._pending_warp = self._pending_warp, None
    if warped is None:
      raise RuntimeError("Native modeld warp wait() without start()")
    value = warped.numpy()
    if value.shape != self.output.shape or value.dtype != np.uint8:
      raise RuntimeError(f"Native modeld warp returned {value.shape} {value.dtype}")
    np.copyto(self.output, value)
    # Keep the realized QCOM Tensor available for the resident policy during
    # CTM hot recovery. Normal remote authority never consumes it and the next
    # start() clears it.
    self._local_warp = warped

  def take_local_warp(self):
    """Return the just-computed native QCOM warp once, without recomputing it."""
    warped, self._local_warp = self._local_warp, None
    return warped

def attach_native(small_model, cam_w: int, cam_h: int, *, runner: str = 'stock'):
  """Stage a native Jetlink model; Zoompilot owns all swaps and demotions."""
  from openpilot.jetlink_authority import (_Small, _Control, _Progress,
                                             _prepare_small_reset, _reset_small, discover_phone,
                                             PORT, MODEL_SHA, MODEL_NBYTES)
  from openpilot.common.swaglog import cloudlog
  from jetlink.client import JetlinkClient
  from jetlink.openpilot.joining import JoiningModelState
  from jetlink.openpilot.model_state import (
    HOLDS_IN_A_ROW,
    HOLD_WINDOW,
    PROVING_FRAMES,
    SETTLING_FRAMES,
    JetlinkModelState,
  )
  from jetlink.openpilot.stock import Stock

  # Stock is the only runner whose modeld interface has been checked here.
  if runner != 'stock':
    raise RuntimeError(f'Native LS2 adapter not qualified for local runner {runner!r}')
  _prepare_small_reset(small_model)
  stock = Stock()
  face = stock.model_face()
  # Match Zoompilot/Clarity's architecture: preprocessing stays on the comma
  # and uses the fork's own compiled modeld warp. No parallel V5.8 warp math.
  if hasattr(small_model, "packed_input"):
    from openpilot.jetlink_recorded_warp import PackedWarp
    warp = PackedWarp(small_model)
  else:
    warp = NativeModeldWarp(small_model)

  def connect(should_stop=None):
    if should_stop is not None and should_stop():
      raise InterruptedError('Zoompilot join stopped')
    host = discover_phone()  # current phone USB-NCM gateway, verified usb0
    transport = _pixel_transport(host, PORT)
    client = JetlinkClient(transport, deadline=JETLINK_FRAME_FAILURE_S,
                           name='XNOR-TensorG6-native-LS2', want_hidden=False)

    def socket_ends():
      try:
        return transport.sock.getsockname(), transport.sock.getpeername()
      except Exception:
        return None, None

    stage = 'hello'
    try:
      local, peer = socket_ends()
      cloudlog.warning(
        'xnor-jetlink: Pixel TCP connected local=%s peer=%s host=%s:%s',
        local, peer, host, PORT,
      )

      hello = client.hello(timeout=3.0)
      # Our native Pixel adapter does not use 0.10.4's early FRAME_PART path.
      # Keep the proven full-frame path explicit even if the 0.10.4 server
      # advertises the new capability.
      client.frame_parts = False
      udp = bool(client.t.datagrams)
      cloudlog.warning(
        'xnor-jetlink: Pixel HELLO ok udp=%s frame_port=%s frame_token=%s '
        'server_frame_parts=%s engine_state=%s loaded=%s backend=%s device=%s phone_health=%s',
        udp, hello.get('frame_port'), hello.get('frame_token'),
        hello.get('frame_parts'), hello.get('engine_state'),
        str(hello.get('loaded'))[:16], hello.get('backend'),
        hello.get('device'), hello.get('phone_health'),
      )

      if not udp:
        # 0.10.4 must not turn a missing UDP offer into a connection teardown.
        # Continue over the already-working USB-NCM TCP socket. This is also a
        # clean discriminator: if the engine loads / frames start, the break is
        # specifically the server's UDP-offer detection.
        client.deadline = max(client.deadline, 0.75)
        cloudlog.warning(
          'xnor-jetlink: Pixel did not offer UDP; keeping TCP/5599 session alive '
          'and using full-frame TCP fallback (deadline=%.2fs)',
          client.deadline,
        )

      stage = 'engine'
      spec = client.ensure_engine(MODEL_SHA, MODEL_NBYTES, frame_skip=4,
                                  build_timeout=PIXEL_SERVER_TIMEOUT_S,
                                  should_stop=should_stop)
      cloudlog.warning(
        'xnor-jetlink: Pixel engine ready sha=%s frame_skip=%s udp=%s',
        str(getattr(spec, 'sha256', ''))[:16],
        getattr(spec, 'frame_skip', None), bool(client.t.datagrams),
      )

      stage = 'spec'
      _model_spec_checks(spec)
      return client, spec
    except Exception as exc:
      local, peer = socket_ends()
      cloudlog.warning(
        'xnor-jetlink: Pixel setup failed stage=%s error=%s: %s '
        'local=%s peer=%s udp=%s',
        stage, type(exc).__name__, exc, local, peer,
        bool(getattr(client.t, 'datagrams', False)),
      )
      client.close()
      raise

  class LS2JetlinkModelState(JetlinkModelState):
    """LS2 model state with CTM V2's proven hold/demotion envelope."""

    def __init__(self, *args, **kwargs):
      super().__init__(*args, **kwargs)
      self._ls2_proving_holds = 0

    @property
    def _can_hold(self) -> bool:
      return bool(LS2_HOLD_FRAME_S) and self.client.last_output is not None

    def _hold_left(self, frame) -> float:
      return LS2_HOLD_FRAME_S - (time.perf_counter() - frame.t0)

    def _note_hold(self, held: bool) -> str | None:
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
        self._ls2_proving_holds += 1
        if self._holds_in_a_row > LS2_PROVING_MAX_CONSECUTIVE_HOLDS:
          return f'held {self._holds_in_a_row} consecutive frames while proving'
        if self._ls2_proving_holds > LS2_PROVING_MAX_POST_SETTLE_HOLDS:
          return f'held {self._ls2_proving_holds} frames in the first {PROVING_FRAMES}'
        return None

      if self._holds_in_a_row >= HOLDS_IN_A_ROW:
        return f'held {self._holds_in_a_row} frames in a row'
      if len(self._holds) > LS2_LIVE_HOLDS_ALLOWED:
        return f'held {len(self._holds)} frames in {HOLD_WINDOW:.0f} s'
      return None

    def run(self, bufs, transforms, inputs, after_enqueue=None):
      """Run LS2 one frame behind after synchronously priming valid output.

      The first inference waits normally so recurrent state and a finite output
      are established. Later cycles match CTM's camera-safe pipeline: drain the
      prior reply while preparing this frame, submit this frame, and publish
      the newest already-validated output without spending the remaining
      camera cadence synchronously waiting on the phone.
      """
      if self.client.last_output is None:
        return super().run(bufs, transforms, inputs, after_enqueue)

      self.prepare(bufs, transforms, inputs)
      events = self.client.take_reply_events()

      self.send(after_enqueue is not None)
      frame, self._frame = self._frame, None

      if after_enqueue is not None:
        after_enqueue()

      self.client.drain()
      events.extend(self.client.take_reply_events())

      if self.client.last_output is None:
        raise RuntimeError("LS2 live pipeline has no reusable output")

      fresh = bool(events)
      held = self.held = not fresh
      self.behind = self._note_hold(held)

      lag_frames = None
      if events:
        latest = events[-1]
        lag_frames = self._frame_id - latest.frame_id
        if not 0 <= lag_frames <= LS2_PIPELINE_MAX_FRAME_LAG:
          # Setting behind alone still publishes this result. The joining
          # wrapper reruns the same camera frame locally on an exception.
          self.behind = f'reply lag {lag_frames} frames in live LS2 pipeline'
          raise RuntimeError(self.behind)
        self.trips.record(latest.observed_s, latest.total_us)
      else:
        self.trips.record(LS2_HOLD_FRAME_S, self.client.last_timings[2])

      outputs = self._outputs(self.client.last_output)

      now = time.monotonic()
      log_hold = held and (self.trips.held <= 3 or now - self._last_hold_logged >= 1.0)
      if self._frame_id <= 3 or log_hold:
        if held:
          self._last_hold_logged = now
        gpu_us, queue_us, total_us = self.client.last_timings
        newest_ms = events[-1].observed_s * 1e3 if events else -1.0
        self._log.warning(
          "jetlink: LS2 pipeline frame %d local %.1f ms fresh=%d reply %.1f ms%s; "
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

  def build(client, spec):
    _model_spec_checks(spec)
    return LS2JetlinkModelState(client, spec, warp, face=face,
                                log=cloudlog, event=cloudlog.event)

  cloudlog.warning('xnor-jetlink: native Jetlink client + exact 0.11.2 modeld warp staged; stock fallback retained; parity validation required')
  return JoiningModelState(_Small(small_model, normalize_stock_views=True), connect, build,
                           reset_small=lambda: _reset_small(small_model),
                           progress=_Progress(), log=cloudlog,
                           in_control=_Control.in_control,
                           name=lambda sha: 'XNOR LS2 Tensor G6 (native Jetlink)')
