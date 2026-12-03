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
import functools
import socket
import time
from typing import Any

VERSION = '5.9.5-mtu-safe-usb-udp'
MODEL_W, MODEL_H = 512, 256
PIXEL_SERVER_TIMEOUT_S = 20.0
JETLINK_FRAME_FAILURE_S = 0.20  # Native Jetlink's existing peer-dead limit, NOT a hold budget.

# Keep each Pixel inference UDP packet below usb0's normal 1500-byte IPv4 MTU:
# 1400 Jetlink stream bytes + 20-byte JFRM header + 8-byte UDP + 20-byte IPv4
# = 1448 bytes. This avoids kernel IP fragmentation/reassembly entirely.
PIXEL_UDP_STREAM_PAYLOAD = 1400
PIXEL_UDP_IPV4_WIRE_BYTES = PIXEL_UDP_STREAM_PAYLOAD + 20 + 8 + 20


@functools.lru_cache(maxsize=8)
def _pixel_datagram_pieces(total: int) -> tuple[tuple[int, int], ...]:
  if total <= 0:
    raise ValueError(f'Invalid Pixel UDP frame size: {total}')
  pieces = []
  offset = 0
  while offset < total:
    size = min(PIXEL_UDP_STREAM_PAYLOAD, total - offset)
    pieces.append((offset, size))
    offset += size
  return tuple(pieces)


def _model_spec_checks(spec: Any) -> None:
  """Use the existing V5.9.2 manifest validation, plus native client byte sizes."""
  from openpilot.jetlink_authority import validate_spec, MODEL_HW, REPLY_FLOATS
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
  from jetlink.transport.tcp import TcpTransport
  from jetlink.transport.base import LinkError, advance, take
  from openpilot.jetlink_shadow_bench import udp_sendmmsg

  class PixelUsbTransport(TcpTransport):
    def __init__(self, sock):
      super().__init__(sock)
      self.last_send = {}
      self._pixel_pmtud = False

    def on_the_cable(self):
      # Caller checked the current route is usb0. This is a tether, not WiFi.
      return True

    def use_datagrams(self, port: int, token: int) -> bool:
      ok = super().use_datagrams(port, token)
      if not ok or self._udp is None:
        return ok

      # Fragmentation must never be required for the production Pixel path.
      # Linux exposes these constants inconsistently through Python, so use the
      # stable Linux numeric values only on this Linux-only USB transport.
      udp, _ = self._udp
      try:
        udp.setsockopt(socket.IPPROTO_IP,
                       getattr(socket, 'IP_MTU_DISCOVER', 10),
                       getattr(socket, 'IP_PMTUDISC_DO', 2))
        self._pixel_pmtud = True
      except OSError:
        self._pixel_pmtud = False
      return True

    def link_info(self):
      # Custom Android V5.8 expects kind=usb to advertise its UDP frame port.
      # Native Jetlink phone-dialled mode uses kind=cable instead; passing
      # that through here can silently suppress the phone's UDP offer.
      return {'kind': 'usb'}

    def send(self, msg_type: int, seq: int, parts=(), flags: int = 0,
             timeout: float | None = None) -> None:
      # The custom Pixel V5.8 server receives inference uploads over its
      # negotiated UDP frame channel. The generic Jetlink client normally
      # sends frame 1 over the control stream because there is no prior output
      # to hold yet; that ~393 KB TCP send can block until the 200 ms model
      # deadline and kill the first handover. Route every inference upload,
      # including frame 1, through the already-negotiated USB datagram path.
      if msg_type == P.Msg.INFER_REQ and self.datagrams:
        self.send_datagrams(msg_type, seq, parts, flags)
        return
      super().send(msg_type, seq, parts, flags, timeout)

    def send_datagrams(self, msg_type: int, seq: int, parts=(), flags: int = 0) -> None:
      if self._udp is None:
        raise LinkError('Pixel UDP not negotiated')
      udp, token = self._udp

      # The stock Jetlink UDP transport uses ~65 KB UDP datagrams. usb0 has a
      # 1500-byte MTU, so those are fragmented into dozens of IPv4 fragments.
      # Pixel's reassembler already keys pieces by token/seq/offset/total, so
      # use many MTU-safe application datagrams instead of relying on IP
      # fragmentation. sendmmsg keeps the whole frame to one syscall batch.
      bufs = self._frame(msg_type, seq, parts, flags)
      total = sum(part.nbytes for part in bufs)
      pieces = []
      for offset, size in _pixel_datagram_pieces(total):
        header = P.pack_datagram_header(token, seq, offset, total)
        pieces.append([header, *take(advance(bufs, offset), size)])

      started = time.perf_counter()
      self.last_send = {
        'seq': seq,
        'stream_bytes': total,
        'datagrams': len(pieces),
        'stream_payload': PIXEL_UDP_STREAM_PAYLOAD,
        'max_ipv4_bytes': PIXEL_UDP_IPV4_WIRE_BYTES,
        'pmtud': self._pixel_pmtud,
        'mode': 'sendmmsg',
      }

      try:
        sent, calls = udp_sendmmsg(udp, pieces)
        self.last_send.update(sent=sent, calls=calls)
      except OSError as exc:
        self.last_send.update(error=f'{type(exc).__name__}: {exc}', errno=exc.errno)
        # The real-road failure at 355 s was a one-off EINVAL from sendmmsg
        # while the connected USB UDP socket remained present. Preserve the
        # exact datagrams and retry only that syscall-specific failure with
        # ordinary sendmsg. A genuine socket/link error still fails closed.
        if exc.errno != errno.EINVAL:
          raise LinkError(f'Pixel USB datagram upload failed: {exc}') from exc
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
        raise LinkError(f'Pixel USB datagram upload failed: {exc}') from exc
      finally:
        self.last_send['send_ms'] = round((time.perf_counter() - started) * 1e3, 3)

      if sent != len(pieces):
        self.last_send['error'] = f'partial batch {sent}/{len(pieces)}'
        raise LinkError(f'Partial Pixel datagram batch: {sent}/{len(pieces)}')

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

def attach_native(small_model, cam_w: int, cam_h: int, *, runner: str = 'stock'):
  """Stage a native Jetlink model; Zoompilot owns all swaps and demotions."""
  from openpilot.jetlink_authority import (_Small, _Control, _Progress,
                                             _prepare_small_reset, _reset_small, discover_phone,
                                             PORT, MODEL_SHA, MODEL_NBYTES)
  from openpilot.common.swaglog import cloudlog
  from jetlink.client import JetlinkClient
  from jetlink.openpilot.joining import JoiningModelState
  from jetlink.openpilot.model_state import JetlinkModelState
  from jetlink.openpilot.stock import Stock

  # Stock is the only runner whose modeld interface has been checked here.
  if runner != 'stock':
    raise RuntimeError(f'Native LS2 adapter not qualified for local runner {runner!r}')
  _prepare_small_reset(small_model)
  stock = Stock()
  face = stock.model_face()
  # Match Zoompilot/Clarity's architecture: preprocessing stays on the comma
  # and uses the fork's own compiled modeld warp. No parallel V5.8 warp math.
  warp = NativeModeldWarp(small_model)

  def connect(should_stop=None):
    if should_stop is not None and should_stop():
      raise InterruptedError('Zoompilot join stopped')
    host = discover_phone()  # current phone USB-NCM gateway, verified usb0
    transport = _pixel_transport(host, PORT)
    client = JetlinkClient(transport, deadline=JETLINK_FRAME_FAILURE_S,
                           name='XNOR-TensorG6-native-LS2', want_hidden=False)
    try:
      hello = client.hello(timeout=3.0)
      if not client.t.datagrams:
        raise RuntimeError('Custom Pixel server did not negotiate USB UDP frames')
      spec = client.ensure_engine(MODEL_SHA, MODEL_NBYTES, frame_skip=4,
                                  build_timeout=PIXEL_SERVER_TIMEOUT_S,
                                  should_stop=should_stop)
      _model_spec_checks(spec)
      return client, spec
    except Exception:
      client.close()
      raise

  def build(client, spec):
    _model_spec_checks(spec)
    # Native JetlinkModelState owns prepare->send->end, output parsing,
    # HOLD_FRAME measured from warp start, and _note_hold().
    return JetlinkModelState(client, spec, warp, face=face,
                             log=cloudlog, event=cloudlog.event)

  cloudlog.warning('xnor-jetlink: native Jetlink client + exact 0.11.2 modeld warp staged; stock fallback retained; parity validation required')
  return JoiningModelState(_Small(small_model, normalize_stock_views=True), connect, build,
                           reset_small=lambda: _reset_small(small_model),
                           progress=_Progress(), log=cloudlog,
                           in_control=_Control.in_control,
                           name=lambda sha: 'XNOR LS2 Tensor G6 (native Jetlink)')
