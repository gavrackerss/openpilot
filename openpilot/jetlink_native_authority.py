#!/usr/bin/env python3
"""XNOR Jetlink V5.9.9: native JetlinkClient + JetlinkModelState, Pixel protocol-v3.

The native Jetlink frame lifecycle, hold accounting, parser, and Zoompilot
joining/demotion logic own timing. This module adds only the Pixel USB-tether
transport adapter and the camera-warp adapter ported to the resident 1.0 modeld.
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

import ctypes
import errno
import socket
import subprocess
import threading
import time
from typing import Any

VERSION = '5.9.9-pixel-ncm-preemptive-tcp-fallback'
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

# A hard UDP failure poisons the C3X-side data path for the rest of modeld's
# lifetime. Repeated HELLO sessions otherwise accept another Pixel UDP offer
# over the same usb0/kernel state and reproduce the failure indefinitely.
# TCP/5599 remains on the same verified USB route and must pass the normal
# model-specific recovery proof before it can regain authority.
_udp_quarantine_lock = threading.Lock()
_udp_quarantine_reason: str | None = None
_udp_quarantine_at = 0.0
_transport_baseline_logged = False
_tcp_recovery_logged = False
_tcp_failure_logged = False

_CDC_NCM_EARLY_WARNING = "kevent 2 may have been dropped"
_CDC_NCM_UNREGISTER = "kernel is trying to unregister usb0"


class _IOVec(ctypes.Structure):
  _fields_ = [("iov_base", ctypes.c_void_p), ("iov_len", ctypes.c_size_t)]


class _MsgHdr(ctypes.Structure):
  _fields_ = [
    ("msg_name", ctypes.c_void_p),
    ("msg_namelen", ctypes.c_uint),
    ("msg_iov", ctypes.POINTER(_IOVec)),
    ("msg_iovlen", ctypes.c_size_t),
    ("msg_control", ctypes.c_void_p),
    ("msg_controllen", ctypes.c_size_t),
    ("msg_flags", ctypes.c_int),
  ]


class _MMsgHdr(ctypes.Structure):
  _fields_ = [("msg_hdr", _MsgHdr), ("msg_len", ctypes.c_uint)]


class DatagramBatchError(OSError):
  """Preserve progress across a failed multi-call sendmmsg batch."""
  def __init__(self, code: int, message: str, submitted: int, calls: int):
    super().__init__(code, message)
    self.submitted = submitted
    self.calls = calls


def udp_sendmmsg(sock: socket.socket, datagrams) -> tuple[int, int]:
  """Send the proven Jetlink UDP fragments without a legacy migration import."""
  libc = ctypes.CDLL(None, use_errno=True)
  sendmmsg = getattr(libc, "sendmmsg", None)
  if sendmmsg is None:
    raise RuntimeError("Linux sendmmsg() unavailable")
  sendmmsg.argtypes = [ctypes.c_int, ctypes.POINTER(_MMsgHdr), ctypes.c_uint, ctypes.c_uint]
  sendmmsg.restype = ctypes.c_int
  datagrams = list(datagrams)
  if not datagrams:
    return 0, 0
  if len(datagrams) > 1024:
    raise ValueError("Too many datagrams for one sendmmsg batch")

  msg_array = (_MMsgHdr * len(datagrams))()
  keepalive = []
  totals = []
  for i, parts in enumerate(datagrams):
    vec = (_IOVec * len(parts))()
    keepalive.append(vec)
    total = 0
    for j, part in enumerate(parts):
      part = memoryview(part).cast("B")
      try:
        owner = (ctypes.c_char * len(part)).from_buffer(part)
      except (TypeError, BufferError):
        owner = ctypes.create_string_buffer(part.tobytes())
      keepalive.append(owner)
      vec[j].iov_base = ctypes.addressof(owner)
      vec[j].iov_len = len(part)
      total += len(part)
    msg_array[i].msg_hdr.msg_iov = ctypes.cast(vec, ctypes.POINTER(_IOVec))
    msg_array[i].msg_hdr.msg_iovlen = len(parts)
    totals.append(total)

  submitted = 0
  calls = 0
  while submitted < len(datagrams):
    tail = ctypes.cast(
      ctypes.byref(msg_array, submitted * ctypes.sizeof(_MMsgHdr)),
      ctypes.POINTER(_MMsgHdr),
    )
    ret = sendmmsg(sock.fileno(), tail, len(datagrams) - submitted, 0)
    calls += 1
    if ret < 0:
      code = ctypes.get_errno()
      if code == errno.EINTR:
        continue
      raise DatagramBatchError(code, "sendmmsg USB UDP upload failed", submitted, calls)
    if ret == 0:
      raise DatagramBatchError(errno.EIO, "Jetlink sendmmsg submitted no datagrams", submitted, calls)
    if ret > len(datagrams) - submitted:
      raise DatagramBatchError(errno.EIO, "Jetlink sendmmsg returned invalid count", submitted + ret, calls)
    for i in range(submitted, submitted + ret):
      if msg_array[i].msg_len != totals[i]:
        raise DatagramBatchError(errno.EIO, f"Short Jetlink UDP datagram: {msg_array[i].msg_len}/{totals[i]}",
                                 submitted + ret, calls)
    submitted += ret
  return submitted, calls


def udp_quarantined() -> bool:
  with _udp_quarantine_lock:
    return _udp_quarantine_reason is not None


def _cdc_ncm_failure_reason(line: str) -> str | None:
  """Return a bounded reason when the C3X CDC-NCM link starts failing.

  The real-road failure emits repeated ``cdc_ncm ... usb0: kevent 2 may have
  been dropped`` warnings well before sendmmsg returns EINVAL and usb0 is
  unregistered. Watching only new kernel messages lets us demote while the
  verified TCP socket and route still exist; old warnings in the ring buffer
  must never poison a later session.
  """
  normalized = " ".join(line.strip().lower().split())
  if "usb0" not in normalized:
    return None
  if "cdc_ncm" in normalized and _CDC_NCM_EARLY_WARNING in normalized:
    return "CDC-NCM usb0 reported a dropped kevent before transport teardown"
  if _CDC_NCM_UNREGISTER in normalized:
    return "C3X kernel started unregistering usb0"
  return None


def _read_text(path: str, limit: int = 4096) -> str | None:
  try:
    with open(path, encoding="utf-8", errors="replace") as f:
      return f.read(limit).strip()
  except OSError:
    return None


def _socket_diagnostics(sock: socket.socket | None) -> dict[str, Any]:
  if sock is None:
    return {}
  result: dict[str, Any] = {"fd": sock.fileno()}
  for name, fn in (
    ("local", sock.getsockname),
    ("peer", sock.getpeername),
    ("so_error", lambda: sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)),
    ("sndbuf", lambda: sock.getsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF)),
    ("rcvbuf", lambda: sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)),
  ):
    try:
      result[name] = fn()
    except OSError as exc:
      result[name] = f"{type(exc).__name__}: {exc}"
  return result


def _udp_snmp() -> dict[str, int]:
  raw = _read_text("/proc/net/snmp", 64 * 1024) or ""
  lines = [line.split() for line in raw.splitlines() if line.startswith("Udp:")]
  if len(lines) < 2:
    return {}
  try:
    return {key: int(value) for key, value in zip(lines[-2][1:], lines[-1][1:], strict=False)}
  except ValueError:
    return {}


def _usb0_diagnostics() -> dict[str, Any]:
  base = "/sys/class/net/usb0"
  result: dict[str, Any] = {
    key: _read_text(f"{base}/{key}")
    for key in ("operstate", "carrier", "mtu", "address")
  }
  result["statistics"] = {
    key: _read_text(f"{base}/statistics/{key}")
    for key in (
      "rx_bytes", "rx_packets", "rx_errors", "rx_dropped",
      "tx_bytes", "tx_packets", "tx_errors", "tx_dropped",
    )
  }
  return result


def _command_output(args: list[str], limit: int = 4096) -> str:
  try:
    proc = subprocess.run(args, capture_output=True, text=True, timeout=1.0, check=False)
    output = (proc.stdout or proc.stderr).strip()
    return output[-limit:]
  except Exception as exc:
    return f"{type(exc).__name__}: {exc}"


def _net_drops(transport) -> int | None:
  try:
    return transport.net_drops() if transport is not None else None
  except Exception:
    return None


def _log_transport_diagnostics(phase: str, reason: str, transport=None) -> None:
  """Collect failure evidence away from modeld's realtime frame thread."""
  from openpilot.common.swaglog import cloudlog

  tcp_sock = getattr(transport, "sock", None)
  udp_entry = getattr(transport, "_udp", None)
  udp_sock = udp_entry[0] if udp_entry else None
  peer = _socket_diagnostics(tcp_sock).get("peer")
  peer_host = str(peer[0]) if isinstance(peer, (tuple, list)) and peer else "10.169.232.180"
  cloudlog.event(
    "jetlinkTransportDiagnostic",
    phase=phase,
    reason=reason,
    udp_quarantined=udp_quarantined(),
    quarantine_age_s=max(0.0, time.monotonic() - _udp_quarantine_at) if udp_quarantined() else 0.0,
    tcp=_socket_diagnostics(tcp_sock),
    udp=_socket_diagnostics(udp_sock),
    last_send=dict(getattr(transport, "last_send", {}) or {}),
    send_totals=dict(getattr(transport, "send_totals", {}) or {}),
    usb0=_usb0_diagnostics(),
    udp_snmp=_udp_snmp(),
    softnet_drops=_net_drops(transport),
    route=_command_output(["ip", "-4", "route", "get", peer_host]),
    link=_command_output(["ip", "-s", "link", "show", "dev", "usb0"]),
    qdisc=_command_output(["tc", "-s", "qdisc", "show", "dev", "usb0"]),
    sockets=_command_output(["ss", "-s"]),
    tcp_socket=_command_output(["ss", "-tin", "dst", peer_host]),
    udp_socket=_command_output(["ss", "-uin", "dst", peer_host]),
    kernel_tail=_command_output(["dmesg", "--ctime", "--level=err,warn"], 8192),
  )


def schedule_transport_diagnostics(phase: str, reason: str, transport=None) -> None:
  threading.Thread(
    target=_log_transport_diagnostics,
    args=(phase, reason, transport),
    name=f"jetlink-{phase}-diagnostics",
    daemon=True,
  ).start()


def quarantine_udp(reason: str, transport=None) -> bool:
  """Disable Pixel UDP until modeld restarts. Return True on the first edge."""
  global _udp_quarantine_reason, _udp_quarantine_at
  with _udp_quarantine_lock:
    first = _udp_quarantine_reason is None
    if first:
      _udp_quarantine_reason = reason
      _udp_quarantine_at = time.monotonic()
  if first:
    from openpilot.common.swaglog import cloudlog
    cloudlog.error(
      "xnor-jetlink: quarantining Pixel UDP for this drive (%s); next session uses TCP/5599",
      reason,
    )
    schedule_transport_diagnostics("udp_quarantine", reason, transport)
  return first


def note_transport_connected(transport, mode: str, reason: str) -> None:
  global _transport_baseline_logged, _tcp_recovery_logged
  if mode == "udp" and not _transport_baseline_logged:
    _transport_baseline_logged = True
    schedule_transport_diagnostics("udp_baseline", reason, transport)
  elif mode == "tcp" and not _tcp_recovery_logged:
    _tcp_recovery_logged = True
    schedule_transport_diagnostics("tcp_recovery", reason, transport)


def note_transport_failed(transport, mode: str, reason: str) -> None:
  global _tcp_failure_logged
  if mode == "tcp" and not _tcp_failure_logged:
    _tcp_failure_logged = True
    schedule_transport_diagnostics("tcp_failure", reason, transport)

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

  class PixelUsbTransport(TcpTransport):
    def __init__(self, sock):
      super().__init__(sock)
      self._ncm_monitor_stop = threading.Event()
      self._ncm_monitor_proc = None
      self._ncm_monitor_thread = None
      self._preemptive_tcp_reason = None
      self.last_send = {}
      self.send_totals = {
        'frames': 0,
        'stream_bytes': 0,
        'datagrams': 0,
        'calls': 0,
        'errors': 0,
        'einval_retries': 0,
        'udp_frames': 0,
        'tcp_frames': 0,
      }

    def on_the_cable(self):
      # Caller checked the current route is usb0. This is a tether, not WiFi.
      return True

    def link_info(self):
      # Custom Android V5.8 expects kind=usb to advertise its UDP frame port.
      # Native Jetlink phone-dialled mode uses kind=cable instead; passing
      # that through here can silently suppress the phone's UDP offer.
      return {'kind': 'usb'}

    def _note_cdc_ncm_warning(self, line: str) -> bool:
      reason = _cdc_ncm_failure_reason(line)
      if reason is None or self._preemptive_tcp_reason is not None:
        return False
      self._preemptive_tcp_reason = reason
      quarantine_udp(reason, self)
      return True

    def _monitor_cdc_ncm(self) -> None:
      """Watch only future kernel messages; never replay stale dmesg history."""
      from openpilot.common.swaglog import cloudlog

      proc = None
      try:
        proc = subprocess.Popen(
          ["dmesg", "--follow-new", "--raw"],
          stdout=subprocess.PIPE,
          stderr=subprocess.PIPE,
          text=True,
          bufsize=1,
        )
        self._ncm_monitor_proc = proc
        # close() may win the race while Popen is still creating the child.
        # Do not block on stdout waiting for the next kernel message in that
        # case; the finally block terminates and reaps the retired watcher.
        if self._ncm_monitor_stop.is_set():
          return
        if proc.stdout is None:
          raise RuntimeError("dmesg monitor has no stdout")
        for line in proc.stdout:
          if self._ncm_monitor_stop.is_set():
            break
          if self._note_cdc_ncm_warning(line):
            cloudlog.error(
              "xnor-jetlink: pre-failure CDC-NCM warning detected; demoting to "
              "QCOM before proved TCP recovery: %s",
              line.strip(),
            )
            break
        if not self._ncm_monitor_stop.is_set() and proc.poll() not in (None, 0):
          error = proc.stderr.read(512).strip() if proc.stderr is not None else ""
          cloudlog.warning(
            "xnor-jetlink: CDC-NCM warning monitor exited rc=%s error=%s; "
            "terminal UDP quarantine remains armed",
            proc.returncode, error,
          )
      except Exception as exc:
        if not self._ncm_monitor_stop.is_set():
          cloudlog.warning(
            "xnor-jetlink: CDC-NCM warning monitor unavailable (%s: %s); "
            "terminal UDP quarantine remains armed",
            type(exc).__name__, exc,
          )
      finally:
        self._ncm_monitor_proc = None
        if proc is not None and proc.poll() is None:
          proc.terminate()
          try:
            proc.wait(timeout=0.5)
          except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=0.5)

    def _start_cdc_ncm_monitor(self) -> None:
      if self._ncm_monitor_thread is not None and self._ncm_monitor_thread.is_alive():
        # use_datagrams() first stops any prior offer. Give that reader a
        # bounded moment to observe terminate before replacing it.
        self._ncm_monitor_thread.join(timeout=0.2)
        if self._ncm_monitor_thread.is_alive():
          return
      self._ncm_monitor_stop.clear()
      self._ncm_monitor_thread = threading.Thread(
        target=self._monitor_cdc_ncm,
        name="jetlink-cdc-ncm-monitor",
        daemon=True,
      )
      self._ncm_monitor_thread.start()

    def _stop_cdc_ncm_monitor(self) -> None:
      self._ncm_monitor_stop.set()
      proc = self._ncm_monitor_proc
      if proc is not None and proc.poll() is None:
        proc.terminate()

    def use_datagrams(self, port: int, token: int) -> bool:
      if udp_quarantined():
        # Do not change an existing UDP session to TCP in place. It must
        # fail normally; a fresh connection can negotiate proved TCP.
        return False
      enabled = super().use_datagrams(port, token)
      if enabled and udp_quarantined():
        # A different session/early-frame failure raced the HELLO offer.
        # This transport is not yet authoritative.
        self.stop_datagrams()
        return False
      if enabled:
        self._start_cdc_ncm_monitor()
      return enabled

    def stop_datagrams(self) -> None:
      self._stop_cdc_ncm_monitor()
      super().stop_datagrams()

    def close(self) -> None:
      self._stop_cdc_ncm_monitor()
      super().close()

    def send(self, msg_type: int, seq: int, parts=(), flags: int = 0,
             timeout: float | None = None) -> None:
      # The custom Pixel server receives inference uploads over its negotiated
      # UDP frame channel. Keep the proven Jetlink production packetisation:
      # roughly seven equal application datagrams per ~393 KB inference frame.
      if msg_type == P.Msg.INFER_REQ and self.datagrams:
        self.send_datagrams(msg_type, seq, parts, flags)
        return
      if msg_type == P.Msg.INFER_REQ:
        self._send_infer_tcp(msg_type, seq, parts, flags, timeout)
        return
      super().send(msg_type, seq, parts, flags, timeout)

    def _send_infer_tcp(self, msg_type: int, seq: int, parts=(), flags: int = 0,
                        timeout: float | None = None) -> bool:
      """Send one complete inference request on the ordered TCP control stream."""
      parts = tuple(parts)
      stream_bytes = sum(memoryview(part).nbytes for part in self._frame(msg_type, seq, parts, flags))
      started = time.perf_counter()
      self.last_send = {
        'seq': seq,
        'stream_bytes': stream_bytes,
        'datagrams': 0,
        'mode': 'tcp',
        'calls': 1,
      }
      try:
        super().send(msg_type, seq, parts, flags, timeout)
      except Exception as exc:
        self.last_send.update(error=f'{type(exc).__name__}: {exc}')
        self.send_totals['errors'] += 1
        raise
      finally:
        self.last_send['send_ms'] = round((time.perf_counter() - started) * 1e3, 3)

      self.send_totals['frames'] += 1
      self.send_totals['stream_bytes'] += stream_bytes
      self.send_totals['calls'] += 1
      self.send_totals['tcp_frames'] += 1
      return True

    def send_datagrams(self, msg_type: int, seq: int, parts=(), flags: int = 0,
                       wait: bool = True) -> bool:
      """0.10.4-compatible datagram sender for the legacy Pixel USB-tether path.

      Normal inference keeps the proven batched sendmmsg path. Early frame
      preload calls TcpTransport.send_ahead(), which now passes wait=False;
      use non-blocking serial sendmsg there so a full kernel queue skips only
      that preloaded frame instead of tearing down the otherwise healthy link.
      """
      # A warning detected by the background kernel watcher is an early edge,
      # not permission to put an unproved TCP path directly in authority. Let
      # ahead preload skip cleanly; the main frame raises on the next cycle,
      # which makes Zoompilot demote to resident QCOM. The following session
      # cannot negotiate UDP and must pass the normal LS2/CTM TCP proof.
      if self._preemptive_tcp_reason is not None:
        if not wait:
          return False
        raise LinkError(
          f"pre-failure CDC-NCM warning; proved TCP fallback required: "
          f"{self._preemptive_tcp_reason}"
        )
      if udp_quarantined():
        # A hard ahead-send error or another transport can quarantine UDP
        # without setting this transport's CDC-NCM warning field.
        if not wait:
          return False
        raise LinkError("UDP quarantined; proved TCP fallback required")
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
          quarantine_udp(f'UDP early-frame send failed: {type(exc).__name__}: {exc}', self)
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
        submitted = getattr(exc, 'submitted', 0)
        calls = getattr(exc, 'calls', 1)
        self.last_send.update(error=f'{type(exc).__name__}: {exc}', errno=exc.errno,
                              sent=submitted, calls=calls)
        self.send_totals['errors'] += 1
        # Retrying the complete message is valid only before any fragment
        # was accepted. Never replay a partially delivered batch or switch
        # an authoritative session's transport without a fresh proof.
        if exc.errno != errno.EINVAL or submitted != 0:
          quarantine_udp(f'UDP sendmmsg failed after {submitted}/{len(pieces)} datagrams: {type(exc).__name__}: {exc}', self)
          raise LinkError(f'Pixel USB datagram upload failed: {exc}') from exc
        self.send_totals['einval_retries'] += 1
        sent = 0
        try:
          for group in pieces:
            expected = sum(memoryview(part).nbytes for part in group)
            actual = udp.sendmsg(group, [], socket.MSG_DONTWAIT)
            if actual != expected:
              raise OSError(errno.EIO, f'short serial USB UDP datagram: {actual}/{expected}')
            sent += 1
          self.last_send.update(sent=sent, calls=len(pieces), mode='sendmsg-einval-retry')
        except OSError as retry_exc:
          self.last_send.update(retry_error=f'{type(retry_exc).__name__}: {retry_exc}',
                                retry_errno=retry_exc.errno, serial_sent=sent)
          reason = (
            f'UDP sendmmsg EINVAL and serial retry failed after {sent}/{len(pieces)} datagrams: '
            f'{type(retry_exc).__name__}: {retry_exc}'
          )
          quarantine_udp(reason, self)
          # Even when the first datagram was rejected, do not change an
          # authoritative session to unproved TCP in-place. Demote to resident
          # QCOM; the reconnect is forced to TCP and must pass the normal
          # model-specific shadow proof before remote authority can return.
          raise LinkError(
            f'Pixel USB datagram upload failed after {sent}/{len(pieces)} datagrams; '
            f'proved TCP fallback required: {retry_exc}'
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
        quarantine_udp(f'partial UDP batch {sent}/{len(pieces)}', self)
        raise LinkError(f'Partial Pixel datagram batch: {sent}/{len(pieces)}')

      self.send_totals['frames'] += 1
      self.send_totals['stream_bytes'] += total
      self.send_totals['datagrams'] += sent
      self.send_totals['calls'] += self.last_send.get('calls', 0)
      self.send_totals['udp_frames'] += 1
      return True

  return PixelUsbTransport.connect(host, port, timeout=3.0)




class NativeModeldWarp:
  """Run the compiled camera warp used by the resident 1.0 model.

  Zoompilot/Clarity keep camera preprocessing on the comma and feed the remote
  model the byte output of openpilot's own driving warp. XNOR previously
  reimplemented that step with the V5.8 CPU warp_indices path. This adapter
  deliberately reuses ModelState.warp, its transform tensors, QCOM device and
  NV12 geometry so LS2 receives exactly the same current-frame tensor the
  local 1.0 modeld preprocessing would produce.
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
  from jetlink.openpilot.joining import BEHIND, LEAVING, LOST, JoiningModelState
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
    forced_tcp = udp_quarantined()
    client.allow_datagrams = not forced_tcp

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
          'xnor-jetlink: LS2 using full-frame TCP/5599 fallback forced=%s '
          '(deadline=%.2fs); normal LS2 proving still applies',
          forced_tcp, client.deadline,
        )
        note_transport_connected(
          transport,
          'tcp',
          'UDP quarantined after a C3X transport failure' if forced_tcp else 'Pixel did not offer UDP',
        )
      else:
        note_transport_connected(transport, 'udp', 'LS2 USB datagrams negotiated')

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

    def send(self, want_telemetry: bool = False) -> None:
      """Quarantine a failed LS2 UDP session before the joiner reconnects."""
      try:
        super().send(want_telemetry)
      except Exception as exc:
        transport = self.client.t
        if transport.datagrams:
          quarantine_udp(
            f'LS2 UDP inference send failed: {type(exc).__name__}: {exc}; '
            f'last_send={getattr(transport, "last_send", {})}',
            transport,
          )
        else:
          note_transport_failed(
            transport,
            'tcp',
            f'LS2 TCP inference send failed: {type(exc).__name__}: {exc}',
          )
        raise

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

  class LS2RecoveringJoiningModelState(JoiningModelState):
    def _close_retired(self, retired, why: str) -> None:
      """Close a failed transport so a quarantined UDP path cannot be reused."""
      client = getattr(retired, 'client', retired)
      transport = getattr(client, 't', None)
      if why in (LOST, BEHIND):
        reason = f'LS2 session retired as {why}; last_send={getattr(transport, "last_send", {})}'
        if bool(getattr(transport, 'datagrams', False)):
          quarantine_udp(reason, transport)
        else:
          note_transport_failed(transport, 'tcp', reason)
      try:
        getattr(retired, 'stop_ahead', lambda: None)()
      except Exception:
        self._log.exception('xnor-jetlink: stopping retired LS2 early preload')
      self._leave(retired, LEAVING.get(why, why))
      try:
        retired.close()
      except Exception:
        self._log.exception('xnor-jetlink: closing retired Pixel LS2 session')

  cloudlog.warning('xnor-jetlink: native Jetlink client + resident 1.0 modeld warp staged; stock fallback retained; parity validation required')
  return LS2RecoveringJoiningModelState(
    _Small(small_model, normalize_stock_views=True), connect, build,
    reset_small=lambda: _reset_small(small_model),
    progress=_Progress(), log=cloudlog,
    in_control=_Control.in_control,
    name=lambda sha: 'XNOR LS2 Tensor G6 (native Jetlink)',
  )
