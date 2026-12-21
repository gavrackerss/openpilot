#!/usr/bin/env python3
"""Regression coverage for XNOR Pixel USB Jetlink transport reliability."""

from pathlib import Path
import errno
import socket
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
NATIVE_PATH = ROOT / "openpilot/jetlink_native_authority.py"


class JetlinkUsbTransportReliability(unittest.TestCase):
  def test_production_restores_proven_jetlink_piece_layout(self):
    source = NATIVE_PATH.read_text()
    self.assertIn("VERSION = '5.9.9-pixel-ncm-preemptive-tcp-fallback'", source)
    self.assertIn("from jetlink.transport.tcp import TcpTransport, datagrams", source)
    self.assertIn("for group in datagrams(self._frame(msg_type, seq, parts, flags), token, seq):", source)
    self.assertNotIn("IP_MTU_DISCOVER", source)
    self.assertNotIn("IP_PMTUDISC_DO", source)

  def test_transport_keeps_batch_diagnostics_and_einval_recovery(self):
    source = NATIVE_PATH.read_text()
    self.assertIn("self.last_send = {", source)
    self.assertIn("self.send_totals = {", source)
    self.assertIn("'frames': 0", source)
    self.assertIn("'stream_bytes': 0", source)
    self.assertIn("'datagrams': 0", source)
    self.assertIn("'calls': 0", source)
    self.assertIn("self.send_totals['frames'] += 1", source)
    self.assertIn("self.send_totals['datagrams'] += sent", source)
    self.assertIn("'datagrams': len(pieces)", source)
    self.assertIn("'send_ms'", source)
    self.assertIn("udp_sendmmsg(udp, pieces)", source)
    self.assertIn("if exc.errno != errno.EINVAL:", source)
    self.assertIn("sendmmsg EINVAL recovered by serial USB UDP retry", source)

  def test_small_payload_experiment_is_absent_from_production(self):
    source = NATIVE_PATH.read_text()
    self.assertNotIn("choices=(1400", source)
    self.assertNotIn("IP_MTU_DISCOVER", source)
    self.assertIn("for group in datagrams(self._frame(msg_type, seq, parts, flags), token, seq):", source)

  def test_failed_udp_is_quarantined_with_c3x_diagnostics_and_tcp_fallback(self):
    source = NATIVE_PATH.read_text()
    ctm = (ROOT / "openpilot/jetlink_v2_native_authority.py").read_text()

    self.assertIn("def quarantine_udp(", source)
    self.assertIn("jetlinkTransportDiagnostic", source)
    for field in ("udp_snmp", "softnet_drops", "kernel_tail", "usb0", "route",
                  "qdisc", "sockets", "tcp_socket", "udp_socket"):
      self.assertIn(f"{field}=", source)
    self.assertIn("proved TCP fallback required", source)
    self.assertIn("do not change an", source)
    self.assertIn("client.allow_datagrams = not forced_tcp", source)
    self.assertIn("client.allow_datagrams = not forced_tcp", ctm)
    self.assertIn("class LS2RecoveringJoiningModelState(JoiningModelState):", source)
    self.assertIn("note_transport_failed(", ctm)
    self.assertNotIn('raise RuntimeError("CTM V2 Pixel server did not negotiate USB UDP frames")', ctm)

  def test_tcp_fallback_does_not_weaken_ctm_recovery_proof(self):
    ctm = (ROOT / "openpilot/jetlink_v2_native_authority.py").read_text()
    self.assertIn("V2_RECOVERY_REPLY_DEADLINE_S = 0.075", ctm)
    self.assertIn("V2_RECOVERY_SERVER_MAX_US = 38_000", ctm)
    self.assertIn("unchanged recovery proof still applies", ctm)

  def test_embedded_sendmmsg_preserves_fragment_bytes(self):
    from openpilot import jetlink_native_authority as authority

    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.addCleanup(receiver.close)
    self.addCleanup(sender.close)
    receiver.bind(("127.0.0.1", 0))
    receiver.settimeout(1.0)
    sender.connect(receiver.getsockname())
    datagrams = ((b"header-0", bytearray(b"payload-0")),
                 (b"header-1", memoryview(bytearray(b"payload-1"))))

    sent, calls = authority.udp_sendmmsg(sender, datagrams)

    self.assertEqual((sent, calls), (2, 1))
    self.assertEqual(receiver.recv(64), b"header-0payload-0")
    self.assertEqual(receiver.recv(64), b"header-1payload-1")

  def test_cdc_ncm_warning_is_detected_before_usb0_unregisters(self):
    from openpilot.jetlink_native_authority import _cdc_ncm_failure_reason

    self.assertEqual(
      _cdc_ncm_failure_reason(
        "cdc_ncm 4-1.1:1.0 usb0: kevent 2 may have been dropped"
      ),
      "CDC-NCM usb0 reported a dropped kevent before transport teardown",
    )
    self.assertEqual(
      _cdc_ncm_failure_reason(
        "[RMNET:HI] rmnet_config_notify_cb(): Kernel is trying to unregister usb0"
      ),
      "C3X kernel started unregistering usb0",
    )
    self.assertIsNone(_cdc_ncm_failure_reason("cdc_ncm wlan0: kevent 2 may have been dropped"))

  def test_cdc_ncm_warning_demotes_before_next_authoritative_udp_frame(self):
    from jetlink import protocol as P
    from jetlink.transport.base import LinkError
    from openpilot import jetlink_native_authority as authority

    class FakeTcpSocket:
      def setsockopt(self, *_args):
        pass

      def settimeout(self, _timeout):
        pass

      def getsockname(self):
        return ("10.169.232.1", 40000)

      def getpeername(self):
        return ("10.169.232.180", 5599)

      def shutdown(self, *_args):
        pass

      def close(self):
        pass

    class FakeUdpSocket:
      def close(self):
        pass

    quarantined = []
    with (patch.object(socket, "create_connection", return_value=FakeTcpSocket()),
          patch.object(authority, "quarantine_udp",
                       side_effect=lambda reason, _transport: quarantined.append(reason))):
      transport = authority._pixel_transport("10.169.232.180", 5599)
      transport._udp = (FakeUdpSocket(), 1234)
      self.assertTrue(transport._note_cdc_ncm_warning(
        "cdc_ncm 4-1.1:1.0 usb0: kevent 2 may have been dropped"
      ))
      # Ahead preload does not crash its worker; the main frame triggers the
      # normal Zoompilot demotion and subsequent proved TCP reconnect.
      self.assertFalse(transport.send_datagrams(P.Msg.INFER_REQ, 76, (b"ahead",), wait=False))
      with self.assertRaisesRegex(LinkError, "pre-failure CDC-NCM warning"):
        transport.send_datagrams(P.Msg.INFER_REQ, 77, (b"frame", b"packed"))

    self.assertEqual(len(quarantined), 1)

  def test_zero_datagram_einval_demotes_before_a_new_tcp_session(self):
    from jetlink import protocol as P
    from jetlink.transport.base import LinkError
    from openpilot import jetlink_native_authority as authority

    class FakeTcpSocket:
      def __init__(self):
        self.writes = []

      def setsockopt(self, *_args):
        pass

      def settimeout(self, _timeout):
        pass

      def getsockname(self):
        return ("10.169.232.1", 40000)

      def getpeername(self):
        return ("10.169.232.180", 5599)

      def sendmsg(self, bufs):
        wire = b"".join(bytes(buf) for buf in bufs)
        self.writes.append(wire)
        return len(wire)

    class FailedUdpSocket:
      def sendmsg(self, *_args):
        raise OSError(errno.EINVAL, "simulated poisoned UDP socket")

      def close(self):
        pass

    tcp = FakeTcpSocket()
    quarantined = []
    with (patch.object(socket, "create_connection", return_value=tcp),
          patch.object(authority, "quarantine_udp", side_effect=lambda reason, _transport: quarantined.append(reason)),
          patch.object(authority, "udp_sendmmsg",
                       side_effect=OSError(errno.EINVAL, "simulated sendmmsg failure"))):
      transport = authority._pixel_transport("10.169.232.180", 5599)
      transport._udp = (FailedUdpSocket(), 1234)
      with self.assertRaisesRegex(LinkError, "proved TCP fallback required"):
        transport.send_datagrams(P.Msg.INFER_REQ, 77, (b"frame", b"packed"))

    self.assertTrue(transport.datagrams)
    self.assertEqual(transport.last_send["seq"], 77)
    self.assertEqual(transport.last_send["mode"], "sendmmsg")
    self.assertEqual(len(tcp.writes), 0)
    self.assertEqual(len(quarantined), 1)

    # The reconnect does not negotiate datagrams. Complete inference frames
    # then use the ordered TCP stream, where model-specific shadow proof gates
    # promotion back from resident QCOM.
    with patch.object(socket, "create_connection", return_value=tcp):
      tcp_transport = authority._pixel_transport("10.169.232.180", 5599)
      tcp_transport.send(P.Msg.INFER_REQ, 78, (b"frame", b"packed"))
    self.assertEqual(tcp_transport.last_send["mode"], "tcp")
    self.assertEqual(tcp_transport.send_totals["tcp_frames"], 1)
    self.assertEqual(len(tcp.writes), 1)

  def test_actual_link_error_is_logged_not_only_last_send_metadata(self):
    live = (ROOT / "jetlink/openpilot/model_state.py").read_text()
    self.assertIn('send failed: %s; transport=%s', live)
    self.assertIn('totals=self.client.t.send_totals.copy()', live)
    self.assertIn('self._frame_id, exc, getattr(self.client.t, \'last_send\', {})', live)


if __name__ == "__main__":
  unittest.main(verbosity=2)
