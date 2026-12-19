#!/usr/bin/env python3
"""Regression coverage for XNOR Pixel USB Jetlink transport reliability."""

from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
NATIVE_PATH = ROOT / "openpilot/jetlink_native_authority.py"


class JetlinkUsbTransportReliability(unittest.TestCase):
  def test_production_restores_proven_jetlink_piece_layout(self):
    source = NATIVE_PATH.read_text()
    self.assertIn("VERSION = '5.9.7-pixel-send-telemetry'", source)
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

  def test_actual_link_error_is_logged_not_only_last_send_metadata(self):
    live = (ROOT / "jetlink/openpilot/model_state.py").read_text()
    self.assertIn('send failed: %s; transport=%s', live)
    self.assertIn('totals=self.client.t.send_totals.copy()', live)
    self.assertIn('self._frame_id, exc, getattr(self.client.t, \'last_send\', {})', live)


if __name__ == "__main__":
  unittest.main(verbosity=2)
