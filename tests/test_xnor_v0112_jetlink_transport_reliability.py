#!/usr/bin/env python3
"""Regression coverage for XNOR Pixel USB Jetlink transport reliability."""

from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
NATIVE_PATH = ROOT / "openpilot/jetlink_native_authority.py"
BENCH_PATH = ROOT / "migration/jetlink_adapters_legacy/jetlink_shadow_bench.py"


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

  def test_small_payloads_remain_parked_benchmark_only(self):
    bench = BENCH_PATH.read_text()
    self.assertIn("choices=(1400,8192,16384,32768,65000)", bench)
    self.assertIn("1400 is MTU-safe on usb0", bench)

  def test_actual_link_error_is_logged_not_only_last_send_metadata(self):
    live = (ROOT / "jetlink/openpilot/model_state.py").read_text()
    archived = (ROOT / "migration/jetlink_legacy/openpilot/model_state.py").read_text()
    self.assertIn('send failed: %s; transport=%s', live)
    self.assertIn('totals=self.client.t.send_totals.copy()', live)
    self.assertIn('self._frame_id, exc, getattr(self.client.t, \'last_send\', {})', live)
    self.assertEqual(live, archived)


if __name__ == "__main__":
  unittest.main(verbosity=2)
