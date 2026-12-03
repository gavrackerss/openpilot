#!/usr/bin/env python3
"""Regression coverage for XNOR Pixel USB Jetlink transport reliability."""

import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
NATIVE_PATH = ROOT / "openpilot/jetlink_native_authority.py"

SPEC = importlib.util.spec_from_file_location("xnvr_jetlink_native_authority", NATIVE_PATH)
native = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(native)


class JetlinkUsbTransportReliability(unittest.TestCase):
  def test_pixel_packets_fit_usb0_ipv4_mtu(self):
    self.assertEqual(native.PIXEL_UDP_STREAM_PAYLOAD, 1400)
    self.assertEqual(native.PIXEL_UDP_IPV4_WIRE_BYTES, 1448)
    self.assertLessEqual(native.PIXEL_UDP_IPV4_WIRE_BYTES, 1500)

  def test_full_ctm_upload_is_contiguous_and_one_sendmmsg_batch(self):
    # CTM/LS2 warped bytes are 2*6*128*256 = 393216 bytes, plus the
    # Jetlink stream header, infer header and packed scalar bytes.
    total = 393216 + 32 + 8 + 48
    pieces = native._pixel_datagram_pieces(total)

    self.assertGreater(len(pieces), 1)
    self.assertLessEqual(len(pieces), 1024)
    self.assertEqual(pieces[0][0], 0)

    offset = 0
    for got_offset, size in pieces:
      self.assertEqual(got_offset, offset)
      self.assertGreater(size, 0)
      self.assertLessEqual(size, native.PIXEL_UDP_STREAM_PAYLOAD)
      offset += size
    self.assertEqual(offset, total)

  def test_piece_layout_is_cached_and_rejects_empty_frames(self):
    total = 393304
    self.assertIs(native._pixel_datagram_pieces(total), native._pixel_datagram_pieces(total))
    with self.assertRaises(ValueError):
      native._pixel_datagram_pieces(0)

  def test_live_sender_uses_mtu_chunks_pmtud_and_batch_telemetry(self):
    source = NATIVE_PATH.read_text()
    self.assertIn("_pixel_datagram_pieces(total)", source)
    self.assertIn("P.pack_datagram_header(token, seq, offset, total)", source)
    self.assertIn("IP_MTU_DISCOVER", source)
    self.assertIn("IP_PMTUDISC_DO", source)
    self.assertIn("udp_sendmmsg(udp, pieces)", source)
    self.assertIn("'stream_payload': PIXEL_UDP_STREAM_PAYLOAD", source)
    self.assertIn("'max_ipv4_bytes': PIXEL_UDP_IPV4_WIRE_BYTES", source)
    self.assertIn("'send_ms'", source)

  def test_actual_link_error_is_logged_not_only_last_send_metadata(self):
    live = (ROOT / "jetlink/openpilot/model_state.py").read_text()
    archived = (ROOT / "migration/jetlink_legacy/openpilot/model_state.py").read_text()

    self.assertIn('send failed: %s; transport=%s', live)
    self.assertIn('self._frame_id, exc, getattr(self.client.t, \'last_send\', {})', live)
    # Keep the preserved live/archive Jetlink source contract aligned.
    self.assertEqual(live, archived)


if __name__ == "__main__":
  unittest.main(verbosity=2)
