#!/usr/bin/env python3
"""Regression tests for parameter-selected Jetlink authority."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from openpilot.jetlink_selection import CTM_V2, LS2, OFF, PARAM, enabled, normalize, qualified, selected


class FakeParams:
  def __init__(self, value=OFF):
    self.value = value

  def get(self, key, encoding=None):
    assert key == PARAM
    return self.value


class JetlinkAuthoritySelection(unittest.TestCase):
  def test_normalize_fails_closed(self):
    self.assertEqual(normalize(None), OFF)
    self.assertEqual(normalize("unknown"), OFF)
    self.assertEqual(normalize(b"LS2"), LS2)
    self.assertEqual(normalize(" ctm_v2 "), CTM_V2)

  def test_one_parameter_never_selects_both(self):
    for choice in (OFF, LS2, CTM_V2):
      params = FakeParams(choice)
      self.assertEqual(selected(params), choice)
      self.assertFalse(selected(params) == LS2 and selected(params) == CTM_V2)

  def test_qualification_is_separate_and_parked_test_blocks(self):
    with TemporaryDirectory() as td:
      root = Path(td)
      self.assertFalse(qualified(LS2, root))
      self.assertFalse(qualified(CTM_V2, root))

      (root / "LS2_AUTHORITY_QUALIFIED").touch()
      (root / "V2_AUTHORITY_QUALIFIED").touch()
      self.assertTrue(enabled(LS2, FakeParams(LS2), root))
      self.assertFalse(enabled(CTM_V2, FakeParams(LS2), root))
      self.assertTrue(enabled(CTM_V2, FakeParams(CTM_V2), root))
      self.assertFalse(enabled(LS2, FakeParams(CTM_V2), root))

      (root / "CTM_PARKED_TEST_ENABLED").touch()
      self.assertFalse(enabled(LS2, FakeParams(LS2), root))
      self.assertFalse(enabled(CTM_V2, FakeParams(CTM_V2), root))

  def test_runtime_sources_use_selector_not_enable_markers(self):
    root = Path(__file__).resolve().parents[1]
    params = (root / "openpilot/common/params_keys.h").read_text()
    manager = (root / "openpilot/system/manager/process_config.py").read_text()
    ls2 = (root / "openpilot/jetlink_authority.py").read_text()
    ctm = (root / "openpilot/jetlink_v2_authority.py").read_text()
    ui = (root / "openpilot/selfdrive/ui/layouts/settings/models.py").read_text()

    self.assertIn('{"JetlinkAuthority", {PERSISTENT, STRING, "off"}}', params)
    self.assertIn("selection_enabled(LS2)", ls2)
    self.assertIn("selection_enabled(CTM_V2)", ctm)
    self.assertIn("from openpilot.jetlink_selection import", manager)
    self.assertNotIn('os.path.isfile("/data/jetlink_xnor/AUTHORITY_ENABLED")', manager)
    self.assertNotIn('os.path.isfile("/data/jetlink_xnor/V2_AUTHORITY_ENABLED")', manager)
    self.assertIn("Select Jetlink Authority", ui)


if __name__ == "__main__":
  unittest.main(verbosity=2)
