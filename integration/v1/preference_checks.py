"""Run against the compiled desktop tree in a CI checkout."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
from openpilot.system.manager import process_config as config
from openpilot.selfdrive.ui.onroad.manual_speed_limit_demo_state import SpeedSignDemo, preview_target_mph

params = Mock()
params.get.return_value = 'ls2'
assert config.native_model_session(True, params, NS())
assert config._requested_jetlink == 'ls2'
params.get.return_value = 'ctm_v2'
assert config.native_model_session(True, params, NS())
assert config._requested_jetlink == 'ls2' and params.get.call_count == 1
assert not config.native_model_session(False, params, NS())
assert config.native_model_session(True, params, NS())
assert config._requested_jetlink == 'ctm_v2'
assert not config.native_model_session(False, params, NS())
params.get.side_effect = OSError('synthetic failed read')
assert config.native_model_session(True, params, NS())
assert config._requested_jetlink == 'off'
assert 'modeld' in config.managed_processes and 'modeld_tinygrad' in config.managed_processes

from unittest.mock import patch
from openpilot.sunnypilot.models import helpers
from openpilot.cereal import custom
import hashlib
import json

assert not config.native_model_session(False, params, NS())
bundle = {"internalName": "fixture"}
digest = hashlib.sha256(json.dumps(bundle, separators=(",", ":")).encode()).hexdigest()
values = {"JetlinkAuthority": "off", "ModelManager_ActiveBundle": bundle, "ModelRunnerTypeCache": 1}
params.get.side_effect = values.get
assert not config.verified_sunny_bundle(params)
with patch.object(config, 'COMMA_HARDWARE', True), patch.object(config, '_QUALIFIED_V10_BUNDLES', {digest}), \
     patch.object(helpers, 'get_active_bundle', return_value=NS(runner=NS(raw=int(custom.ModelManagerSP.Runner.tinygrad)))), \
     patch.object(helpers, '_bundle_integrity_issues', return_value=[]) as issues:
  assert config.sunny_model_session(True, params, NS())
  assert not config.native_model_session(True, params, NS())
  issues.return_value = ['changed file']
  assert config.sunny_model_session(True, params, NS())
  assert not config.sunny_model_session(False, params, NS())
  assert config.native_model_session(True, params, NS())
  assert not config.sunny_model_session(True, params, NS())
  assert issues.call_count == 2
  for engine in ('ls2', 'ctm_v2'):
    values['JetlinkAuthority'] = engine
    assert not config.native_model_session(False, params, NS())
    assert config.native_model_session(True, params, NS())
    assert not config.sunny_model_session(True, params, NS())
  assert issues.call_count == 2

for speed in (40, 50, 60, 70):
  demo = SpeedSignDemo()
  assert not demo.tap(speed, 1., True)
  assert not demo.tap(speed, 4., True)
  assert demo.tap(speed, 5., True)
  assert demo.selected == speed
  assert demo.tap(0, 5.1, True)
  assert demo.selected == 0
  assert not demo.tap(speed, 6., False)
assert abs(preview_target_mph(50, 10, True, False) - 55) < 1e-6
assert preview_target_mph(40, 5, False, False) == 45
print("Session latch, fallback and offroad preset checks passed")
