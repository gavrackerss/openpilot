"""Offline catalogue, version collision and fallback checks. No PKL execution."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import Mock

from openpilot.sunnypilot.models.fetcher import ModelFetcher
from openpilot.selfdrive.modeld.helpers import modeld_pkl_path

legacy, modern = [json.loads(Path(arg).read_text()) for arg in sys.argv[1:]]
saved = {}
params = Mock()
params.get.side_effect = saved.get
fetcher = ModelFetcher(params)
fetcher.model_cache.get = Mock(return_value=(legacy, False))
fetcher.modern_cache.get = Mock(return_value=(modern, False))
available = fetcher.get_available_bundles()
new = [b for b in available if b.minimumSelectorVersion == 20]
assert len(new) == 55 and len(available) == 56
assert new[0].internalName == 'TSFDOM'
assert all(b.is20hz and b.generation == 12 and b.displayName.isascii() for b in new)
assert len({b.index for b in available}) == len(available)
assert [b.index for b in new] == sorted([b.index for b in new], reverse=True)
opm = [b for b in available if b.internalName == "OPM10V3"]
assert len(opm) == 2 and opm[0].ref == opm[1].ref
assert opm[0].models[0].artifact.downloadUri.sha256 != opm[1].models[0].artifact.downloadUri.sha256
for b in opm:
  saved["ModelManager_ActiveBundle"] = b.to_dict()
  assert len(fetcher.get_available_bundles()) == 56
for invalid in ({"is_20hz": "false"}, {"is_big": None}, {"generation": 11}, {"runner": "snpe"}):
  assert not fetcher._compatible_small_model(dict(modern["bundles"][76], **invalid))
print("55 v23 models, separate v17 OPM10V3, stable indices and selector filters passed")

assert modeld_pkl_path(False).name == 'driving_tinygrad.pkl'
assert modeld_pkl_path(True).name == 'big_driving_tinygrad.pkl'
wrapper = Path('openpilot/sunnypilot/modeld_v2/modeld')
assert wrapper.stat().st_mode & 0o111, "SunnyPilot wrapper must be executable"
with tempfile.TemporaryDirectory() as tmp:
  target = Path(tmp) / wrapper
  target.parent.mkdir(parents=True)
  target.write_bytes(wrapper.read_bytes())
  stock = Path(tmp) / 'openpilot/selfdrive/modeld/modeld.py'
  stock.parent.mkdir(parents=True)
  stock.write_text('print("stock")')
  for rc in (0, 1, 127):
    target.with_suffix('.py').write_text(f'print("sunny")\nraise SystemExit({rc})')
    result = subprocess.run(['bash', str(target)], text=True, capture_output=True, check=True, timeout=10)
    assert result.stdout.splitlines() == (['sunny','stock'] if rc else ['sunny'])
print("Native model filenames and SunnyPilot wrapper fallback passed")

from unittest.mock import patch
from openpilot.sunnypilot.models.fetcher import ModelCache
cache = ModelCache(params,cache_timeout=10**9,source='modern')
with patch('openpilot.sunnypilot.models.fetcher.time.monotonic', return_value=5):
  for stamp, expired in [(0,True),(4000000000,True),(4000000001,False),(6000000000,True),('bad',True)]:
    saved[cache._LAST_SYNC_KEY]=stamp
    assert cache._is_expired()==expired
with patch('openpilot.sunnypilot.models.fetcher.requests.get') as get:
  fetcher.modern_cache.set=Mock()
  for invalid in [{}, {'bundles':[dict(modern['bundles'][76],is_big=True)]},
                   {'bundles':[dict(modern['bundles'][76],models=[])]}]:
    get.return_value.json.return_value=invalid
    assert not fetcher._fetch_and_cache_models('test',fetcher.modern_cache)
  fetcher.modern_cache.set.assert_not_called()
  get.return_value.json.return_value=modern
  assert fetcher._fetch_and_cache_models('test',fetcher.modern_cache)
  fetcher.modern_cache.set.assert_called_once_with(modern)
print('Reboot, corrupt timer, timeout and incompatible SunnyPilot refresh cases passed')
