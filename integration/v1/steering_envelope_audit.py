"""Compare immutable production and candidate limits, offline; never raise a limit."""
import ast
import math
import re
import sys
from pathlib import Path

import numpy as np
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY as G
from openpilot.common.realtime import DT_CTRL


def helper(path):
  tree = ast.parse(path.read_text())
  names = {'MIN_SPEED', 'MAX_CURVATURE', 'MAX_LATERAL_JERK', 'MAX_LATERAL_ACCEL_NO_ROLL',
           'clamp', 'clip_curvature'}
  selected = [n for n in tree.body if
              getattr(n, 'name', None) in names or
              (isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name) and n.targets[0].id in names)]
  env = dict(np=np, DT_CTRL=DT_CTRL, ACCELERATION_DUE_TO_GRAVITY=G)
  exec(compile(ast.Module(selected, []), str(path), 'exec'), env)
  return env


def envelope(root, expected, jerk):
  names = {'ISO_LATERAL_ACCEL', 'ISO_LATERAL_JERK', 'LATERAL_ACCEL_NO_ROLL',
           'AVERAGE_ROAD_ROLL', 'MAX_LATERAL_ACCEL', 'MAX_LATERAL_JERK'}
  path = root / 'opendbc/car/lateral.py'
  nodes = [n for n in ast.parse(path.read_text()).body if
           isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name) and n.targets[0].id in names]
  env = dict(ACCELERATION_DUE_TO_GRAVITY=G)
  exec(compile(ast.Module(nodes, []), str(path), 'exec'), env)
  assert math.isclose(env['MAX_LATERAL_ACCEL'], expected + G*.06)
  assert math.isclose(env['MAX_LATERAL_JERK'], jerk + G*.06)
  safety = (root / 'opendbc/safety/lateral.h').read_text()
  base_name = 'LATERAL_ACCEL_NO_ROLL' if expected == 3.5 else 'ISO_LATERAL_ACCEL'
  assert re.search(r'ISO_LATERAL_ACCEL\s*=\s*3\.0f?;', safety)
  if expected == 3.5:
    assert re.search(r'LATERAL_ACCEL_NO_ROLL\s*=\s*ISO_LATERAL_ACCEL\s*\+\s*0\.5f?;', safety)
  assert len(re.findall(r'MAX_LATERAL_ACCEL\s*=\s*' + base_name +
                       r'\s*\+\s*\(EARTH_G\s*\*\s*AVERAGE_ROAD_ROLL\)', safety)) >= 2
  j = r'ISO_LATERAL_JERK' if jerk == 5. else r'3\.0f?'
  assert len(re.findall(r'MAX_LATERAL_JERK\s*=\s*' + j +
                       r'\s*\+\s*\(EARTH_G\s*\*\s*AVERAGE_ROAD_ROLL\)', safety)) >= 2


old = helper(Path(sys.argv[1]))
new = helper(Path('openpilot/selfdrive/controls/lib/drive_helpers.py'))
assert old['MAX_LATERAL_ACCEL_NO_ROLL'] == 3.5 and new['MAX_LATERAL_ACCEL_NO_ROLL'] == 3.
assert old['MAX_LATERAL_JERK'] == new['MAX_LATERAL_JERK'] == 5.
envelope(Path(sys.argv[2]), 3.5, 5.)
envelope(Path('opendbc_repo'), 3., 3.)
count = changed = 0
for index in range(201):
  v = max(1., index/4.)
  for roll in (-.06, 0., .06):
    for a in (-5., -3.5, -3., -1., 0., 1., 3., 3.5, 5.):
      for change in (-.1, 0., .1):
        last = (a + G*roll)/v**2
        target = last + change/v**2
        o, _ = old['clip_curvature'](v, last, target, roll)
        n, _ = new['clip_curvature'](v, last, target, roll)
        assert math.isfinite(n) and abs(n) <= .2
        # At very low speed the absolute curvature cap also limits the value.
        assert abs(n*v*v-G*roll) <= 3.+1e-9
        if not math.isclose(n,o,abs_tol=1e-12):
          assert abs(o*v*v-G*roll) > 3.-1e-9
          changed += 1
        count += 1
assert changed
print(f'{count} pinned production/candidate curvature comparisons; {changed} narrower-envelope cases')
print('Path, Python vehicle model and C firmware retain the native 1.0 envelope; no limit changed')
