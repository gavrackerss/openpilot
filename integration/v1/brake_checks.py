"""Run the exact longitudinal gate from the disposable controlsd overlay."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

source = Path('openpilot/selfdrive/controls/controlsd.py').read_text()
start = source.index('    tesla_op_long_brake_latch =')
end = source.index('    # Sample unmodified planning', start)
gate = compile(ast.parse('if True:\n' + source[start:end]), 'controlsd.py', 'exec')
cloudlog = Mock()
time = NS(monotonic_ns=lambda: now * 1_000_000)
car = NS(CarState=NS(ButtonEvent=NS(Type=NS(resumeCruise='resume'))))
self = NS(CP=NS(brand='tesla', openpilotLongitudinalControl=True), sm={'onroadEvents': []},
          _xnor_param_refresh_frame=0, _xnor_auto_resume_acc=True, _xnor_tesla_brake_long_cancelled=False)
CC = NS(enabled=True, latActive=True)
CS = NS(brakePressed=False, regenBraking=False, gasPressed=False, buttonEvents=[])
def check(t, expected):
  global now
  now = t
  exec(gate, globals())
  assert CC.longActive == expected and CC.latActive, t

check(10, True)
CS.brakePressed = True
check(100, False)
CS.brakePressed, CS.regenBraking = False, True
check(1200, False)
CS.regenBraking = False
check(2199, False)
CS.gasPressed = True
check(2200, False)
CS.gasPressed, CS.accFaulted = False, True
check(2201, False)
CS.accFaulted = False
check(2202, True)
self._xnor_auto_resume_acc = False
CS.brakePressed = True
check(2300, False)
CS.brakePressed = False
CS.buttonEvents = [NS(type='accel')]
check(5000, False)
CS.buttonEvents = [NS(type='resume')]
check(5100, True)
self.sm['onroadEvents'] = [NS(overrideLongitudinal=True)]
check(5200, False)
self.CP.brand = 'other'
CS.brakePressed = True
check(5300, False)
self.sm['onroadEvents'] = []
check(5400, True)  # upstream handles other brands via onroadEvents
print("Tesla brake, regen, 1 s delay, manual resume and upstream non-Tesla gate passed")

import math as _math
_tree = ast.parse(source, 'controlsd.py')
_fn = next(n for n in _tree.body if isinstance(n, ast.FunctionDef) and n.name == '_xnor_inside_apex_guard')
_ns = {'math': _math, 'LaneChangeState': NS(off='off', laneChangeStarting='starting')}
exec(compile(ast.Module(body=[_fn], type_ignores=[]), 'controlsd.py', 'exec'), _ns)
_guard = _ns['_xnor_inside_apex_guard']

def _model(lane_l=-1.8, lane_r=1.8, p_l=0.9, p_r=0.9, edge_l=-4.0, edge_r=4.0, std_l=0.5, std_r=0.5, lcs='off'):
  return NS(
    meta=NS(laneChangeState=lcs),
    laneLines=[NS(y=[-5.0]), NS(y=[lane_l]), NS(y=[lane_r]), NS(y=[5.0])],
    laneLineProbs=[0.0, p_l, p_r, 0.0],
    roadEdges=[NS(y=[edge_l]), NS(y=[edge_r])],
    roadEdgeStds=[std_l, std_r],
  )

# 1) Exact 00000646--8 left bend diving toward inside kerb with wide outside room
c1 = _guard(-0.0308, 8.6, _model(lane_l=-1.14, lane_r=2.76, edge_l=-4.56, edge_r=6.65))
c2 = _guard(-0.0347, 8.0, _model(lane_l=-0.96, lane_r=2.67, edge_l=-4.55, edge_r=7.20))
c3 = _guard(-0.0370, 7.6, _model(lane_l=-0.76, lane_r=2.63, edge_l=-5.23, edge_r=6.45))
assert -0.0308 < c1 < -0.0308 * 0.55 and c1 < 0.0
assert -0.0347 < c2 < -0.0347 * 0.55 and (c2 / -0.0347) < (c1 / -0.0308)
assert abs((c3 / -0.0370) - 0.55) < 1e-6  # full 45% softening, never reverses direction

# 2) Symmetric right bend cutting inside right lane with spare left room
cr = _guard(+0.035, 7.5, _model(lane_l=-2.50, lane_r=+0.80, edge_l=-5.0, edge_r=+4.5))
assert 0.035 * 0.55 <= cr < 0.035 * 0.70

# 3) Narrow UK lane: must NOT soften into tight outside lane
assert _guard(-0.035, 7.5, _model(lane_l=-1.05, lane_r=+1.45, edge_l=-1.5, edge_r=+2.0)) == -0.035
assert _guard(+0.035, 7.5, _model(lane_l=-1.45, lane_r=+1.05, edge_l=-2.0, edge_r=+1.5)) == +0.035

# 4) Unmarked kerb-only corner (no lane lines): softens only when both road edges are confident
cu = _guard(-0.035, 7.5, _model(p_l=0.0, p_r=0.0, edge_l=-0.85, edge_r=+3.50, std_l=0.5, std_r=0.5))
assert -0.035 < cu < -0.035 * 0.55
assert _guard(-0.035, 7.5, _model(p_l=0.0, p_r=0.0, edge_l=-0.85, edge_r=+3.50, std_l=0.5, std_r=2.0)) == -0.035

# 5) Speed fade-out, gentle curve, active lane change, standstill, and NaN pass-through
assert _guard(-0.035, 18.0, _model(lane_l=-0.75, lane_r=+2.60)) == -0.035
c_mid = _guard(-0.035, 14.0, _model(lane_l=-0.75, lane_r=+2.60))
assert abs((c_mid / -0.035) - (1.0 - 0.45 * 0.5)) < 1e-6
assert _guard(-0.005, 8.0, _model(lane_l=-0.75, lane_r=+2.60)) == -0.005
assert _guard(-0.035, 8.0, _model(lane_l=-0.75, lane_r=+2.60, lcs='starting')) == -0.035
assert _guard(-0.035, 0.5, _model(lane_l=-0.75, lane_r=+2.60)) == -0.035
assert _math.isnan(_guard(float('nan'), 8.0, _model(lane_l=-0.75, lane_r=+2.60)))
assert _guard(-0.035, 8.0, _model(lane_l=float('nan'), lane_r=+2.60, edge_l=float('nan'))) == -0.035
print("Tesla low-speed inside-apex kerb guard checks passed")

