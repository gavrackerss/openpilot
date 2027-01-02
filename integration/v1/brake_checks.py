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
_fns = [n for n in _tree.body if isinstance(n, ast.FunctionDef) and n.name in (
  '_xnor_inside_apex_scale', '_xnor_smooth_apex_scale', '_xnor_inside_apex_guard')]
assert len(_fns) == 3
_ns = {'math': _math, 'LaneChangeState': NS(off='off', laneChangeStarting='starting')}
exec(compile(ast.Module(body=_fns, type_ignores=[]), 'controlsd.py', 'exec'), _ns)
_scale = _ns['_xnor_inside_apex_scale']
_smooth = _ns['_xnor_smooth_apex_scale']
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
assert -0.0308 < c1 < -0.0308 * 0.45 and c1 < 0.0
assert -0.0347 < c2 < -0.0347 * 0.45 and (c2 / -0.0347) < (c1 / -0.0308)
assert abs((c3 / -0.0370) - 0.45) < 1e-6  # full 55% softening, never reverses direction

# 2) Exact 00000647--4 right bend with low laneLineProbs (0.05..0.22) & high roadEdgeStds (1.6..3.5)
r1 = _guard(+0.0206, 8.7, _model(lane_l=-2.28, lane_r=+1.17, p_l=0.11, p_r=0.05, edge_l=-6.29, edge_r=+1.85, std_l=1.10, std_r=0.88))
r2 = _guard(+0.0297, 7.5, _model(lane_l=-2.23, lane_r=+1.11, p_l=0.24, p_r=0.14, edge_l=-6.60, edge_r=+2.83, std_l=1.40, std_r=2.47))
r3 = _guard(+0.0247, 6.6, _model(lane_l=-2.52, lane_r=+0.91, p_l=0.15, p_r=0.17, edge_l=-7.48, edge_r=+2.80, std_l=2.16, std_r=3.52))
r4 = _guard(+0.0203, 6.1, _model(lane_l=-2.49, lane_r=+0.83, p_l=0.17, p_r=0.22, edge_l=-6.28, edge_r=+2.05, std_l=1.12, std_r=1.55))
assert 0.0206 * 0.45 < r1 < 0.0206 * 0.80
assert 0.0297 * 0.45 < r2 < 0.0297 * 0.70
assert 0.45 <= (r3 / +0.0247) < 0.46
assert abs((r4 / +0.0203) - 0.45) < 1e-6

# 3) Exact 00000648--0 Corner 1 (p_out=0.03..0.04) & 00000648--1 Corner 2 (p_in 0.06->0.04 no snap!)
k1_a = _scale(+0.0276, 6.8, _model(lane_l=-2.08, lane_r=+1.08, p_l=0.03, p_r=0.07, std_l=2.5, std_r=2.5))
k1_b = _scale(+0.0363, 6.5, _model(lane_l=-2.20, lane_r=+0.94, p_l=0.04, p_r=0.07, std_l=2.5, std_r=2.5))
assert 0.60 < k1_a < 0.75 and abs(k1_b - 0.45) < 1e-6
k2_a = _scale(-0.0334, 7.5, _model(lane_l=-1.08, lane_r=+2.35, p_l=0.06, p_r=0.06, std_l=2.5, std_r=2.5))
k2_b = _scale(-0.0406, 6.7, _model(lane_l=-1.18, lane_r=+2.27, p_l=0.04, p_r=0.08, std_l=2.5, std_r=2.5))
k2_c = _scale(-0.0558, 5.6, _model(lane_l=-1.02, lane_r=+2.43, p_l=0.04, p_r=0.05, std_l=2.5, std_r=2.5))
assert 0.55 < k2_a < 0.65 and 0.60 < k2_b < 0.75 and abs(k2_c - 0.45) < 1e-6  # continuous, zero cliff!

# 4) Stateful asymmetric rate limiter: fast engage (-3.0/s), slow release (+0.35/s, no step snap)
s = 1.0
for _ in range(15):  # 0.15 s engage
  s = _smooth(s, 0.55, 0.01)
assert abs(s - 0.55) < 1e-6
for _ in range(20):  # 0.20 s sudden target drop to 1.0 -> rises only +0.07, never snaps!
  s = _smooth(s, 1.0, 0.01)
assert abs(s - 0.62) < 1e-6

# 5) Unmarked junction interior (p_in+p_out <= 0.03) & implausible low-prob lane width stay untouched
assert _guard(+0.0217, 5.1, _model(lane_l=-2.35, lane_r=+1.03, p_l=0.01, p_r=0.01, edge_l=-5.15, edge_r=+3.37, std_l=1.89, std_r=2.32)) == +0.0217
assert _guard(+0.0250, 7.5, _model(lane_l=-0.90, lane_r=+0.90, p_l=0.10, p_r=0.10, edge_l=-5.0, edge_r=+5.0, std_l=2.0, std_r=2.0)) == +0.0250
assert _guard(+0.0250, 7.5, _model(lane_l=-5.00, lane_r=+0.90, p_l=0.10, p_r=0.10, edge_l=-6.0, edge_r=+5.0, std_l=2.0, std_r=2.0)) == +0.0250

# 6) Narrow UK lane: must NOT soften into tight outside lane
assert _guard(-0.035, 7.5, _model(lane_l=-1.05, lane_r=+1.55, edge_l=-1.5, edge_r=+2.0)) == -0.035
assert _guard(+0.035, 7.5, _model(lane_l=-1.55, lane_r=+1.05, edge_l=-2.0, edge_r=+1.5)) == +0.035

# 7) Unmarked kerb-only corner (no lane lines): softens only when both road edges are confident
cu = _guard(-0.035, 7.5, _model(p_l=0.0, p_r=0.0, edge_l=-0.85, edge_r=+3.50, std_l=0.5, std_r=0.5))
assert abs((cu / -0.035) - 0.45) < 1e-6
assert _guard(-0.035, 7.5, _model(p_l=0.0, p_r=0.0, edge_l=-0.85, edge_r=+3.50, std_l=0.5, std_r=2.0)) == -0.035

# 8) Speed fade-out, gentle curve, active lane change, standstill, and NaN pass-through
assert _guard(-0.035, 18.0, _model(lane_l=-0.75, lane_r=+2.60)) == -0.035
c_mid = _guard(-0.035, 14.0, _model(lane_l=-0.75, lane_r=+2.60))
assert abs((c_mid / -0.035) - (1.0 - 0.55 * 0.5)) < 1e-6
assert _guard(-0.005, 8.0, _model(lane_l=-0.75, lane_r=+2.60)) == -0.005
assert _guard(-0.035, 8.0, _model(lane_l=-0.75, lane_r=+2.60, lcs='starting')) == -0.035
assert _guard(-0.035, 0.5, _model(lane_l=-0.75, lane_r=+2.60)) == -0.035
assert _math.isnan(_guard(float('nan'), 8.0, _model(lane_l=-0.75, lane_r=+2.60)))
assert _guard(-0.035, 8.0, _model(lane_l=float('nan'), lane_r=+2.60, edge_l=float('nan'))) == -0.035
print("Tesla low-speed inside-apex kerb guard checks passed")

