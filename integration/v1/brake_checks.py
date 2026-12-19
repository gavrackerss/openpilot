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
