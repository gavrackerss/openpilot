"""Execute card initialization gates without CAN I/O, with the original method bodies."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

source = Path("openpilot/selfdrive/car/card.py").read_text()
tree = ast.parse(source)
assert "XnorForceFingerprint" not in source
assert source.index('self.CI = get_car(') < source.index('put_bool("FirmwareQueryDone"') < source.index('put("CarParams",')
assert source.count('put_bool("ControlsReady"') == 1
methods = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name in ('step','controls_update')]
env = dict(EventName=NS(selfdriveInitializing='startup'))
exec(compile(ast.Module(ast.parse('from __future__ import annotations').body + methods, []), 'card.py', 'exec'),env)
for passive in (True,False):
  events = []
  class SM(dict):
    seen = {'onroadEvents':False}
    def all_alive(self, services):
      return False
  sm = SM(onroadEvents=[],carControl=NS())
  ctx = NS(CP=NS(passive=passive), initialized_prev=False, sm=sm, can_callbacks=(),
           state_update=lambda:(NS(),None), state_publish=Mock(),
           CI=NS(init=lambda *_:events.append('init')),
           params=NS(put_bool=lambda k,v:events.append((k,v))))
  ctx.controls_update = lambda *args:env['controls_update'](ctx,*args)
  tick = lambda:env['step'](ctx)
  tick()
  sm.seen['onroadEvents']=True
  sm['onroadEvents']=[NS(name='startup')]
  tick()
  assert events == []
  sm['onroadEvents']=[]
  if not passive:
    ctx.CI.init = Mock(side_effect=RuntimeError('init failed'))
    try:
      tick()
    except RuntimeError as e:
      assert str(e)=='init failed'
    else:
      raise AssertionError('failed init was swallowed')
    assert events==[] and not ctx.initialized_prev
    ctx.CI.init = lambda *_:events.append('init')
  tick()
  tick()
  assert events == ([] if passive else ['init',('ControlsReady',True)])
print('Native fingerprint order, unseen and initializing events, passive mode, failed init and recovery passed')
