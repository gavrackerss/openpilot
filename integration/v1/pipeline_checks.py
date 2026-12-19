"""Exercise the adapter loops and production join fallback against deterministic fake replies."""
import ast
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import time

def nodes(file):
  return ast.walk(ast.parse(Path(file).read_text()))

def select(file, cls):
  return next(n for n in nodes(file) if isinstance(n,ast.ClassDef) and n.name==cls)

class Peer:
  def __init__(self):
    self._frame_id=0
    self._holds=deque()
    self._holds_in_a_row=0
    self._last_hold_logged=0
    self._log=Mock()
    self.trips=NS(held=0,record=Mock())
    self.ahead=None
    self.pending=[]
    self.client=NS(frames_lost=0,unanswered=0,last_output=None,last_timings=(30000,100,30100),
                   take_reply_events=self.take,drain=Mock())
    self.primes=0
  def take(self):
    events,self.pending=self.pending,[]
    return events
  def prepare(self,*args):
    self._frame=NS(t0=time.perf_counter())
  def send(self,*args):
    self._frame_id+=1
  def _outputs(self,value):
    return value
  def run(self,*args):
    self.primes+=1
    self._frame_id+=1
    self.client.last_output='prime'
    return 'prime'

def adapter(file,cls):
  env=dict(JetlinkModelState=Peer,time=time)
  body=[]
  for path in ['jetlink/openpilot/model_state.py',file]:
    for n in ast.parse(Path(path).read_text()).body:
      if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id.startswith(
          ('V2_','LS2_','HOLDS_IN_A_ROW','PROVING_FRAMES','HOLD_WINDOW','SETTLING_FRAMES')):
        body.append(n)
      if path == file and isinstance(n,ast.FunctionDef) and n.name in ('_v2_preload_ready',):
        body.append(n)
  body.append(select(file,cls))
  exec(compile(ast.Module(body,[]),file,'exec'),env)
  return env[cls]

join=select("jetlink/openpilot/joining.py","JoiningModelState")
method=next(n for n in join.body if isinstance(n,ast.FunctionDef) and n.name=='_run_big')
env=dict(time=time, P=NS(NotFinite=ValueError),BAD_OUTPUT='bad',LOST='lost')
exec(compile(ast.Module([method],[]),'joining.py','exec'),env)
for file,cls in [('openpilot/jetlink_native_authority.py','LS2JetlinkModelState'),
                 ('openpilot/jetlink_v2_native_authority.py','V2JetlinkModelState')]:
  State=adapter(file,cls)
  def ready():
    state=State()
    if cls.startswith('LS2'):
      assert state.run(None,None,None)=='prime' and state.primes==1
    else:
      state.client.last_output='prime'
      state._frame_id=1
    return state
  def cycle(state,lag):
    if lag is not None:
      state.pending=[NS(frame_id=state._frame_id+1-lag,observed_s=.043,total_us=32000)]
      state.client.last_output='remote'
    callback=Mock()
    assert state.run(None,None,None,callback)=='remote'
    callback.assert_called_once_with()
    assert state.held==(lag is None)
    return state.behind
  a=ready()
  for i in range(64):
    assert not cycle(a,1)
  assert not cycle(a,2)
  if cls.startswith('V2'):
    # An AheadWarp object exists throughout its 48-frame row-timing
    # calibration. It must stay on the pipelined path until it has actually
    # supplied a verified published frame; object existence alone caused the
    # field-observed recovery/handback loop.
    a=ready()
    a.ahead=NS(timing=None,used=0,off=lambda:None)
    assert not cycle(a,1)
    a.ahead.timing=object()
    a.ahead.used=1
    primes=a.primes
    assert a.run(None,None,None)=='prime' and a.primes==primes+1
    a=ready()
    a._frame_id=21
    a.client.last_output='remote'
  assert all(not cycle(a,None) for _ in range(4))
  assert '5 frames' in cycle(a,None)
  a=ready()
  for lag in (1,1,None,None):
    assert not cycle(a,lag)
  assert '3 consecutive' in cycle(a,None)
  a=ready()
  for lag in (1,1,None,1,None,1,None,1):
    assert not cycle(a,lag)
  assert '4 frames' in cycle(a,None)
  for fault in ('lag','future','disconnect','invalid','missing','warp'):
    a=ready()
    a._frame_id=21
    a.pending=[NS(frame_id={'lag':19,'future':23}.get(fault,21),observed_s=.043,total_us=32000)]
    if fault=='disconnect':
      a.client.drain.side_effect=ConnectionError()
    elif fault=='invalid':
      a._outputs=Mock(side_effect=ValueError())
    elif fault=='missing':
      a.client.last_output='remote'
      a.client.drain.side_effect=lambda:setattr(a.client,'last_output',None)
    elif fault=='warp':
      a.prepare=Mock(side_effect=RuntimeError())
    ctx=NS(_big=a,_log=Mock(),_demote=Mock(),_small=NS(run=Mock(return_value='local')),_loading=False)
    callback=Mock()
    assert env['_run_big'](ctx,1,2,3,callback)=='local'
    ctx._small.run.assert_called_once_with(1,2,3,None)
    ctx._demote.assert_called_once_with('bad' if fault=='invalid' else 'lost')
    assert callback.call_count==int(fault!='warp')
  print(cls,'64 healthy cycles, lag, hold limits and six same-frame fallback cases passed')
