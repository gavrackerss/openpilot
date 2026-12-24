"""Exercise the compiled 1.0 solver and pinned 0.11.2 turn and stop decisions on synthetic inputs."""
import ast
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, CONTROL_N_T_IDX, ACCEL_MIN, ACCEL_MAX
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState, LongControl
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from recorded_dynamics_evidence import planner_decision

legacy=ast.parse(Path(sys.argv[1]).read_text())
nodes=[n for n in legacy.body if (isinstance(n,ast.Assign) and n.targets[0].id.startswith('_LOW_SPEED_TURN_'))
       or getattr(n,'name',None)=='XnorLowSpeedSharpTurnGuard']
nodes.append(next(n for n in ast.walk(legacy) if getattr(n,'name',None)=='_xnor_mpc_should_stop'))
env=dict(CV=CV,ModelConstants=ModelConstants,math=math,np=np,CONTROL_N_T_IDX=CONTROL_N_T_IDX,should_stop=should_stop)
exec(compile(ast.Module(nodes,[]),'legacy.py','exec'),env)
cp=NS(brand='tesla',openpilotLongitudinalControl=True,steerRatio=15.,wheelbase=2.96,longitudinalActuatorDelay=.3,
      longitudinalTuning=NS(kiBP=[0.],kiV=[.1]),stopAccel=-2.,deprecated=NS(vEgoStopping=.1,stoppingDecelRate=.3))
t=np.array(ModelConstants.T_IDXS)
def scene(speed,curvature=0.,lead=None):
  distance=speed*t
  yaw=distance*curvature
  x=np.sin(yaw)/curvature if curvature else distance
  y=(1-np.cos(yaw))/curvature if curvature else np.zeros_like(t)
  car=NS(vEgo=speed,aEgo=0.,vCruise=100.,gasPressed=False,standstill=speed==0.,followDistanceS=3,brakePressed=False,cruiseState=NS(standstill=False))
  model=NS(big=False,position=NS(x=x,y=y,t=t),orientation=NS(z=yaw),velocity=NS(x=np.full_like(t,speed)),
           orientationRate=NS(z=np.full_like(t,speed*curvature)),action=NS(desiredAcceleration=.7,shouldStop=False),
           leadsV3=[NS(a=np.zeros(6)),NS(a=np.zeros(6))])
  empty=NS(present=False,modelProb=0.)
  return dict(modelV2=model,carState=car,vehicleParameters=NS(roll=0.),radarState=NS(leadOne=lead or empty,leadTwo=empty),
              selfdriveState=NS(enabled=True,personality=log.LongitudinalPersonality.standard),
              controlsState=NS(forceDecel=False,longControlState=LongCtrlState.pid))

for k in [-.045,.045]:
  guard=env['XnorLowSpeedSharpTurnGuard'](cp)
  curve=CurveSpeed(.05)
  boost=AccelBoost()
  bend=scene(10.,k)
  straight=scene(10.)
  for i in range(24):
    offset=curve.update(bend['modelV2'],0.)
    cap=guard.update(bend['modelV2'],10.,True)
    assert (cap is None)==(i<2)
    assert boost.update(bend,.7,offset)==.7
  assert cap<0 and offset==-.5
  print('Synthetic curvature',k,'legacy cap',cap,'native offset',offset)
  assert guard.update(bend['modelV2'],10.,True,True) is None
  assert guard.update(bend['modelV2'],10.,False) is None
  for _ in range(4):
    guard.update(bend['modelV2'],10.,True)
  for _ in range(24):
    offset=curve.update(straight['modelV2'],0.)
    cap=guard.update(straight['modelV2'],10.,True)
  assert cap is None and offset==0.
  straight['modelV2'].position.x=12*t
  recovery=[boost.update(straight,.7,offset) for _ in range(30)]
  assert recovery[0]==.7 and recovery[-1]>.7 and np.all(np.diff(recovery)>=0)
  boost.reset()
  assert boost.bias_filter.x==0.
print('Mirrored bend confirmation, bypass, pedal override, straight release and boost suppression passed')

for a,b in [(0.,0.),(.09,.2),(.2,.09),(.1,.1)]:
  trajectory=np.interp(CONTROL_N_T_IDX,[.5,1.2],[a,b])
  assert env['_xnor_mpc_should_stop'](NS(CP=cp,v_desired_trajectory=trajectory),.35,.1,0.)==(a<.1 and b<.1)
controller=LongControl(cp)
cs=scene(0.)['carState']
def step(stop):
  return controller.update(True,cs,.7,stop,(-3.,2.))
for i in range(100):
  assert math.isclose(step(True),-(i+1)*.003,abs_tol=1e-9)
for item,key in [(cs,'brakePressed'),(cs.cruiseState,'standstill')]:
  setattr(item,key,True)
  assert step(False)<0 and controller.long_control_state==LongCtrlState.stopping
  setattr(item,key,False)
assert step(False)>0 and controller.long_control_state==LongCtrlState.pid
assert controller.update(False,cs,1.,False,(-3.,2.))==0.
print('Legacy two-horizon stop decisions, 100 ramp samples, brake, standstill, release and disable passed')

for controlled in (False,True):
  cp.openpilotLongitudinalControl=controlled
  for setting in range(7):
    s=scene(10.)
    s['carState'].followDistanceS=setting
    p=LongitudinalPlanner(cp,init_v=10.)
    p.update(s)
    assert np.allclose(p.mpc.params[:,4],.7+.2*setting)
cp.openpilotLongitudinalControl=True
for speed,dist,lead_speed in [(0.,4.,0.),(5.,12.,0.),(13.,32.,5.),(10.,40.,10.)]:
  outputs=[]
  for lead in (None,NS(present=True,dRel=dist,vLead=lead_speed,aLeadK=0.,aLeadTau=1.5,modelProb=.95)):
    p=LongitudinalPlanner(cp,init_v=speed)
    s=scene(speed,lead=lead)
    def reject_reset():
      raise AssertionError('solver reset')
    p.mpc.reset=reject_reset
    for _ in range(20):
      candidates, offset = planner_decision(p, s)
      assert len(candidates) == 3 and math.isfinite(offset)
      assert np.isfinite(p.v_desired_trajectory).all() and ACCEL_MIN<=p.output_a_target<=ACCEL_MAX
      assert math.isclose(p.output_a_target, np.clip(min(a for a, _, _ in candidates), ACCEL_MIN, ACCEL_MAX))
      assert p.output_should_stop == any(stop for _, _, stop in candidates)
    outputs.append(float(p.output_a_target))
    if speed==0 and lead:
      assert p.output_should_stop
    s['modelV2'].action.shouldStop=True
    candidates, _ = planner_decision(p, s)
    assert candidates[2][2] and p.output_should_stop
  print('Ego, range, lead speed, open and lead accelerations',speed,dist,lead_speed,outputs)
  assert outputs[1]<=outputs[0]+1e-4
print('Compiled MPC, both stalk paths, stopped, closing, matched and empty lead scenes passed')

for sign in (-1,1):
  for speed in (2.9,3.,6.,10.,14.,18.,18.1):
    ref=env['XnorLowSpeedSharpTurnGuard'](cp)
    p=LongitudinalPlanner(cp,init_v=speed)
    for i in range(50):
      s=scene(speed,sign*.045 if i<32 else 0.)
      s['modelV2'].big=i==6
      s['carState'].gasPressed=i==12
      s['carState'].brakePressed=i==18
      cap=ref.update(s['modelV2'],speed,i!=6,i in (12,18))
      p.update(s)
      assert vars(ref)==vars(p.turn_guard), (speed,i,ref.reason,p.turn_guard.reason)
      if cap is not None:
        assert p.output_a_target<=cap+1e-6
      if speed==10. and i==5:
        assert cap is not None and math.isclose(p.output_a_target,cap,abs_tol=1e-6)
    assert not p.turn_guard.active
print('700 pinned guard state comparisons through the compiled planner and mirrored output caps passed')
