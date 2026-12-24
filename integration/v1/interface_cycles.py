"""Full parser-to-CarState path. Synthetic RX only, no USB or CAN interface."""
from opendbc.car import structs
import math


def check_cycles(ci):
  now = 1000000000
  cold = ci.update([(now, [])])
  assert cold.followDistanceS == 255
  assert not cold.canValid
  assert math.isnan(ci.CS.physical_steer_torque)
  positions = (0,33,66,100,133,166,200)
  # This input is never sent. Use the real parser for the party bus.
  for raw in (*positions,1,32,67,199,201,254,255,0):
    now += 100000000
    packet = (0x45, bytes([0,raw,0,0,0,0,0,0]), 0)
    ret = ci.update([(now,[packet])])
    expected = positions.index(raw) if raw in positions else 255
    assert ret.followDistanceS == expected,(raw,ret.followDistanceS)
    assert not ret.canValid
    assert ci.update([(now+10000000,[])]).followDistanceS == expected
  ci.CS._tinkla.hands_on_level=2.
  for hands in (0,1,2,3,0):
    now += 40000000
    packet = (0x370,bytes([0,0,0,0,hands<<6,0,0,0]),0)
    ret = ci.update([(now,[packet])])
    assert ci.CS.hands_on_level==hands
    assert ci.CS.HSOSteeringPressed==(hands>=2)
    assert math.isfinite(ci.CS.physical_steer_torque)
  # A parser's previous value stays populated after a frame is missed.
  # VTB must not continue using that value past its freshness boundary.
  ci.update([(now+60000000,[])])
  assert math.isfinite(ci.CS.physical_steer_torque)
  ci.update([(now+60000001,[])])
  assert math.isnan(ci.CS.physical_steer_torque)
  now += 60000001
  # Run a disengaged actuator update and serialize the result. Discard all
  # generated templates in memory. No transport object exists here.
  output, templates = ci.apply(structs.CarControl().as_reader(), now)
  assert isinstance(templates,list)
  assert structs.CarControl(actuators=output).to_bytes()
  print('HW2 parser, cold start, all DTR positions, reserved inputs, HSO threshold and disabled update passed')

  # Drive the controller and real DBC packer. Inject sensor values directly
  # to isolate handback scheduling from the separate HSO timeout tests.
  from unittest.mock import patch
  from opendbc.car.tesla.values import STEER_THRESHOLD
  cc, cs = ci.CC, ci.CS
  cc._cached_hybrid_native_ap=True
  cc._cached_autopilot_disabled=False
  cc._vtb=True
  cs.hands_on_level=0
  cs.eac_error_code_raw=0
  command=structs.CarControl(enabled=True,latActive=True)
  command.actuators.steeringAngleDeg=1.
  cc.frame=100
  with patch.object(cs.hso_controller,'update_stat',return_value=False):
    for tick in range(66):
      native=tick<8
      cs.eac_status_raw=4 if 8<=tick<12 else 2
      cs.physical_steer_torque=math.nan if tick in (57,58) else (0. if tick>=60 else -STEER_THRESHOLD/2)
      cs.out=structs.CarState(vEgo=5.,vEgoRaw=5.,stockLkas=native,steeringAngleDeg=-1.,
                             steeringPressed=tick==55,steerFaultTemporary=tick==62).as_reader()
      result, frames=cc.update(command.as_reader(),cs,now+tick*10000000)
      steer=[data for addr,data,bus in frames if addr==0x488 and bus==0]
      assert not any(addr==0x239 for addr,_,_ in frames)
      expected=tick>=36 and tick%2==0 and tick<62 and tick!=58
      assert len(steer)==int(expected),(tick,cc._v212_epas_good_frames,len(steer))
      if expected:
        target=-1. if tick in (36,56,60) else 0.
        assert abs(result.steeringAngleDeg-target)<1e-5,(tick,result.steeringAngleDeg,target)
        assert steer[0][2]>>6==1 and (sum(steer[0][:3])+0x8c)&255==steer[0][3]
  print('66 HW2 controller cycles with native release, EPAS qualification, torque blend, odd-cycle override, stale EPAS restart and fault passed')
