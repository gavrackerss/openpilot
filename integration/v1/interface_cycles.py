"""Full parser-to-CarState path. Synthetic RX only, no USB or CAN interface."""
from opendbc.car import structs


def check_cycles(ci):
  now = 1000000000
  cold = ci.update([(now, [])])
  assert cold.followDistanceS == 255
  assert not cold.canValid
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
  # Run a disengaged actuator update and serialize the result. Discard all
  # generated templates in memory. No transport object exists here.
  output, templates = ci.apply(structs.CarControl().as_reader(), now)
  assert isinstance(templates,list)
  assert structs.CarControl(actuators=output).to_bytes()
  print('HW2 parser, cold start, all DTR positions, reserved inputs, HSO threshold and disabled update passed')
