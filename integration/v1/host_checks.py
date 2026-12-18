"""Offline behavioural checks on the applied host patch. No CAN, Panda, UI or phone."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
import unittest


def definitions(name, names, **bindings):
  code = ast.parse(Path('openpilot/selfdrive', name).read_text())
  code.body = [node for node in code.body if getattr(node, 'name', None) in names]
  assert {node.name for node in code.body} == set(names)
  exec(compile(code, name, 'exec'), bindings)
  return NS(**{key: bindings[key] for key in names})


class Offline(unittest.TestCase):
  def test_follow_stalk(self):
    p = NS(relaxed=0, standard=1, aggressive=2)
    lib = definitions('controls/lib/longitudinal_mpc_lib/long_mpc.py', ['get_T_FOLLOW','get_t_follow_from_carstate'],
                      log=NS(LongitudinalPersonality=p))
    for pos, gap in enumerate([.7, .9, 1.1, 1.3, 1.5, 1.7, 1.9]):
      self.assertAlmostEqual(lib.get_t_follow_from_carstate(NS(followDistanceS=pos)), gap)
    for state in [None, NS(), NS(followDistanceS=255), NS(followDistanceS=-1), NS(followDistanceS=None)]:
      for profile in [p.standard,p.relaxed,p.aggressive]:
        self.assertEqual(lib.get_t_follow_from_carstate(state, profile), lib.get_T_FOLLOW(profile))

  def setUp(self):
    self.now = 100.
    self.enabled = True
    self.cs = NS(vEgo=25., leftBlinker=True, rightBlinker=False, leftBlindspot=False,
                 rightBlindspot=False, steeringPressed=False, steeringTorque=0.)
    self.state = NS(off=0, preLaneChange=1, laneChangeStarting=2)
    params = NS(get_bool=lambda key: self.enabled, get=lambda key, **kw: 2.0)
    lib = definitions('controls/lib/desire_helper.py', ['DesireHelper'], LaneChangeState=self.state,
                      LaneChangeDirection=NS(none=0,left=1,right=2), time=NS(monotonic=lambda:self.now),
                      log=NS(Desire=NS(none=0,laneChangeLeft=1,laneChangeRight=2)), UnknownKeyName=KeyError,
                      LANE_CHANGE_SPEED_MIN=8.94, LANE_CHANGE_TIME_MAX=10., _XNOR_ALC_PARAM_POLL_S=1.,
                      LANE_CHANGE_START_TIME=.5, DT_MDL=.05)
    self.helper=lib.DesireHelper(params=params)

  def advance(self, delay=0., active=True):
    self.now += delay
    self.helper.update(self.cs, active, 0.)
    return self.helper.lane_change_state

  def test_tap_delay_and_blindspot(self):
    self.assertEqual(self.advance(), 1)
    self.cs.leftBlinker=False
    self.assertEqual(self.advance(1.9), 1)
    self.cs.leftBlindspot=True
    self.assertEqual(self.advance(.2), 1)
    self.assertEqual(self.helper.desire, 0)
    self.cs.leftBlindspot=False
    self.assertEqual(self.advance(), 2)
    self.assertEqual(self.helper.desire, 1)

  def test_one_command_per_lane(self):
    self.advance()
    self.assertEqual(self.advance(2.1), 2)
    for _ in range(15):
      self.advance(.05)
    self.assertEqual(self.advance(2.1), 0)
    self.cs.rightBlinker=True
    self.advance()
    self.cs.rightBlinker=False
    self.assertEqual(self.advance(), 0)
    self.cs.leftBlinker=False
    self.advance()
    self.cs.leftBlinker=True
    self.assertEqual(self.advance(), 1)

  def test_manual_and_inactive(self):
    self.enabled=False
    self.cs.steeringPressed=True
    self.cs.steeringTorque=2.
    self.advance(active=False)
    self.advance()
    self.assertEqual(self.advance(2.1), 1)
    self.cs.steeringPressed=False
    self.advance()
    self.cs.steeringPressed=True
    self.assertEqual(self.advance(), 2)
    self.assertEqual(self.advance(active=False), 0)

  def test_low_speed(self):
    self.cs.vEgo=2.
    self.assertEqual(self.advance(), 0)
    self.assertEqual(self.advance(3.), 0)


if __name__ == '__main__':
  unittest.main()
