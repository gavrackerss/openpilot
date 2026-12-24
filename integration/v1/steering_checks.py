"""Legacy HW2 must use the continuous 0.11.2 Model S HW3 envelope."""
import ast
import math
import re
from pathlib import Path
from unittest.mock import patch

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.vehicle_model import calc_slip_factor


def check_legacy(controller):
  base = Path('opendbc_repo/opendbc')
  calls = {c.func.id for c in ast.walk(ast.parse((base / 'car/tesla/carcontroller.py').read_text()))
           if isinstance(c, ast.Call) and isinstance(c.func, ast.Name)}
  assert 'apply_steer_angle_limits_vm' in calls and 'apply_steer_angle_limits' not in calls
  safety = (base / 'safety/modes/tesla_legacy.h').read_text()
  assert re.search(r'steer_angle_cmd_checks_vm\([^;]*TESLA_LEGACY_STEERING_PARAMS\)', safety)
  assert not re.search(r'\bsteer_angle_cmd_checks\(', safety)
  vm = controller.VM
  slip = -0.0005666493436310427
  for name, host, expected in [('steer_ratio', vm.sR, 15.), ('wheelbase', vm.l, 2.96), ('slip_factor', calc_slip_factor(vm), slip)]:
    firmware = float(re.search(r'\.' + name + r'\s*=\s*([-0-9.]+)f', safety)[1])
    assert math.isclose(host, expected, rel_tol=1e-6) and math.isclose(firmware, expected), (name, host, firmware, expected)
  with patch('numpy.interp', side_effect=AssertionError('table interpolation in limiter')):
    for i in range(201):
      speed = i / 4
      v = max(speed, 1.)
      angle = math.degrees((3 + ACCELERATION_DUE_TO_GRAVITY * .06) * 15 * 2.96 * (1 - slip*v*v) / (v*v))
      for direction in (-1, 1):
        for last, expected in [(0., min(5., .02 * angle)), (500., min(360., angle))]:
          got = apply_steer_angle_limits_vm(direction*600, direction*last, speed, 0., True, CarControllerParams, vm)
          assert math.isclose(got, direction*expected, rel_tol=1e-6), (speed, last, got, expected)
      if i % 40 == 0:
        print(f'Legacy {speed:g} m/s, cap {min(360.,angle):.4f} deg, step {min(5.,.02*angle):.4f} deg')
  print('804 continuous steering limit comparisons passed')
  from types import SimpleNamespace as NS
  from opendbc.car.tesla.values import STEER_THRESHOLD
  from opendbc.car.tesla.carstate import _fresh_epas_torque
  for age, timestamp, torque, expected in [(0, 100, 1., 1.), (60_000_000, 100, -1., -1.),
                                            (60_000_001, 100, 1., math.nan), (0, 0, 0., math.nan),
                                            (-1, 100, 1., math.nan), (0, 100, math.inf, math.nan)]:
    parser = NS(ts_nanos={"EPAS": {"torque": timestamp}}, _last_update_nanos=timestamp+age)
    result = _fresh_epas_torque(parser, "EPAS", "torque", torque)
    assert (math.isnan(result) if math.isnan(expected) else result == expected)
    assert math.isnan(_fresh_epas_torque(parser, "OTHER", "torque", torque))
  assert not controller._vtb
  for sign in (-1.,1.):
    cs=NS(out=NS(steeringAngleDeg=3.,steeringTorque=2.*sign),physical_steer_torque=-sign*STEER_THRESHOLD)
    target=3.+4.*sign
    assert controller._blend_target(cs,target)==target
    controller._vtb=True
    for fraction in (-1.,0.,.25,.5,.75,1.,2.,math.nan,math.inf):
      cs.physical_steer_torque=-sign*STEER_THRESHOLD*fraction
      expected=3.+4.*sign*max(0.,min(1.,1.-fraction)) if math.isfinite(fraction) else 3.
      assert controller._blend_target(cs,target)==expected
    controller._vtb=False
  assert not hasattr(controller,'_process_lane_telemetry') and not hasattr(controller,'_ic_lane_model_state')
  print('Opposing physical torque, synthetic nudge isolation, both signs, off and invalid input passed')
  previous = controller.frame
  for start in (0,1):
    controller._hybrid_owned_last=False
    sequence=[]
    for frame in range(start,16):
      controller.frame=frame
      if controller._hybrid_steering_cycle(frame not in (5,10,11,12)):
        sequence.append(frame)
    assert sequence==[2*start,6,14]
  controller.frame=previous
  controller._hybrid_owned_last=False
  print('Odd-cycle veto, even-cycle veto and measured restart scheduling passed')
