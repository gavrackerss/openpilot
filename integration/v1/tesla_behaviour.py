"""Exercise patched 0.11.2 controller predicates without attaching any CAN transport."""
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
from unittest.mock import patch
import math

from opendbc.car.tesla import carcontroller as cc
from opendbc.car.tesla.carstate import CarState
from openpilot.system.manager.process_config import tesla_v275_shadow

controller = cc.CarController
for native, healthy, rearm, failed, inhibit in product([False, True], repeat=5):
  for good, idle in product([0, 24, 25, 26], [0, 4, 5, 6]):
    ok = controller._v212_handover_ready(native_lkas=native, epas_healthy=healthy, epas_good_frames=good,
                                         native_idle_good_frames=idle, coop_rearm=rearm, coop_failed=failed, steer_inhibit=inhibit)
    assert ok == (healthy and good >= 25 and idle >= 5 and not any((native, rearm, failed, inhibit)))
for active, native, requested, healthy, rearm, failed in product([False, True], repeat=6):
  route = controller._v211_lane_change_route(native_alc_active=active, native_lkas=native, op_request=requested,
                                             epas_healthy=healthy, coop_rearm=rearm, coop_failed=failed)
  if active and native and healthy:
    assert route == 'NATIVE_ALC'
  elif requested and native:
    assert route == 'NATIVE_LKAS_BLOCK'
  elif requested and (rearm or failed):
    assert route == 'WAIT_EPAS'
  else:
    assert route == ('OP_IDLE_CARRIER' if requested else 'IDLE')
print("512 handover boundaries and 64 lane change routes passed")

for selected, hybrid, disabled, acc, stock in product([False, True], repeat=5):
  ctx = NS(_v229_stopgo_selected=selected, _cached_hybrid_native_ap=hybrid,
           _cached_autopilot_disabled=disabled, _cached_enable_acc=acc)
  owns = controller._v229_compute_owner(ctx, NS(out=NS(stockLkas=stock, canValid=True, canTimeout=False, gasPressed=False, brakePressed=False, regenBraking=False, stockAeb=False)))
  assert owns == (selected and (acc if disabled else hybrid and not stock))
  if selected and hybrid and not disabled:
    assert cc._v226_powertrain_tx_allowed(True, True, owns) == (not stock)
print("32 longitudinal ownership combinations passed")

ctx = NS(_v229_stopgo_selected=True, _cached_hybrid_native_ap=True, _cached_auto_resume_acc=True,
         _queue_stalk_pulse=lambda *args: True, _now_ms=lambda: 0, frame=0)
state = NS(out=NS(brakePressed=True), stock_cruise_state='STANDBY')
control = NS(enabled=True, longActive=True)
def resume(native=False):
  return controller._v241_auto_resume_stalk(ctx, control, state, [], native_lkas=native)
assert not resume()
state.out.brakePressed = False
assert not resume(True)
for obj, key, value in [(ctx,'_cached_auto_resume_acc',False), (control,'longActive',False),
                        (state.out,'regenBraking',True), (state.out,'gasPressed',True),
                        (state,'human_control',True), (state,'cruise_buttons',cc.BTN_MAIN)]:
  with patch.object(obj, key, value, create=True):
    assert not resume()
events = []
for ctx.frame in range(251):
  if resume():
    events.append(ctx.frame)
assert events == [0, 50, 100] and not ctx._v241_autoresume_brake_seen
state.out.brakePressed = True
assert not resume()
state.out.brakePressed = False
control.enabled = False
assert not resume()
control.enabled = True
assert not resume()
print("Bounded resume, cancellation, pedal and driver override checks passed")

for units, factor in [('MPH', .44704), ('KPH', 1/3.6)]:
  for relative, ui in product([False, True], repeat=2):
    cs = NS(speed_limit_ms=20., ui_speed_limit_offset_valid=ui, ui_speed_limit_offset_uom=5.,
            _tinkla=NS(speed_limit_offset=10., speed_limit_use_relative=relative))
    expected = 20. + (5 if ui else 10) * (.2 if relative else factor)
    assert math.isclose(CarState._calc_speed_limit_target_ms(cs,units),expected,abs_tol=1e-5)
with TemporaryDirectory() as tmp:
  cap, preset = Path(tmp)/'cap', Path(tmp)/'preset'
  with patch.object(cc,'ROADWORKS_CAP_FILE',str(cap)), patch.object(cc,'ROADWORKS_PRESET_FILE',str(preset)):
    car = object.__new__(controller)
    car._roadworks_main_pulls_ms = []
    car._roadworks_toggle_latch_until_ms = 0
    car._prev_cruise_buttons = cc.BTN_IDLE
    car._now_ms = lambda: now
    for now in [10, 1000]:
      car._maybe_handle_roadworks_triple_pull(NS(cruise_buttons=cc.BTN_MAIN))
    assert not cap.exists()
    now = 1810
    car._maybe_handle_roadworks_triple_pull(NS(cruise_buttons=cc.BTN_MAIN))
    assert abs(float(cap.read_text()) - 80.4672) < .001
    for now in [1811, 1820, 1830]:
      car._maybe_handle_roadworks_triple_pull(NS(cruise_buttons=cc.BTN_MAIN))
    assert cap.exists()
    for now in [4000, 4100, 4200]:
      car._maybe_handle_roadworks_triple_pull(NS(cruise_buttons=cc.BTN_MAIN))
    assert not cap.exists()
    preset.write_text('NaN')
    assert car._roadworks_cap_preset_kph() == cc.ROADWORKS_DEFAULT_KPH
    preset.write_text('65')
    assert car._roadworks_cap_preset_kph() == 65.
print("Speed offset units, priority, roadworks timing, preset and reset passed")

for started, tesla, live, marker in product([False, True], repeat=4):
  with patch("os.path.isfile",return_value=marker):
    assert tesla_v275_shadow(started, NS(get_bool=lambda key: live), NS(brand='tesla' if tesla else 'other')) == (
      started and tesla and not live and marker)
print("16 passive shadow conditions passed")

def set_sync(target, current, age, *, gas=False, fault=False, active=True, human=False):
  pulses = []
  planner = NS(update=lambda *a, **k: None, v231_setsync_target_ms=target, v231_setsync_mono_ms=5000-age)
  context = NS(_v279_manual_target_mph=lambda: 0, _v229_owner_now=True, frame=1, _long_module=planner,
               _now_ms=lambda: 5000, _human_cruise_action_time_ms=4990 if human else 0,
               _v231_setsync_last_button_ms=0, _stw_release_frame=-1,
               _queue_stalk_pulse=lambda cs, sends, btn: pulses.append(btn) or True)
  cs = NS(out=NS(gasPressed=gas, accFaulted=fault), stock_cruise_state='ENABLED', stock_cruise_set_speed_ms=current)
  controller._speed_limit_sync(context, NS(enabled=True, longActive=active), cs, [])
  return pulses

for speed in (30,40,50,60,70):
  target = speed * .44704
  assert set_sync(target, target-3, 700) == [cc.BTN_UP2]
  assert set_sync(target, target+3, 0) == [cc.BTN_DOWN2]
  assert not set_sync(target,target,0)
  for age in (-1, 701):
    assert not set_sync(target,target-3,age)
  for opts in (dict(active=False), dict(gas=True), dict(fault=True), dict(human=True)):
    assert not set_sync(target,target-3,0,**opts)
  for invalid in (0., -1., float('nan'), float('inf')):
    assert not set_sync(target, invalid, 0) and not set_sync(invalid, target, 0)
print("V231 posted speeds, freshness, invalid set speed and intervention gates passed")

from opendbc.car.tesla.legacy_modules.HSO_module import HSOController
hso = HSOController()
driver = NS(enableHSO=True, HSOSteeringPressed=True, hsoNumbPeriod=1.5,
            turnSignalStalkState=0, out=NS(steeringAngleDeg=0.0))
wheel = NS(steeringAngleDeg=0.)
for frame in range(200,501):
  assert hso.update_stat(driver,True,wheel,frame)
driver.HSOSteeringPressed=False
assert hso.update_stat(driver,True,wheel,649)
assert not hso.update_stat(driver,True,wheel,650)
for stalk, angle, extended in [(0,30,False),(0,-30.01,True),(1,0,True),(2,0,True)]:
  driver.HSOSteeringPressed=True
  assert hso.update_stat(driver,True,wheel,700)
  driver.HSOSteeringPressed=False
  driver.turnSignalStalkState=stalk
  wheel.steeringAngleDeg=angle
  assert hso.update_stat(driver,True,wheel,849)
  assert hso.update_stat(driver,True,wheel,850)==extended
  assert not hso.update_stat(driver,False,wheel,851)
print('Sustained HSO, exact delay, stalk and angle extensions passed')

encoded = []
packer = cc.TeslaCANLegacy({0:cc.CANPacker('tesla_can'),4:cc.CANPacker('tesla_powertrain')})
def encode(**kwargs):
  encoded.append(kwargs)
  return packer.create_das_control_template(**kwargs)

ctx = NS(_v229_di_engaged_since_frame=-1,_v229_owner_now=True,_v229_mode='init',_v229_last_diag_frame=-1000,
         tesla_can=NS(create_das_control_template=encode))
state = NS(stock_cruise_state='STANDBY',out=NS(vEgo=0.,gearShifter=cc.structs.CarState.GearShifter.drive,
                                             brakePressed=False,gasPressed=False,regenBraking=False))
control = NS(enabled=False,longActive=False,actuators=NS(accel=1.),cruiseControl=NS(cancel=False))
def templates(frame,mode):
  encoded.clear()
  sends=[]
  ctx.frame=frame
  controller._v229_stopgo_long(ctx,control,state,sends)
  assert ctx._v229_mode==mode
  if not ctx._v229_owner_now or frame%2:
    assert not sends
    return
  assert cc._v229_pair_valid(sends,(frame//2)%8)
  sends=encoded
  assert [m['powertrain'] for m in sends]==[False,True]
  for m in sends:
    assert m['counter']==(frame//2)%8 and math.isfinite(m['set_speed_kph'])
    if mode in ('neutral','cancel'):
      assert m['accel_max']==m['accel_min']==0.
  return sends[0]
assert templates(0,'priming')['set_speed_kph']==0
control.enabled=True
templates(2,'neutral')
control.longActive=True
assert templates(4,'active')['accel_max']==1.
templates(5,'active')
for key in ['brakePressed','gasPressed','regenBraking']:
  with patch.object(state.out,key,True):
    templates(6,'neutral')
for obj,key,value in [(control,'enabled',False),(control.cruiseControl,'cancel',True),
                      (state.out,'vEgo',float('nan')),(control.actuators,'accel',float('inf'))]:
  with patch.object(obj,key,value):
    templates(8,'cancel')
state.stock_cruise_state='STANDSTILL'
control.actuators.accel=-99.
assert templates(14,'active')['accel_min']==cc.CarControllerParams.ACCEL_MIN
control.enabled=control.longActive=False
templates(16,'cancel')
ctx._v229_owner_now=False
templates(18,'native')
print('V229 standstill, both templates, pedal vetoes, invalid inputs, counter wrap and handback passed')

for count in range(8):
  pair=[packer.create_das_control_template(powertrain=pt,acc_state=4,set_speed_kph=44.,
          accel_min=-.4,accel_max=0.,jerk_min=-1.,jerk_max=1.,counter=count) for pt in (False,True)]
  assert cc._v229_pair_valid(pair,count)
  assert not cc._v229_pair_valid(pair,(count+1)%8)
  assert not cc._v229_pair_valid(pair[:1],count)
  a,d,b=pair[1]
  for other in (None,pair[0],(a,d,0),(a,d[:-1],b),(a,d[:7]+bytes([d[7]^1]),b)):
    assert not cc._v229_pair_valid([pair[0],other],count)
ctx._v229_owner_now=True
ctx.frame=20
ctx.tesla_can.create_das_control_template=lambda **kw: pair[0]
discard=[]
controller._v229_stopgo_long(ctx,control,state,discard)
assert not discard and ctx._v229_mode=='invalid_pair'
print('Real V229 DBC encoders, all counters, incomplete or mismatched pairs and all-or-none host output passed')

ho = cc._SteerHandover()
assert ho.update(False, 0.0) == (False, 0.0) and ho.state == ho.OFF
# 1) Busy hands at engage keep handover in WAITING; truly letting go (< 0.3 Nm for 0.1 s) gives quick 0.7 s EASING with 7 deg RETURN_LEAD
assert ho.update(True, 1.2, angle=20.0, wanted_angle=0.0) == (False, 0.0) and ho.state == ho.WAITING
assert ho.update(True, 0.1, angle=20.0, wanted_angle=0.0, hands_on_level=2) == (False, 0.0) and ho.state == ho.WAITING
for _ in range(ho.FREE_FRAMES - 1):
  assert ho.update(True, 0.1, angle=20.0, wanted_angle=0.0, hands_on_level=0) == (False, 0.0)
assert ho.update(True, 0.1, angle=20.0, wanted_angle=0.0, hands_on_level=0) == (True, ho.EASE_START)
assert ho.state == ho.EASING and ho.lead == ho.RETURN_LEAD
# Monotonic cubic smoothstep across TAKEOVER_EASE_FRAMES into STEERING (clearing lead)
prev_share = ho.EASE_START
for i in range(1, ho.TAKEOVER_EASE_FRAMES):
  allowed, share = ho.update(True, 0.1, angle=10.0, wanted_angle=0.0, hands_on_level=0)
  assert allowed and prev_share < share < 1.0 and ho.lead == ho.RETURN_LEAD, (i, prev_share, share)
  prev_share = share
assert ho.update(True, 0.1, angle=0.0, wanted_angle=0.0, hands_on_level=0) == (True, 1.0)
assert ho.state == ho.STEERING and ho.lead is None

# 2) High wheel-acceleration inertia with hands off (h=0) or resting (h=1) must NEVER yield steering
for _ in range(100):
  assert ho.update(True, -2.65, angle=80.0, wanted_angle=150.0, hands_on_level=0) == (True, 1.0) and ho.state == ho.STEERING
  assert ho.update(True, -1.77, angle=80.0, wanted_angle=150.0, hands_on_level=1) == (True, 1.0) and ho.state == ho.STEERING

# 3) Helping push (same sign as wanted - angle >= 3 deg) does NOT trigger steady 1.5 Nm yield
for _ in range(ho.STEADY_FRAMES + 10):
  assert ho.update(True, 1.8, angle=10.0, wanted_angle=30.0, hands_on_level=2) == (True, 1.0) and ho.state == ho.STEERING

# 4) Opposing sustained firm push (h=2, >= 1.5 Nm for 40 frames) yields cleanly to WAITING and doubles backoff
for _ in range(ho.STEADY_FRAMES - 1):
  assert ho.update(True, -1.6, angle=10.0, wanted_angle=30.0, hands_on_level=2) == (True, 1.0)
assert ho.update(True, -1.6, angle=10.0, wanted_angle=30.0, hands_on_level=2) == (False, 0.0) and ho.state == ho.WAITING
assert ho._pushed and ho._follow_time == 2.0

# 5) WheelSwing: swinging wheel from left bend into right bend (> 10 deg/s) through 0 Nm is NOT letting go
for k in range(35):
  ang = 30.0 - k * 0.5  # -50 deg/s toward wanted=-15
  assert ho.update(True, 0.1, angle=ang, wanted_angle=-15.0, hands_on_level=0) == (False, 0.0)
  assert ho.state == ho.WAITING

# 6) After a push, quiet hands (0.5 Nm, not free) start SOFT with lead=0 growing smoothly; resistance yields lead
for _ in range(ho.QUIET_FRAMES - 1):
  assert ho.update(True, 0.5, angle=0.0, wanted_angle=15.0, hands_on_level=1) == (False, 0.0)
assert ho.update(True, 0.5, angle=0.0, wanted_angle=15.0, hands_on_level=1) == (True, 1.0)
assert ho.state == ho.SOFT and ho.lead == 0.0
for _ in range(50):
  ho.update(True, 0.5, angle=0.0, wanted_angle=15.0, hands_on_level=1)
lead_grown = ho.lead
assert ho.state == ho.SOFT and lead_grown > 0.5
# Resisting > 2.0 Nm above grip in SOFT yields lead smoothly without dropping
ho.update(True, -3.0, angle=0.0, wanted_angle=15.0, hands_on_level=1)
assert ho.state == ho.SOFT and ho.lead < lead_grown
# Hard firm push (h=2, >= 2.5 Nm above grip for 15 frames) in SOFT returns to WAITING
for _ in range(ho.PUSH_FRAMES - 1):
  allowed, _ = ho.update(True, -3.2, angle=0.0, wanted_angle=15.0, hands_on_level=2)
  assert allowed
assert ho.update(True, -3.2, angle=0.0, wanted_angle=15.0, hands_on_level=2) == (False, 0.0) and ho.state == ho.WAITING

# 7) Hard override (h=3), NaN torque fail-safe, and LineFollow hands-on soft start
ho.reset()
ho.update(True, 2.0, angle=20.0, wanted_angle=20.0, hands_on_level=2)  # OFF -> WAITING
for _ in range(98):
  assert ho.update(True, 2.0, angle=20.0, wanted_angle=20.0, hands_on_level=2) == (False, 0.0)
assert ho.update(True, 2.0, angle=20.0, wanted_angle=20.0, hands_on_level=2) == (True, 1.0)
assert ho.state == ho.SOFT and abs(ho._grip - 2.0) < 1e-6
assert ho.update(True, 0.0, angle=20.0, wanted_angle=20.0, hands_on_level=3, hard_override=True) == (False, 0.0) and ho.state == ho.WAITING
assert ho.update(True, math.nan) == (False, 0.0) and ho.state == ho.WAITING
assert ho.update(False, 0.0) == (False, 0.0) and ho.state == ho.OFF

# 8) VTB _blend_target with _steer_handover active + CURVE_ASSIST disabled below 8 m/s
vtb_cc = NS(_vtb=True, _steer_handover=ho)
vtb_cs = NS(hands_on_level=0, physical_steer_torque=-2.65, out=NS(steeringAngleDeg=80.0))
assert controller._blend_target(vtb_cc, vtb_cs, 150.0) == 150.0
vtb_cs.hands_on_level, vtb_cs.physical_steer_torque = 1, -2.5
assert abs(controller._blend_target(vtb_cc, vtb_cs, 150.0) - (80.0 + 70.0 * 0.55)) < 1e-6
vtb_cs.hands_on_level, vtb_cs.physical_steer_torque = 2, -1.8
assert abs(controller._blend_target(vtb_cc, vtb_cs, 150.0) - 80.0) < 1e-6
assert controller._lane_positioned_target_angle(vtb_cc, 120.0, 100.0, 6.0) == 120.0
print('Model S P6g9YHK6/dev _SteerHandover (WheelSwing, LineFollow, SOFT, RETURN_LEAD) + VTB inertia-immune co-op steering passed')

# 9) EASING wrong-side pullback clamp (_ease_apply_angle): never pull back into a bend or exceed VM bounds
assert controller._ease_apply_angle(115.0, 107.0, 102.0, 109.0, 0.05) == 109.0  # 00000646--8 unwind pullback
assert controller._ease_apply_angle(72.5, 80.5, 86.1, 79.1, 0.05) == 79.1      # 00000646--8 turn-in fight
assert controller._ease_apply_angle(120.0, 112.0, 102.0, 109.0, 0.05) == 112.0 # bounded by vm_apply
assert controller._ease_apply_angle(65.0, 73.0, 86.1, 79.1, 0.05) == 73.0      # bounded by vm_apply
assert math.isclose(controller._ease_apply_angle(109.0, 107.0, 102.0, 109.0, 0.05), 108.9, abs_tol=1e-9)
assert controller._ease_apply_angle(115.0, 107.0, 102.0, 109.0, 1.0) == 107.0
for last in (-120.0, -50.0, 0.0, 50.0, 120.0):
  for vm in (last - 8.0, last - 2.0, last, last + 2.0, last + 8.0):
    for meas in (last - 10.0, last - 4.0, last, last + 4.0, last + 10.0):
      for des in (meas - 15.0, meas, meas + 15.0):
        for share in (0.05, 0.25, 0.75, 1.0):
          out = controller._ease_apply_angle(last, vm, des, meas, share)
          assert min(last, vm) - 1e-9 <= out <= max(last, vm) + 1e-9, (last, vm, des, meas, share, out)
print('EASING wrong-side pullback clamp and VM/Panda bound preservation passed')



