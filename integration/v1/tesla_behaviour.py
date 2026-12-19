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
  owns = controller._v229_compute_owner(ctx, NS(out=NS(stockLkas=stock)))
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
