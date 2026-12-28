"""Isolate the actual packet gate from the patched tree and inject routing faults."""
from pathlib import Path
import subprocess
import tempfile

source = Path("opendbc_repo/opendbc/safety/safety.h").read_text()
gate = source[source.index("static int legacy_packet_destination"):source.index("// Preserve normal order")]
test = """
#include <assert.h>
#include <stdbool.h>
#define SAFETY_TESLA_LEGACY 42
struct { int current_safety_mode; } safety_setup;
typedef struct { unsigned addr; } CANPacket_t;
int safety_a, safety_b, *current_copy = &safety_a;
bool fault = false;
bool safety_redundancy_check(bool same) { fault |= !same; return same; }
int fwd_hook_copy(int bus, unsigned addr) { return *current_copy; }
int safety_fwd_hook(int bus, unsigned addr) { return 7; }
""" + gate + """
int main(void) {
  CANPacket_t packet = {0x659};
  assert(safety_fwd_hook_packet(0, &packet) == 7);
  safety_setup.current_safety_mode = SAFETY_TESLA_LEGACY;
  safety_a = safety_b = 2;
  assert(safety_fwd_hook_packet(0, &packet) == -1);
  packet.addr = 0x2b9;
  assert(safety_fwd_hook_packet(0, &packet) == 2);
  safety_a = safety_b = -1;
  assert(safety_fwd_hook_packet(0, &packet) == -1 && !fault);
  safety_a = 2;
  assert(safety_fwd_hook_packet(0, &packet) == -1 && fault);
  assert(current_copy == &safety_a);
}
"""
with tempfile.TemporaryDirectory() as tmp:
  exe = Path(tmp) / "packet"
  subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", "-x", "c", "-", "-o", exe], input=test, text=True, check=True)
  subprocess.run([exe], check=True)
print("Carrier isolation and simulated routing disagreement passed")

# Execute the actual host encoder without importing opendbc's device stack.
import ast
import itertools
tree = ast.parse(Path("opendbc_repo/opendbc/car/tesla/teslacan.py").read_text())
encoder = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "create_fake_das_msg")
namespace = {}
exec(compile(ast.Module(body=[encoder], type_ignores=[]), "teslacan.py", "exec"), namespace)
assert "hybrid_observe(msg, safety_ts);\n    return false;" in source
# Exercise the complete pinned safety implementation instead of extracting
# an incomplete observer: newly added helpers must be compiled and executed.
replay = """
#include <assert.h>
#include "opendbc/safety/tests/libsafety/safety.c"
int main(void) {
  assert(set_safety_hooks(SAFETY_TESLA_LEGACY, 16U | 64U | 1U) == 0);
  SAFETY_SET(controls_allowed, true);
  CANPacket_t p = {.data_len_code=8};
  uint32_t t = UINT32_MAX - 90000U;
"""
for hybrid, disabled, cancel, owner, stopgo in itertools.product((False, True), repeat=5):
  addr, data, bus = namespace['create_fake_das_msg'](False, disabled, 0, hybrid_native_ap=hybrid, stalk_cancel=cancel,
                                                     v221_hil_owner_request=owner, v229_stopgo_owner=stopgo)
  assert (addr, len(data), bus) == (0x659, 8, 0)
  active = hybrid and not disabled and not cancel
  replay += f"p.data[4]={data[4]}; p.data[5]={data[5]}; hybrid_observe(&p,t);\n"
  for elapsed in (0, 150000, 150001, 250000, 250001):
    replay += f"hybrid_expire(t+{elapsed}U);\n"
    replay += f"assert(safety.hybrid_v221_requested == {int(active and owner and elapsed <= 150000)});\n"
    replay += f"assert(safety.hybrid_v229_requested == {int(active and stopgo and elapsed <= 250000)});\n"
for hybrid, disabled, cancel, zero, highway, always, test in itertools.product((False, True), repeat=7):
  _, data, _ = namespace['create_fake_das_msg'](False, disabled, 0, hybrid_native_ap=hybrid, stalk_cancel=cancel,
    acc_from_zero_enable=zero, offhighway_alc_enable=highway, autopilot_always_on_enable=always, autosteer_247_test=test)
  expected = 0 if cancel or (hybrid and disabled) else 16*zero + 8*highway + 32*(hybrid and always) + (disabled and test)
  replay += f"""
  p.data[4]={data[4]}; p.data[5]={data[5]}; hybrid_observe(&p,t);
  hybrid_expire(t+150000U); assert(safety.hybrid_capabilities == {expected});
  hybrid_expire(t+150001U); assert(safety.hybrid_capabilities == 0);
"""
for field in ('bus', 'extended', 'fd', 'returned', 'rejected', 'data_len_code'):
  replay += f"""
  p.data[4]=64; p.data[5]=72; hybrid_observe(&p,t);
  assert(safety.hybrid_v221_requested && safety.hybrid_v229_requested);
  p.{field}=1; hybrid_observe(&p,t);
  assert(!safety.hybrid_v221_requested && !safety.hybrid_v229_requested);
  p.{field}={8 if field == 'data_len_code' else 0};
"""
with tempfile.TemporaryDirectory() as tmp:
  exe = Path(tmp) / "observer"
  subprocess.run(["cc", "-Iopendbc_repo", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                  "-Wno-pointer-to-int-cast", "-fsanitize=undefined", "-fno-sanitize-recover=undefined",
                  "-x", "c", "-", "-lm", "-o", exe], input=replay + "}\n", text=True, check=True)
  subprocess.run([exe], check=True)
print("128 capability cases, 32 host carrier combinations, expiry across timer wrap and six malformed headers passed")

# Use the candidate controller and real encoder together, including the odd
# cycle between template updates. No transport or vehicle objects involved.
from types import SimpleNamespace as NS
controller = ast.parse(Path('opendbc_repo/opendbc/car/tesla/carcontroller.py').read_text())
methods = [n for n in ast.walk(controller) if isinstance(n, ast.FunctionDef)
           and n.name in ('_v229_compute_owner', '_emit_internal_0x659')]
assert len(methods) == 2
env = dict(BTN_MAIN=1, BTN_CANCEL=2, CANBUS=NS(party=0, powertrain=4), LEGACY_CARS={'HW2'},
           create_fake_das=namespace['create_fake_das_msg'], os=NS(path=NS(exists=lambda _: False)))
exec(compile(ast.Module(methods, []), 'carcontroller.py', 'exec'), env)
healthy = dict(canValid=True, canTimeout=False, gasPressed=False, brakePressed=False,
               regenBraking=False, stockAeb=False, stockLkas=False)
for key in healthy:
  for missing in (False, True):
    for frame in (1, 2):
      ctx = NS(CP=NS(carFingerprint='HW2'), _v229_stopgo_selected=True, _cached_hybrid_native_ap=True,
               _cached_autopilot_disabled=False, _cached_pedal_enabled=False, _op659_prev_btn=0,
               _v213_offhighway_alc_enable=False, _v216_acc_from_zero_enable=False,
               _v217_autopilot_always_on_enable=False, _v229_owner_last_sent=None)
      bad = healthy.copy()
      if missing:
        del bad[key]
      else:
        bad[key] = not bad[key]
      for tick, signals, expected in [(0, healthy, True), (frame, bad, False), (frame+1, healthy, True)]:
        ctx.frame = tick
        cs = NS(out=NS(**signals))
        request = env['_v229_compute_owner'](ctx, cs)
        assert request is expected
        sends = []
        env['_emit_internal_0x659'](ctx, cs, sends, v229_stopgo_owner=request)
        assert [(addr, bus, bool(body[5] & 8)) for addr, body, bus in sends] == [(0x659, 0, expected), (0x659, 4, expected)]
print('28 shared host veto and recovery cases passed on both internal buses')
