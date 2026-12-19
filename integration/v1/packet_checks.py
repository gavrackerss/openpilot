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
observer = source[source.index("static void hybrid_observe"):source.index("static bool rx_hook_copy")]
assert "hybrid_observe(msg, safety_ts);\n    return false;" in source
replay = """
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
typedef struct { unsigned bus, data_len_code, extended, fd, returned, rejected; uint8_t data[8]; } CANPacket_t;
struct { uint8_t hybrid_capabilities; uint32_t hybrid_seen_us, hybrid_steer_us, hybrid_long_us; bool hybrid_long_sample; bool hybrid_hold_candidate, hybrid_observed, hybrid_steer_sample, hybrid_v221_requested, hybrid_v229_requested; } safety;
""" + observer + """
int main(void) {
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
  subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", "-x", "c", "-", "-o", exe], input=replay + "}\n", text=True, check=True)
  subprocess.run([exe], check=True)
print("128 capability cases, 32 host carrier combinations, expiry across timer wrap and six malformed headers passed")
