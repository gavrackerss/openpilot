"""Isolate the actual packet gate from the patched tree and inject routing faults."""
from pathlib import Path
import subprocess
import tempfile

source = Path("opendbc_repo/opendbc/safety/safety.h").read_text()
gate = source[source.index("static int legacy_packet_destination"):source.index("// 1Hz safety function called by main")]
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
