"""Check retained schema ABI and executable packaging before device testing."""

from pathlib import Path
import re
import runpy
import subprocess
import sys

services = runpy.run_path("openpilot/cereal/services.py")
QueueSize = services["QueueSize"]
SERVICE_LIST = services["SERVICE_LIST"]


if len(sys.argv) != 2:
  raise SystemExit("usage: package_checks.py OLD_XNOR_COMMIT")

old_ref = sys.argv[1]
schema_path = Path("openpilot/cereal/custom.capnp")
old_schema = subprocess.check_output(
  ["git", "show", f"{old_ref}:{schema_path.as_posix()}"], text=True,
)
assert schema_path.read_text() == old_schema, "custom.capnp no longer matches the qualified 0.11.2 ABI"

log_schema = Path("openpilot/cereal/log.capnp").read_text()
union_fields = {
  "modelManagerSP": (108, "ModelManagerSP"),
  "mapdExtendedOut": (143, "MapdExtendedOut"),
  "mapdIn": (144, "MapdIn"),
  "mapdOut": (145, "MapdOut"),
}
for name, (ordinal, schema_type) in union_fields.items():
  pattern = rf"^\s*{name}\s+@{ordinal}\s+:Custom\.{schema_type};\s*$"
  assert len(re.findall(pattern, log_schema, flags=re.MULTILINE)) == 1, f"bad union ABI for {name}"

service_contracts = {
  "modelManagerSP": (False, 1.0, 1, QueueSize.BIG),
  "mapdOut": (True, 20.0, 20, QueueSize.MEDIUM),
  "mapdExtendedOut": (False, 1.0, None, QueueSize.SMALL),
  "mapdIn": (False, 0.0, None, QueueSize.SMALL),
  "mapdCli": (False, 0.0, None, QueueSize.SMALL),
}
for name, expected in service_contracts.items():
  service = SERVICE_LIST[name]
  actual = (service.should_log, service.frequency, service.decimation, service.queue_size)
  assert actual == expected, f"bad service contract for {name}: {actual!r}"

executables = (
  "launch_chffrplus.sh",
  "launch_openpilot.sh",
  "openpilot/sunnypilot/modeld_v2/modeld",
)
for path in executables:
  entry = subprocess.check_output(["git", "ls-files", "--stage", "--", path], text=True).split()
  assert entry and entry[0] == "100755", f"{path} lost its executable bit"

shell_scripts = (*executables, "jetlink/comma/jetlink-root.sh")
subprocess.run(["bash", "-n", *shell_scripts], check=True)

print("Qualified custom schema, five service contracts, executable modes and shell syntax passed")
