"""Rehearse materialising the pinned 0.11.2 rollback tree without moving a ref."""

from pathlib import Path
import subprocess
import sys
import tempfile


if len(sys.argv) != 2:
  raise SystemExit("usage: rollback_rehearsal.py ROLLBACK_COMMIT")

rollback = sys.argv[1]
assert subprocess.check_output(["git", "rev-parse", f"{rollback}^{{commit}}"], text=True).strip() == rollback

expected_gitlinks = {
  "msgq_repo": "0e266c1dbcf7328beee3e57b4a8688555387c877",
  "opendbc_repo": "34ddccfefd80ad57d635a98080d3e3652766a1b1",
  "panda": "d2900687ae9d984acd1ec2ef023677907536fe45",
  "rednose_repo": "28d4a7f69e80e1c3e0d24ca0733d7daeaeade3d0",
  "teleoprtc_repo": "31db236a9ef820d7051ccd53488153cfbc84d3b9",
  "tinygrad_repo": "8611fe22a7fcc7d1928bbde19ded66277cb12f3e",
}
device_baseline = rollback == "4affe3404e54756b73273c7a58545224c98ef0fe"
if device_baseline:
  expected_gitlinks["opendbc_repo"] = "fb31af2176e7d71f75b4a3db128c72667d6792c4"
elif rollback != "122dc2ce03c5d0591d742be07c4ba0c76ec77980":
  raise ValueError("No rollback manifest for this revision")

tree = subprocess.check_output(["git", "ls-tree", "-rz", "-r", rollback])
blobs = []
gitlinks = {}
for entry in tree.rstrip(b"\0").split(b"\0"):
  metadata, raw_path = entry.split(b"\t", 1)
  mode, kind, sha = metadata.decode().split()
  path = raw_path.decode()
  if mode == "160000":
    gitlinks[path] = sha
  else:
    assert kind == "blob"
    blobs.append(path)
assert gitlinks == expected_gitlinks

status_before = subprocess.check_output(["git", "status", "--porcelain=v1", "--untracked-files=no"])
with tempfile.TemporaryDirectory() as tmp:
  root = Path(tmp)
  archive = root / "xnor-v0112-rollback.tar"
  restored = root / "restored"
  restored.mkdir()
  subprocess.run(["git", "archive", "--format=tar", f"--output={archive}", rollback], check=True)
  subprocess.run(["tar", "-xf", archive, "-C", restored], check=True)
  if device_baseline:
    # The older CI fixture has a different lateral safety implementation.
    # Restore the two control dependencies to the temporary tree as well.
    for repo, paths in {"opendbc_repo": ["opendbc/safety/lateral.h", "opendbc/car/tesla/values.py"],
                        "panda": ["board/drivers/bxcan.h", "board/drivers/fdcan.h"]}.items():
      pin = expected_gitlinks[repo]
      subprocess.run(["git", "-C", repo, "archive", "--format=tar", f"--output={archive}", pin], check=True)
      subprocess.run(["tar", "-xf", archive, "-C", restored/repo], check=True)
      for path in paths:
        assert (restored/repo/path).read_bytes() == subprocess.check_output(["git", "-C", repo, "show", f"{pin}:{path}"])
    print("Restored device opendbc and Panda sources, verified lateral, Tesla values and both CAN drivers")
  missing = [path for path in blobs if not (restored / path).exists() and not (restored / path).is_symlink()]
  assert not missing, f"rollback archive omitted tracked paths: {missing[:10]}"
  assert 'COMMA_VERSION "0.11.2"' in (restored / "openpilot/common/version.h").read_text()
  assert 'AGNOS_VERSION="19.6"' in (restored / "launch_env.sh").read_text()
  assert (restored / "launch_openpilot.sh").stat().st_mode & 0o111

status_after = subprocess.check_output(["git", "status", "--porcelain=v1", "--untracked-files=no"])
assert status_after == status_before, "rollback rehearsal changed the candidate worktree"
print(f"Rollback archive restored {len(blobs)} tracked blobs and six exact gitlinks at {rollback}")
