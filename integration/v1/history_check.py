"""Compare pinned rollback content with this candidate. No branch, ref or worktree writes."""
from pathlib import Path
import subprocess
import sys
import tempfile

base='122dc2ce03c5d0591d742be07c4ba0c76ec77980'
def git(*args):
  return subprocess.check_output(['git',*args])

assert git('rev-parse','FETCH_HEAD').decode().strip()==base
old=git('show',base+':openpilot/selfdrive/controls/lib/longitudinal_planner.py')
assert old==Path(sys.argv[1]).read_bytes()
with tempfile.TemporaryDirectory() as tmp:
  # Restore representative files to a temporary tree and compare their original blob IDs.
  for filename in ('openpilot/common/version.h','launch_env.sh','openpilot/selfdrive/controls/lib/longitudinal_planner.py',
                   'openpilot/selfdrive/modeld/modeld.py','openpilot/common/params_keys.h'):
    ref=base+':'+filename
    dest=Path(tmp)/filename
    dest.parent.mkdir(parents=True,exist_ok=True)
    dest.write_bytes(git('show',ref))
    assert git('hash-object',str(dest))==git('rev-parse',ref)
  print('Five rollback blobs restored and matched at',base)
for ref in (base,'HEAD'):
  print(ref,'submodules',git('ls-tree',ref,'opendbc_repo','panda','tinygrad_repo','msgq_repo').decode().strip())
  for key in ('XnorTeslaVirtualTorqueBlending','TinklaRadarOffset','TinklaTeslaRadarIgnoreSGUError','TinklaUseTeslaRadarUpsideDown','VisionSpeedLimitDetection'):
    matches=subprocess.run(['git','grep','-l','-F',key,ref,'--','openpilot','*.cc','*.h'],capture_output=True)
    assert matches.returncode in (0,1)
    paths=[line.split(':',1)[1] for line in matches.stdout.decode().splitlines()]
    print(ref[:9],key,paths)
removed=git('diff','--find-renames=50%','--name-only','--diff-filter=D',base,'HEAD','--','tests','jetlink','openpilot','tools').decode().splitlines()
custom=[path for path in removed if any(k in path.lower() for k in ('tesla','xnor','jetlink','sunnypilot','v275','v220','v230','ls2','ctm'))]
print('Historical paths absent by original name, review required',len(custom))
for path in custom:
  print('Review path',path)

# This is a triage list. An association does not imply equivalent coverage.
inventory={}
for line in Path(__file__).with_name('legacy_paths.txt').read_text().splitlines():
  checks,path=line.split()
  assert path not in inventory and all(1<=int(check)<=50 for check in checks.split(','))
  inventory[path]=checks
# Git reports these as renames once their 1.0 versions exist. Retain
# the original check IDs and verify both sides explicitly.
for role in ('camera','reference'):
  old_path=f'tools/xnor_v0112_opm10v3_{role}.py'
  new_path=f'tools/xnor_v10_opm10v3_{role}.py'
  git('cat-file','-e',base+':'+old_path)
  git('cat-file','-e','HEAD:'+new_path)
  if old_path not in custom:
    custom.append(old_path)
assert set(custom)==set(inventory),sorted(set(custom)^set(inventory))
print('All',len(custom),'flagged historical test/tool paths linked to acceptance checks')
