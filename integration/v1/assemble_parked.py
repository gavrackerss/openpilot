"""Install a separate source tree for bench use. Never start manager or write a Panda."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LEGACY = '34ddccfefd80ad57d635a98080d3e3652766a1b1'
PINS = {'opendbc_repo': '6f035f1c761ce31e6c2730835de4e755d8e6527f',
        'panda': 'a797998a582bf61aecfd551851039944c87f0973'}

def git(repo, *args):
  return subprocess.check_output(['git', '-C', repo, *args], text=True).strip()

def export(repo, ref, dest, *paths, env=None):
  # Stream only committed files, never local parameters, build products or Git credentials.
  with subprocess.Popen(['git', '-C', repo, 'archive', ref, *paths], stdout=subprocess.PIPE, env=env) as proc:
    subprocess.run(['tar', '-xf', '-', '-C', dest], stdin=proc.stdout, check=True)
    if proc.wait():
      raise RuntimeError(f'could not export {ref}')

def build(out, exclude_big_model=False):
  if not __debug__ or out.exists() or out.is_symlink() or ROOT in out.parents or Path('/data/openpilot') in (out, *out.parents):
    raise ValueError('Use an absent, separate directory outside the checkout with assertions on')
  ref = git(ROOT, 'rev-parse', 'HEAD')
  pins = {row.split('\t')[1]: row.split()[2] for row in git(ROOT, 'ls-tree', ref).splitlines() if row.startswith('160000 ')}
  if not PINS.items() <= pins.items():
    raise ValueError('Unsupported control dependencies')
  with tempfile.TemporaryDirectory(dir=out.parent) as work:
    tree = Path(work)/'candidate'
    tree.mkdir()
    export_env = None
    if exclude_big_model:
      export_env = dict(os.environ, GIT_CONFIG_COUNT='1', GIT_CONFIG_KEY_0='lfs.fetchexclude',
                        GIT_CONFIG_VALUE_0='openpilot/selfdrive/modeld/models/big_driving_tinygrad.pkl')
    export(ROOT, ref, tree, env=export_env)
    for module, sha in pins.items():
      sub = ROOT/module
      if git(sub, 'rev-parse', 'HEAD') != sha:
        raise ValueError(f'wrong pin for {module}')
      (tree/module).mkdir(exist_ok=True)
      export(sub, sha, tree/module)
    dbc = tree/'opendbc_repo'
    export(ROOT/'opendbc_repo', LEGACY, dbc, 'opendbc/car/tesla/legacy_modules')
    tesla = dbc/'opendbc/car/tesla'
    for name in ('carcontroller','carstate'):
      shutil.copyfile(tesla/f'{name}.py', tesla/f'{name}_native_v10.py')
    def run(*args, **kw):
      subprocess.run(args, cwd=tree, check=True, **kw)
    d = tree/'integration/v1'
    for patch in ('tesla-host.patch','hybrid-firmware.patch'):
      run('git','apply','--check',d/patch)
      run('git','apply',d/patch)
    for name in ('msgq','opendbc','rednose','teleoprtc','tinygrad'):
      (tree/name).symlink_to(f'{name}_repo/{name}')
    for name in ('launch_openpilot.sh','launch_chffrplus.sh'):
      (tree/name).write_text('#!/bin/sh\necho "Bench source only. Vehicle launch disabled." >&2\nexit 78\n')
    py = [sys.executable, '-I', '-B']
    for test in ('boot_checks','host_checks','packet_checks','ownership_pairs'):
      run(*py, d/(test+'.py'))
    tmp = Path(work)
    old = tmp/'old.h'
    old.write_bytes(subprocess.check_output(['git','-C',ROOT/'opendbc_repo','show',LEGACY+':opendbc/safety/modes/tesla_legacy.h']))
    with (tmp/'reference.inc').open('wb') as file:
      run(*py,d/'v229_reference.py',old,stdout=file)
    for name in ('safety_replay','v229_replay','steering_recorded_replay'):
      run('cc','-I'+str(tmp),'-Iopendbc_repo','-std=gnu11','-O1','-Wall','-Wextra','-Werror',
          '-Wno-pointer-to-int-cast','-fsanitize=undefined','-fno-sanitize-recover=undefined',d/(name+'.c'),'-lm','-o',tmp/name)
    run(tmp/'safety_replay')
    run(sys.executable,'-B',d/'v229_compare.py',tmp/'v229_replay')
    # Build in an isolated copy. Neither the binaries nor SCons byproducts
    # belong in a source installation where pandad might discover them.
    check = tmp/'arm-build'
    shutil.copytree(tree/'panda', check/'panda', symlinks=True)
    shutil.copytree(dbc/'opendbc', check/'opendbc', symlinks=True)
    env = dict(os.environ, PYTHONPATH=str(check), PYTHONDONTWRITEBYTECODE='1')
    for key in ('CERT', 'RELEASE', 'SCONSFLAGS'):
      env.pop(key, None)
    images = [f'board/obj/panda_{arch}.bin.signed' for arch in ('f4', 'h7')]
    subprocess.run(['scons', '-j2', *images], cwd=check/'panda', env=env, check=True)
    built = {name: (check/'panda'/name).stat().st_size for name in images}
    if not all(built.values()):
      raise ValueError('empty firmware build')
    paths = [p for p in tree.rglob('*') if not p.is_symlink() and p.is_file()]
    hashes = {}
    pointers = []
    for p in paths:
      data = p.read_bytes()
      key = str(p.relative_to(tree))
      if data.startswith(b'version https://git-lfs.github.com/spec/v1'):
        pointers.append(key)
      hashes[key] = hashlib.sha256(data).hexdigest()
    (tree/'BENCH.json').write_text(json.dumps(dict(commit=ref, dependencies=pins, legacy=LEGACY,
      debug_build_bytes=built, vehicle_launch=False, firmware_flash=False, lfs_pointers=sorted(pointers), sha256=hashes), sort_keys=True, indent=2))
    if out.exists() or out.is_symlink():
      raise FileExistsError(out)
    tree.rename(out)
    print('Installed bench sources', ref, 'at', out, 'LFS pointers', len(pointers))

if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('destination', type=Path)
  parser.add_argument('--exclude-big-model', action='store_true',
                      help='Leave openpilot/selfdrive/modeld/models/big_driving_tinygrad.pkl as an LFS pointer (matches C3X without Chestnut)')
  args = parser.parse_args()
  build(args.destination.absolute().resolve(), exclude_big_model=args.exclude_big_model)
