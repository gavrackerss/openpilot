"""Read-only check for historical Tesla preference consumers in pinned dependencies."""
import subprocess

for repo, old in [('opendbc_repo','34ddccfefd80ad57d635a98080d3e3652766a1b1'),
                  ('panda','d2900687ae9d984acd1ec2ef023677907536fe45')]:
  for ref in (old,'HEAD'):
    result=subprocess.run(['git','-C',repo,'grep','-n','-i','-I','-E',
      r'XnorTeslaVirtualTorqueBlending|virtual[_ ]?torque|torque[_ ]?blend|\bvtb\b|TinklaRadarOffset|TinklaUseTeslaRadarUpsideDown|TinklaTeslaRadarIgnoreSGUError',
      ref,'--','*.py','*.h','*.c','*.cc','*.cpp','*.sh'],text=True,capture_output=True)
    if result.returncode not in (0,1):
      result.check_returncode()
    lines=result.stdout.splitlines()
    print('Dependency key scan',repo,ref,len(lines),'matches')
    for line in lines[:30]:
      print('Dependency hit',line[:220])
