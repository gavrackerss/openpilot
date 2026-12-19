"""Run isolated 1.0 model loader and camera switching branches with fake devices."""
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
from itertools import product
import threading
import ast


source = Path("openpilot/selfdrive/modeld/modeld.py").read_text()
selection = next(x for x in ast.walk(ast.parse(source)) if isinstance(x, ast.Assign)
                 and isinstance(x.targets[0],ast.Name) and x.targets[0].id == "CHESTNUT")
predicate = compile(ast.Expression(selection.value), "modeld.py", "eval")
loader = compile("def load():\n"+source[source.index('  model = None\n  if CHESTNUT:'):source.index('  cloudlog.warning(f"models loaded')]+'  return model, small_model\nmodel, small_model = load()', "modeld.py", "exec")
for compiled, present, cable, host in product((False,True),repeat=4):
  detected = eval(predicate, dict(chestnut_compiled=lambda: compiled, chestnut_present=lambda: present,
                                  cable_connected=lambda: cable, usb_host_connected=lambda: host))
  assert detected == (compiled and (present or (cable and not host)))
for chestnut, failed, retried in product((False,True), repeat=3):
  params = Mock()
  params.get_bool.return_value = retried
  loaded = []
  def construct(w,h,big):
    loaded.append(big)
    if big and failed:
      raise RuntimeError("synthetic load failure")
    return NS(chestnut=big, warmup=lambda: None)
  env = dict(CHESTNUT=chestnut, cloudlog=Mock(), params=params, BIG_MODEL_TIMEOUT=5, threading=threading,
             wait_for_chestnut=lambda: None, cam_w=100, cam_h=80, ModelState=construct)
  exec(loader, env)
  assert loaded == ([True,False] if chestnut else [False])
  assert env['model'].chestnut == (chestnut and not failed)
  assert env['small_model'].chestnut is False
  writes = dict(c.args for c in params.put_bool.call_args_list)
  assert bool(writes.get("OnroadCycleRequested")) == (chestnut and failed and not retried)
  assert writes["ChestnutLoading"] is False
print("16 USB detection combinations and 8 native loader and retry cases passed")

path = Path('openpilot/selfdrive/ui/mici/onroad/augmented_road_view.py')
node = next(n for n in ast.walk(ast.parse(path.read_text())) if isinstance(n,ast.FunctionDef) and n.name=='_switch_stream_if_needed')
env = dict(WIDE_CAM=1,NARROW_ROAD_CAM=0,WIDE_CAM_MAX_SPEED=5.,ROAD_CAM_MIN_SPEED=10.)
exec(compile(ast.Module(body=[node],type_ignores=[]), str(path), 'exec'),env)
switches = []
cam = NS(stream_type=0,available_streams={0,1})
def switch(which):
  switches.append(which)
  cam.stream_type = which
cam.switch_stream = switch
for _ in range(100):
  for speed in (4,4,5,8,10,11,11,6):
    env['_switch_stream_if_needed'](cam,{'carParams':NS(openpilotLongitudinalControl=True),'carState':NS(vEgo=speed)})
assert switches == [1,0]*100
print("Mici camera hysteresis passed 100 switch cycles without redundant switch calls")
