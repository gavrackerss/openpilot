"""1.0 runtime contract exercised with no hardware, model files or network."""
from types import SimpleNamespace as NS
import numpy as np

from openpilot.sunnypilot.modeld_v2 import modeld as sunny
from openpilot.selfdrive.modeld.modeld import ModelState, dtypes
from openpilot.jetlink_authority import _prepare_small_reset, _reset_small
from jetlink.openpilot.model_state import JetlinkModelState

assert callable(sunny.main)


def tensor():
  data = bytearray([11] * 4)
  buf = NS(nbytes=4, is_initialized=lambda: True, as_memoryview=lambda **kw: memoryview(data))
  return NS(shape=(4,), dtype=np.uint8, data=data, uop=NS(base=NS(buffer=buf)))


pairs = {f'q{i}': f'next_q{i}' for i in range(3)}
resident = NS(state_pairs=pairs, input_queues={k: tensor() for k in pairs}, outputs={k: tensor() for k in pairs.values()},
              npy={'desire': np.ones(8)}, prev_desire=np.ones(8))
assert len(_prepare_small_reset(resident)) == 6
for k, nxt in pairs.items():
  resident.input_queues[k], resident.outputs[nxt] = resident.outputs[nxt], resident.input_queues[k]
_reset_small(resident)
assert not resident.prev_desire.any() and not resident.npy['desire'].any()
assert all(not any(t.data) for t in [*resident.input_queues.values(), *resident.outputs.values()])

events = []
warp = NS(shape=(2, 6, 128, 256), dtype=dtypes.uint8, device='QCOM')
model = ModelState.__new__(ModelState)
model.chestnut = False
model.model_device = 'QCOM'
model.input_shapes = {'new_img': (warp.shape, np.dtype('uint8'))}
model.npy = {k: np.zeros(2) for k in ('desire', 'action_t', 'traffic_convention')}
model.prev_desire = np.zeros(2)
model.copy_inputs = lambda: events.append('copy')
model.input_queues = {}
model.outputs = {}
model.state_pairs = {}
model.run_model = lambda **kw: events.append(kw['new_img'])
model.copy_outputs = lambda: NS(numpy=lambda: np.ones((1, 2)))
model.output_slices = {}
model.parser = NS(parse_outputs=lambda x: x)
inputs = {'desire_pulse': np.ones(2), 'action_t': np.ones(2), 'traffic_convention': np.zeros(2)}
model.run_from_warped(warp, inputs, lambda: events.append('enqueue'))
assert events == ['copy', warp, 'enqueue']
remote = NS(warp=NS(start_buffers=lambda b, t: events.append((b, t))))
JetlinkModelState._start_warp(remote, 1, 2)
assert events[-1] == (1, 2)
print('SunnyPilot import, packed Jetlink dispatch, warp reuse and rotating state reset passed')
