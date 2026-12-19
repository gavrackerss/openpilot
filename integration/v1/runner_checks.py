"""1.0 runtime contract exercised with no hardware, model files or network."""
from types import SimpleNamespace as NS
import numpy as np

from openpilot.sunnypilot.modeld_v2 import modeld as sunny
from openpilot.selfdrive.modeld.modeld import ModelState, dtypes
from openpilot.jetlink_authority import _Small, _prepare_small_reset, _reset_small
from jetlink.openpilot.model_state import JetlinkModelState

assert callable(sunny.main)


from tinygrad import Tensor


def tensor():
  return Tensor(np.full(16, 11, dtype=np.uint8), device="CPU").realize()


pairs = {f'q{i}': f'next_q{i}' for i in range(3)}
resident = NS(state_pairs=pairs, input_queues={k: tensor() for k in pairs}, outputs={k: tensor() for k in pairs.values()},
              npy={'desire': np.ones(8)}, prev_desire=np.ones(8))
assert all((t.numpy() == 11).all() for t in [*resident.input_queues.values(), *resident.outputs.values()])
assert len(_prepare_small_reset(resident)) == 6
for k, nxt in pairs.items():
  resident.input_queues[k], resident.outputs[nxt] = resident.outputs[nxt], resident.input_queues[k]
_reset_small(resident)
assert not resident.prev_desire.any() and not resident.npy['desire'].any()
assert all(not t.numpy().any() for t in [*resident.input_queues.values(), *resident.outputs.values()])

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
model.packed_input = True
_Small(model).run_from_warped(warp, inputs, lambda: events.append('enqueue'))
assert events == ['copy', warp, 'enqueue']
remote = NS(warp=NS(start_buffers=lambda b, t: events.append((b, t))))
JetlinkModelState._start_warp(remote, 1, 2)
assert events[-1] == (1, 2)
print('SunnyPilot import, packed Jetlink dispatch, warp reuse and rotating state reset passed')

from pathlib import Path
import tempfile
import hashlib
from openpilot.common.file_chunker import get_chunk_name, get_manifest_path, open_file_chunked
from openpilot.sunnypilot.models.helpers import _compute_hash
from openpilot.jetlink_v2_native_authority import _clarity_v2_model_face
from jetlink.openpilot.stock import Stock

for face in (Stock().model_face(), _clarity_v2_model_face()):
  assert face.desire_len == 8

with tempfile.TemporaryDirectory() as tmp:
  path = str(Path(tmp) / "model.pkl")
  Path(get_manifest_path(path)).write_text("2")
  for i, block in enumerate((b"first", b"second")):
    Path(get_chunk_name(path, i, 2)).write_bytes(block)
  with open_file_chunked(path) as f:
    assert f.read() == b"firstsecond"
  assert _compute_hash(path) == hashlib.sha256(b"firstsecond").hexdigest()
  Path(get_chunk_name(path, 1, 2)).unlink()
  assert _compute_hash(path) is None
print("LS2 and CTM model interfaces and chunked model integrity passed")

# Exercise real queue allocation and action extraction without a downloaded PKL.
from openpilot.sunnypilot.modeld_v2.runtime_helpers import make_split_input_queues, make_supercombo_input_queues
from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants

vision = {"img": (1, 12, 8, 16), "big_img": (1, 12, 8, 16)}
policy = {"features_buffer": (1, 25, 16), "desire": (1, 25, 8), "traffic_convention": (1, 2)}
for queues, arrays in (make_split_input_queues(vision, policy, 4, "CPU"),
                       make_supercombo_input_queues(vision | policy, 4, "CPU")):
  assert queues["img_q"].shape == queues["big_img_q"].shape == (5, 6, 8, 16)
  assert queues["feat_q"].shape == (97, 1, 16) and queues["desire_q"].shape == (100, 1, 8)
  arrays["desire"][1] = 1
  assert queues["desire"].numpy()[1] == 1

state = sunny.SunnyPilotModelState.__new__(sunny.SunnyPilotModelState)
state.constants = ModelConstants
state.generation, state.mlsim, state.min_lat_speed = 12, True, .3
state.long_smooth, state.lat_smooth = 0., 0.
prev = log.ModelDataV2.Action(desiredCurvature=.015)
plan = np.zeros((1, 33, 15), dtype=np.float32)
stopped = state.action({"plan": plan}, prev, .2, .2, 0.)
assert stopped.shouldStop and abs(stopped.desiredCurvature - .015) < 1e-6
plan[:, :, 3] = 15
moving = state.action({"plan": plan}, prev, .2, .2, 15.)
assert not moving.shouldStop and abs(moving.desiredCurvature) < 1e-6 and abs(moving.desiredAcceleration) < 1e-6
print("SunnyPilot split and combined queues, stationary and moving actions passed")

from openpilot import jetlink_native_authority as ls2
from openpilot import jetlink_v2_native_authority as ctm

for name, expected in [('HOLD_FRAME_S', .046), ('PROVING_MAX_POST_SETTLE_HOLDS', 3),
                       ('PROVING_MAX_CONSECUTIVE_HOLDS', 2), ('LIVE_HOLDS_ALLOWED', 40), ('PIPELINE_MAX_FRAME_LAG', 2)]:
  assert getattr(ls2, 'LS2_' + name) == getattr(ctm, 'V2_' + name) == expected
assert ctm._v2_recovery_reply_healthy(.075, 38000)
assert not ctm._v2_recovery_reply_healthy(.075001, 38000)
assert not ctm._v2_recovery_reply_healthy(.075, 38001)
assert not ctm._v2_recovery_cycle_healthy([], 0)
assert not ctm._v2_recovery_cycle_healthy([True], 2)
assert ctm._v2_recovery_cycle_healthy([True], 1)
for args, decision in [((29,29,12,0,0),'wait'), ((30,30,11,0,0),'wait'),
                       ((30,30,12,8,0),'promote'), ((30,30,12,9,0),'reject'),
                       ((29,19,0,5,5),'reject'), ((50,29,0,8,0),'reject')]:
  assert ctm._v2_recovery_status(*args)[0] == decision
print("LS2 and CTM timing constants and CTM recovery boundary tests passed")
