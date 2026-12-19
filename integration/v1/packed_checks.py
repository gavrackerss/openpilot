"""Exercise both packed layouts without deserializing any downloaded code."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
import numpy as np

from openpilot.sunnypilot.modeld_v2.packed_runtime import make_packed_queues
from openpilot.sunnypilot.modeld_v2.modeld import SunnyPilotModelState

for combined in (True,False):
  shapes={'img':(1,12,8,16),'big_img':(1,12,8,16),'features_buffer':(1,25,4),
          'desire_pulse':(1,25,8),'traffic_convention':(1,2),'action_t':(1,2)}
  queues,views=make_packed_queues(shapes,4,'CPU',combined)
  assert queues['img_q'].shape==queues['big_img_q'].shape==(5,6,8,16)
  assert queues['feat_q'].shape==((100 if combined else 97),1,4)
  assert queues['desire_q'].shape==(100,1,8)
  assert ('prev_feat' in views)==combined
  m=object.__new__(SunnyPilotModelState)
  m.input_queues,m.npy,m.packed=queues,views,True
  m.desire_key='desire'
  m.prev_desire=np.zeros(8,dtype=np.float32)
  m.combined_type='supercombo' if combined else 'split'
  m.policy_slices=[{'plan':slice(0,4)}]
  m.policy_keys=['policy']
  m.output_slices={'hidden_state':slice(0,4)}
  m.parser=NS(parse_outputs=lambda x:x,parse_vision_outputs=lambda x:x,parse_policy_outputs=lambda x:x)
  m.full_frames,m.blob_cache={},{}
  m.frame_buf_params={}
  bufs={}
  for k in ('img','big_img'):
    arr=np.zeros(512,dtype=np.uint8)
    bufs[k]=NS(data=arr)
    m.frame_buf_params[k]=(0,0,0,512)
    m.blob_cache[k,arr.ctypes.data]=k
  m.warp_enqueue=Mock(return_value='warped')
  fake=NS(numpy=lambda:np.array([1.,2.,3.,4.],dtype=np.float32))
  m.run_policy=Mock(return_value=fake if combined else [fake,fake])
  tfm={'img':np.eye(3),'big_img':np.eye(3)*2}
  inputs={'desire':np.array([1,1,0,0,0,0,0,0]),'traffic_convention':[0,1],'action_t':[.2,.3]}
  assert m.run(bufs,tfm,inputs,True) is None
  assert m.run_policy.call_count==0
  assert set(m.warp_enqueue.call_args.kwargs)=={'frame','big_frame','tfm','big_tfm'}
  np.testing.assert_allclose(queues['packed_npy_inputs'].numpy()[:12],[0,1,0,0,0,0,0,0,0,1,.2,.3])
  assert inputs['desire'][0]==1
  out=m.run(bufs,tfm,inputs,False)
  assert set(m.run_policy.call_args.kwargs)=={'warped','img_q','big_img_q','feat_q','desire_q','packed_npy_inputs'}
  assert not views['desire'].any()
  assert out['hidden_state'].shape==(1,4)
  if combined:
    np.testing.assert_array_equal(views['prev_feat'],[[1.,2.,3.,4.]])
  else:
    assert out['plan'].shape==(1,4)
print('SunnyPilot packed split and combined warp, queue lengths, desire pulses, action timing and feedback passed')
