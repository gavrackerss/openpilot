"""SunnyPilot v23 separate camera warp and packed policy ABI.

Layout reference: sunnypilot/sunnypilot 6135084c941d4d947dd90c78326a557c3c857f89,
modeld_v2/compile_modeld.py. Keep older combined camera dictionaries separate.
"""
import math
import numpy as np
from tinygrad.tensor import Tensor


def make_packed_queues(shapes, skip, device, combined):
  road, = [name for name in shapes if 'img' in name and 'big' not in name]
  wide, = [name for name in shapes if 'img' in name and 'big' in name]
  desire, = [name for name in shapes if name.startswith('desire')]
  batch, channels, height, width = shapes[road]
  if batch != 1 or channels < 6 or channels % 6 or tuple(shapes[road]) != tuple(shapes[wide]) or skip not in (1,4):
    raise ValueError('Unsupported camera layout')
  db, steps, size = shapes[desire]
  if db != 1 or steps < 1 or size != 8:
    raise ValueError('Unsupported desire history')
  layout = {'desire': (size,)}
  for name, shape in shapes.items():
    if name not in (road,wide,desire,'features_buffer'):
      layout[name] = tuple(shape)
  features = shapes.get('features_buffer')
  if features and combined:
    layout['prev_feat'] = (features[0],math.prod(features[2:]))
  # The compiler iterates metadata in insertion order. Every view must
  # retain the backing array passed to Tinygrad for subsequent frames.
  flat = np.zeros(sum(map(math.prod,layout.values())),dtype=np.float32)
  views = {}
  offset = 0
  for name, shape in layout.items():
    end = offset + math.prod(shape)
    views[name] = flat[offset:end].reshape(shape)
    offset = end

  def history(shape, dtype=np.float32):
    return Tensor(np.zeros(shape,dtype=dtype),device=device).contiguous().realize()

  image = (1+skip*(channels//6-1),6,height,width)
  queues = {'img_q':history(image,np.uint8), 'big_img_q':history(image,np.uint8),
            'desire_q':history((skip*steps,db,size)), 'packed_npy_inputs':Tensor(flat,device='NPY').realize()}
  if features:
    length = skip*features[1] if combined else 1+skip*(features[1]-1)
    queues['feat_q'] = history((length,features[0],math.prod(features[2:])))
  for key in ('tfm','big_tfm'):
    views[key] = np.zeros((3,3),dtype=np.float32)
    queues[key] = Tensor(views[key],device='NPY').realize()
  return queues,views


def run_packed(warp, policy, queues, main, wide, prepare_only):
  warped = warp(tfm=queues['tfm'],big_tfm=queues['big_tfm'],frame=main,big_frame=wide)
  if prepare_only:
    return None
  return policy(warped=warped,**{k:v for k,v in queues.items() if k not in ('tfm','big_tfm')})
