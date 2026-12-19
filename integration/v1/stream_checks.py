"""Exercise the deserialization boundary only with synthetic local objects."""
from hashlib import sha256
import io
from pathlib import Path
import pickle
import struct
from tempfile import TemporaryDirectory

from openpilot.common.file_chunker import get_manifest_path, get_chunk_name, open_file_chunked
from openpilot.sunnypilot.models.bundle_stream import read_artifact

def pack(n):
  return struct.pack('<q', n)

def digest(data):
  return sha256(data).hexdigest()

payloads = [bytearray(b'first'),bytearray(b'second')]
objects = []
opcodes = pickle.dumps({'queues':[pickle.PickleBuffer(x) for x in payloads]},protocol=5,buffer_callback=objects.append)
frame=pack(len(opcodes))+opcodes+b''.join(pack(len(x))+x for x in payloads)
with TemporaryDirectory() as tmp:
  path=Path(tmp)/'model.pkl'
  Path(get_manifest_path(path)).write_text('2')
  for cut in range(1,len(frame)):
    for i,part in enumerate([frame[:cut],frame[cut:]]):
      Path(get_chunk_name(path,i,2)).write_bytes(part)
    with open_file_chunked(path) as stream:
      code,buffers=read_artifact(stream,digest(frame))
    assert pickle.loads(code,buffers=buffers)['queues']==payloads
    assert buffers[0].obj is buffers[1].obj
for version in (4,5):
  data=pickle.dumps({'legacy':True},protocol=version)
  code,buffers=read_artifact(io.BytesIO(data),digest(data))
  assert not buffers and pickle.loads(code,buffers=buffers)=={'legacy':True}
for data,expected in [(frame,'0'*64),(frame,''),*((b,digest(b)) for b in
                     [frame[:7],frame[:-1],frame+b'x',pack(-1)+opcodes,pack(len(opcodes))+opcodes+pack(-1)])]:
  try:
    read_artifact(io.BytesIO(data),expected)
  except ValueError:
    continue
  raise AssertionError("Invalid artifact accepted")
print('Synthetic protocol 4/5, all chunk boundaries, truncation, invalid lengths and stale digest passed')
