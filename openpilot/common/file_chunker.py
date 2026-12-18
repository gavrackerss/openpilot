"""Read 0.11.2 SunnyPilot models, including multi-part PKLs."""
import io
import os
from pathlib import Path


def get_chunk_name(name, idx, num_chunks):
  return f"{name}.chunk{idx+1:02d}of{num_chunks:02d}"

def get_manifest_path(name):
  return f"{name}.chunkmanifest"

class ChunkStream(io.RawIOBase):
  def __init__(self, paths):
    self._paths = iter(paths)
    self._f = None

  def close(self):
    if self._f is not None:
      self._f.close()
      self._f = None
    super().close()

  def readable(self):
    return True

  def readinto(self, b):
    n = 0
    view = memoryview(b)
    while n < len(b):
      if self._f is None:
        p = next(self._paths, None)
        if p is None:
          break
        self._f = open(p, 'rb')
      count = self._f.readinto(view[n:])
      if not count:
        self._f.close()
        self._f = None
        continue
      n += count
    return n

def open_file_chunked(path):
  manifest_path = get_manifest_path(path)
  if os.path.isfile(manifest_path):
    num_chunks = int(Path(manifest_path).read_text().strip())
    if not 1 <= num_chunks <= 9999:
      raise ValueError("Invalid model chunk count")
    paths = [get_chunk_name(path, i, num_chunks) for i in range(num_chunks)]
  elif os.path.isfile(path):
    paths = [path]
  else:
    raise FileNotFoundError(path)
  return io.BufferedReader(ChunkStream(paths))
