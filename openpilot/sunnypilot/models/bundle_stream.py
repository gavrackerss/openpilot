"""Read the bytes of an already qualified SunnyPilot driving artifact.

This module never deserializes the download. Framing and file hashes alone
cannot authorize execution. The manager and runner enforce the build allowlist.
"""
import hashlib
import pickletools
import struct
from typing import BinaryIO

from openpilot.sunnypilot.models.native_envelope import MAX_BUFFERS, MAX_OPCODE_BYTES

MAX_ARTIFACT = 512 * 1024**2


def read_artifact(stream: BinaryIO, expected_sha256: str) -> tuple[memoryview, list[memoryview]]:
  if not expected_sha256:
    raise ValueError("Missing assembled driving artifact digest")
  data = bytearray()
  digest = hashlib.sha256()
  while block := stream.read(1024 * 1024):
    if len(data) + len(block) > MAX_ARTIFACT:
      raise ValueError("Oversized driving artifact")
    digest.update(block)
    data.extend(block)
  if digest.hexdigest() != expected_sha256.lower():
    raise ValueError("Driving artifact changed since selection")
  view = memoryview(data)
  if len(data) < 8:
    raise ValueError("Truncated driving artifact")
  # A length can itself start with 80 05. Prefer the length-prefixed
  # representation when the bounded length and protocol header both match.
  size = struct.unpack_from('<q', view)[0]
  if not (0 < size <= MAX_OPCODE_BYTES and view[8:10] == b'\x80\x05'):
    if data[0] == 0x80 and 2 <= data[1] <= 5:
      return view, []
    raise ValueError("Unknown driving artifact format")
  end = 8 + size
  if end > len(view):
    raise ValueError("Truncated opcodes")
  opcodes = view[8:end]
  buffers = []
  stop = None
  for op, _, pos in pickletools.genops(bytes(opcodes)):
    if op.name == 'NEXT_BUFFER':
      if len(buffers) >= MAX_BUFFERS or end + 8 > len(view):
        raise ValueError("Invalid buffer table")
      length = struct.unpack_from('<q', view, end)[0]
      end += 8
      if length < 0 or length > len(view) - end:
        raise ValueError("Truncated or invalid model buffer")
      buffers.append(view[end:end + length])
      end += length
    elif op.name == 'STOP':
      stop = pos
  if stop != size - 1 or end != len(view):
    raise ValueError("Unexpected trailing model data")
  return opcodes, buffers
