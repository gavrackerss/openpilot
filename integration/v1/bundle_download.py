"""Fetch a pinned catalogue entry on a disposable runner. Never deserialize a third-party pickle."""
import hashlib
import json
import sys
import tempfile
from pathlib import Path
from urllib.parse import urlsplit
from unittest.mock import patch
import requests
from openpilot.sunnypilot.models.fetcher import ModelParser
from openpilot.sunnypilot.models.helpers import _bundle_integrity_issues
from openpilot.common.file_chunker import get_chunk_name, get_manifest_path, open_file_chunked

from openpilot.sunnypilot.models.native_envelope import inspect_envelope
from openpilot.sunnypilot.models.bundle_stream import read_artifact
import pickletools

target=sys.argv[2]
assert target in ('OPM10V3','TSFDOM')
item, = [b for b in json.loads(Path(sys.argv[1]).read_text())['bundles']
         if b['short_name']==target and b['is_big'] is False and b['is_20hz'] is True]
bundle = ModelParser._parse_bundle(item)
with tempfile.TemporaryDirectory() as tmp, patch('openpilot.sunnypilot.models.helpers.model_root',return_value=tmp):
  root = Path(tmp)
  assert _bundle_integrity_issues(bundle)
  for model in bundle.models:
    for artifact in (model.artifact,model.metadata):
      if not artifact.fileName:
        continue
      name = artifact.fileName
      assert Path(name).name==name and name not in ('.','..')
      url = artifact.downloadUri.uri
      parsed = urlsplit(url)
      assert parsed.scheme=='https' and parsed.hostname=='huggingface.co' and parsed.path.startswith('/datasets/sunnypilot/')
      count = len(artifact.chunks)
      for i in range(count or 1):
        part = get_chunk_name(name,i,count) if count else name
        expected = artifact.chunks[i].sha256 if count else artifact.downloadUri.sha256
        digest = hashlib.sha256()
        with requests.get(url + part[len(name):], stream=True, timeout=(10,40)) as response:
          response.raise_for_status()
          with (root/part).open('xb') as out:
            for block in response.iter_content(1024*1024):
              assert out.tell()+len(block) <= 512*1024*1024
              digest.update(block)
              out.write(block)
        assert digest.hexdigest()==expected, part
      if count:
        Path(get_manifest_path(root/name)).write_text(str(count))
      with open_file_chunked(root/name) as f:
        assert hashlib.file_digest(f,'sha256').hexdigest()==artifact.downloadUri.sha256, name
      with open_file_chunked(root/name) as stream:
        magic=stream.peek(2)[:2]
        if magic.startswith(b'\x80'):
          assert 2<=magic[1]<=5
          print(target,'plain pickle protocol',magic[1])
        else:
          print(target,'native envelope',inspect_envelope(stream))
      if name.endswith('.pkl'):
        with open_file_chunked(root/name) as stream:
          commands, buffers = read_artifact(stream,artifact.downloadUri.sha256)
        strings = {v for _,v,_ in pickletools.genops(bytes(commands)) if isinstance(v,str)}
        expected = {'metadata','run_policy','warp_enqueue','model','policy','vision','input_specs','run','output_specs','input_shapes'}
        print(target,'runner keys found in opcodes',sorted(strings & expected),'buffers',len(buffers))
        import re
        keys=sorted(k for k in strings if re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]{0,42}',k) and
                    any(part in k.lower() for part in ('warp','frame','enqueue','camera','policy','image','queue','model','jit','spec','input','output')))
        print(target,'image and policy symbols',keys[:100])
        assert len(buffers)==(344 if target=='OPM10V3' else 380)
        del commands,buffers
      print('Verified',name,count,'chunks',flush=True)
  issues=_bundle_integrity_issues(bundle)
  assert not issues, issues
  (root/part).unlink()
  assert _bundle_integrity_issues(bundle)
  print(target,'download, assembled hashes and missing-file rejection passed')
