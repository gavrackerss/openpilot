"""Extract only the pinned 0.11.2 V229 comparison functions for host tests."""
import hashlib
from pathlib import Path
import sys

source = Path(sys.argv[1]).read_bytes()
if hashlib.sha256(source).hexdigest() != '97afc30a57ac7ac5f2bce1d4bb2c768c1d3619dc145c65400c7ef71fac0facec':
  raise ValueError('Wrong reference, expected gavrackerss/opendbc 34ddccfefd80')
lines = source.decode().splitlines()
for lo, hi in [(187,211), (349,368), (491,503), (1085,1258)]:
  print('\n'.join(lines[lo-1:hi]))
