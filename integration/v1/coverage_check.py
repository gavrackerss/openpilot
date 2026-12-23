"""Summarize test scope without authorizing release or asserting hardware parity."""
from collections import Counter
from pathlib import Path
import re

base = Path(__file__).parent
checks = [s.split(" | ") for s in (base/"coverage.txt").read_text().splitlines()]
rows = [s for s in (base/"README.md").read_text().splitlines() if re.match(r'^\| \d+ \|', s)]
assert len(rows) == len(checks) == 50
states = Counter()
for i, (item, evidence, missing) in enumerate(checks, 1):
  number, status = item.split()
  assert i == int(number) == int(rows[i-1].split('|')[1])
  assert status in ('Host','Replay','Open','Retired') and evidence.strip() and missing.strip()
  assert (status == 'Retired') == (i in (7,39,45))
  states[status] += 1
print("Scope only. No release approvals.", dict(states))
