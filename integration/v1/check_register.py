"""Verify coverage in CI. Use --release for the separate pre-merge decision."""
from pathlib import Path
import argparse
import re
import sys

parser = argparse.ArgumentParser()
parser.add_argument('--release', action='store_true')
args = parser.parse_args()
rows = [l.strip('|').split(' | ') for l in Path(__file__).with_name("README.md").read_text().splitlines()
        if re.match(r'^\| \d+ \|', l)]
if [int(row[0]) for row in rows] != list(range(1, 51)) or len({row[1] for row in rows}) != 50:
  sys.exit("Require 50 distinct checks in order")
pending = []
for row in rows:
  if len(row) != 5 or not all(field.strip() for field in row):
    sys.exit(f"Incomplete row {row[0]}")
  if int(row[0]) in (7,39,45):
    if row[2] != 'RETIRED':
      sys.exit('User-retired rows must remain retired')
    continue
  if row[2] == 'RETIRED':
    sys.exit('Unexpected retirement')
  if not re.fullmatch(r'PASS \[evidence\]\(https://[^ )]+\)', row[2]):
    pending.append(f"{row[0].strip()} {row[1]} ({row[2]})")
print(f"50 rows accounted for, {len(pending)} still awaiting release evidence")
if args.release and pending:
  sys.exit("DO NOT MERGE\n" + "\n".join(pending))
