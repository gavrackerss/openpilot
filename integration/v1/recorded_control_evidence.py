#!/usr/bin/env python3
"""Extract private dual-Panda control evidence from local rlogs.

The output contains classic CAN only. Camera, GPS and unrelated message data
are never copied. Normal RX frames are assigned to the Panda whose four-bus
block contains the source. Returned (0x80) and rejected (0xC0) loopback frames
are counted but excluded. Host sendcan frames are marked with bit 7 in the
local bus byte for the isolated replay harness.
"""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
from typing import Any

from openpilot.tools.lib.logreader import LogReader


RECORD = struct.Struct("<IHBB8s")
TIME_MASK = (1 << 32) - 1
PANDA_BUS_OFFSET = 4
RETURNED_OFFSET = 0x80
REJECTED_OFFSET = 0xC0


def sha256(path: Path) -> str:
  digest = hashlib.sha256()
  with path.open("rb") as stream:
    for chunk in iter(lambda: stream.read(1024 * 1024), b""):
      digest.update(chunk)
  return digest.hexdigest()


def pack_record(timestamp_ns: int, address: int, bus: int, data: bytes) -> bytes:
  if not 0 <= address <= 0xFFFF:
    raise ValueError(f"extended CAN address 0x{address:X} is not supported")
  if not 0 <= bus <= 0xFF:
    raise ValueError(f"invalid replay bus {bus}")
  if len(data) > 8:
    raise ValueError(f"CAN-FD payload with {len(data)} bytes is not supported")
  timestamp_us = (timestamp_ns // 1000) & TIME_MASK
  return RECORD.pack(timestamp_us, address, bus, len(data), data.ljust(8, b"\0"))


def extract(rlog: Path) -> tuple[list[bytes], list[bytes], dict[str, Any]]:
  streams: list[list[tuple[int, int, bytes]]] = [[], []]
  counts: Counter[str] = Counter()
  sequence = 0

  for event in LogReader(str(rlog), sort_by_time=False):
    try:
      which = event.which()
    except Exception:
      continue
    if which not in ("can", "sendcan"):
      continue
    timestamp_ns = int(event.logMonoTime)
    for frame in getattr(event, which):
      source = int(frame.src)
      address = int(frame.address)
      data = bytes(frame.dat)
      sequence += 1

      if which == "can":
        if source >= REJECTED_OFFSET:
          counts["rejected_loopback"] += 1
          continue
        if source >= RETURNED_OFFSET:
          counts["returned_loopback"] += 1
          continue
        side = source // PANDA_BUS_OFFSET
        local_bus = source % PANDA_BUS_OFFSET
        if side not in (0, 1):
          counts["other_panda_rx"] += 1
          continue
        counts[f"panda_{side}_rx"] += 1
      else:
        side = source // PANDA_BUS_OFFSET
        local_bus = source % PANDA_BUS_OFFSET
        if side not in (0, 1):
          counts["other_panda_tx"] += 1
          continue
        local_bus |= 0x80
        counts[f"panda_{side}_host"] += 1

      packed = pack_record(timestamp_ns, address, local_bus, data)
      streams[side].append((timestamp_ns, sequence, packed))

  output: list[bytes] = []
  for rows in streams:
    rows.sort(key=lambda row: (row[0], row[1]))
    output.append(b"".join(row[2] for row in rows))

  return output[0], output[1], {
    "input": str(rlog),
    "input_sha256": sha256(rlog),
    "record_format": "<IHBB8s",
    "timestamp": "logMonoTime microseconds modulo 2^32",
    "counts": dict(sorted(counts.items())),
    "main_records": len(output[0]) // RECORD.size,
    "pt_records": len(output[1]) // RECORD.size,
    "privacy": "Classic CAN only; no camera, GPS or unrelated message payloads.",
  }


def replay(executable: Path, main: bytes, pt: bytes) -> dict[str, int]:
  sys.path.insert(0, str(Path(__file__).parent))
  from v229_compare import analyse

  return dict(analyse(str(executable), [main, pt]))


def steering_trace(executable: Path, stream: bytes, *, legacy: bool) -> tuple[dict[int, dict[str, Any]], dict[int, dict[str, Any]]]:
  lines = subprocess.check_output([executable], input=stream).decode().splitlines()
  hosts: dict[int, dict[str, Any]] = {}
  carriers: dict[int, dict[str, Any]] = {}
  for line in lines:
    fields = line.split()
    if fields[0] == "H":
      timestamp = int(fields[1])
      if legacy:
        hosts[timestamp] = {"controls": int(fields[3]), "valid": int(fields[5]), "data": fields[8]}
      else:
        hosts[timestamp] = {"valid": int(fields[2]), "hold": int(fields[3]),
                            "controls": int(fields[4]), "data": fields[18]}
    elif fields[0] == "C":
      timestamp = int(fields[1])
      if legacy:
        carriers[timestamp] = {"applied": int(fields[2]), "controls": int(fields[3]), "data": fields[8]}
      else:
        carriers[timestamp] = {"applied": int(fields[3]), "hold": int(fields[4]),
                               "controls": int(fields[5]), "data": fields[11]}
  return hosts, carriers


def compare_steering(candidate_exe: Path, legacy_exe: Path, stream: bytes) -> dict[str, int]:
  candidate_hosts, candidate_carriers = steering_trace(candidate_exe, stream, legacy=False)
  legacy_hosts, legacy_carriers = steering_trace(legacy_exe, stream, legacy=True)
  if candidate_hosts.keys() != legacy_hosts.keys() or candidate_carriers.keys() != legacy_carriers.keys():
    raise RuntimeError("candidate and legacy steering traces do not contain the same recorded events")

  counts: Counter[str] = Counter()
  for timestamp, candidate in candidate_hosts.items():
    legacy = legacy_hosts[timestamp]
    if candidate["data"] != legacy["data"]:
      raise RuntimeError("candidate and legacy host steering payloads differ")
    counts["host_requests"] += 1
    counts["candidate_host_valid"] += candidate["valid"]
    counts["legacy_host_valid"] += legacy["valid"]
    if candidate["valid"] and legacy["valid"]:
      counts["host_valid_both"] += 1
    elif candidate["valid"]:
      counts["host_valid_candidate_only"] += 1
    elif legacy["valid"]:
      counts["host_valid_legacy_only"] += 1
    else:
      counts["host_valid_neither"] += 1

  for timestamp, candidate in candidate_carriers.items():
    legacy = legacy_carriers[timestamp]
    counts["native_carriers"] += 1
    counts["candidate_applied"] += candidate["applied"]
    counts["legacy_applied"] += legacy["applied"]
    if candidate["applied"] and legacy["applied"]:
      counts["applied_both"] += 1
      if candidate["data"] == legacy["data"]:
        counts["applied_both_same_payload"] += 1
      else:
        counts["applied_both_different_payload"] += 1
    elif candidate["applied"]:
      counts["applied_candidate_only"] += 1
      if candidate["controls"] and not legacy["controls"]:
        counts["candidate_only_legacy_uninitialised"] += 1
      elif candidate["controls"] and legacy["controls"]:
        counts["candidate_only_both_enabled"] += 1
    elif legacy["applied"]:
      counts["applied_legacy_only"] += 1
      if candidate["controls"] and legacy["controls"]:
        counts["legacy_only_both_enabled"] += 1
        counts["legacy_only_candidate_hold_valid"] += candidate["hold"]
        counts["legacy_only_candidate_hold_invalid"] += not candidate["hold"]
      elif legacy["controls"] and not candidate["controls"]:
        counts["legacy_only_candidate_uninitialised"] += 1
    else:
      counts["applied_neither"] += 1

  if counts["applied_both_different_payload"] or counts["candidate_only_both_enabled"]:
    raise RuntimeError(f"unsafe steering replay difference: {dict(counts)}")
  return dict(counts)


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", type=Path, nargs="+", help="local rlog.zst, rlog.bz2 or uncompressed rlog")
  parser.add_argument("--output-dir", type=Path, required=True)
  parser.add_argument("--replay-exe", type=Path, help="optional compiled integration/v1/v229_replay.c executable")
  parser.add_argument("--steering-exe", type=Path, help="optional candidate steering_recorded_replay executable")
  parser.add_argument("--legacy-steering-exe", type=Path, help="exact 0.11.2 steering_v0112_replay executable")
  args = parser.parse_args()
  if (args.steering_exe is None) != (args.legacy_steering_exe is None):
    parser.error("--steering-exe and --legacy-steering-exe must be supplied together")

  args.output_dir.mkdir(parents=True, exist_ok=True)
  manifest: dict[str, Any] = {"format": 1, "segments": []}
  for rlog in args.rlog:
    if not rlog.is_file():
      parser.error(f"rlog not found: {rlog}")
    main_stream, pt_stream, evidence = extract(rlog)
    name = rlog.parent.name if rlog.name.startswith("rlog") else rlog.stem
    main_path = args.output_dir / f"{name}.main.bin"
    pt_path = args.output_dir / f"{name}.pt.bin"
    main_path.write_bytes(main_stream)
    pt_path.write_bytes(pt_stream)
    evidence["outputs"] = {
      "main": {"path": str(main_path), "bytes": len(main_stream), "sha256": sha256(main_path)},
      "pt": {"path": str(pt_path), "bytes": len(pt_stream), "sha256": sha256(pt_path)},
    }
    if args.replay_exe is not None:
      evidence["v229_replay"] = replay(args.replay_exe, main_stream, pt_stream)
    if args.steering_exe is not None and args.legacy_steering_exe is not None:
      evidence["steering_replay"] = compare_steering(args.steering_exe, args.legacy_steering_exe, main_stream)
    manifest["segments"].append(evidence)
    print(f"{name}: main={evidence['main_records']} pt={evidence['pt_records']}")

  manifest_path = args.output_dir / "MANIFEST.json"
  manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
  print(f"Wrote {manifest_path}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
