#!/usr/bin/env python3
"""Compare the pinned sharp-turn guard and native CurveSpeed on local rlogs.

Only aggregate counters are written. The input recordings are not copied and
segment names are deliberately omitted from the output manifest. Large-model
frames remain ineligible for the 1.0 guard; the counterfactual counters make
their geometry visible without treating it as release evidence.
"""
from __future__ import annotations

import argparse
import ast
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np

from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.tools.lib.logreader import LogReader
from opendbc.car.tesla.values import STEER_THRESHOLD


EXPECTED_COUNTS = (
  "model_frames", "big_model_frames", "local_model_frames", "long_control_off_frames", "driver_override_frames",
  "geometry_big", "geometry_local", "eligible_local_frames", "eligible_local_geometry",
  "eligible_guard_caps", "counterfactual_guard_caps", "curve_offset_big", "curve_offset_local",
  "serialized_torque_samples", "serialized_target_pairs", "serialized_opposing_torque_pairs",
  "serialized_opposing_at_threshold", "unreadable_events",
)


def sha256(path: Path) -> str:
  digest = hashlib.sha256()
  with path.open("rb") as stream:
    for chunk in iter(lambda: stream.read(1024 * 1024), b""):
      digest.update(chunk)
  return digest.hexdigest()


def load_guard(source_path: Path) -> type:
  """Load only the pinned constants and guard, never the historical planner."""
  source = source_path.read_text()
  tree = ast.parse(source, filename=str(source_path))
  nodes: list[ast.stmt] = []
  for node in tree.body:
    if (isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)
        and node.targets[0].id.startswith("_LOW_SPEED_TURN_")):
      nodes.append(node)
    elif isinstance(node, ast.ClassDef) and node.name == "XnorLowSpeedSharpTurnGuard":
      nodes.append(node)
  if not any(isinstance(node, ast.ClassDef) for node in nodes):
    raise ValueError("XnorLowSpeedSharpTurnGuard not found in pinned planner")
  environment: dict[str, Any] = {
    "CV": CV,
    "ModelConstants": ModelConstants,
    "math": math,
    "np": np,
  }
  exec(compile(ast.Module(nodes, []), str(source_path), "exec"), environment)
  return environment["XnorLowSpeedSharpTurnGuard"]


def analyse(rlog: Path, guard_type: type) -> dict[str, Any]:
  cp = SimpleNamespace(steerRatio=15.0, wheelbase=2.96)
  eligible_guard = guard_type(cp)
  counterfactual_guard = guard_type(cp)
  curve_speed = CurveSpeed(0.05)
  counts: Counter[str] = Counter()
  latest_car_state = None
  latest_car_control = None
  long_control_enabled = False
  roll = 0.0
  extrema = {
    "counterfactual_min_guard_accel": None,
    "max_abs_serialized_steering_torque": 0.0,
    "max_required_steer_deg": 0.0,
    "max_yaw_excursion_deg": 0.0,
  }

  for event in LogReader(str(rlog), sort_by_time=True):
    try:
      which = event.which()
    except Exception:
      counts["unreadable_events"] += 1
      continue

    if which == "vehicleParameters":
      roll = float(event.vehicleParameters.roll)
    elif which == "controlsState":
      long_control_enabled = str(event.controlsState.longControlState) != "off"
    elif which == "carControl":
      latest_car_control = event.carControl
    elif which == "carState":
      latest_car_state = event.carState
      torque = float(latest_car_state.steeringTorque)
      counts["serialized_torque_samples"] += 1
      extrema["max_abs_serialized_steering_torque"] = max(
        extrema["max_abs_serialized_steering_torque"], abs(torque))
      if latest_car_control is not None:
        delta = (float(latest_car_control.actuators.steeringAngleDeg)
                 - float(latest_car_state.steeringAngleDeg))
        counts["serialized_target_pairs"] += 1
        if delta * torque < 0.0:
          counts["serialized_opposing_torque_pairs"] += 1
          if abs(torque) >= float(STEER_THRESHOLD):
            counts["serialized_opposing_at_threshold"] += 1
    elif which == "modelV2" and latest_car_state is not None:
      model = event.modelV2
      v_ego = float(latest_car_state.vEgo)
      big = bool(model.big)
      local = not big
      driver_override = bool(latest_car_state.gasPressed or latest_car_state.brakePressed)
      counts["model_frames"] += 1
      counts["big_model_frames" if big else "local_model_frames"] += 1
      if not long_control_enabled:
        counts["long_control_off_frames"] += 1
      if driver_override:
        counts["driver_override_frames"] += 1

      geometry = counterfactual_guard._geometry(model, v_ego)
      geometry_valid = geometry is not None
      if geometry_valid:
        counts["geometry_big" if big else "geometry_local"] += 1
        extrema["max_required_steer_deg"] = max(extrema["max_required_steer_deg"], float(geometry[4]))
        extrema["max_yaw_excursion_deg"] = max(
          extrema["max_yaw_excursion_deg"], math.degrees(float(geometry[5])))

      eligible = local and long_control_enabled and not driver_override and 3.0 <= v_ego <= 18.0
      if eligible:
        counts["eligible_local_frames"] += 1
        if geometry_valid:
          counts["eligible_local_geometry"] += 1

      cap = eligible_guard.update(model, v_ego, local and long_control_enabled, driver_override=driver_override)
      if cap is not None:
        if big:
          raise RuntimeError("large-model frame reached the eligible guard")
        counts["eligible_guard_caps"] += 1

      counterfactual_cap = counterfactual_guard.update(model, v_ego, True, driver_override=driver_override)
      if counterfactual_cap is not None:
        counts["counterfactual_guard_caps"] += 1
        previous = extrema["counterfactual_min_guard_accel"]
        extrema["counterfactual_min_guard_accel"] = (
          float(counterfactual_cap) if previous is None else min(previous, float(counterfactual_cap)))

      if not long_control_enabled:
        curve_speed.reset()
      curve_offset = curve_speed.update(model, roll)
      if curve_offset < 0.0:
        counts["curve_offset_big" if big else "curve_offset_local"] += 1

  stable_counts = {key: int(counts[key]) for key in EXPECTED_COUNTS}
  return {
    "input_sha256": sha256(rlog),
    "counts": stable_counts,
    "extrema": extrema,
  }


def add_counts(destination: Counter[str], result: dict[str, Any]) -> None:
  destination.update(result["counts"])


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", type=Path, nargs="+", help="local rlog.zst, rlog.bz2 or uncompressed rlog")
  parser.add_argument("--legacy-planner", type=Path, required=True,
                      help="longitudinal_planner.py from pinned xnor-dev commit 122dc2ce03c5")
  parser.add_argument("--output", type=Path, required=True, help="aggregate JSON manifest")
  args = parser.parse_args()
  if not args.legacy_planner.is_file():
    parser.error(f"pinned planner not found: {args.legacy_planner}")
  for rlog in args.rlog:
    if not rlog.is_file():
      parser.error(f"rlog not found: {rlog}")

  guard_type = load_guard(args.legacy_planner)
  aggregate: Counter[str] = Counter()
  segments = []
  for index, rlog in enumerate(args.rlog):
    result = analyse(rlog, guard_type)
    result["segment"] = index
    segments.append(result)
    add_counts(aggregate, result)
    print(f"segment {index}: {result['counts']}")

  manifest = {
    "format": 1,
    "privacy": "Aggregate planner counters only; no route names, camera, GPS or message payloads.",
    "legacy_planner_sha256": sha256(args.legacy_planner),
    "segments": segments,
    "aggregate": dict(sorted(aggregate.items())),
    "limitations": [
      "Large-model frames are ineligible; counterfactual guard counters are diagnostic only.",
      "Serialized steeringTorque and controlsd carControl do not expose the pre-nudge torque or the post-lane-positioning target.",
    ],
  }
  args.output.parent.mkdir(parents=True, exist_ok=True)
  args.output.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
  print(f"Wrote {args.output}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
