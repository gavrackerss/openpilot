#!/usr/bin/env python3
"""Offline HW2 EPAS and longitudinal replay; emit aggregate results only.

The native or overlaid 1.0 planner can optionally run its compiled MPC on
recorded model/radar inputs. There is no IPC publisher, CAN connection or
vehicle command. Historical trajectory comparisons are diagnostic because
the 0.11.2 planner and the 1.0 solver have different arbitration rules.
"""
from __future__ import annotations

import argparse
import ast
from collections import Counter
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np

from opendbc.can.dbc import DBC
from opendbc.car.tesla.teslacan import tesla_checksum
from opendbc.car.tesla.values import STEER_THRESHOLD
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.tools.lib.logreader import LogReader

T_IDXS = ModelConstants.T_IDXS[:CONTROL_N]
EPAS_ADDRESS = 0x370
EPAS_MAX_AGE_NS = 60_000_000
MESSAGE_MAX_AGE_NS = 100_000_000
EPAS_DBC = DBC('tesla_can').msgs[EPAS_ADDRESS]
PLANNER_SERVICES = ('carState', 'controlsState', 'selfdriveState', 'radarState', 'vehicleParameters')
PLAN_SOURCES = {value: name for name, value in log.LongitudinalPlan.LongitudinalPlanSource.schema.enumerants.items()}
DECISION_NAMES = ('mpc', 'cruise', 'e2e')


@dataclass(frozen=True)
class EpasSample:
  angle: float
  torque: float
  hands: int


def decode_epas(address: int, bus: int, data: bytes) -> EpasSample | None:
  # HW2 EPAS is received on chassis bus 0. Never use loopback (0x80+),
  # another Panda or the native forwarded copy as the physical input.
  if address != EPAS_ADDRESS or bus != 0 or len(data) != EPAS_DBC.size:
    return None
  checksum = EPAS_DBC.sigs['EPAS_sysStatusChecksum']
  if tesla_checksum(address, checksum, bytearray(data)) != checksum.get_raw_value(data):
    return None

  def signal(name: str) -> float:
    sig = EPAS_DBC.sigs['EPAS_' + name]
    return float(sig.get_raw_value(data) * sig.factor + sig.offset)

  # Both pinned Tesla HW2 CarState implementations negate these DBC signals.
  return EpasSample(-signal('internalSAS'), -signal('torsionBarTorque'), int(signal('handsOnLevel')))


def load_stop_predicate(path: Path):
  tree = ast.parse(path.read_text())
  definitions = [node for node in ast.walk(tree)
                 if isinstance(node, ast.FunctionDef) and node.name == '_xnor_mpc_should_stop']
  if len(definitions) != 1:
    raise ValueError('expected one pinned Tesla stop predicate')
  env = {'np': np, 'CONTROL_N_T_IDX': T_IDXS, 'should_stop': should_stop}
  exec(compile(ast.Module(definitions, []), str(path), 'exec'), env)
  return env['_xnor_mpc_should_stop']


def stop_comparison(predicate, cp, speeds, accels, ego: float) -> tuple[bool, bool]:
  action_t = float(cp.longitudinalActuatorDelay) + DT_MDL
  if len(speeds) != CONTROL_N or len(accels) != CONTROL_N or not np.isfinite([*speeds, *accels, ego, action_t]).all() or action_t <= 0:
    raise ValueError('invalid historical trajectory')
  accel = get_accel_from_plan(speeds, accels, T_IDXS, action_t)
  historical = predicate(SimpleNamespace(CP=cp, v_desired_trajectory=speeds), action_t, ego, accel)
  return bool(historical), should_stop(ego, accel)


def fresh(entry, now: int, max_age: int) -> bool:
  return entry is not None and 0 <= now - entry[0] <= max_age


def planner_decision(planner, sm):
  """Observe the exact candidates from the actual compiled planner update.

  This profiles one offline call; no modifications to the planner, solver,
  arbitration, state, or IPC are needed. Fail if the source layout changes.
  """
  observed = []
  code = planner.update.__func__.__code__

  def profile(frame, event, _arg):
    if frame.f_code is code and event == 'return':
      local = frame.f_locals
      if 'candidates' in local and 'curve_offset' in local:
        observed.append((tuple((float(a), int(source), bool(stop)) for a, source, stop in local['candidates']),
                         float(local['curve_offset'])))

  previous = sys.getprofile()
  if previous is not None:
    raise RuntimeError('planner decision audit requires an isolated profiler')
  sys.setprofile(profile)
  try:
    planner.update(sm)
  finally:
    sys.setprofile(previous)
  if len(observed) != 1 or len(observed[0][0]) != len(DECISION_NAMES):
    raise RuntimeError('planner candidate layout changed')
  candidates, curve_offset = observed[0]
  if any(stop for _, _, stop in candidates) != bool(planner.output_should_stop):
    raise RuntimeError('candidate stop flags do not match final arbitration')
  if not np.isfinite([*(a for a, _, _ in candidates), curve_offset]).all():
    raise RuntimeError('non-finite planner candidate')
  return candidates, curve_offset


def attribute_disagreement(counts, scope, planner, candidates, curve_offset, plan, model, cs, state, predicate, cp):
  # These are exact, contemporaneous selected candidates. Historical final
  # output and trajectory are serialized; the complete old arbitration set
  # was not recorded. Do not pretend an inferred old gate is a trace.
  delta = float(planner.output_a_target) - float(plan.aTarget)
  selected = min(range(len(candidates)), key=lambda i: candidates[i][0])
  historical_source = PLAN_SOURCES.get(int(plan.longitudinalPlanSource.raw), 'unknown')
  old_experimental = bool(state.deprecated.experimentalMode)
  if planner.output_should_stop and not plan.shouldStop:
    flags = '+'.join(name for name, (_, _, stop) in zip(DECISION_NAMES, candidates, strict=True) if stop)
    counts[f'attribution_{scope}_extra_stop_{flags}'] += 1
    if old_experimental:
      counts[f'attribution_{scope}_extra_stop_old_experimental'] += 1
    # Apply the legacy two-horizon predicate to the NEW MPC trajectory;
    # only a diagnostic comparison, never a substitute for native stops.
    old_mpc_stop, _ = stop_comparison(predicate, cp, planner.v_desired_trajectory,
                                      planner.a_desired_trajectory, float(cs.vEgo))
    counts[f'attribution_{scope}_extra_stop_legacy_predicate_on_new_mpc'] += old_mpc_stop

  if abs(delta) <= .5:
    return
  prefix = f'attribution_{scope}_material'
  counts[f'{prefix}_selected_{DECISION_NAMES[selected]}'] += 1
  counts[f'{prefix}_historical_{historical_source}'] += 1
  counts[f'{prefix}_old_experimental'] += old_experimental
  raw_model = float(model.action.desiredAcceleration)
  if selected == 2:
    counts[f'{prefix}_e2e_raw_already_lower'] += float(plan.aTarget) - raw_model > .5
    counts[f'{prefix}_e2e_curve_offset'] += abs(curve_offset) > 1e-6
    counts[f'{prefix}_e2e_boost_changed'] += abs(candidates[2][0] - raw_model - curve_offset) > 1e-6
    counts[f'{prefix}_e2e_old_non_e2e_and_lead'] += (
      historical_source != 'e2e' and plan.hasLead and float(plan.aTarget) - raw_model > .5
    )
  if selected == 0 and len(plan.speeds) == CONTROL_N and len(plan.accels) == CONTROL_N:
    historical_mpc = get_accel_from_plan(plan.speeds, plan.accels, T_IDXS,
                                        float(cp.longitudinalActuatorDelay) + DT_MDL)
    counts[f'{prefix}_mpc_lower_than_historical_mpc'] += bool(historical_mpc - candidates[0][0] > .5)


def self_test(predicate):
  from opendbc.can import CANPacker

  packer = CANPacker('tesla_can')
  for sign in (-1, 1):
    for torque in (0., 0.25, 1., 2.):
      _, raw, _ = packer.make_can_msg('EPAS_sysStatus', 0, {
        'EPAS_internalSAS': -sign * 20., 'EPAS_torsionBarTorque': -sign * torque, 'EPAS_handsOnLevel': 2,
      })
      data = bytearray(raw)
      data[7] = tesla_checksum(EPAS_ADDRESS, EPAS_DBC.sigs['EPAS_sysStatusChecksum'], data)
      sample = decode_epas(EPAS_ADDRESS, 0, bytes(data))
      assert sample is not None and math.isclose(sample.angle, sign * 20., abs_tol=.001)
      assert math.isclose(sample.torque, sign * torque, abs_tol=1e-6) and sample.hands == 2
      for bus in (2, 4, 0x80, 0xC0):
        assert decode_epas(EPAS_ADDRESS, bus, bytes(data)) is None
      assert decode_epas(EPAS_ADDRESS, 0, bytes(data[:-1])) is None
      data[7] ^= 1
      assert decode_epas(EPAS_ADDRESS, 0, bytes(data)) is None
  assert fresh((0, None), EPAS_MAX_AGE_NS, EPAS_MAX_AGE_NS)
  assert not fresh((0, None), EPAS_MAX_AGE_NS + 1, EPAS_MAX_AGE_NS)
  assert not fresh((1, None), 0, EPAS_MAX_AGE_NS)

  cp = SimpleNamespace(brand='tesla', openpilotLongitudinalControl=True, longitudinalActuatorDelay=.15,
                       deprecated=SimpleNamespace(vEgoStopping=.1))
  zeros = np.zeros(CONTROL_N)
  assert stop_comparison(predicate, cp, zeros, zeros, 0.) == (True, True)
  assert stop_comparison(predicate, cp, zeros, zeros, .5) == (True, False)
  future_release = np.interp(T_IDXS, [.2, 1.2], [0., .5])
  assert stop_comparison(predicate, cp, future_release, zeros, 0.)[0] is False
  try:
    stop_comparison(predicate, cp, zeros[:-1], zeros, 0.)
  except ValueError:
    pass
  else:
    raise AssertionError('partial trajectory accepted')
  print('EPAS physical sign, source, checksum, expiry and pinned stop predicate checks passed')

  # Exercise the actual log reader and timestamp joins on a synthetic local rlog,
  # including one release, an unmatched model reference and a stale EPAS sample.
  from openpilot.cereal import messaging
  import zstandard

  messages = []
  def message(service, now, size=None):
    event = messaging.new_message(service, size, valid=True, logMonoTime=now)
    messages.append(event)
    return getattr(event, service)

  start = 1_000_000_000
  params = message('carParams', start)
  params.brand, params.carFingerprint = 'tesla', 'TESLA_MODEL_S_HW2'
  params.openpilotLongitudinalControl = True
  params.longitudinalActuatorDelay = .15
  params.deprecated.vEgoStopping = .1
  _, raw, _ = packer.make_can_msg('EPAS_sysStatus', 0, {
    'EPAS_internalSAS': -20., 'EPAS_torsionBarTorque': -2., 'EPAS_handsOnLevel': 2,
  })
  data = bytearray(raw)
  data[7] = tesla_checksum(EPAS_ADDRESS, EPAS_DBC.sigs['EPAS_sysStatusChecksum'], data)
  frame = message('can', start + 1, 1)[0]
  frame.address, frame.src, frame.dat = EPAS_ADDRESS, 0, bytes(data)
  control = message('carControl', start + 2)
  control.latActive, control.actuators.steeringAngleDeg = True, 0.
  for i in range(3):
    now = start + 1_000_000 + i * 50_000_000
    car = message('carState', now)
    car.steeringAngleDeg, car.steeringTorque = 20., 2.
    car.vEgo = 0. if i == 0 else .5
    message('controlsState', now + 1).longControlState = 'pid'
    message('selfdriveState', now + 2)
    message('vehicleParameters', now + 3)
    model_time = now + 4
    if i != 2:
      message('modelV2', model_time)
    message('radarState', now + 5).mdMonoTime = model_time
    plan = message('longitudinalPlan', now + 6)
    plan.modelMonoTime = model_time
    plan.speeds = [0. if i == 0 else .5] * CONTROL_N
    plan.accels = [0.] * CONTROL_N
    plan.shouldStop = i == 0
  with TemporaryDirectory() as directory:
    rlog = Path(directory) / 'rlog.zst'
    rlog.write_bytes(zstandard.ZstdCompressor().compress(b''.join(event.to_bytes() for event in messages)))
    result = analyse(rlog, predicate, False)
  expected = {'epas_frames': 1, 'epas_torque_matched': 2, 'epas_unmatched': 1,
              'opposing_at_threshold': 2, 'matched_plan_frames': 2, 'plan_unmatched': 1,
              'radar_same_model_frame': 2, 'old_stop': 1, 'native_stop': 1,
              'recorded_stop_releases': 1}
  assert all(result[key] == value for key, value in expected.items()), result
  print('Synthetic rlog time joins, stale EPAS rejection, opposing torque and recorded stop release passed')


def analyse(rlog: Path, predicate, run_planner: bool) -> Counter:
  events = LogReader(str(rlog), sort_by_time=True)
  params = next((event.carParams for event in events if event.which() == 'carParams'), None)
  if params is None or params.brand != 'tesla' or str(params.carFingerprint) != 'TESLA_MODEL_S_HW2':
    raise ValueError('recorded HW2 CarParams required')

  counts = Counter()
  for key in ('epas_invalid', 'possible_synthetic_nudge', 'invalid_trajectories', 'recorded_stop_entries',
              'recorded_stop_releases', 'old_only_stop', 'native_only_stop'):
    counts[key] = 0
  if run_planner:
    for key in ('solver_resets', 'solver_extra_stop', 'solver_missed_stop', 'solver_guard_active'):
      counts[key] = 0
  latest = {}
  models = {}
  epas = None
  planner = None
  previous_stop = None
  previous_plan_time = None
  previous_solver_time = None
  if run_planner:
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, ACCEL_MIN, ACCEL_MAX

  for event in events:
    service, now = event.which(), int(event.logMonoTime)
    if service == 'can':
      for frame in event.can:
        if frame.address != EPAS_ADDRESS or frame.src != 0:
          continue
        counts['epas_frames'] += 1
        sample = decode_epas(int(frame.address), int(frame.src), bytes(frame.dat)) if event.valid else None
        if sample is None:
          counts['epas_invalid'] += 1
          epas = None
        else:
          epas = (now, sample)
      continue

    if service in PLANNER_SERVICES or service == 'carControl':
      latest[service] = (now, getattr(event, service)) if event.valid else None
    if service == 'modelV2':
      # The plan references modelMonoTime, not merely the nearest model event.
      if event.valid:
        models[now] = event.modelV2
      continue
    if service == 'carState':
      counts['car_states'] += 1
      if not event.valid or not fresh(epas, now, EPAS_MAX_AGE_NS):
        counts['epas_unmatched'] += 1
        continue
      physical = epas[1]
      cs = event.carState
      if not math.isclose(float(cs.steeringAngleDeg), physical.angle, abs_tol=.001):
        counts['epas_angle_mismatch'] += 1
        continue
      counts['epas_angle_matched'] += 1
      if math.isclose(float(cs.steeringTorque), physical.torque, abs_tol=.001):
        counts['epas_torque_matched'] += 1
      elif abs(float(cs.steeringTorque)) == 2. and cs.steeringPressed:
        counts['possible_synthetic_nudge'] += 1
      else:
        counts['epas_torque_mismatch'] += 1
      command = latest.get('carControl')
      if fresh(command, now, MESSAGE_MAX_AGE_NS) and command[1].latActive:
        counts['lat_active_physical_pairs'] += 1
        delta = float(command[1].actuators.steeringAngleDeg) - physical.angle
        if abs(delta) > .05 and delta * physical.torque < 0.:
          counts['opposing_physical_pairs'] += 1
          if abs(physical.torque) >= STEER_THRESHOLD - 1e-9:
            counts['opposing_at_threshold'] += 1
      continue
    if service != 'longitudinalPlan':
      continue

    counts['plan_frames'] += 1
    plan = event.longitudinalPlan
    model_time = int(plan.modelMonoTime)
    model = models.pop(model_time, None)
    if not event.valid or model is None or not 0 <= now - model_time <= MESSAGE_MAX_AGE_NS or any(
      not fresh(latest.get(key), now, MESSAGE_MAX_AGE_NS) for key in PLANNER_SERVICES
    ):
      counts['plan_unmatched'] += 1
      previous_stop = previous_plan_time = None
      planner = None
      continue
    sm = {key: latest[key][1] for key in PLANNER_SERVICES}
    sm['modelV2'] = model
    cs = sm['carState']
    active = str(sm['controlsState'].longControlState) != 'off'
    scope = 'big' if model.big else 'local'
    counts['matched_plan_frames'] += 1
    counts[f'matched_{scope}_frames'] += 1
    counts['radar_same_model_frame'] += int(sm['radarState'].mdMonoTime) == model_time
    if active and not cs.gasPressed and not cs.brakePressed:
      try:
        old_stop, native_stop = stop_comparison(predicate, params, plan.speeds, plan.accels, float(cs.vEgo))
      except ValueError:
        counts['invalid_trajectories'] += 1
      else:
        counts['active_no_pedal_frames'] += 1
        counts[f'active_{scope}_frames'] += 1
        counts['old_stop'] += old_stop
        counts['native_stop'] += native_stop
        counts['common_stop'] += old_stop and native_stop
        counts['old_only_stop'] += old_stop and not native_stop
        counts['native_only_stop'] += native_stop and not old_stop
        counts[f'native_only_stop_{scope}'] += native_stop and not old_stop
        counts['recorded_final_stop'] += bool(plan.shouldStop)
        counts['model_stop'] += bool(model.action.shouldStop)
        counts['lead_present'] += bool(plan.hasLead)

    if run_planner:
      # Build the real planner once per contiguous matched interval. No
      # feedback to the recording or to controls; this is open-loop replay.
      if planner is None or not 0 < now - previous_solver_time <= MESSAGE_MAX_AGE_NS:
        planner = LongitudinalPlanner(params, init_v=float(cs.vEgo), init_a=float(cs.aEgo))
        original_reset = planner.mpc.reset

        def count_reset(reset=original_reset):
          counts['solver_resets'] += 1
          return reset()

        planner.mpc.reset = count_reset
        counts['planner_initialisations'] += 1
      candidates, curve_offset = planner_decision(planner, sm)
      previous_solver_time = now
      counts['solver_frames'] += 1
      guard = getattr(planner, 'turn_guard', None)
      if guard is not None and guard.active:
        if model.big:
          raise RuntimeError('large-model input activated the local-only turn guard')
        counts['solver_guard_active'] += 1
      if not (np.isfinite(planner.v_desired_trajectory).all() and np.isfinite(planner.a_desired_trajectory).all()
              and math.isfinite(float(planner.output_a_target)) and ACCEL_MIN - 1e-6 <= planner.output_a_target <= ACCEL_MAX + 1e-6):
        raise RuntimeError('non-finite or out-of-envelope compiled planner output')
      if active and not cs.gasPressed and not cs.brakePressed:
        counts['solver_active_frames'] += 1
        counts['solver_stop'] += bool(planner.output_should_stop)
        disagreement = bool(planner.output_should_stop) != bool(plan.shouldStop)
        delta = float(planner.output_a_target) - float(plan.aTarget)
        counts['solver_stop_disagreement'] += disagreement
        counts[f'solver_stop_disagreement_{scope}'] += disagreement
        counts['solver_extra_stop'] += bool(planner.output_should_stop) and not bool(plan.shouldStop)
        counts['solver_missed_stop'] += not bool(planner.output_should_stop) and bool(plan.shouldStop)
        counts['solver_accel_difference_gt_0_5'] += abs(delta) > .5
        counts[f'solver_accel_difference_gt_0_5_{scope}'] += abs(delta) > .5
        counts['solver_higher_accel_gt_0_5'] += delta > .5
        counts['solver_lower_accel_gt_0_5'] += delta < -.5
        counts[f'solver_higher_accel_gt_0_5_{scope}'] += delta > .5
        counts[f'solver_lower_accel_gt_0_5_{scope}'] += delta < -.5
        if abs(delta) > .5:
          counts[f'solver_delta_{scope}_lead_present'] += bool(plan.hasLead)
          counts[f'solver_delta_{scope}_same_radar_frame'] += int(sm['radarState'].mdMonoTime) == model_time
          source = PLAN_SOURCES.get(int(planner.mpc.source), 'unknown')
          counts[f'solver_delta_{scope}_source_{source}'] += 1
        attribute_disagreement(counts, scope, planner, candidates, curve_offset, plan, model, cs,
                               sm['selfdriveState'], predicate, params)

    # Count only complete, contiguous recorded final stop-to-release edges.
    if active and not cs.brakePressed and not cs.gasPressed:
      if previous_plan_time is not None and 0 < now - previous_plan_time <= MESSAGE_MAX_AGE_NS:
        counts['recorded_stop_entries'] += bool(plan.shouldStop) and previous_stop is False
        counts['recorded_stop_releases'] += not bool(plan.shouldStop) and previous_stop is True
      previous_stop, previous_plan_time = bool(plan.shouldStop), now
    else:
      previous_stop = previous_plan_time = None
  return counts


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('rlog', type=Path, nargs='*')
  parser.add_argument('--legacy-planner', type=Path, required=True)
  parser.add_argument('--output', type=Path)
  parser.add_argument('--compiled-planner', action='store_true')
  parser.add_argument('--self-test', action='store_true')
  args = parser.parse_args()
  predicate = load_stop_predicate(args.legacy_planner)
  if args.self_test:
    self_test(predicate)
  if not args.rlog:
    if not args.self_test:
      parser.error('provide local rlogs or --self-test')
    return
  if args.output is None or any(not p.is_file() for p in args.rlog):
    parser.error('valid local rlogs and --output are required')
  totals = Counter()
  for rlog in args.rlog:
    totals.update(analyse(rlog, predicate, args.compiled_planner))
  args.output.parent.mkdir(parents=True, exist_ok=True)
  manifest = {'segments': len(args.rlog), 'aggregate': {key: int(value) for key, value in sorted(totals.items())},
              'compiled_planner': args.compiled_planner,
              'legacy_planner_sha256': hashlib.sha256(args.legacy_planner.read_bytes()).hexdigest()}
  if args.compiled_planner:
    from openpilot.selfdrive.controls.lib import longitudinal_planner
    manifest['replayed_planner_sha256'] = hashlib.sha256(Path(longitudinal_planner.__file__).read_bytes()).hexdigest()
  args.output.write_text(json.dumps(manifest, indent=2) + '\n')
  print(json.dumps(manifest['aggregate'], indent=2))


if __name__ == '__main__':
  main()
