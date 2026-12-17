"""Private offline replay. Folders represent separate, independently verified harness groups."""
import argparse
import math
from types import SimpleNamespace
from collections import Counter
import json
from pathlib import Path
import zstandard
import capnp
from openpilot.cereal import log
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, NetworkLocation


def segment(path, gateway):
  stats = Counter(segments=1)
  fp = gen_empty_fingerprint()
  with path.open('rb') as f, zstandard.ZstdDecompressor().stream_reader(f) as stream:
    data = stream.read()
  packets = []
  ci = None
  params = SimpleNamespace(roll=0., angleOffsetDeg=0.)
  target = None
  target_time = 0
  controls = structs.CarControl(enabled=True, latActive=True, longActive=True)
  reader = iter(log.Event.read_multiple_bytes(data))
  while True:
    try:
      e = next(reader)
    except StopIteration:
      break
    except capnp.KjException:
      stats['truncated'] += 1
      break
    if e.which() == 'modelV2':
      target = e.modelV2.action.desiredCurvature
      target_time = e.logMonoTime
    if e.which() != 'can':
      continue
    frames = [(c.address, c.dat, c.src) for c in e.can if c.src in (0, 1, 2)]
    for addr, _dat, bus in frames:
      if addr in (0x300, 0xdb):
        stats[f'{addr:x}_bus{bus}'] += 1
    if not frames:
      continue
    packets.append((e.logMonoTime, frames))
    if ci is None:
      for addr, dat, bus in frames:
        fp[bus][addr] = len(dat)
      if e.logMonoTime - packets[0][0] < 1e9:
        continue
      cp = CarInterface.get_params(CAR.VOLKSWAGEN_TIGUAN_MK3, fp, [], False, False, False)
      stats["gateway_topology"] += int(cp.networkLocation == NetworkLocation.gateway)
      if gateway is not None:
        cp.networkLocation = NetworkLocation.gateway if gateway else NetworkLocation.fwdCamera
      vm = VehicleModel(cp)
      ci = CarInterface(cp)
      lat = LatControlCurvature(cp, ci, .05)
    if e.logMonoTime - packets[0][0] < 40000000:
      continue
    state = ci.update(packets)
    packets.clear()
    if target is not None and 0 <= e.logMonoTime - target_time < 150000000 and state.canValid and state.vEgo > 1:
      active = not (state.steeringPressed or state.steerFaultPermanent or state.steerFaultTemporary)
      _, curvature, _ = lat.update(active, state, vm, params, False, target, False, cp.steerActuatorDelay)
      if not math.isfinite(curvature) or (not active and curvature != 0.):
        raise ValueError('invalid shadow curvature')
      stats['lateral_samples'] += 1
      stats['lateral_inhibited'] += int(not active)
    factory = ci.CS.factory
    if state.accFaulted or not factory.complete:
      if state.cruiseState.available or state.cruiseState.enabled or state.cruiseState.standstill or ci.CS.observation is not None:
        raise RuntimeError('invalid factory state reported as usable')
    if factory.radar in (6, 7) and not state.accFaulted:
      raise RuntimeError('factory fault masked')
    stats.update(acc_fault=int(state.accFaulted), status_missing=int(not factory.complete), status_disagree=int(factory.disagree),
                 radar_7=int(factory.radar == 7), radar_7_tsk_normal=int(factory.radar == 7 and factory.tsk in (2, 3, 4)),
                 stopped_hold=int(state.cruiseState.standstill), stopped_hold_esp=int(state.cruiseState.standstill and factory.esp_hold))
    if ci.apply(controls, e.logMonoTime)[1]:
      raise RuntimeError('unexpected output')
    stats.update(samples=1, can_valid=int(state.canValid), moving=int(state.vEgo > 1),
                 tracked=int(ci.CS.observation is not None), override=int(state.steeringPressed),
                 factory_acc=int(state.cruiseState.enabled), fault=int(state.steerFaultPermanent))
  return stats


if __name__ == '__main__':
  parser = argparse.ArgumentParser()
  parser.add_argument('--gateway', action=argparse.BooleanOptionalAction, default=None)
  parser.add_argument('paths', nargs='+', type=Path)
  args = parser.parse_args()
  total = Counter()
  for file in sorted(args.paths):
    total.update(segment(file, args.gateway))
    print(json.dumps(total), flush=True)
  if not total['can_valid']:
    raise SystemExit('no valid samples')
