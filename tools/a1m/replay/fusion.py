#!/usr/bin/env python3
"""Offline comparison of today's camera-only plan with the Tiguan radar fusion.

Every logged CAN frame goes through the real RadarInterface, radard and planner, twice: without and with the radar
target. The recorded motion is kept, so the car does not react to the new plan. closed-loop simulates one approach
in which it does.

  fusion.py run <segments.csv> <out>        columns: route, segment, factory_bus, rlog
  fusion.py report <out>
  fusion.py closed-loop <rlog> --start 10608 [--bus 2]
"""
import argparse
import csv
import multiprocessing
import time
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import capnp
import numpy as np
import zstandard

from openpilot.cereal import log
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.radar_interface import RadarInterface
from opendbc.car.volkswagen.tiguan import apply_manual_profile
from opendbc.car.volkswagen.values import CAR, NetworkLocation
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.bend_speed import LATERAL_ACCEL
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RadarD

FIELDS = ("t", "v", "a", "brake", "gas", "enabled", "lane_change", "a_camera", "a_fusion", "stop_camera", "stop_fusion", "state", "applied",
          "track", "d", "v_lead", "y", "d_camera", "v_camera", "p_camera", "a_logged", "error")
NO_LIMIT_KPH = 145.
STARTUP = 1.5  # s, parsers need their first frames


def read(path):
  with open(path, "rb") as f:
    data = zstandard.ZstdDecompressor().stream_reader(f).read()
  try:
    yield from log.Event.read_multiple_bytes(data)
  except capnp.KjException:  # truncated at power off
    return


def car_params(first_frames, bus):
  fingerprint = gen_empty_fingerprint()
  for address, data, src in first_frames:
    if src in fingerprint:
      fingerprint[src][address] = len(data)
  cp = CarInterface.get_params(CAR.VOLKSWAGEN_TIGUAN_MK3, fingerprint, [], True, False, False)
  apply_manual_profile(cp, 2, True, radar=True)
  cp.networkLocation = NetworkLocation.gateway if bus == 2 else NetworkLocation.fwdCamera
  return cp


class CarStateView:
  """The logged carState, with a set speed that never limits when the drive did not have one."""
  def __init__(self, cs, **overrides):
    self._cs = cs
    self.__dict__.update(overrides)
    if not 0. < cs.vCruise < 250.:
      self.vCruise = NO_LIMIT_KPH

  def __getattr__(self, name):
    return getattr(self._cs, name)


class Messages(dict):
  """The parts of SubMaster that radard and the planner use."""
  def __init__(self):
    super().__init__(vehicleParameters=SimpleNamespace(roll=0.), controlsState=SimpleNamespace(forceDecel=False, longControlState=1))
    self.seen = defaultdict(bool)
    self.recv_frame = defaultdict(int)
    self.logMonoTime = defaultdict(int)
    self.updated = defaultdict(bool)
    self.alive = self.valid = defaultdict(lambda: True)
    self.frame = 0

  def receive(self, name, value, mono_time):
    self[name] = value
    self.seen[name] = True
    self.recv_frame[name] += 1
    self.logMonoTime[name] = mono_time

  def all_checks(self, *_args, **_kwargs):
    return True


NO_ERRORS = log.RadarState.new_message().radarErrors
NO_FACTORY_ACC = structs.RadarData.FactoryAcc()


class Stack:
  """radard and the planner for one configuration."""
  def __init__(self, cp, cs, bend_lateral_accel=None):
    self.radard = RadarD(cp.radarDelay)
    self.planner = LongitudinalPlanner(cp, cs.vEgo, cs.aEgo, bend_lateral_accel=bend_lateral_accel)

  def update(self, sm, points, factory_acc=NO_FACTORY_ACC):
    self.radard.update(sm, SimpleNamespace(points=points, errors=NO_ERRORS, factoryAcc=factory_acc))
    planner_sm = Messages()
    planner_sm.update(sm)
    planner_sm.logMonoTime = sm.logMonoTime
    planner_sm["radarState"] = self.radard.radar_state
    planner_sm["customReserved1"] = self.radard.selected_message().customReserved1
    self.planner.update(planner_sm)
    return float(self.planner.output_a_target), bool(self.planner.output_should_stop)


def ticks(path, bus):
  """Yield (messages, radar data) for every model frame."""
  sm = Messages()
  radar, interface, cp, first, first_ns, spent = None, None, None, [], None, 0.
  for e in read(path):
    which = e.which()
    if which == "can":
      frames = [(c.address, c.dat, c.src) for c in e.can if c.src in (0, 2)]
      if interface is None:
        first_ns = first_ns or e.logMonoTime
        first += frames
        if e.logMonoTime - first_ns > 0.3e9:
          cp = car_params(first, bus)
          interface = RadarInterface(cp)
        continue
      start = time.perf_counter()
      rr = interface.update([(e.logMonoTime, frames)])
      spent += time.perf_counter() - start
      radar = rr if rr is not None else radar
    elif which in ("carState", "selfdriveState", "vehicleParameters", "longitudinalPlan"):
      value = getattr(e, which)
      sm.receive(which, CarStateView(value) if which == "carState" else value, e.logMonoTime)
    elif which == "modelV2":
      sm.receive(which, e.modelV2, e.logMonoTime)
      if radar is not None and sm.seen["carState"] and sm.seen["selfdriveState"]:
        sm.frame += 1
        yield sm, radar, cp, spent


def run_segment(job):
  row, out, bend_mode = job
  bus = int(row["factory_bus"])
  camera: Stack | None = None
  fusion: Stack | None = None
  rows, spent = [], 0.
  for sm, radar, cp, spent in ticks(row["rlog"], bus):  # noqa: B007
    cs, model = sm["carState"], sm["modelV2"]
    if camera is None or fusion is None:
      camera, fusion = Stack(cp, cs), Stack(cp, cs, LATERAL_ACCEL.get(bend_mode))
    a_camera, stop_camera = camera.update(sm, [])
    a_fusion, stop_fusion = fusion.update(sm, list(radar.points), radar.factoryAcc)
    target = fusion.radard.selected
    lead = model.leadsV3[0]
    rows.append((sm.logMonoTime["modelV2"] * 1e-9, cs.vEgo, cs.aEgo, cs.brakePressed, cs.gasPressed, sm["selfdriveState"].enabled,
                 model.meta.laneChangeState.raw, a_camera, a_fusion, stop_camera, stop_fusion, fusion.radard.selected_state,
                 fusion.radard.selected_applied, *((target.identifier, target.dRel, target.vLead, target.yRel) if target else (-1, np.nan, np.nan, np.nan)),
                 lead.x[0] - 1.52, lead.v[0], lead.prob, sm["longitudinalPlan"].aTarget if sm.seen["longitudinalPlan"] else np.nan, radar.errors.canError))
  name = f"{row['route'][5:8]}-{int(row['segment']):03d}"
  np.save(Path(out) / f"{name}.npy", np.array(rows, dtype=float).reshape(-1, len(FIELDS)))
  return name, len(rows), spent


def run(args):
  Path(args.out).mkdir(parents=True, exist_ok=True)
  with open(args.segments) as f:
    rows = [r for r in csv.DictReader(f) if r["rlog"]]
  if args.only:
    only = set(args.only.split(","))
    rows = [r for r in rows if r["route"][5:8] in only or f"{r['route'][5:8]}/{int(r['segment'])}" in only]
  done = {p.stem for p in Path(args.out).glob("*.npy")}
  rows = [r for r in rows if f"{r['route'][5:8]}-{int(r['segment']):03d}" not in done]
  start = time.monotonic()
  with multiprocessing.get_context("fork").Pool(args.jobs) as pool:
    results = list(pool.imap_unordered(run_segment, [(r, args.out, args.bend_mode) for r in rows], chunksize=1))
  n = sum(r[1] for r in results)
  print(f"{len(results)} segments, {n * DT_MDL / 60:.0f} min, in {time.monotonic() - start:.0f} s")
  if n:
    print(f"RadarInterface: {1e6 * sum(r[2] for r in results) / (n * 5):.0f} us per 100 Hz update on this computer")


def groups(mask, gap):
  idx = np.flatnonzero(mask)
  if not len(idx):
    return []
  return [(int(g[0]), int(g[-1])) for g in np.split(idx, np.flatnonzero(np.diff(idx) > gap) + 1)]


def events(c):
  """Braking that the camera-only plan did not ask for."""
  out = []
  for i, j in groups((c["a_fusion"] < c["a_camera"] - 0.3) & (c["a_fusion"] < -0.5) & (c["v"] > 0.5), 20):
    if (c["a_fusion"][i:j + 1] < c["a_camera"][i:j + 1] - 0.3).sum() < 6:
      continue
    after = slice(i, min(j + 80, len(c["t"])))
    camera = np.flatnonzero(c["a_camera"][after] < -0.5)
    car = np.flatnonzero((c["a"][after] < -0.7) | (c["brake"][after] > 0))
    k = i + int(np.argmin(c["a_fusion"][i:j + 1]))
    states = Counter(c["state"][i:j + 1][c["applied"][i:j + 1] > 0].astype(int).tolist())
    out.append({"t": c["t"][i], "s": (j - i + 1) * DT_MDL, "v": c["v"][i] * 3.6, "min": c["a_fusion"][k], "camera": c["a_camera"][k], "d": c["d"][k],
                "v_lead": c["v_lead"][k] * 3.6, "d_camera": c["d_camera"][k], "v_camera": c["v_camera"][k] * 3.6, "p": c["p_camera"][k],
                "earlier": camera[0] * DT_MDL if len(camera) else np.nan, "car": car[0] * DT_MDL if len(car) else np.nan,
                "state": states.most_common(1)[0][0] if states else 0})
  return out


def launches(c):
  """Delay of the first go after each standstill."""
  out = []
  stopped = c["v"] < 0.1
  go = {k: (c[f"a_{k}"] > 0.2) & (c[f"stop_{k}"] == 0) for k in ("camera", "fusion")}
  for i, j in groups(stopped, 1):
    if j - i < 20:
      continue
    span = slice(i, min(j + 100, len(c["t"])))
    first = {k: np.flatnonzero(g[span]) for k, g in go.items()}
    if len(first["camera"]) and first["camera"][0] > 5:
      out.append((first["fusion"][0] - first["camera"][0]) * DT_MDL if len(first["fusion"]) else 5.)
  return out


def load(out):
  for path in sorted(Path(out).glob("*.npy")):
    data = np.load(path)
    if len(data) > 60:
      yield path.stem, dict(zip(FIELDS, data[int(STARTUP / DT_MDL):].T, strict=True))


def report(args):
  only = set(args.only.split(",")) if args.only else None
  total = moving = less = applied = errors = 0
  delay, all_events, jerk = [], [], {"camera": [], "fusion": []}
  state = Counter()
  for name, c in load(args.out):
    if only and name.split("-")[0] not in only:
      continue
    m = c["v"] > 0.5
    total += len(m)
    moving += m.sum()
    less += (m & (c["a_fusion"] > c["a_camera"] + 0.3)).sum()
    applied += (c["applied"] > 0).sum()
    errors += (c["error"] > 0).sum()
    state.update(c["state"].astype(int).tolist())
    delay += launches(c)
    all_events += [(name, e) for e in events(c)]
    for k, values in jerk.items():
      values.append((np.diff(c[f"a_{k}"]) / DT_MDL)[m[1:]])
  jerk = {k: np.concatenate(v) for k, v in jerk.items()}
  good = [e for _, e in all_events if not (np.isnan(e["earlier"]) and np.isnan(e["car"]))]
  earlier = np.array([e["earlier"] for _, e in all_events if not np.isnan(e["earlier"])])
  print(f"{total * DT_MDL / 60:.0f} min, radar target used as second lead {100 * applied / total:.1f} %, radar errors {errors}")
  print(f"states {dict(sorted(state.items()))}")
  print(f"brakes more than 0.3 less than today: {100 * less / moving:.3f} % of moving time")
  if delay:
    print(f"launches {len(delay)}: median {np.median(delay):.2f}, p90 {np.percentile(delay, 90):.2f}, max {max(delay):.2f} s")
  print("jerk rms " + ", ".join(f"{k} {np.sqrt(np.mean(v ** 2)):.3f}, p99.9 {np.percentile(abs(v), 99.9):.2f}" for k, v in jerk.items()))
  print(f"extra braking {len(all_events)}, car or camera braked too {len(good)}"
        + (f", before the camera: median {np.median(earlier):.2f}, p75 {np.percentile(earlier, 75):.2f} s" if len(earlier) else ""))
  for name, e in all_events:
    alone = np.isnan(e["earlier"]) and np.isnan(e["car"])
    if args.all or alone:
      columns = (
        f"{'ALONE' if alone else '':5s} {name} t {e['t']:.2f} {e['s']:4.1f} s, {e['v']:3.0f} km/h, {e['min']:5.2f} vs {e['camera']:5.2f}",
        f"state {e['state']}",
        f"radar {e['d']:5.1f} m {e['v_lead']:4.0f} km/h",
        f"camera {e['d_camera']:5.1f} m {e['v_camera']:4.0f} km/h p {e['p']:.2f}",
        f"camera after {e['earlier']:.1f}",
        f"car after {e['car']:.1f}",
      )
      print(", ".join(columns))


@dataclass
class SimulatedCar:
  v: float
  a: float
  queue: list[float]   # accelerations that the car has not reached yet
  ahead: float = 0.    # m, compared with the recording


def closed_loop(args):
  """The car follows the plan. Vehicles keep their recorded motion, and the model's own acceleration is left out."""
  stacks: dict[str, Stack] = {}
  sim: dict[str, SimulatedCar] = {}
  last = None
  minimum = {}
  for sm, radar, cp, _ in ticks(args.rlog, args.bus):
    t, cs = sm.logMonoTime["modelV2"] * 1e-9, sm["carState"]
    if not stacks:
      stacks = {k: Stack(cp, cs) for k in ("camera", "fusion")}
    dt = 0. if last is None else t - last
    last = t
    if not sim or t < args.start:
      sim = {k: SimulatedCar(cs.vEgo, cs.aEgo, [cs.aEgo] * 6) for k in stacks}
    line = [f"{t:.2f} recorded {cs.vEgo * 3.6:5.1f} km/h{' brake' if cs.brakePressed else ''}"]
    for name, stack in stacks.items():
      s = sim[name]
      if t >= args.start:
        s.a += (s.queue.pop(0) - s.a) * min(dt / 0.15, 1.)
        v = max(s.v + s.a * dt, 0.)
        s.ahead += dt * ((v + s.v) / 2. - cs.vEgo)
        s.v = v
      model = sm["modelV2"].as_builder()
      model.action.desiredAcceleration = 2.
      model.action.shouldStop = False
      for lead in model.leadsV3:
        lead.x = [x - s.ahead for x in lead.x]
      points = []
      for p in radar.points if name == "fusion" else ():
        q = p.as_builder() if hasattr(p, "as_builder") else p.copy()
        q.dRel, q.vRel = p.dRel - s.ahead, p.vRel + cs.vEgo - s.v
        points.append(q)
      own = Messages()
      own.update(sm)
      own.seen, own.recv_frame, own.logMonoTime = sm.seen, sm.recv_frame, sm.logMonoTime
      own["modelV2"] = model.as_reader()
      own["carState"] = CarStateView(cs, vEgo=s.v, aEgo=s.a, standstill=s.v < 0.01)
      a, _ = stack.update(own, points)
      s.queue.append(a if t >= args.start else cs.aEgo)
      gap = radar.points[0].dRel - s.ahead if len(radar.points) else np.nan
      if t >= args.start:
        low = minimum.setdefault(name, [np.inf, np.inf])
        low[0], low[1] = min(low[0], a), np.nanmin([low[1], gap])
      line.append(f"{name} {s.v * 3.6:5.1f} km/h plan {a:5.2f} gap {gap:5.1f}")
    if args.start - 1 <= t <= args.start + args.duration and sm.frame % 5 == 0:
      print(" | ".join(line))
    if t > args.start + args.duration:
      break
  for name, (a, gap) in minimum.items():
    print(f"{name}: hardest braking {a:.2f} m/s^2, smallest gap to the radar target {gap:.1f} m")


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  commands = parser.add_subparsers(required=True)
  p = commands.add_parser("run")
  p.add_argument("segments")
  p.add_argument("out")
  p.add_argument("--only", help="routes (129) or segments (126/20), separated by commas")
  p.add_argument("--bend-mode", type=int, default=0, choices=(0, *LATERAL_ACCEL), help="also slow down for bends, 1 Normal, 2 Aggressive")
  p.add_argument("--jobs", type=int, default=max(multiprocessing.cpu_count() - 1, 1))
  p.set_defaults(func=run)
  p = commands.add_parser("report")
  p.add_argument("out")
  p.add_argument("--only", help="routes, separated by commas")
  p.add_argument("--all", action="store_true", help="also list events where the car or the camera braked too")
  p.set_defaults(func=report)
  p = commands.add_parser("closed-loop")
  p.add_argument("rlog")
  p.add_argument("--start", type=float, required=True, help="log time at which the car starts to follow the plan")
  p.add_argument("--duration", type=float, default=12.)
  p.add_argument("--bus", type=int, default=2)
  p.set_defaults(func=closed_loop)
  arguments = parser.parse_args()
  arguments.func(arguments)
