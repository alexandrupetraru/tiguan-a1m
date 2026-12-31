#!/usr/bin/env python3
"""Offline check of the bend slowdown and its warning with the code that runs in the car.

  bends.py <segments.csv> [--mode 1|2] [--only 129] [--list]     columns: route, segment, rlog

The road and the model's view of it are the recorded ones, matched by position. The simulated car drives at the recorded
speed, but slower where BendSpeed asks for it. Lateral acceleration is the measured curvature times the speed squared.
"""
import argparse
import csv
import multiprocessing
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from openpilot.a1m.bend_alert import BendWarning, needed_lateral_accel
from openpilot.selfdrive.controls.lib.bend_speed import LATERAL_ACCEL, LATERAL_ACCEL_WARNING, BendSpeed, path_curvature
from tools.a1m.replay.fusion import read

FIELDS = ("t", "v", "yaw_rate", "gas", "brake", "lat", "long", "requested", "a", "pressed")
STEP = 0.05
CRAWL = 1.5        # m/s, below this the recording is followed as it is
DELAY = 6          # steps until the car reacts, plus LAG
LAG = 0.25         # s
SMOOTH = 7         # samples of the yaw rate
TURN = 0.15        # m/s^2, smaller changes of the request are not felt


def extract(row):
  """20 Hz arrays of one segment: state, distance along the model's path and its curvature."""
  state, distance, curvature = [], [], []
  cs = None
  lat = long = False
  requested = 0.
  for e in read(row["rlog"]):
    which = e.which()
    if which == "carState":
      cs = e.carState
    elif which == "carControl":
      lat, long = e.carControl.latActive, e.carControl.longActive
    elif which == "controlsState":
      requested = e.controlsState.desiredCurvature
    elif which == "modelV2" and cs is not None:
      d, k = path_curvature(e.modelV2)
      if len(d) == 33:
        state.append((e.logMonoTime * 1e-9, cs.vEgo, cs.yawRate, cs.gasPressed, cs.brakePressed, lat, long, requested, cs.aEgo, cs.steeringPressed))
        distance.append(d)
        curvature.append(k)
  return row["route"], int(row["segment"]), np.array(state, dtype=float).reshape(-1, len(FIELDS)), np.array(distance), np.array(curvature)


def groups(mask, gap):
  i = np.flatnonzero(mask)
  if not len(i):
    return []
  cut = np.flatnonzero(np.diff(i) > gap)
  return list(zip(i[np.r_[0, cut + 1]], i[np.r_[cut, len(i) - 1]], strict=True))


def turns(x, size=TURN):
  """How often x changes its direction by more than size."""
  n, up, low, high = 0, None, x[0], x[0]
  for value in x:
    low, high = min(low, value), max(high, value)
    if up is not False and value < high - size:
      n, up, low, high = n + 1, False, value, value
    elif up is not True and value > low + size:
      n, up, low, high = n + 1, True, value, value
  return n


def simulate(job):
  name, state, distance, curvature, mode = job
  c = dict(zip(FIELDS, state.T, strict=True))
  dt = np.clip(np.diff(c["t"], prepend=c["t"][0]), 0., .2)
  position = np.cumsum(c["v"] * dt)
  yaw_rate = np.convolve(np.pad(c["yaw_rate"], SMOOTH // 2, "edge"), np.ones(SMOOTH) / SMOOTH, "valid")
  road = np.where(c["v"] > 2., np.abs(yaw_rate) / np.maximum(c["v"], 2.), 0.)
  recorded_accel = np.gradient(c["v"], STEP)
  n = len(position)

  bend = BendSpeed(LATERAL_ACCEL[mode])
  warnings = {"recorded": BendWarning(), "simulated": BendWarning()}
  speed, asked, decided = np.full(n, np.nan), np.zeros(n), [[]]
  warned = {k: [] for k in warnings}
  for i in range(n):  # the warning at the recorded speed, whoever controlled it
    if c["lat"][i] and warnings["recorded"].update(needed_lateral_accel(distance[i], curvature[i], c["v"][i], c["a"][i], c["requested"][i])):
      warned["recorded"].append(i)
    elif not c["lat"][i]:
      warnings["recorded"].reset()

  x, v, a, plan, queue = position[0], c["v"][0], 0., 0., [0.] * DELAY
  while x < position[-1] - 1.:
    i = min(max(int(np.searchsorted(position, x, side="right")) - 1, 0), n - 1)
    if c["v"][i] < CRAWL:
      j = i
      while j < n and c["v"][j] < CRAWL:
        j += 1
      speed[i:j] = c["v"][i:j]
      if j >= n:
        break
      x, v, a, plan, queue = position[j] + 1e-3, c["v"][j], 0., 0., [0.] * DELAY
      bend.reset()
      continue
    follow = float(np.clip((c["v"][i] - v) * .8 + recorded_accel[i], -3.5, 1.2))
    limit = bend.update(distance[i], curvature[i], v, bool(c["gas"][i]), plan)
    plan = follow if limit is None else min(follow, limit)
    if limit is not None and limit < follow:
      asked[i] = min(asked[i], limit)
      decided[-1].append(limit)
    elif decided[-1]:
      decided.append([])
    if c["lat"][i] and warnings["simulated"].update(needed_lateral_accel(distance[i], curvature[i], v, plan, c["requested"][i])):
      warned["simulated"].append(i)
    queue.append(plan)
    a += (queue.pop(0) - a) * min(STEP / LAG, 1.)
    v = max(v + a * STEP, 1.)
    x += v * STEP
    speed[i] = v
  known = np.isfinite(speed)
  if known.sum() < 50:
    return None
  speed = np.interp(np.arange(n), np.flatnonzero(known), speed[known])

  before, after = road * c["v"] ** 2, road * speed ** 2
  bends = []
  for i, j in groups((before >= LATERAL_ACCEL_WARNING - .2) & (c["v"] > 5.), 20):
    if j - i >= 6:
      s, early = slice(i, j + 1), slice(max(i - 60, 0), j + 1)
      peak = i + int(np.argmax(after[s]))
      pulled = c["pressed"][max(peak - 5, 0):peak + 6].any()  # the driver may be tightening the bend
      bends.append({"name": name, "t": c["t"][i], "before": before[s].max(), "after": after[s].max(), "v": c["v"][s].max() * 3.6,
                    "v_after": speed[s].max() * 3.6, "auto": bool(c["long"][s].all() and c["lat"][s].all() and not (c["gas"][early].any() or pulled)),
                    "brake": -asked[max(i - 120, 0):j + 1].min(), "warned": any(i - 100 <= w <= j for w in warned["simulated"])})
  slowdowns = groups((asked < -.3) & (speed < c["v"] - .3), 20)
  needless = 0
  for i, j in slowdowns:
    s = slice(i, min(j + 60, n))
    needless += before[s].max() < .85 * LATERAL_ACCEL[mode] and (c["v"][s] - speed[s]).max() > 1.
  moving = c["v"] > CRAWL
  decided = [d for d in decided if len(d) * STEP >= 1.]
  return {"bends": bends, "slowdowns": len(slowdowns), "needless": needless, "hours": dt.sum() / 3600.,
          "turns": sum(turns(d) for d in decided), "decided": sum(map(len, decided)) * STEP,
          "steering": float((dt * c["lat"]).sum() / 3600.), "lost": float((dt[moving] * (c["v"][moving] / speed[moving] - 1.)).sum()),
          "warned": {k: len(w) for k, w in warned.items()}}


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("segments")
  parser.add_argument("--mode", type=int, choices=sorted(LATERAL_ACCEL), help="1 Normal, 2 Aggressive. Both if left out")
  parser.add_argument("--only", help="ends of route names, separated by commas")
  parser.add_argument("--list", action="store_true", help="every bend")
  parser.add_argument("--jobs", type=int, default=max(multiprocessing.cpu_count() - 1, 1))
  args = parser.parse_args()
  with open(args.segments) as f:
    rows = [r for r in csv.DictReader(f) if r["rlog"]]
  if args.only:
    rows = [r for r in rows if any(r["route"].split("--")[0].endswith(x) for x in args.only.split(","))]

  with ProcessPoolExecutor(args.jobs) as pool:
    routes = defaultdict(list)
    for route, segment, *data in pool.map(extract, rows, chunksize=4):
      if len(data[0]):
        routes[route].append((segment, *data))
    drives = []
    for route, parts in routes.items():
      parts.sort(key=lambda p: p[0])
      start = 0
      for i in range(1, len(parts) + 1):  # join segments without a gap between them
        if i == len(parts) or not 0. < parts[i][1][0, 0] - parts[i - 1][1][-1, 0] < .3:
          drives.append((route.split("--")[0][-3:], *(np.concatenate([p[k] for p in parts[start:i]]) for k in (1, 2, 3))))
          start = i

    for mode in (args.mode,) if args.mode else sorted(LATERAL_ACCEL):
      done = [r for r in pool.map(simulate, [(*d, mode) for d in drives if len(d[1]) > 200]) if r is not None]
      bends = [b for r in done for b in r["bends"]]
      hours = sum(r["hours"] for r in done)
      print(f"mode {mode}, {LATERAL_ACCEL[mode]} m/s2, {hours:.1f} h")
      for title, auto in (("AutoSpeed in control", True), ("driver on the pedals or steering", False)):
        chosen = [b for b in bends if b["auto"] == auto]
        before, after = (np.array([b[k] for b in chosen]) for k in ("before", "after"))
        if len(chosen):
          print(f"  {title}: {len(chosen)} bends, {LATERAL_ACCEL_WARNING} or more {(before >= LATERAL_ACCEL_WARNING).sum()} -> "
                + f"{(after >= LATERAL_ACCEL_WARNING).sum()}, highest {before.max():.2f} -> {after.max():.2f}, "
                + f"slower by {np.median([b['v'] - b['v_after'] for b in chosen]):.0f} km/h (up to {max(b['v'] - b['v_after'] for b in chosen):.0f}), "
                + f"braking median {np.median([b['brake'] for b in chosen]):.1f}, up to {max(b['brake'] for b in chosen):.1f}")
      steering = sum(r["steering"] for r in done)
      print(f"  slowdowns {sum(r['slowdowns'] for r in done) / hours:.0f} per hour, needless {sum(r['needless'] for r in done)}, "
            + f"{sum(r['lost'] for r in done) / hours:.0f} s longer per hour")
      print(f"  the request changes its direction {10. * sum(r['turns'] for r in done) / max(sum(r['decided'] for r in done), 1.):.1f} times in 10 s "
            + "while a bend decides the speed")
      print(f"  warnings in {steering:.1f} h of steering: {sum(r['warned']['recorded'] for r in done)} at the recorded speed, "
            + f"{sum(r['warned']['simulated'] for r in done)} with the slowdown")
      for b in sorted(bends, key=lambda b: -b["after"]) if args.list else ():
        print(f"    {b['name']} t {b['t']:.0f}  {b['v']:.0f} -> {b['v_after']:.0f} km/h, {b['before']:.2f} -> {b['after']:.2f} m/s2, "
              + f"braking {b['brake']:.1f}, {'AutoSpeed' if b['auto'] else 'driver'}{', warned' if b['warned'] else ''}")


if __name__ == "__main__":
  main()
