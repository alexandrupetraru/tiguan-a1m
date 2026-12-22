"""Audit shoulder passes and simulate overtaking a half-in-lane car with the archived Assist mode (eb6469c20) offline."""

import argparse
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from opendbc.car import structs
from openpilot.a1m.radar_assist.tracking import EvidenceTracker
from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RadarD
from tools.a1m.replay.legacy_controls import LegacyLongitudinalPlanner, LegacyRadarD
from tools.a1m.replay.legacy_radar import Mode, PlannerAssist, RadarAssist
from tools.a1m.replay.radar_assist_modes import (
  PlannerSM,
  ReplayParams,
  ReplayRadarSM,
  RouteSimulation,
  discover,
  replay_cp,
)


class ShoulderRouteSimulation(RouteSimulation):
  def __init__(self, route, segments):
    super().__init__(route, segments)
    self.lateral_records = []

  def _record_model(self, now, model):
    super()._record_model(now, model)
    rt = self.runtimes[Mode.ASSIST]
    status = rt.radar.assist.status
    if not status["applied"] or status["state"] != 2:
      return
    lead = rt.radar.radar_state.leadOne
    y_rel = float(lead.yRel)
    if abs(y_rel) < 0.8 or float(lead.dRel) > 45.0:
      return
    off = self.runtimes[Mode.OFF].plan
    assist = self.runtimes[Mode.ASSIST].plan
    if off is None or assist is None:
      return
    cs = self.latest.get("carState")
    self.lateral_records.append(
      {
        "segment": self.current_segment,
        "time_s": round(now * 1e-9, 3),
        "track_id": int(lead.radarTrackId),
        "y_rel": y_rel,
        "d_rel": float(lead.dRel),
        "v_rel": float(lead.vRel),
        "v_ego": float(cs.vEgo) if cs is not None else 0.0,
        "active": self._is_active(now),
        "off_a": float(off["a"]),
        "assist_a": float(assist["a"]),
        "off_stop": bool(off["stop"]),
        "assist_stop": bool(assist["stop"]),
      }
    )

  def result(self):
    result = super().result()
    result["lateral_records"] = self.lateral_records
    return result


def route_worker(item):
  route, segments = item
  result = ShoulderRouteSimulation(route, segments).run()
  print(f"{route}: lateral_records={len(result['lateral_records'])}", flush=True)
  return result


def group_episodes(results):
  episodes = []
  for result in results:
    records = sorted(result["lateral_records"], key=lambda r: (r["segment"], r["time_s"]))
    current = None
    for record in records:
      candidate = abs(record["y_rel"]) >= 1.0 and record["d_rel"] <= 35.0 and record["v_ego"] > 2.0
      contiguous = (
        current is not None
        and record["segment"] == current["segment"]
        and record["track_id"] == current["track_id"]
        and 0.0 <= record["time_s"] - current["end_s"] <= 0.2
      )
      if not candidate:
        current = None
        continue
      if not contiguous:
        current = {
          "route": result["route"],
          "segment": record["segment"],
          "track_id": record["track_id"],
          "start_s": record["time_s"],
          "end_s": record["time_s"],
          "samples": [],
        }
        episodes.append(current)
      current["end_s"] = record["time_s"]
      current["samples"].append(record)

  summary = []
  for episode in episodes:
    samples = episode.pop("samples")
    deltas = [sample["off_a"] - sample["assist_a"] for sample in samples]
    episode.update(
      {
        "duration_s": round(episode["end_s"] - episode["start_s"], 3),
        "frames": len(samples),
        "active_frames": sum(sample["active"] for sample in samples),
        "y_min": min(sample["y_rel"] for sample in samples),
        "y_max": max(sample["y_rel"] for sample in samples),
        "d_start": samples[0]["d_rel"],
        "d_min": min(sample["d_rel"] for sample in samples),
        "d_end": samples[-1]["d_rel"],
        "v_ego_max": max(sample["v_ego"] for sample in samples),
        "off_min": min(sample["off_a"] for sample in samples),
        "assist_min": min(sample["assist_a"] for sample in samples),
        "max_extra_braking": max(deltas),
        "extra_braking_integral": sum(max(0.0, delta) for delta in deltas) * 0.05,
        "max_less_cautious": max(-delta for delta in deltas),
        "stop_added": sum(sample["assist_stop"] and not sample["off_stop"] for sample in samples),
      }
    )
    summary.append(episode)
  return sorted(summary, key=lambda e: e["max_extra_braking"], reverse=True)


def lateral_bins(results):
  bins = ((0.8, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, 100.0))
  output = {}
  for low, high in bins:
    records = [record for result in results for record in result["lateral_records"] if low <= abs(record["y_rel"]) < high]
    deltas = [record["off_a"] - record["assist_a"] for record in records]
    output[f"{low:.1f}-{high:.1f}"] = {
      "frames": len(records),
      "active_frames": sum(record["active"] for record in records),
      "mean_extra_braking": sum(deltas) / len(deltas) if deltas else 0.0,
      "max_extra_braking": max(deltas, default=0.0),
      "max_less_cautious": max((-d for d in deltas), default=0.0),
      "more_cautious_frames": sum(delta > 0.01 for delta in deltas),
    }
  return output


def make_model(ego: float, distance: float, y_rel: float, lead_speed: float, probability: float):
  msg = messaging.new_message("modelV2")
  model = msg.modelV2
  x = np.linspace(0.0, 200.0, 33)
  model.position.x = x.tolist()
  model.position.y = [0.0] * len(x)
  model.position.z = [0.0] * len(x)
  model.position.t = (x / ego).tolist()
  model.velocity.x = [ego] * len(x)
  model.velocity.y = [0.0] * len(x)
  model.velocity.z = [0.0] * len(x)
  model.action.desiredAcceleration = 0.5
  model.action.shouldStop = False
  leads = model.init("leadsV3", 3)
  lead = leads[0]
  lead.prob = probability
  lead.x = [distance + 1.52] * 6
  lead.y = [-y_rel] * 6
  lead.v = [lead_speed] * 6
  lead.a = [0.0] * 6
  lead.xStd = [2.0] * 6
  lead.yStd = [0.8] * 6
  lead.vStd = [1.0] * 6
  lead.aStd = [1.0] * 6
  for other in list(leads)[1:]:
    other.prob = 0.0
  return msg


def make_car_state(ego: float):
  msg = messaging.new_message("carState")
  state = msg.carState
  state.vEgo = ego
  state.aEgo = 0.0
  state.vCruise = 60.0
  state.standstill = False
  state.brakePressed = False
  state.gasPressed = False
  state.canValid = True
  state.cruiseState.available = True
  state.cruiseState.enabled = True
  state.cruiseState.standstill = False
  return msg


def synthetic_case(cp, *, distance: float, lead_speed: float, y_rel: float, probability: float, radar_bias: float = 0.0, duration: float = 4.0):
  ego = 8.0
  off_radar = RadarD(cp.radarDelay)
  assist_radar = LegacyRadarD(cp.radarDelay, RadarAssist(cp, ReplayParams(Mode.ASSIST)))
  off_planner = LongitudinalPlanner(cp)
  assist_planner = LegacyLongitudinalPlanner(cp, PlannerAssist(cp, ReplayParams(Mode.ASSIST)))
  tracker = EvidenceTracker()
  next_acc = 0.0
  samples = []

  for index in range(int(duration / 0.05)):
    t = index * 0.05
    d_rel = max(1.0, distance + (lead_speed - ego) * t)
    if t + 1e-9 >= next_acc:
      tracker.update(t, d_rel + 2.5 + radar_bias, ego)
      next_acc += 0.06
    model = make_model(ego, d_rel, y_rel, lead_speed, probability)
    car_state = make_car_state(ego)
    model_reader = model.as_reader().modelV2
    car_reader = car_state.as_reader().carState
    ev = tracker.evidence
    ev.can_valid = True
    evidence = SimpleNamespace(
      present=ev.present,
      fresh=ev.fresh,
      canValid=True,
      trackId=ev.track_id,
      dRel=ev.d_rel,
      vRel=ev.v_rel,
      trackAge=ev.track_age,
      movingFor=ev.moving_for,
      radarTimeNs=ev.radar_time_ns,
      rearFog=False,
      wipers=False,
    )
    now = index * 50_000_000
    radar_sm = ReplayRadarSM(
      ["modelV2", "carState", "radarTracks", "customReserved0"],
      {"modelV2": model_reader, "carState": car_reader, "customReserved0": evidence},
      {"modelV2": now, "carState": now, "customReserved0": now},
      index,
    )
    off_radar.update(radar_sm, structs.RadarData())
    assist_radar.update(radar_sm, structs.RadarData())
    controls = log.ControlsState.new_message(longControlState="pid", forceDecel=False)
    selfdrive = log.SelfdriveState.new_message(personality="standard")
    data = {
      "carState": car_reader,
      "modelV2": model_reader,
      "vehicleParameters": SimpleNamespace(roll=0.0),
      "controlsState": controls,
      "selfdriveState": selfdrive,
    }
    off_planner.update(PlannerSM(data | {"radarState": off_radar.radar_state}))
    assist_planner.update(PlannerSM(data | {"radarState": assist_radar.radar_state}))
    samples.append(
      {
        "t": t,
        "off_a": float(off_planner.output_a_target),
        "assist_a": float(assist_planner.output_a_target),
        "applied": bool(assist_radar.assist.status["applied"]),
        "state": int(assist_radar.assist.status["state"]),
        "off_stop": bool(off_planner.output_should_stop),
        "assist_stop": bool(assist_planner.output_should_stop),
      }
    )

  def first_brake(key):
    return next((sample["t"] for sample in samples if sample[key] < -0.2), None)

  deltas = [sample["off_a"] - sample["assist_a"] for sample in samples]
  return {
    "distance": distance,
    "lead_speed": lead_speed,
    "y_rel": y_rel,
    "camera_probability": probability,
    "radar_bias": radar_bias,
    "off_min": min(sample["off_a"] for sample in samples),
    "assist_min": min(sample["assist_a"] for sample in samples),
    "off_first_brake_s": first_brake("off_a"),
    "assist_first_brake_s": first_brake("assist_a"),
    "max_extra_braking": max(deltas),
    "extra_braking_integral": sum(max(0.0, delta) for delta in deltas) * 0.05,
    "max_less_cautious": max(-delta for delta in deltas),
    "applied_frames": sum(sample["applied"] for sample in samples),
    "states": dict(Counter(sample["state"] for sample in samples)),
    "stop_added": sum(sample["assist_stop"] and not sample["off_stop"] for sample in samples),
  }


def synthetic_suite():
  cp = replay_cp()
  cases = []
  for distance in (15.0, 25.0, 40.0):
    for lead_speed in (0.0, 4.0, 7.0):
      for y_rel in (-0.6, -1.0, -1.4, -1.8, -2.2):
        cases.append(synthetic_case(cp, distance=distance, lead_speed=lead_speed, y_rel=y_rel, probability=0.9))
  for lead_speed in (0.0, 5.0):
    cases.append(synthetic_case(cp, distance=25.0, lead_speed=lead_speed, y_rel=-1.4, probability=0.0))
  return cases


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--root", action="append", type=Path)
  parser.add_argument("--results", type=Path, required=True)
  parser.add_argument("--jobs", type=int, default=4)
  parser.add_argument("--output", type=Path)
  args = parser.parse_args()
  roots = args.root or [Path("/Users/alexandrupetraru/Documents/tiguan-drives")]
  routes, duplicates = discover(roots)
  prior = json.loads(args.results.read_text())
  active_routes = {route["route"] for route in prior["routes"] if route["stats"].get("assist_applied", 0) > 0}
  items = [(route, segments) for route, segments in routes.items() if route in active_routes]
  results = []
  with ProcessPoolExecutor(max_workers=args.jobs) as pool:
    futures = [pool.submit(route_worker, item) for item in items]
    for future in as_completed(futures):
      results.append(future.result())
  results.sort(key=lambda result: result["route"])
  episodes = group_episodes(results)
  output = {
    "duplicate_segments_ignored": duplicates,
    "active_routes_scanned": len(items),
    "lateral_bins": lateral_bins(results),
    "near_edge_episodes": episodes,
    "synthetic_cases": synthetic_suite(),
  }
  if args.output:
    args.output.write_text(json.dumps(output, indent=2, sort_keys=True) + "\n")
  print(
    json.dumps(
      {
        "active_routes_scanned": len(items),
        "lateral_bins": output["lateral_bins"],
        "near_edge_episode_count": len(episodes),
        "top_episodes": episodes[:10],
        "synthetic_max_extra_braking": max(case["max_extra_braking"] for case in output["synthetic_cases"]),
      },
      indent=2,
      sort_keys=True,
    )
  )
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
