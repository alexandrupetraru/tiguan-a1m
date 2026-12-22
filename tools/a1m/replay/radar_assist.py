"""Replay the archived A1M radar-assist fusion (eb6469c20) against saved routes offline."""

import argparse
import json
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.lead_observer import ACC_LEAD_ADDR, ACC_LEAD_STALE_S
from opendbc.car.volkswagen.tiguan import apply_manual_profile
from opendbc.car.volkswagen.values import CAR, DBC, CanBus
from openpilot.a1m.radar_assist.tracking import EvidenceTracker
from openpilot.cereal import messaging
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.tools.lib.logreader import LogReader
from tools.a1m.replay.legacy_radar import Mode, PlannerAssist, RadarAssist

WEATHER_NS = 1_000_000_000


class ReplayParams:
  def __init__(self, mode):
    self.mode = mode

  def get(self, key):
    return self.mode


class ReplaySM:
  def __init__(self, model, evidence, now):
    self.services = ["modelV2", "carState", "radarTracks", "customReserved0"]
    self.data = {"modelV2": model, "customReserved0": evidence}
    self.seen = {"customReserved0": True}
    self.valid = {"customReserved0": True}
    self.logMonoTime = {"modelV2": now, "customReserved0": now}

  def __getitem__(self, key):
    return self.data[key]


class ReplayRadarD:
  def __init__(self):
    self.ready = True
    self.v_ego = 0.0
    self.lead_prob_filters = [FirstOrderFilter(0.0, 0.2, DT_MDL), FirstOrderFilter(0.0, 0.2, DT_MDL)]
    self.radar_state = messaging.new_message("radarState").radarState


class ReplayPlannerSM:
  def __init__(self, lead):
    self._lead = lead

  def __getitem__(self, key):
    if key != "radarState":
      raise KeyError(key)
    return SimpleNamespace(leadOne=self._lead)


def replay_segment(path: Path) -> tuple[Counter, list[dict]]:
  fp = gen_empty_fingerprint()
  cp = CarInterface.get_params(CAR.VOLKSWAGEN_TIGUAN_MK3, fp, [], True, False, False)
  apply_manual_profile(cp, 2, True)
  ext = CANParser(DBC[cp.carFingerprint][Bus.pt], [("ACC_19", float("nan"))], CanBus(cp).ext)
  pt = CANParser(DBC[cp.carFingerprint][Bus.pt], [("Licht_hinten_01", float("nan")), ("Gateway_72", float("nan"))], CanBus(cp).pt)

  stats = Counter(segments=1)
  episodes = []
  tracker = EvidenceTracker()
  radar = ReplayRadarD()
  assist = RadarAssist(cp, ReplayParams(int(Mode.ASSIST)))
  planner = PlannerAssist(cp, ReplayParams(int(Mode.ASSIST)))
  v_ego = 0.0
  last_acc = 0
  last_state = None
  episode = None

  for m in LogReader(str(path), sort_by_time=True):
    now = int(m.logMonoTime)
    kind = m.which()
    if kind == "carState":
      v_ego = float(m.carState.vEgo)
    elif kind == "can":
      frames = [(int(f.address), bytes(f.dat), int(f.src)) for f in m.can]
      updated_ext = ext.update([(now, frames)]) if frames else set()
      if frames:
        pt.update([(now, frames)])
      if ACC_LEAD_ADDR in updated_ext:
        t = ext.ts_nanos["ACC_19"]["Lead_Distance"] * 1e-9
        tracker.update(t, ext.vl["ACC_19"]["Lead_Distance"], v_ego)
        last_acc = now
        stats["acc_frames"] += 1
    elif kind == "modelV2":
      if now - last_acc > ACC_LEAD_STALE_S * 1e9:
        tracker.mark_stale()
      ev = tracker.evidence
      fog_ts = pt.ts_nanos["Licht_hinten_01"].get("LH_Nebelschluss_aktiv", 0)
      wiper_ts = pt.ts_nanos["Gateway_72"].get("Wischer_vorne_aktiv", 0)
      ev.rear_fog = 0 <= now - fog_ts <= WEATHER_NS and bool(pt.vl["Licht_hinten_01"]["LH_Nebelschluss_aktiv"])
      ev.wipers = 0 <= now - wiper_ts <= WEATHER_NS and bool(pt.vl["Gateway_72"]["Wischer_vorne_aktiv"])
      ev.can_valid = bool(ext.can_valid)

      lead = m.modelV2.leadsV3[0] if len(m.modelV2.leadsV3) else None
      prob = float(lead.prob) if lead is not None else 0.0
      filt = radar.lead_prob_filters[0]
      if prob > filt.x:
        filt.x = prob
      else:
        filt.update(prob)
      radar.v_ego = v_ego
      radar.radar_state = messaging.new_message("radarState").radarState
      sm = ReplaySM(
        m.modelV2,
        SimpleNamespace(
          present=ev.present,
          canValid=ev.can_valid,
          trackId=ev.track_id,
          dRel=ev.d_rel,
          vRel=ev.v_rel,
          trackAge=ev.track_age,
          movingFor=ev.moving_for,
          radarTimeNs=ev.radar_time_ns,
          rearFog=ev.rear_fog,
          wipers=ev.wipers,
        ),
        now,
      )
      assist.update(radar, sm)
      state = assist.status["state"]
      stats["model_ticks"] += 1
      stats[f"state_{state}"] += 1
      if state == 2:
        stats["matched"] += 1
        if radar.radar_state.leadOne.dRel > (lead.x[0] - RADAR_TO_CAMERA) + 1e-3:
          stats["matched_less_cautious_distance"] += 1
      elif state == 3:
        stats["bridged"] += 1
      elif state == 4:
        stats["radar_only"] += 1
        if assist.status["fusedDRel"] < 50.0:
          stats["radar_only_under_50m"] += 1
        stats["radar_only_fog"] += int(bool(ev.rear_fog))
        stats["radar_only_wipers"] += int(bool(ev.wipers))
        stats["radar_only_far"] += int(float(ev.d_rel) >= 80.0)

      limited = planner.update(ReplayPlannerSM(radar.radar_state.leadOne))
      stats["planner_limited"] += int(limited)
      stats["planner_limited_or_vision"] += int(limited)

      if state != last_state:
        if episode is not None:
          episode["ticks"] = stats["_state_ticks"]
          episodes.append(episode)
        episode = (
          None
          if state in (0, 1)
          else {
            "segment": path.parent.name,
            "time_s": round(now * 1e-9, 2),
            "state": state,
            "ticks": 0,
            "min_d_rel": float(ev.d_rel),
            "max_d_rel": float(ev.d_rel),
            "min_v_rel": float(ev.v_rel),
            "max_v_rel": float(ev.v_rel),
            "fog": bool(ev.rear_fog),
            "wipers": bool(ev.wipers),
          }
        )
        stats["_state_ticks"] = 0
        last_state = state
      elif episode is not None:
        episode["min_d_rel"] = min(episode["min_d_rel"], float(ev.d_rel))
        episode["max_d_rel"] = max(episode["max_d_rel"], float(ev.d_rel))
        episode["min_v_rel"] = min(episode["min_v_rel"], float(ev.v_rel))
        episode["max_v_rel"] = max(episode["max_v_rel"], float(ev.v_rel))
        episode["fog"] = episode["fog"] or bool(ev.rear_fog)
        episode["wipers"] = episode["wipers"] or bool(ev.wipers)
      stats["_state_ticks"] += 1

  if episode is not None:
    episode["ticks"] = stats.pop("_state_ticks", 0)
    episodes.append(episode)
  stats.pop("_state_ticks", None)
  return stats, episodes


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("paths", nargs="+", type=Path)
  parser.add_argument("--output", type=Path)
  parser.add_argument("--quiet", action="store_true")
  args = parser.parse_args()
  total = Counter()
  episodes = []
  for path in sorted(args.paths):
    stats, found = replay_segment(path)
    total.update(stats)
    episodes.extend(found)
    if not args.quiet:
      print(json.dumps({"path": str(path), "stats": dict(stats)}), flush=True)
  result = {"totals": dict(total), "episodes": episodes}
  if args.output:
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
  if not args.quiet:
    print(json.dumps(result, indent=2, sort_keys=True))
  else:
    print(json.dumps(result["totals"], indent=2, sort_keys=True))
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
