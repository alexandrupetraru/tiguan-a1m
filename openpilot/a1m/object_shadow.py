"""Receive-only Tiguan diagnostics. No radar publication, lead fusion or controller interface."""
import math
from collections import defaultdict
from dataclasses import dataclass

from opendbc.car.volkswagen.tiguan_objects import MS, ObjectDecoder, Snapshot, Track
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA


@dataclass(frozen=True, slots=True)
class Vision:
  x: float
  y: float
  v_rel: float
  probability: float

  @classmethod
  def from_model(cls, model):
    # First raw prediction from this recording. radarState may already incorporate other inputs.
    if not model.leadsV3 or not model.velocity.x:
      return None
    lead = model.leadsV3[0]
    if not (lead.x and lead.y and lead.v and .5 < lead.prob <= 1):
      return None
    values = (lead.x[0] - RADAR_TO_CAMERA, -lead.y[0], lead.v[0] - model.velocity.x[0])
    return cls(*values, lead.prob) if all(map(math.isfinite, values)) and values[0] > 0 else None


@dataclass(frozen=True, slots=True)
class Sample:
  time_ns: int
  pair: Snapshot | None
  vision: Vision | None
  ego: float | None
  stopped: bool
  active: bool
  code: int | None


def corridor(pair: Snapshot, bank: str) -> list[Track]:
  # Deliberately independent of the ACC range and the vision prediction. This is not a lane model.
  return sorted((t for t in pair.tracks if t.bank == bank and t.point.x > 1 and abs(t.point.y) <= 1.5), key=lambda t: t.point.x)


def range_code(data: bytes) -> int | None:
  if len(data) != 48:
    return None
  raw = (int.from_bytes(data, "little") >> 290) & 1023
  return raw if 3 <= raw < 1000 else None


class Shadow:
  def __init__(self, harness: str):
    self.decoder = ObjectDecoder({"camera": 0, "gateway": 2}[harness])
    self.stats: defaultdict[str, float] = defaultdict(int, segments=1)
    self.state: tuple[int, float | None, bool] = (-1, None, False)
    self.control = (-1, False)
    self.model: tuple[int, Vision | None] = (-1, None)
    self._runs: set[int] = set()

  def sample(self, now: int, code: int | None = None) -> Sample:
    ts, speed, stopped = self.state
    if not 0 <= now - ts < 100 * MS:
      speed, stopped = None, False
    tc, active = self.control
    tm, vision = self.model
    return Sample(now, self.decoder.latest(now), vision if 0 <= now - tm < 150 * MS else None,
                  speed, stopped, active and 0 <= now - tc < 100 * MS, code)

  def on_pair(self, pair: Snapshot) -> None:
    s = self.sample(pair.time_ns)
    self.stats["pairs"] += 1
    self.stats["records"] += len(pair.tracks)
    self.stats["empty_pairs"] += not pair.tracks
    for t in pair.tracks:
      self.stats["runs"] += t.generation not in self._runs
    self._runs = {t.generation for t in pair.tracks}
    if s.vision is None:
      return
    self.stats["vision_pairs"] += 1
    self.stats["vision_empty"] += not pair.tracks
    for bank in ("A", "B"):
      objects = corridor(pair, bank)
      if not objects:
        continue
      p = objects[0].point
      self.stats[f"{bank}_vision"] += 1
      self.stats[f"{bank}_vision_multiple"] += len(objects) > 1
      self.stats[f"{bank}_vision_abs_x_m"] += abs(p.x - s.vision.x)
      self.stats[f"{bank}_vision_abs_y_m"] += abs(p.y - s.vision.y)
      self.stats[f"{bank}_vision_abs_center_x_m"] += abs(p.center[0] - s.vision.x)
      if s.ego is not None:
        self.stats[f"{bank}_velocity"] += 1
        self.stats[f"{bank}_abs_v_rel_mps"] += abs(p.vx - s.ego - s.vision.v_rel)

  def on_acc(self, now: int, data: bytes) -> Sample:
    s = self.sample(now, range_code(data))
    self.stats["acc_ticks"] += 1
    if s.code is None or s.ego is None:
      return s
    groups = ["range"]
    if s.ego > 1:
      groups.append("moving")
      if s.active:
        groups.append("active_moving")
    if s.stopped:
      groups.append("stopped")
    candidates = {bank: corridor(s.pair, bank) for bank in ("A", "B")} if s.pair is not None else {}
    for group in groups:
      self.stats[group] += 1
      if s.pair is None:
        self.stats[group + "_unavailable"] += 1
        continue
      self.stats[group + "_paired"] += 1
      self.stats[group + "_empty"] += not s.pair.tracks
      self.stats[group + "_vision"] += s.vision is not None
      self.stats[group + "_corridor"] += any(candidates.values())
      for bank, objects in candidates.items():
        if not objects:
          continue
        p = objects[0].point
        key = f"{group}_{bank}"
        self.stats[key] += 1
        self.stats[key + "_multiple"] += len(objects) > 1
        for label, scale in (("017", .17), ("020", .20)):
          self.stats[f"{key}_abs_{label}_m"] += abs(p.x - s.code * scale)
    return s
