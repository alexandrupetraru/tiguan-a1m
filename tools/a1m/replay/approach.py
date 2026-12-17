"""Offline cross-checks for the Tiguan's candidate object velocities. No target selection."""
from collections import Counter, deque
from dataclasses import dataclass
import math

from opendbc.car.volkswagen.tiguan_objects import MS
from openpilot.a1m.object_shadow import Sample


@dataclass(frozen=True)
class Motion:
  bank: str
  x: float
  y: float
  range_rate: float
  inferred_rate: float


class ApproachAudit:
  """Bounded, trailing windows. One instance per segment, one sample per decoded pair."""

  def __init__(self):
    self.history = {}
    self.stats = Counter()

  def observe(self, sample: Sample) -> list[Motion]:
    now, pair, ego = sample.time_ns, sample.pair, sample.ego
    if pair is None or pair.time_ns != now or ego is None or not math.isfinite(ego):
      self.history.clear()
      return []
    current = {}
    reports = []
    for track in pair.tracks:
      p = track.point
      if not all(map(math.isfinite, (p.x, p.y, p.vx))):
        continue
      key = track.bank, track.generation, p.local_id, p.reference
      window = self.history.get(key)
      if not window or not 15 * MS <= now - window[-1][0] <= 85 * MS:
        window = deque(maxlen=11)
      window.append((now, p.x, p.vx, ego))
      current[key] = window
      dt = now - window[0][0]
      if len(window) < 11 or dt < 400 * MS:
        continue
      avg_ego = sum(row[3] for row in window) / len(window)
      if avg_ego <= 1:
        continue
      vx = sum(row[2] for row in window) / len(window)
      slope = (p.x - window[0][1]) * 1e9 / dt
      rate = vx - avg_ego
      self.stats[f"{track.bank}_windows"] += 1
      self.stats[f"{track.bank}_ground_closer"] += int(abs(slope - rate) < abs(slope - vx))
      if abs(slope - rate) > 1:
        self.stats[f"{track.bank}_inconsistent"] += 1
        continue
      reports.append(Motion(track.bank, p.x, p.y, slope, rate))
    self.history = current
    # Deliberately keep conflicts. Similar X and speed cannot establish a shared
    # object or lane. These bins are for finding replay examples, never fusion.
    for a in reports:
      if a.bank != "A" or a.x <= 1 or a.range_rate >= -3:
        continue
      for b in reports:
        if b.bank != "B" or b.x <= 1 or b.range_rate >= -3 or abs(a.x - b.x) > 3 or abs(a.range_rate - b.range_rate) > 1:
          continue
        self.stats["closing_comparisons"] += 1
        if abs(a.y - b.y) > 1.5:
          self.stats["lateral_conflicts"] += 1
        if sample.vision is None:
          self.stats["without_vision"] += 1
        elif sample.vision.v_rel - max(a.range_rate, b.range_rate) > 3:
          self.stats["vision_closing_slower"] += 1
          self.stats["slower_with_lateral_conflict"] += int(abs(a.y - b.y) > 1.5)
    return reports
