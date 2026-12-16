"""Offline Tiguan coverage audit. Keep historical predictions separate from camera input availability."""
import argparse
import itertools
import json
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict, deque
from pathlib import Path

from opendbc.car.volkswagen.lead_observer import ACC_LEAD_ADDR
from opendbc.car.volkswagen.tiguan_objects import MS
from openpilot.a1m.object_shadow import Sample, corridor, range_code
from tools.a1m.replay.objects import replay

# These four neighbours shared the object-list counter and cadence in the audit.
# Agreement checks message delivery only. The contents and health semantics are unknown.
COMPANIONS = {0xAF95405: 20, 0xAF95406: 20, 0xAF9540E: 64, 0xAF9540F: 64}
SCALES = (0.17, 0.20)
DISTANCE_BANDS = ("under_10", "10_to_60", "60_to_100", "100_plus")


class Inventory:
  def __init__(self, harness: str):
    self.bus = {"camera": 0, "gateway": 2}[harness]
    self.first: int | None = None
    self.media = Counter()
    self.thumbnails: list[int] = []
    self.companions: defaultdict[tuple[int, int], list[int]] = defaultdict(list)
    self.display: defaultdict[int, deque[tuple[int, int, int]]] = defaultdict(deque)

  def observe(self, event):
    k = event.which()
    now = event.logMonoTime
    if k == "can" and self.first is None:
      self.first = now
    if not event.valid:
      return
    if k == "can":
      for c in event.can:
        addr = c.address
        if addr in COMPANIONS and c.src == self.bus and len(c.dat) == COMPANIONS[addr]:
          self.companions[addr, c.dat[1] & 15].append(now)
        elif addr == ACC_LEAD_ADDR and c.src == self.bus and len(c.dat) == 48:
          # ACC_19 display classification bits from the fork's DBC. No target ID is implied.
          data = int.from_bytes(c.dat, "little")
          if range_code(c.dat) is not None:
            self.display[now].append(((data >> 265) & 1, (data >> 287) & 7, (data >> 109) & 3))
    elif k in ("narrowRoadCameraState", "wideRoadCameraState"):
      self.media[k] += 1
      self.media[k + "_with_pixels"] += bool(getattr(event, k).image)
    elif k in ("narrowRoadEncodeIdx", "wideRoadEncodeIdx", "qNarrowRoadEncodeIdx", "modelV2", "extrinsicsCalibration"):
      self.media[k] += 1
    elif k.endswith("EncodeData") and "Road" in k:
      self.media[k] += bool(getattr(event, k).data)
    elif k == "thumbnail" and event.thumbnail.thumbnail:
      self.media[k] += 1
      if event.thumbnail.timestampEof:
        self.thumbnails.append(event.thumbnail.timestampEof)

  def finalize(self):
    for times in self.companions.values():
      times.sort()
    self.thumbnails.sort()

  def delivered(self, stamp: int, counter: int) -> bool:
    # Offline only. A companion may arrive just after the pair.
    return all(near(self.companions.get((addr, counter), []), stamp, 25 * MS) for addr in COMPANIONS)


def near(times, stamp, tolerance):
  i = bisect_left(times, stamp)
  return (i < len(times) and times[i] - stamp < tolerance) or (i > 0 and stamp - times[i-1] < tolerance)


def speed_band(speed: float) -> str:
  if abs(speed) <= 1:
    return "near_stationary"
  return "forward_motion" if speed > 3 else "other"


def motion(samples: list[Sample], i: int, scale: float) -> str:
  """Estimate along-path motion from a short range history. This does not identify a target."""
  if i < 5 or i + 5 >= len(samples):
    return "unknown"
  window = samples[i-5:i+6]
  distance = 0.
  for a, b in itertools.pairwise(window):
    dt = (b.time_ns - a.time_ns) / 1e9
    if a.ego is None or b.ego is None or a.code is None or b.code is None or not .03 <= dt <= .09:
      return "unknown"
    if abs(b.code - a.code) * scale > 3:
      return "unknown"
    distance += (a.ego + b.ego) * .5 * dt
  start, end = window[0], window[-1]
  if end.code is None or start.code is None:
    return "unknown"
  speed = (distance + scale * (end.code - start.code)) / ((end.time_ns - start.time_ns) / 1e9)
  return speed_band(speed)


def classify(s: Sample, scale: float) -> str:
  if s.pair is None or s.code is None:
    return "unavailable"
  if not s.pair.tracks:
    return "empty"
  ahead = corridor(s.pair, "A") + corridor(s.pair, "B")
  if not ahead:
    return "outside_corridor"
  if abs(min(t.point.x for t in ahead) - s.code * scale) <= 3:
    return "within_3m"
  return "different_range"


def audit(path: Path, harness: str) -> dict[str, Counter]:
  inv = Inventory(harness)
  rows: list[Sample] = []
  replayed = replay(path, harness, rows, observe=inv.observe)
  inv.finalize()
  # Pair-only rows in the HTML stream have no range. Never span a missing range in a motion window.
  result = defaultdict(Counter)
  result["media"].update(inv.media)
  # This is an existence check. A stream still needs decoding, synchronization and calibration.
  for name in ("fcamera.hevc", "ecamera.hevc", "qcamera.ts"):
    sidecar = path.with_name(name)
    result["media"][name] = int(sidecar.is_file() and sidecar.stat().st_size > 0)
  result["media"]["segments"] = 1
  result["media"]["partial"] = replayed.stats["partial_segments"]
  result["media"]["no_pairs"] = replayed.stats["segments_without_pairs"]
  for i, s in enumerate(rows):
    if s.code is None or inv.first is None:
      continue
    detected, kind, relevant = inv.display[inv.first + s.time_ns].popleft()
    if s.ego is None:
      continue
    groups = ["range"]
    if s.ego > 1:
      groups.append("moving")
      if s.active:
        groups.append("active_moving")
    if s.stopped:
      groups.append("stopped")
      if s.code in (29, 30):
        groups.append("stopped_code_29_30")
    companions = s.pair is not None and inv.delivered(inv.first + s.pair.time_ns, s.pair.counter)
    for group in groups:
      c = result[group]
      c["ticks"] += 1
      c["paired"] += s.pair is not None
      c["all_four_companions"] += companions
      c["display_detected"] += detected
      c["display_car"] += kind == 3
      c["relevant_object_nonzero"] += relevant != 0
      c["recorded_vision"] += s.vision is not None
      if s.pair is not None and not s.pair.tracks:
        c["empty_with_vision"] += s.vision is not None
        c["empty_with_companions"] += companions
        c["empty_near_thumbnail"] += near(inv.thumbnails, inv.first + s.time_ns, 30 * MS)
    # Independent sensitivity check. No ACC scale, slope or object position enters the vision speed bin.
    if s.ego > 1 and s.vision is not None and 10 <= s.vision.x < 60 and s.pair is not None:
      comparison = result["recorded_motion/" + speed_band(s.ego + s.vision.v_rel)]
      comparison["paired"] += 1
      comparison["empty"] += not s.pair.tracks
      comparison["no_corridor"] += not (corridor(s.pair, "A") or corridor(s.pair, "B"))
    for scale in SCALES:
      label = f"{scale:.2f}"
      category = classify(s, scale)
      for group in groups:
        result[group + "/" + label][category] += 1
      if s.ego > 1:
        band = DISTANCE_BANDS[bisect_right((10, 60, 100), s.code * scale)]
        estimate = motion(rows, i, scale)
        result[f"moving/{label}/{band}/{estimate}"][category] += 1
        if s.active:
          result[f"active_moving/{label}/{band}/{estimate}"][category] += 1
  return dict(result)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--harness", choices=("camera", "gateway"), required=True)
  parser.add_argument("paths", type=Path, nargs="+")
  args = parser.parse_args()
  total = defaultdict(Counter)
  for path in args.paths:
    for label, counts in audit(path, args.harness).items():
      total[label].update(counts)
  print(json.dumps(total, indent=2, sort_keys=True))
  if total["media"]["no_pairs"] == len(args.paths):
    raise SystemExit("No coherent pairs. Confirm the receive layout and recording type.")


if __name__ == "__main__":
  main()
