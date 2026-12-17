"""Replay private rlogs into the isolated Tiguan shadow decoder. No connection to a device."""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import capnp
import zstandard
from opendbc.car.volkswagen.lead_observer import ACC_LEAD_ADDR
from opendbc.car.volkswagen.tiguan_objects import FRAMES
from openpilot.a1m.object_shadow import Sample, Shadow, Vision
from openpilot.cereal import log
from tools.a1m.replay.approach import ApproachAudit


def events(path, bus, stats, observe=None):
  # Different services can be logged out of timestamp order. Keep only the relevant fields
  # for one segment and process ACC after all other messages with the same timestamp.
  with path.open("rb") as f, zstandard.ZstdDecompressor().stream_reader(f) as stream:
    data = stream.read()
  reader = iter(log.Event.read_multiple_bytes(data))
  first = None
  while True:
    try:
      e = next(reader)
    except StopIteration:
      return
    except capnp.KjException as exc:
      if "array.size()" not in str(exc):
        raise
      stats["partial_segments"] += 1
      return
    kind, now = e.which(), e.logMonoTime
    if observe is not None:
      observe(e)
    if kind == "can":
      if first is None:
        first = now
      if not e.valid:
        yield now - first, "invalid", None
        continue
      for c in e.can:
        addr = c.address
        if addr in FRAMES or addr == ACC_LEAD_ADDR:
          if c.src == bus:
            if addr == ACC_LEAD_ADDR:
              yield now - first, "acc", c.dat
            else:
              yield now - first, "frame", (addr, c.dat)
    elif first is not None and now >= first:
      if kind == "carState":
        cs = e.carState
        good = e.valid and cs.canValid and math.isfinite(cs.vEgo)
        yield now - first, "state", (cs.vEgo if good else None, good and cs.standstill)
      elif kind == "carControl":
        yield now - first, "control", e.valid and e.carControl.longActive
      elif kind == "modelV2":
        yield now - first, "model", Vision.from_model(e.modelV2) if e.valid else None


def replay(path: Path, harness: str, samples: list[Sample] | None = None, observe=None) -> Shadow:
  shadow = Shadow(harness)
  decoder = shadow.decoder
  approach = ApproachAudit()
  timeline = sorted(events(path, decoder.bus, shadow.stats, observe), key=lambda row: (row[0], row[1] == "acc"))
  last_acc = None
  for now, kind, value in timeline:
    if kind == "state":
      shadow.state = (now, *value)
    elif kind == "model":
      shadow.model = now, value
    elif kind == "control":
      shadow.control = now, value
    elif kind == "invalid":
      decoder.invalidate()
      shadow.stats["invalid_can"] += 1
    elif kind == "frame":
      pair = decoder.feed(now, decoder.bus, *value)
      if pair is not None:
        shadow.on_pair(pair)
        approach.observe(shadow.sample(now))
        if samples is not None and (last_acc is None or now - last_acc >= 100_000_000):
          samples.append(shadow.sample(now))
    elif kind == "acc":
      sample = shadow.on_acc(now, value)
      last_acc = now
      if samples is not None:
        samples.append(sample)
  shadow.stats.update({"approach_" + k: v for k, v in approach.stats.items()})
  shadow.stats["rejected"] += decoder.rejected
  shadow.stats["segments_without_pairs"] += not shadow.stats["pairs"]
  return shadow


def summary(stats):
  # Convert additive absolute-error totals to means only after combining segments.
  result = dict(stats)
  for key, value in stats.items():
    if "_abs_" in key:
      prefix, suffix = key.split("_abs_")
      denominator = prefix + "_velocity" if suffix == "v_rel_mps" else prefix
      result[prefix + "_mae_" + suffix] = round(value / stats[denominator], 4)
      del result[key]
  return result


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--harness", choices=("camera", "gateway"), required=True)
  parser.add_argument("--html", type=Path, help="Write a standalone diagnostic view of one segment")
  parser.add_argument("paths", type=Path, nargs="+")
  args = parser.parse_args()
  if args.html and (len(args.paths) != 1 or args.html.suffix.lower() != ".html"):
    parser.error("--html requires one input and an .html destination")
  samples = [] if args.html else None
  total: defaultdict[str, float] = defaultdict(int)
  for path in args.paths:
    for key, value in replay(path, args.harness, samples).stats.items():
      total[key] += value
  print(json.dumps(summary(total), sort_keys=True, indent=2))
  if not total["pairs"]:
    raise SystemExit("No coherent object pairs. Check the recording and harness selection.")
  if args.html and samples is not None:
    from tools.a1m.replay.object_view import write_view
    write_view(args.html, args.harness, samples)


if __name__ == "__main__":
  main()
