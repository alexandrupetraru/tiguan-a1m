"""Write a self-contained, segment-relative replay. Never serialize log events or input paths."""
import json
from pathlib import Path

from opendbc.car.volkswagen.tiguan_objects import MS, Track
from openpilot.a1m.object_shadow import Sample


def track_row(track: Track):
  p = track.point
  return [track.bank, p.local_id, track.generation, p.reference, p.age,
          *(round(v, 3) for v in (p.x, p.y, *p.center, p.vx, p.vy, p.length, p.width, p.heading))]


def sample_row(s: Sample):
  vision = None if s.vision is None else [round(v, 3) for v in (s.vision.x, s.vision.y, s.vision.v_rel, s.vision.probability)]
  return {"t": round(s.time_ns / 1e9, 4), "code": s.code, "speed": None if s.ego is None else round(s.ego, 3),
          "active": s.active, "vision": vision, "age": None if s.pair is None else round((s.time_ns - s.pair.time_ns) / MS),
          "tracks": None if s.pair is None else [track_row(t) for t in s.pair.tracks]}


def write_view(path: Path, harness: str, samples: list[Sample]):
  if harness not in ("camera", "gateway") or not samples:
    raise ValueError("Expected one segment and a known harness")
  template = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")
  data = json.dumps([sample_row(s) for s in samples], allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
  with path.open("x", encoding="utf-8") as f:
    f.write(template.replace("__HARNESS__", harness.title()).replace("__SAMPLES__", data))
