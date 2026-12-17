"""Offline Tiguan harness audit for the legacy MQB Evo log format. Never open a Panda connection."""

import argparse
import itertools
import json
from collections import Counter, defaultdict, deque
from pathlib import Path

import numpy as np
import zstandard
from openpilot.cereal import log

CLOCK = 0xA5
HEADERS = (0xAF95405, 0xAF95406)
COUNTERS = {(0, 253): "ESP_21", (0, 267): "Motor_51", (2, 333): "ACC_18", (2, 219): "AWV_03"}
ERRORS = ("totalErrorCnt", "totalTxLostCnt", "totalRxLostCnt", "busOffCnt", "canCoreResetCnt")
LEGACY_MQB_EVO = 29  # Numeric safetyModel in the recording, independent of the current safety enum.


def read_events(path):
  with path.open("rb") as f, zstandard.ZstdDecompressor().stream_reader(f) as stream:
    yield from log.Event.read_multiple_bytes(stream.read())


def health(t, p):
  counters = {f"{i}.{key}": getattr(core, key) for i, core in enumerate((p.canState0, p.canState1, p.canState2)) for key in ERRORS}
  counters.update({key: getattr(p, key) for key in ("rxBufferOverflow", "txBufferOverflow", "spiErrorCount", "safetyRxInvalid")})
  return {
    "t": t,
    "mode": p.safetyModel.raw,
    "status": str(p.harnessStatus),
    "voltage": p.voltage,
    "uptime": p.uptime,
    "counters": counters,
    "faults": tuple(map(str, p.faults)),
    "ignition": p.ignitionCan,
    "heartbeat_lost": p.heartbeatLost,
    "invalid": p.safetyRxChecksInvalid,
  }


def summarize(states, start, end):
  samples = [s for s in states if start <= s["t"] <= end]
  if len(samples) < 2:
    raise ValueError("Insufficient health coverage")
  changes = Counter()
  for a, b in itertools.pairwise(states):
    if start <= b["t"] <= end:
      changes.update({k: abs(v - a["counters"][k]) for k, v in b["counters"].items() if v != a["counters"][k]})
      if b["uptime"] < a["uptime"]:
        changes["uptime_decreased"] += 1
  voltage = [s["voltage"] for s in samples]
  gaps = np.diff([start, *(s["t"] for s in samples), end])
  return {
    "samples": len(samples),
    "max_gap_s": round(float(max(gaps)), 4),
    "changes": changes,
    "min_mV": min(voltage),
    "max_mV": max(voltage),
    "faults": sorted({f for s in samples for f in s["faults"]}),
    "harness": sorted({s["status"] for s in samples}),
    "invalid": any(s["invalid"] for s in samples),
    "ignition_lost": any(not s["ignition"] for s in samples),
    "heartbeat_lost": any(s["heartbeat_lost"] for s in samples),
  }


def timing(streams, start, end):
  """Compare advances across two object cycles. Both timestamp fields and the cutoff are exploratory."""

  def select(key):
    return [(t, data) for t, data in streams[key] if start < t < end]

  x = np.array([t for t, data in select((0, CLOCK)) if data[0] == 0x20 and start + 0.1 < t < end - 0.22])
  gaps = []
  for addr in HEADERS:
    times = []
    values = []
    for t, data in select((2, addr)):
      word = int.from_bytes(data, "little")
      times.append(t)
      values.append(((word >> 62) & 0xFFFFFFFF) * 1000 + ((word >> 30) & 0x3FFFFFFF) / 1e6)
    if len(times) < 4:
      raise ValueError("Missing bus 2 object data")
    t, ms = np.array(times), np.array(values)
    i = np.clip(t.searchsorted(x, "right") - 1, 0, len(t) - 1)
    j = np.minimum(i + 1, len(t) - 1)
    i = np.where(abs(t[j] - x) < abs(t[i] - x), j, i)
    j = np.minimum(i + 1, len(t) - 1)
    k = np.minimum(i + 3, len(t) - 1)
    gap = ms[k] - ms[j] - 101.272
    valid = (abs(t[i] - x) < 0.04) & (abs(t[k] - x - 0.15) < 0.04) & (abs(gap) < 10)
    gaps.append(np.where(valid, gap, np.nan))
  mean = np.mean(gaps, axis=0)
  counts = {str(s): sum(data[0] == 0x20 for _, data in select((s, CLOCK))) for s in (0, 2, 130)}
  return {"duration_s": round(end - start, 3), "sync": counts, "valid": int(np.isfinite(mean).sum()), "shortfalls": int((mean <= -1.5).sum())}


def analyze(paths):
  label = paths[0].parent.name.rsplit("--", 1)[0]
  segments = sorted((int(p.parent.name.rsplit("--", 1)[1]), p) for p in paths)
  if any(p.parent.name.rsplit("--", 1)[0] != label for p in paths) or [i for i, _ in segments] != list(range(len(paths))):
    raise ValueError("Supply one contiguous route starting with segment zero")
  start = None
  last_can = 0.0
  states, events, spans = [], [], []
  streams = defaultdict(list)
  recent = deque(maxlen=128)
  for _, path in segments:
    for e in read_events(path):
      kind = e.which()
      if kind not in ("pandaStates", "can", "sendcan") or not len(getattr(e, kind)):
        continue
      if start is None:
        if kind == "pandaStates":
          continue
        start = e.logMonoTime
      t = (e.logMonoTime - start) / 1e9
      if kind == "sendcan":
        continue
      if not e.valid:
        raise ValueError(f"Invalid {kind} batch at {t:.3f}s")
      if kind == "pandaStates":
        states.append(health(t, e.pandaStates[0]))
        continue
      last_can = t
      for c in e.can:
        src, addr = c.src, c.address
        if src not in (2, 130) and (src != 0 or (addr != CLOCK and (src, addr) not in COUNTERS)):
          continue
        data = c.dat
        if (src, addr) in COUNTERS or addr == CLOCK or (addr in HEADERS and t < 60):
          streams[src, addr].append((t, data))
        if src == 2 and addr == 0x16A954C2 and len(data) == 8 and data[0] == 0xEE and data[2:] == bytes.fromhex("7f6018010002"):
          events.append(t)
        if src == 130 and addr == CLOCK and len(data) == 16 and data[0] == 0x20:
          # Immediate submissions can precede their RX record. Only positive spans can establish a busy-queue scenario.
          j = next((i for i in range(len(recent) - 1, -1, -1) if recent[i][1:] == (0, CLOCK, data)), None)
          if j is not None and t - recent[j][0] < 0.04:
            before = list(recent)
            prev = next(([a, b.hex()] for _, s, a, b in reversed(before[:j]) if s == 130), None)
            queue = [[a, b.hex()] for _, s, a, b in before[j + 1 :] if s == 130]
            span = sum(len(b) for _, s, _, b in before[j + 1 :] if s in (2, 130))
            spans.append((recent[j][0], t, span, prev, queue, data.hex()))
        if src in (2, 130) or addr == CLOCK:
          recent.append((t, src, addr, data))
  change = next((s["t"] for s in states if s["mode"] == LEGACY_MQB_EVO), 0.0)
  if not 2 < change < 29 or states[-1]["t"] < 2 * change:
    raise ValueError("No complete matched startup windows")
  if any(s["mode"] not in (3, 19) for s in states if s["t"] < change):
    raise ValueError("Unexpected legacy startup mode")
  before = timing(streams, 0.35, change - 0.35)
  after = timing(streams, change + 0.35, 2 * change - 0.35)
  if not before["valid"] or not after["valid"] or any(s["mode"] != LEGACY_MQB_EVO for s in states if change <= s["t"] <= 2 * change):
    raise ValueError("Incomplete clock comparison or unstable modes")
  if before["sync"]["130"] or not before["sync"]["2"] or not after["sync"]["130"] or after["sync"]["2"]:
    raise ValueError("Clock traffic does not support a direct-to-bridged comparison")
  report = {"switch_s": round(change, 3), "direct": before, "bridged": after, "health": summarize(states, 14, states[-1]["t"]), "windows": []}
  end = last_can - 0.2
  for key, name in COUNTERS.items():
    counters = [data[1] & 15 for t, data in streams[key] if 14 <= t <= end]
    report[name] = {"samples": len(counters), "discontinuities": sum((b - a) % 16 != 1 for a, b in itertools.pairwise(counters))}
  # Consume byte-identical TX submissions at most once, allowing batched records in either order.
  echoes = defaultdict(deque)
  for t, data in streams[130, CLOCK]:
    echoes[data].append(t)
  count = missing = 0
  for t, data in streams[0, CLOCK]:
    if 14 <= t <= end:
      count += 1
      hits = echoes[data]
      while hits and hits[0] < t - 0.04:
        hits.popleft()
      if hits and hits[0] <= t + 0.04:
        hits.popleft()
      else:
        missing += 1
  report["clock"] = {"samples": count, "missing_payloads": missing}
  fixtures = []
  for t in events:
    if t < 14:
      continue
    window = summarize(states, t - 2.1, t + 2.1)
    window["event_s"] = round(t, 4)
    report["windows"].append(window)
    peak = max((x for x in spans if x[0] >= t - 0.5 and x[1] < t), key=lambda x: x[2], default=None)
    if peak and peak[3] and peak[2] and window["harness"] in (["normal"], ["flipped"]):
      fixtures.append(
        {
          "drive": label.split("--")[0],
          "EE_s": round(t, 4),
          "sync_s": round(peak[0], 4),
          "span": peak[2],
          "prev": peak[3],
          "queue": peak[4],
          "payload": peak[5],
          "flipped": window["harness"] == ["flipped"],
        }
      )
  report["fixtures"] = len(fixtures)
  return report, fixtures


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("segments", type=Path, nargs="+")
  parser.add_argument("--fixtures", type=Path, help="Optional private output with CAN payloads")
  args = parser.parse_args()
  report, fixtures = analyze(args.segments)
  print(json.dumps(report, indent=2))
  if args.fixtures:
    with args.fixtures.open("x") as f:
      json.dump(fixtures, f, indent=2)
