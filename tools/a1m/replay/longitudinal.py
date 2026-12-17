"""Receive-only Tiguan route audit. Reads logged events, never connects to a vehicle."""
import argparse
import json
from collections import Counter, deque
from pathlib import Path

import capnp
import zstandard

from openpilot.a1m.object_shadow import range_code
from openpilot.cereal import log

MS = 1_000_000
# Address, size and layout from vw_mqbevo_2024. The names are hypotheses on this vehicle.
SIZES = {0x14D: 32, 0x300: 48, 0xDB: 48, 0x16A954AD: 8, 0x16A954C2: 8, 0x10B: 48, 0x102: 48, 0xFD: 8, 0x139: 32}
EXTERNAL = {0x14D, 0x300, 0xDB, 0x16A954AD, 0x16A954C2}
# Observed sequence in MEB_Radar_Unknown_01. Byte 1 varies. Semantics unknown.
EE_PATTERN = bytes.fromhex("ee 7f 60 18 01 00 02")


class Audit:
  def __init__(self, harness: str):
    self.ext = {"gateway": 2, "camera": 0}[harness]
    self.stats: Counter[str] = Counter()
    self.last: dict[str, tuple[int, int]] = {}
    self.pending: deque[int] = deque()

  def reset(self):
    self.last.clear()
    self.pending.clear()

  def correlate(self, now: int, pattern: bool):
    # Count each moving HUD sample once if either ordering matches within 100 ms.
    while self.pending and not 0 <= now - self.pending[0] < 100 * MS:
      self.pending.popleft()
    if pattern:
      self.stats["ee_samples"] += 1
      self.last["ee"] = now, 1
      self.stats["moving_hud_near_ee"] += len(self.pending)
      self.pending.clear()
    elif self.recent("moving", now) == 1:
      self.stats["moving_hud_samples"] += 1
      if self.recent("ee", now):
        self.stats["moving_hud_near_ee"] += 1
      else:
        self.pending.append(now)

  def recent(self, key: str, now: int, limit_ms: int = 100) -> int | None:
    if key in self.last:
      stamp, value = self.last[key]
      if 0 <= now - stamp < limit_ms * MS:
        return value
    return None

  def sample(self, key: str, now: int, value: int, gap_ms: int = 100):
    prev = self.recent(key, now, gap_ms)
    self.last[key] = (now, value)
    if value and value != prev:
      self.stats[f"{key}_{value}_runs"] += 1

  def observe(self, event):
    now, kind = event.logMonoTime, event.which()
    if kind == "pandaStates":
      if not event.valid or len(event.pandaStates) != 1:
        self.stats["unknown_panda"] += 1
        return
      p = event.pandaStates[0]
      # Firmware numbers FDCAN1..3, pandad serializes canState0..2. The
      # temporary fault bit can outlive the one-second rate measurement.
      rate = max(p.canState1.irq0CallRate, p.canState1.irq1CallRate)
      mode = "elm" if p.safetyModel == "elm327" else "other"
      self.stats["panda_samples"] += 1
      self.stats["panda_can2_flag"] += int(any(f == "interruptRateCan2" for f in p.faults))
      self.stats[f"can1_{mode}_peak_irq"] = max(self.stats[f"can1_{mode}_peak_irq"], rate)
      # This threshold comes from the recorded STM32H7 build, not a new limit.
      self.stats[f"can1_{mode}_above_16000"] += int(rate > 16000)
    elif kind == "carParams" and event.valid:
      cp = event.carParams
      mode = {(False, True): "factory", (True, False): "software"}.get((cp.openpilotLongitudinalControl, cp.pcmCruise), "other")
      self.stats["params_" + ("passive" if cp.passive else mode)] += 1
    elif kind == "carControl":
      if not event.valid:
        self.last.pop("enabled", None)
        self.last.pop("active", None)
        return
      cc = event.carControl
      if cc.enabled and self.recent("enabled", now) == 0 and self.recent("acc", now) == 7:
        self.stats["engagements_during_7"] += 1
      self.last["enabled"] = now, int(cc.enabled)
      self.last["active"] = now, int(cc.longActive)
    elif kind == "carState":
      if event.valid and event.carState.canValid:
        self.last["reported_fault"] = now, int(event.carState.accFaulted)
        self.last["moving"] = now, int(event.carState.vEgo > 1.)
      else:
        self.last.pop("reported_fault", None)
        self.last.pop("moving", None)
    elif kind in ("can", "sendcan"):
      if not event.valid:
        self.stats[f"invalid_{kind}"] += 1
        if kind == "can":
          self.reset()
        return
      for c in getattr(event, kind):
        if kind == "sendcan" and c.src == 1:
          self.stats["bus1_requests"] += 1
        if c.address in SIZES:
          self.frame(now, c.address, c.src, c.dat, kind == "sendcan")

  def handover(self, now: int, address: int, bus: int, data: bytes):
    # A gateway initially connects both halves. Compare the last physical bus 0
    # reception with the first observed bus 0 echo, never with a send request.
    channel = "acc" if address == 0x14D else "display"
    key = "before_" + channel
    if bus == 0:
      self.last[key] = now, int.from_bytes(data, "little")
    elif bus == 128 and key in self.last:
      stamp, prior = self.last.pop(key)
      if not 0 <= now - stamp < 150 * MS:
        self.stats[channel + "_handover_gap"] += 1
        return
      word = int.from_bytes(data, "little")
      self.stats[channel + "_handovers"] += 1
      if address == 0x14D:
        step = ((word >> 8) - (prior >> 8)) & 15
        self.stats[f"acc_counter_step_{step}"] += 1
        self.stats["acc_handover_discontinuity"] += int(step != 1)
      else:
        for name, shift, mask in (("status", 208, 7), ("heartbeat", 150, 511), ("extra_text", 120, 63), ("set_speed", 76, 1023)):
          self.stats[f"display_{name}_changed"] += int(((word ^ prior) >> shift) & mask != 0)

  def frame(self, now: int, address: int, bus: int, data: bytes, sent: bool = False):
    if self.ext == 2 and not sent and address in (0x14D, 0x300) and bus in (0, 128, 192):
      if len(data) != SIZES[address]:
        self.stats["bad_handover_length"] += 1
        self.reset()
        return
      self.handover(now, address, bus, data)
      if bus == 192:
        self.stats["rejected_acc" if address == 0x14D else "rejected_display"] += 1
      elif bus == 128 and address == 0x300:
        self.stats["echo_display_off_text"] += int(data[15] & 63 == 1)
      return
    if sent:
      if bus != 0 or address not in (0x14D, 0x300):
        return
    elif bus != (self.ext if address in EXTERNAL else 0):
      return  # Do not count forwarded copies, echo or rejected TX as factory observations.
    if len(data) != SIZES[address]:
      self.stats["wrong_length"] += 1
      self.reset()
      return
    word = int.from_bytes(data, "little")
    if sent and address == 0x300:
      self.stats["display_requests"] += 1
      self.stats["requested_display_off_text"] += int(data[15] & 63 == 1)
    elif sent:
      self.stats["acc_requests"] += 1
      self.stats["requests_while_disabled"] += int(self.recent("enabled", now) == 0)
      self.stats["requests_while_inactive"] += int(self.recent("active", now) == 0)
      if self.recent("acc", now) == 7:
        self.stats["requests_during_7"] += 1
        self.stats["requests_during_7_reporting_ready"] += int((word >> 60) & 7 in (2, 3, 4))
      self.stats["drive_off_requests"] += int((word >> 77) & 7 == 4)
      self.stats["start_bit_requests"] += (word >> 56) & 1
    elif address == 0x16A954C2:
      self.stats["unknown_radar_samples"] += 1
      if data[:1] + data[2:] == EE_PATTERN:
        self.correlate(now, pattern=True)
    elif address in (0xDB, 0x16A954AD):
      # Different signals at different rates. Neither establishes what the cluster displayed.
      key, bit, gap = ("awv", 17, 1500) if address == 0xDB else ("hud", 15, 350)
      flag = (word >> bit) & 1
      self.stats[f"{key}_samples"] += 1
      self.stats[f"{key}_flag_samples"] += flag
      if key == "hud" and flag:
        self.correlate(now, pattern=False)
      if flag and self.recent(key, now, gap) != 1:
        active = self.recent("active", now)
        self.stats[f"{key}_onset_" + {1: "active", 0: "inactive", None: "unknown"}[active]] += 1
      self.sample(key, now, flag, gap)
    elif address == 0x10B:
      self.last["tsk"] = now, (word >> 88) & 7
    elif address == 0x14D:
      status = (word >> 60) & 7
      self.sample("acc", now, status)
      self.stats[f"acc_{status}_frames"] += 1
      if status == self.recent("tsk", now) == 3:
        self.stats["regulating_both"] += 1
        if self.recent("motion", now) == 3 and (word >> 77) & 7 == 1:
          self.stats["factory_stationary_hold_requests"] += 1
          for name in ("vmm", "hold"):
            observed = self.recent(name, now)
            self.stats["stationary_" + name + "_" + {1: "set", 0: "clear", None: "unknown"}[observed]] += 1
      if status in (6, 7):
        tsk = self.recent("tsk", now)
        if tsk is not None and tsk not in (6, 7):
          self.stats[f"acc_{status}_without_tsk_fault"] += 1
        if self.recent("reported_fault", now) == 0:
          self.stats[f"acc_{status}_reported_clear"] += 1
        if self.recent("active", now) == 1:
          self.stats[f"acc_{status}_active"] += 1
    elif address == 0x300:
      self.stats["factory_display_off_text"] += int(data[15] & 63 == 1)
      if self.recent("acc", now) == 7:
        self.stats["display_samples_during_7"] += 1
        self.stats["range_codes_during_7"] += int(range_code(data) is not None)
    elif address == 0x139:
      self.last["vmm"] = now, (word >> 35) & 1
    elif address == 0xFD:
      self.last["hold"] = now, (word >> 53) & 1
    elif address == 0x102:
      # ESC_50 Motion_State is Motorola 171|2@0. Both bits are in byte 21.
      motion = (data[21] >> 2) & 3
      self.last["motion"] = now, motion
      if motion == 3 and self.recent("active", now) == 1:
        hold = self.recent("hold", now)
        self.stats["stopped_active_hold_" + {1: "set", 0: "clear", None: "unknown"}[hold]] += 1


def replay(paths: list[Path], harness: str) -> Counter[str]:
  """Read segments from a single route in numerical order, clearing context at gaps."""
  segments = {}
  routes = set()
  for path in paths:
    route, sep, segment = path.parent.name.rpartition("--")
    if not sep or not route or not segment.isdigit() or int(segment) in segments:
      raise ValueError("Expected distinct numbered segments of one route")
    routes.add(route)
    segments[int(segment)] = path
  if len(routes) != 1:
    raise ValueError("Supply a single route")
  audit = Audit(harness)
  previous = None
  for index, path in sorted(segments.items()):
    if previous is not None and index != previous + 1:
      audit.reset()
      audit.stats["segment_gaps"] += 1
    previous = index
    with path.open("rb") as f, zstandard.ZstdDecompressor().stream_reader(f) as stream:
      raw = stream.read()
    audit.stats["segments"] += 1
    # Logging order across services can differ from publication order.
    partial = False
    reader = iter(log.Event.read_multiple_bytes(raw))
    relevant = []
    while True:
      try:
        event = next(reader)
      except StopIteration:
        break
      except capnp.KjException as exc:
        if "array.size()" not in str(exc):
          raise
        audit.stats["partial_segments"] += 1
        partial = True
        break
      if event.which() in ("can", "sendcan", "carControl", "carState", "carParams", "pandaStates"):
        relevant.append(event)
    for event in sorted(relevant, key=lambda e: e.logMonoTime):
      audit.observe(event)
    if partial:
      audit.reset()
  return audit.stats


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--harness", choices=("gateway", "camera"), required=True)
  parser.add_argument("paths", type=Path, nargs="+")
  args = parser.parse_args()
  result = replay(args.paths, args.harness)
  print(json.dumps(result, indent=2, sort_keys=True))
  if not any(k.startswith("acc_") and k.endswith("_frames") for k in result) or result["partial_segments"] or result["segment_gaps"]:
    raise SystemExit(2)
