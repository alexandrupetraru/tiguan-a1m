"""A1M process that converts incoming VW range, ACC demand and weather CAN into optional advisories."""

import time

import openpilot.cereal.messaging as messaging
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.volkswagen.tiguan_acc import TiguanParser
from opendbc.car.volkswagen.values import DBC, CanBus
from openpilot.a1m.radar_assist.approach import MAX_AGE, ApproachDetector, StoppedDetector
from openpilot.a1m.radar_assist.mode import should_run
from openpilot.a1m.radar_assist.tracking import EvidenceTracker
from openpilot.a1m.radar_assist.weather import WeatherTracker
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, Ratekeeper, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.radard import SelectedState
from openpilot.selfdrive.pandad.pandad_api_impl import can_capnp_to_list

ACC_LEAD_ADDR = 0x300  # ACC_19
WEATHER_MS = 1000
HEARTBEAT_S = 0.1


def message_fresh(parser: CANParser, message: str, now_s: float, limit_ms: float = WEATHER_MS) -> bool:
  """Check a parsed message against the monotonic timestamp in CANParser.ts_nanos."""
  last_ns = max(parser.ts_nanos.get(message, {}).values(), default=0)
  return last_ns > 0 and 0 <= now_s - last_ns * 1e-9 <= limit_ms / 1000.0


def update_weather(parser: CANParser, weather: WeatherTracker, now_s: float) -> tuple[bool, bool]:
  fog_fresh = message_fresh(parser, "Licht_hinten_01", now_s)
  wiper_fresh = message_fresh(parser, "Gateway_72", now_s)
  return weather.update(
    now_s,
    fog_fresh,
    bool(parser.vl["Licht_hinten_01"]["LH_Nebelschluss_aktiv"]) if fog_fresh else False,
    wiper_fresh,
    bool(parser.vl["Gateway_72"]["Wischer_vorne_aktiv"]) if wiper_fresh else False,
  )


def approach_warning(detector, ext, sm, ev, now_ns):
  # Only the incoming factory bus. A mixed/rejected batch or inactive ACC is
  # insufficient, even if the previous acceleration value is still in vl.
  acc = ext.vl["ACC_18"]
  display = ext.vl["ACC_19"]
  if not (ext.fresh("ACC_18", 60) and ext.fresh("ACC_19", 100)
          and acc["ACC_Status_ACC"] == 3 and not acc["ACC_Anfahren"]
          and not display["ACC_Limiter_Mode"] and not ext.message_states[0x14D].counter_fail):
    return detector.clear()
  return detector.update(now_ns, sm, ev, display["Lead_Distance"], ext.ts_nanos["ACC_18"]["ACC_Sollbeschleunigung_02"],
                         acc["ACC_Sollbeschleunigung_02"])


def fusion_state(sm, now_ns) -> tuple[int, bool]:
  """What radard does with the same target, and whether the car already follows it."""
  if not (sm.valid["customReserved1"] and sm.alive["customReserved1"] and 0 <= now_ns - sm.logMonoTime["customReserved1"] < MAX_AGE):
    return SelectedState.NONE, False
  fusion = sm["customReserved1"]
  return fusion.state, fusion.applied


def warning(detector, stopped, fusion, ext, sm, ev, now_ns):
  # Both detectors run on every range, so that they keep their history while the other one or the fusion acts
  state, applied = fusion_state(sm, now_ns) if fusion else (SelectedState.NONE, False)
  approach = approach_warning(detector, ext, sm, ev, now_ns)
  blind = stopped.update(now_ns, sm, ev) if state == SelectedState.REJECTED else stopped.clear()
  return 0 if applied else approach or blind


def main() -> None:
  config_realtime_process(5, Priority.CTRL_LOW)
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), structs.CarParams)
  if not should_run(True, params, CP):
    return

  ext = TiguanParser(DBC[CP.carFingerprint][Bus.pt], [("ACC_19", float("nan")), ("ACC_18", float("nan"))], CanBus(CP).ext)
  pt = CANParser(
    DBC[CP.carFingerprint][Bus.pt],
    [("Licht_hinten_01", float("nan")), ("Gateway_72", float("nan"))],
    CanBus(CP).pt,
  )
  sock = messaging.sub_sock("can", timeout=20)
  fusion = not CP.radarUnavailable
  sm = messaging.SubMaster(["carState", "carControl", "modelV2", *(["customReserved1"] if fusion else [])], poll="carState")
  pm = messaging.PubMaster(["customReserved0"])

  tracker = EvidenceTracker()
  detector, stopped = ApproachDetector(), StoppedDetector()
  weather = WeatherTracker()
  rk = Ratekeeper(100, print_delay_threshold=None)
  last_acc_mono = 0.0
  heartbeat = 0.0

  while True:
    sm.update(0)
    raws = messaging.drain_sock_raw(sock, wait_for_one=False)
    new_range = False
    if raws:
      can_list = can_capnp_to_list(raws)
      updated = ext.update(can_list)
      pt.update(can_list)
      if ACC_LEAD_ADDR in updated:
        new_range = True
        t = ext.ts_nanos["ACC_19"]["Lead_Distance"] * 1e-9
        tracker.update(t, ext.vl["ACC_19"]["Lead_Distance"], sm["carState"].vEgo)
        last_acc_mono = time.monotonic()

    now = time.monotonic()
    if now - last_acc_mono > tracker.stale_after():
      tracker.mark_stale()

    # Forward each ACC_19 update immediately. A separate 20 Hz send clock can
    # leave the UI with a stale range while a fresh reading waits to be sent.
    if new_range or now >= heartbeat:
      ev = tracker.evidence
      ev.can_valid = bool(ext.can_valid)
      ev.rear_fog, ev.wipers = update_weather(pt, weather, now)

      msg = messaging.new_message("customReserved0")
      msg.valid = True
      out = msg.customReserved0
      out.schemaVersion = 1
      out.present = bool(ev.present)
      out.fresh = bool(ev.fresh)
      out.canValid = bool(ev.can_valid)
      out.trackId = int(ev.track_id)
      out.dRel = float(ev.d_rel)
      out.vRel = float(ev.v_rel)
      out.trackAge = float(ev.track_age)
      out.movingFor = float(ev.moving_for)
      out.radarTimeNs = int(ev.radar_time_ns)
      out.rearFog = bool(ev.rear_fog)
      out.wipers = bool(ev.wipers)
      if new_range and detector is not None:
        try:
          out.approachWarningNs = warning(detector, stopped, fusion, ext, sm, ev, int(now * 1e9))
        except Exception:
          detector = None
          cloudlog.exception("Disabling optional approach warning for this drive")
      pm.send("customReserved0", msg)
      heartbeat = now + HEARTBEAT_S

    rk.keep_time()


if __name__ == "__main__":
  main()
