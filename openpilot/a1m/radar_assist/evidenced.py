"""A1M process that converts factory ACC_19 range and weather CAN into radar evidence."""

import time

import openpilot.cereal.messaging as messaging
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.volkswagen.lead_observer import ACC_LEAD_ADDR
from opendbc.car.volkswagen.values import DBC, CanBus
from openpilot.a1m.radar_assist.mode import should_run
from openpilot.a1m.radar_assist.tracking import EvidenceTracker
from openpilot.a1m.radar_assist.weather import WeatherTracker
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, Ratekeeper, config_realtime_process
from openpilot.selfdrive.pandad.pandad_api_impl import can_capnp_to_list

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


def main() -> None:
  config_realtime_process(5, Priority.CTRL_LOW)
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), structs.CarParams)
  if not should_run(True, params, CP):
    return

  ext = CANParser(DBC[CP.carFingerprint][Bus.pt], [("ACC_19", float("nan"))], CanBus(CP).ext)
  pt = CANParser(
    DBC[CP.carFingerprint][Bus.pt],
    [("Licht_hinten_01", float("nan")), ("Gateway_72", float("nan"))],
    CanBus(CP).pt,
  )
  sock = messaging.sub_sock("can", timeout=20)
  sm = messaging.SubMaster(["carState"], poll="carState")
  pm = messaging.PubMaster(["customReserved0"])

  tracker = EvidenceTracker()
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
      pm.send("customReserved0", msg)
      heartbeat = now + HEARTBEAT_S

    rk.keep_time()


if __name__ == "__main__":
  main()
