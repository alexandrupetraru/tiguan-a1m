"""Replay the real `card` process on an rlog with manual Tiguan gateway params.

This exercises the full Params -> get_car() -> CarInterface -> CarController
integration, including the generated carParams, carState, radarTracks and
sendcan messages. It is host-only and never opens a device socket.

The car's answer at the start is simulated. With --silent-car it never answers,
and card has to stay passive and send nothing.
"""
from __future__ import annotations

import argparse
import json
import logging
import os
import re
import tempfile
import time
from collections import Counter
from pathlib import Path

from opendbc.can import CANParser
from opendbc.car.carlog import carlog
from opendbc.car.volkswagen.values import CAR, Bus, DBC, VolkswagenFlags
from openpilot.tools.lib.logreader import LogReader

carlog.setLevel(logging.ERROR)

ALLOWED_LONG = {(addr, 0) for addr in (0x303, 0x397, 0x300, 0x14D, 0x26B)}
REQUIRED_LONG = {(addr, 0) for addr in (0x303, 0x397, 0x300, 0x14D)}
ALLOWED_STOCK = {(0x303, 0), (0x397, 0), (0x12B, 2)}
REQUIRED_STOCK = {(0x303, 0), (0x397, 0)}
RADAR_ANSWER = (0x7C1, bytes.fromhex("027e00aaaaaaaaaa"), 0)
PROCESS_ERROR = re.compile(r"(?im)^(?:traceback|fatal|exception|error:)|uncaught exception|process crashed")


def start_card(answers: bool):
  """Feed card the start of the recording in real time, with or without the radar's answer to "are you there"."""
  def callback(rc, pm, msgs, fingerprint):
    from openpilot.cereal import messaging
    from openpilot.common.params import Params

    rc.send_sync(pm, "can", messaging.new_message("can", 1))
    pm.send("pandaStates", messaging.new_message("pandaStates", 1))
    rc.send_sync(pm, "can", messaging.new_message("can", 1))
    rc.wait_for_next_recv(True)
    for m in (m for m in msgs if m.which() == "can"):
      if Params().get("CarParams") is not None:
        return
      frames = [(frame.address, frame.dat, frame.src) for frame in m.can if frame.address != RADAR_ANSWER[0]]
      if answers:
        frames.append(RADAR_ANSWER)
      event = messaging.new_message("can", len(frames))
      for i, (address, dat, src) in enumerate(frames):
        event.can[i].address, event.can[i].dat, event.can[i].src = address, dat, src
      time.sleep(0.005)
      rc.send_sync(pm, "can", event.to_bytes())
      rc.wait_for_next_recv(True)
    raise ValueError("card did not start with this recording")
  return callback


def replay(path: Path, vehicle: int, harness: int, alpha_long: bool, cold_start: bool = False, radar: bool = True, answers: bool = True) -> dict:
  import openpilot.selfdrive.test.process_replay.process_replay as pr

  old_generate = pr.generate_environ_config
  old_params_root = os.environ.get("PARAMS_ROOT")
  all_logs = list(LogReader(str(path)))
  with tempfile.TemporaryDirectory() as tmp:
    params_root = Path(tmp) / "params"
    os.environ["PARAMS_ROOT"] = str(params_root)
    stdout_path = Path(tmp) / "card.stdout"
    stderr_path = Path(tmp) / "card.stderr"

    def generate_environ_config(*args, **kwargs):
      env = old_generate(*args, **kwargs)
      env["PARAMS_ROOT"] = str(params_root)
      env["LOGPRINT"] = "ERROR"
      if cold_start:
        env["SKIP_FW_QUERY"] = "1"
      return env

    pr.generate_environ_config = generate_environ_config
    migration_module = None
    old_migrate_all = None
    if cold_start:
      # Exercise the production fallback path: no cached CarParams and no FW
      # responses, so card must use A1mVehicle/A1mHarness after CAN
      # fingerprinting. Migration still needs the legacy CP, so strip it after
      # migration and before process replay builds Params.
      import openpilot.selfdrive.test.process_replay.migration as migration_module
      old_migrate_all = migration_module.migrate_all

      def cold_migrate_all(logs, *args, **kwargs):
        return [event for event in old_migrate_all(logs, *args, **kwargs) if event.which() != "carParams"]

      migration_module.migrate_all = cold_migrate_all
    try:
      cfg = pr.get_process_config("card")
      cfg.init_callback = start_card(answers)
      saved_stdout, saved_stderr = os.dup(1), os.dup(2)
      with stdout_path.open("wb") as capture_stdout, stderr_path.open("wb") as capture_stderr:
        os.dup2(capture_stdout.fileno(), 1)
        os.dup2(capture_stderr.fileno(), 2)
        try:
          logs = pr.replay_process(
            cfg,
            all_logs,
            custom_params={
              "OpenpilotEnabledToggle": True,
              "A1mVehicle": vehicle,
              "A1mHarness": harness,
              "AlphaLongitudinalEnabled": alpha_long,
              "A1mRadarFusion": radar,
            },
            disable_progress=True,
          )
        finally:
          os.dup2(saved_stdout, 1)
          os.dup2(saved_stderr, 2)
          os.close(saved_stdout)
          os.close(saved_stderr)
      stdout = stdout_path.read_text(encoding="utf8", errors="replace")
      stderr = stderr_path.read_text(encoding="utf8", errors="replace")
    finally:
      pr.generate_environ_config = old_generate
      if migration_module is not None:
        migration_module.migrate_all = old_migrate_all
      if old_params_root is None:
        os.environ.pop("PARAMS_ROOT", None)
      else:
        os.environ["PARAMS_ROOT"] = old_params_root

  stats = Counter()
  send_addresses = Counter()
  send_buses = Counter()
  acc18_statuses = Counter()
  pair_counts = Counter()
  all_pair_counts = Counter()
  acc18_parser = CANParser(DBC[CAR.VOLKSWAGEN_TIGUAN_MK3][Bus.pt], [("ACC_18", 50)], 0)
  params = []
  radar_points = 0
  last_car_state_valid = None
  for event in sorted(logs, key=lambda item: item.logMonoTime):
    kind = event.which()
    if kind == "carParams":
      cp = event.carParams
      params.append({
        "carFingerprint": str(cp.carFingerprint),
        "networkLocation": str(cp.networkLocation),
        "passive": bool(cp.passive),
        "dashcamOnly": bool(cp.dashcamOnly),
        "openpilotLongitudinalControl": bool(cp.openpilotLongitudinalControl),
        "pcmCruise": bool(cp.pcmCruise),
        "radarUnavailable": bool(cp.radarUnavailable),
        "alphaLongitudinalAvailable": bool(cp.alphaLongitudinalAvailable),
        "no_answer": bool(cp.flags & VolkswagenFlags.NO_ANSWER),
        "safetyModel": str(cp.safetyConfigs[0].safetyModel) if len(cp.safetyConfigs) else None,
        "safetyParam": int(cp.safetyConfigs[0].safetyParam) if len(cp.safetyConfigs) else None,
      })
    elif kind == "carState":
      cs = event.carState
      last_car_state_valid = bool(cs.canValid)
      stats["car_state"] += 1
      stats["can_valid"] += int(cs.canValid)
      stats["acc_faulted"] += int(cs.accFaulted)
      stats["stock_aeb"] += int(cs.stockAeb)
      stats["stock_fcw"] += int(cs.stockFcw)
    elif kind == "radarTracks":
      radar_points += len(event.radarTracks.points)
      stats["radar_tracks"] += 1
      stats["radar_errors"] += int(event.radarTracks.errors.canError)
      stats["unexpected_radar_points"] += sum(not point.selected for point in event.radarTracks.points) + max(len(event.radarTracks.points) - 1, 0)
    elif kind == "sendcan":
      sendcan_valid = bool(event.valid)
      stats["sendcan_events"] += 1
      stats["invalid_sendcan_events"] += int(not sendcan_valid)
      if last_car_state_valid is not None and sendcan_valid != last_car_state_valid:
        stats["sendcan_validity_mismatch"] += 1
      acc18_parser.update([(event.logMonoTime, [(frame.address, bytes(frame.dat), frame.src) for frame in event.sendcan])])
      for status in acc18_parser.vl_all[0x14D]["ACC_Status_ACC"]:
        acc18_statuses[int(status)] += 1
      for frame in event.sendcan:
        send_addresses[frame.address] += 1
        send_buses[(frame.address, frame.src)] += 1
        all_pair_counts[(frame.address, frame.src)] += 1
        stats["sendcan_frames"] += 1
        if sendcan_valid:
          pair_counts[(frame.address, frame.src)] += 1
          stats["valid_sendcan_frames"] += 1
        else:
          stats["invalid_sendcan_frames"] += 1
        if not (0 < len(frame.dat) <= 64):
          stats["bad_sendcan_length"] += 1
        stats["sendcan_bytes"] += len(frame.dat)

  final_params = params[-1] if params else None
  if final_params is None:
    raise RuntimeError("card did not publish carParams")
  if final_params["carFingerprint"] != "VOLKSWAGEN_TIGUAN_MK3":
    raise RuntimeError(f"wrong fingerprint: {final_params}")
  if harness == 1:
    if (final_params["networkLocation"] != "fwdCamera" or not final_params["passive"] or
        not final_params["dashcamOnly"] or final_params["openpilotLongitudinalControl"] or
        final_params["safetyModel"] != "noOutput"):
      raise RuntimeError(f"wrong manual camera profile: {final_params}")
    allowed_pairs, required_pairs = set(), set()
  elif harness == 2 and vehicle == 1 and not answers:
    if not (final_params["passive"] and final_params["dashcamOnly"] and final_params["no_answer"] and
            final_params["alphaLongitudinalAvailable"] and final_params["safetyModel"] == "noOutput"):
      raise RuntimeError(f"not passive although the car does not answer: {final_params}")
    allowed_pairs, required_pairs = set(), set()
  elif harness == 2 and vehicle == 1:
    if final_params["no_answer"]:
      raise RuntimeError(f"the car's answer was not recognized: {final_params}")
    if final_params["networkLocation"] != "gateway" or final_params["passive"] or final_params["dashcamOnly"]:
      raise RuntimeError(f"wrong manual gateway profile: {final_params}")
    if final_params["openpilotLongitudinalControl"] != alpha_long or final_params["pcmCruise"] != (not alpha_long):
      raise RuntimeError(f"wrong longitudinal profile: {final_params}")
    if final_params["safetyModel"] != "volkswagenMqbEvo":
      raise RuntimeError(f"wrong safety model: {final_params}")
    if final_params["safetyParam"] != (2 | 16 | (1 if alpha_long else 0)):
      raise RuntimeError(f"wrong safety param: {final_params}")
    allowed_pairs = ALLOWED_LONG if alpha_long else ALLOWED_STOCK
    required_pairs = REQUIRED_LONG if alpha_long else REQUIRED_STOCK
  else:
    raise RuntimeError(f"unsupported manual test profile vehicle={vehicle} harness={harness}")

  radar_used = radar and alpha_long and harness == 2
  if final_params["radarUnavailable"] == radar_used:
    raise RuntimeError(f"wrong radar profile: {final_params}")
  if (radar_points and not radar_used) or stats["unexpected_radar_points"]:
    raise RuntimeError(f"radarTracks published {radar_points} points, {stats['unexpected_radar_points']} unexpected")
  if stats["bad_sendcan_length"]:
    raise RuntimeError(f"invalid sendcan output: {dict(stats)}")
  if required_pairs and stats["valid_sendcan_frames"] == 0:
    raise RuntimeError("card produced no sendcan frames")
  unexpected_pairs = set(all_pair_counts) - allowed_pairs
  missing_pairs = required_pairs - set(pair_counts)
  if unexpected_pairs or missing_pairs:
    raise RuntimeError(f"sendcan address/bus mismatch: unexpected={sorted(unexpected_pairs)} missing={sorted(missing_pairs)}")

  if PROCESS_ERROR.search(stdout) or PROCESS_ERROR.search(stderr):
    raise RuntimeError(f"card process reported an error:\n{stdout[-1000:]}\n{stderr[-1000:]}")

  return {
    "path": str(path),
    "cold_start": cold_start,
    "answers": answers,
    "params": final_params,
    "stats": dict(sorted(stats.items())),
    "send_addresses": {hex(addr): count for addr, count in sorted(send_addresses.items())},
    "send_buses": {f"{addr:#x}@{bus}": count for (addr, bus), count in sorted(send_buses.items())},
    "acc18_status_counts": {str(status): count for status, count in sorted(acc18_statuses.items())},
    "process_output": {"stdout_bytes": len(stdout), "stderr_bytes": len(stderr)},
    "radar_points": radar_points,
    "ok": True,
  }


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("paths", nargs="+", type=Path)
  parser.add_argument("--vehicle", type=int, default=1)
  parser.add_argument("--harness", type=int, default=2)
  parser.add_argument("--no-alpha-long", action="store_true")
  parser.add_argument("--cold-start", action="store_true")
  parser.add_argument("--no-radar", action="store_true", help="As with the radar fusion setting off")
  parser.add_argument("--silent-car", action="store_true", help="The car never answers at the start")
  parser.add_argument("--json", type=Path)
  args = parser.parse_args()

  alpha_long = not args.no_alpha_long
  results = []
  failed = False
  for path in args.paths:
    try:
      result = replay(path, args.vehicle, args.harness, alpha_long, args.cold_start, not args.no_radar, not args.silent_car)
    except Exception as exc:
      failed = True
      result = {"path": str(path), "ok": False, "error": f"{type(exc).__name__}: {exc}"}
    results.append(result)
    print(f"{path}: ok={result.get('ok')} {result.get('error', '')}".rstrip(), flush=True)

  manifest = {"alpha_long": alpha_long, "radar": not args.no_radar, "cold_start": args.cold_start, "silent_car": args.silent_car,
              "vehicle": args.vehicle, "harness": args.harness, "results": results}
  if args.json:
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
  return int(failed)


if __name__ == "__main__":
  raise SystemExit(main())
