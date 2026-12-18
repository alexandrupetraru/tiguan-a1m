"""Replay the real `card` process on an rlog with manual Tiguan gateway params.

This exercises the full Params -> get_car() -> CarInterface -> CarController
integration, including the generated carParams, carState, radarTracks and
sendcan messages. It is host-only and never opens a device socket.
"""
from __future__ import annotations

import argparse
import json
import logging
import os
import tempfile
from collections import Counter
from pathlib import Path

from opendbc.car.carlog import carlog
from openpilot.tools.lib.logreader import LogReader

carlog.setLevel(logging.ERROR)


def replay(path: Path, vehicle: int, harness: int, alpha_long: bool) -> dict:
  import openpilot.selfdrive.test.process_replay.process_replay as pr

  old_generate = pr.generate_environ_config
  old_params_root = os.environ.get("PARAMS_ROOT")
  with tempfile.TemporaryDirectory() as tmp:
    params_root = Path(tmp) / "params"
    os.environ["PARAMS_ROOT"] = str(params_root)

    def generate_environ_config(*args, **kwargs):
      env = old_generate(*args, **kwargs)
      env["PARAMS_ROOT"] = str(params_root)
      env["LOGPRINT"] = "ERROR"
      return env

    pr.generate_environ_config = generate_environ_config
    try:
      cfg = pr.get_process_config("card")
      logs = pr.replay_process(
        cfg,
        list(LogReader(str(path))),
        custom_params={
          "OpenpilotEnabledToggle": True,
          "A1mVehicle": vehicle,
          "A1mHarness": harness,
          "AlphaLongitudinalEnabled": alpha_long,
        },
        disable_progress=True,
      )
    finally:
      pr.generate_environ_config = old_generate
      if old_params_root is None:
        os.environ.pop("PARAMS_ROOT", None)
      else:
        os.environ["PARAMS_ROOT"] = old_params_root

  stats = Counter()
  send_addresses = Counter()
  params = []
  radar_points = 0
  for event in logs:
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
        "safetyModel": str(cp.safetyConfigs[0].safetyModel) if len(cp.safetyConfigs) else None,
        "safetyParam": int(cp.safetyConfigs[0].safetyParam) if len(cp.safetyConfigs) else None,
      })
    elif kind == "carState":
      cs = event.carState
      stats["car_state"] += 1
      stats["can_valid"] += int(cs.canValid)
      stats["acc_faulted"] += int(cs.accFaulted)
      stats["stock_aeb"] += int(cs.stockAeb)
      stats["stock_fcw"] += int(cs.stockFcw)
    elif kind == "radarTracks":
      radar_points += len(event.radarTracks.points)
      stats["radar_tracks"] += 1
    elif kind == "sendcan":
      for frame in event.sendcan:
        send_addresses[frame.address] += 1
        stats["sendcan_frames"] += 1
        if len(frame.dat) <= 64:
          stats["sendcan_bytes"] += len(frame.dat)

  final_params = params[-1] if params else None
  if final_params is None:
    raise RuntimeError("card did not publish carParams")
  if final_params["carFingerprint"] != "VOLKSWAGEN_TIGUAN_MK3":
    raise RuntimeError(f"wrong fingerprint: {final_params}")
  if final_params["networkLocation"] != "gateway" or final_params["passive"] or final_params["dashcamOnly"]:
    raise RuntimeError(f"wrong manual gateway profile: {final_params}")
  if not final_params["openpilotLongitudinalControl"] or final_params["pcmCruise"]:
    raise RuntimeError(f"wrong longitudinal profile: {final_params}")
  if final_params["safetyModel"] != "volkswagenMqbEvo":
    raise RuntimeError(f"wrong safety model: {final_params}")
  if final_params["safetyParam"] != (2 | 16 | (1 if alpha_long else 0)):
    raise RuntimeError(f"wrong safety param: {final_params}")
  if radar_points:
    raise RuntimeError(f"radarTracks published {radar_points} points")
  if stats["sendcan_frames"] == 0:
    raise RuntimeError("card produced no sendcan frames")
  return {
    "path": str(path),
    "params": final_params,
    "stats": dict(sorted(stats.items())),
    "send_addresses": {hex(addr): count for addr, count in sorted(send_addresses.items())},
    "radar_points": radar_points,
    "ok": True,
  }


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("paths", nargs="+", type=Path)
  parser.add_argument("--vehicle", type=int, default=1)
  parser.add_argument("--harness", type=int, default=2)
  parser.add_argument("--no-alpha-long", action="store_true")
  parser.add_argument("--json", type=Path)
  args = parser.parse_args()

  alpha_long = not args.no_alpha_long
  results = []
  failed = False
  for path in args.paths:
    try:
      result = replay(path, args.vehicle, args.harness, alpha_long)
    except Exception as exc:
      failed = True
      result = {"path": str(path), "ok": False, "error": f"{type(exc).__name__}: {exc}"}
    results.append(result)
    print(f"{path}: ok={result.get('ok')} {result.get('error', '')}".rstrip(), flush=True)

  manifest = {"alpha_long": alpha_long, "vehicle": args.vehicle, "harness": args.harness,
              "results": results}
  if args.json:
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
  return int(failed)


if __name__ == "__main__":
  raise SystemExit(main())
