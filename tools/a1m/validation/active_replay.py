"""Replay recorded routes through the comma 1.0 Tiguan state, controller and safety policy.

The replay is offline and never opens a device socket. It discovers rlog segments,
groups them by route, identifies the recorded harness from the CAN layout, feeds
recorded CAN into the active Tiguan interface, derives lateral and longitudinal
commands from the recorded model and planner, and checks every generated CAN frame
against the MQBEVO safety hooks compiled from opendbc.
"""
from __future__ import annotations

import argparse
import json
import logging
import math
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from types import SimpleNamespace

import capnp
import zstandard

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.carlog import carlog
from opendbc.can import CANPacker
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.tiguan import apply_manual_profile, profile_supported
from opendbc.car.volkswagen.values import CAR, DBC, NetworkLocation
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py

MODEL = CAR.VOLKSWAGEN_TIGUAN_MK3
carlog.setLevel(logging.ERROR)
RELEVANT_EVENTS = {
  "can", "modelV2", "carControl", "selfdriveState", "longitudinalPlan",
  "vehicleParameters", "radarState", "pandaStates", "carParams",
}

ACC_CTRL_ACTIVE = 3
ACC_CTRL_OVERRIDE = 4
ACC_CTRL_STANDBY = 2
ACC_CTRL_ERROR = 6
ACC_HMS_HOLD = 1
ACC_HMS_LAUNCH = 4
ACC_HMS_RAMP = 5

EXPECTED_LONG_ADDRS = {0x303, 0x397, 0x300, 0x14D, 0x26B}
EXPECTED_STOCK_ADDRS = {0x303, 0x397, 0x12B}


def discover_routes(roots: list[Path]) -> dict[str, list[tuple[int, Path]]]:
  """Group rlog.zst files by comma route directory prefix."""
  groups: dict[str, dict[int, Path]] = defaultdict(dict)
  seen: set[Path] = set()
  for root in roots:
    files = [root] if root.is_file() else sorted(root.rglob("rlog.zst"))
    for path in files:
      resolved = path.resolve()
      if resolved in seen:
        continue
      seen.add(resolved)
      name = path.parent.name
      route, sep, segment = name.rpartition("--")
      if not sep or not segment.isdigit():
        continue
      index = int(segment)
      if index in groups[route]:
        raise ValueError(f"duplicate segment {index} for route {route}: {groups[route][index]} and {path}")
      groups[route][index] = path
  return {route: sorted(segments.items()) for route, segments in sorted(groups.items())}


def read_events(path: Path) -> tuple[list[capnp._DynamicStructReader], bool]:
  """Read and sort only the events needed by the active replay."""
  with path.open("rb") as f, zstandard.ZstdDecompressor().stream_reader(f) as stream:
    raw = stream.read()

  events = []
  partial = False
  reader = iter(log.Event.read_multiple_bytes(raw))
  while True:
    try:
      event = next(reader)
    except StopIteration:
      break
    except capnp.KjException:
      partial = True
      break
    if event.which() in RELEVANT_EVENTS:
      events.append(event)
  events.sort(key=lambda event: event.logMonoTime)
  return events, partial


def can_frames(event) -> list[tuple[int, bytes, int]]:
  if not event.valid:
    return []
  return [(frame.address, bytes(frame.dat), frame.src) for frame in event.can if frame.src in (0, 1, 2)]


def route_topology(events: list[capnp._DynamicStructReader]) -> tuple[str, dict[int, dict[int, int]]]:
  """Identify the recorded gateway/camera layout from CAN lengths and carParams."""
  fingerprint = gen_empty_fingerprint()
  recorded_location = None
  can_count = 0

  for event in events:
    if event.which() == "carParams" and event.valid:
      recorded_location = int(event.carParams.networkLocation.raw)
      break
  for event in events:
    if event.which() == "can":
      for addr, data, bus in can_frames(event):
        if bus < 128:
          fingerprint[bus][addr] = len(data)
      can_count += 1
      if can_count >= 400:
        break

  camera_ok = profile_supported(fingerprint, 1)
  gateway_ok = profile_supported(fingerprint, 2)
  if recorded_location == int(NetworkLocation.gateway) and gateway_ok:
    return "gateway", fingerprint
  if recorded_location == int(NetworkLocation.fwdCamera) and camera_ok:
    return "camera", fingerprint
  if gateway_ok and not camera_ok:
    return "gateway", fingerprint
  if camera_ok and not gateway_ok:
    return "camera", fingerprint
  if gateway_ok and 0x14D in fingerprint.get(2, {}):
    return "gateway", fingerprint
  if camera_ok:
    return "camera", fingerprint
  return "unknown", fingerprint


class SafetyChecker:
  def __init__(self, safety_param: int):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(structs.CarParams.SafetyModel.volkswagenMqbEvo, safety_param)
    self.packet = libsafety_py.make_CANPacket
    self.rx_rejected = 0
    self.tx_rejected = 0

  def rx(self, addr: int, data: bytes, bus: int) -> bool:
    ok = bool(self.safety.safety_rx_hook(self.packet(addr, bus, data)))
    self.rx_rejected += int(not ok)
    return ok

  def rx_packet(self, packet) -> bool:
    ok = bool(self.safety.safety_rx_hook(packet))
    self.rx_rejected += int(not ok)
    return ok

  def tx(self, addr: int, data: bytes, bus: int) -> bool:
    ok = bool(self.safety.safety_tx_hook(self.packet(addr, bus, data)))
    self.tx_rejected += int(not ok)
    return ok

  def set_controls_allowed(self, allowed: bool) -> None:
    self.safety.set_controls_allowed(bool(allowed))

  def get_controls_allowed(self) -> bool:
    return bool(self.safety.get_controls_allowed())

  def set_time(self, timestamp_ns: int, route_start_ns: int) -> None:
    # The safety library models the MCU microsecond timer as a 32-bit counter.
    self.safety.set_timer(((timestamp_ns - route_start_ns) // 1_000) & 0xFFFFFFFF)

  def set_timer_us(self, timestamp_us: int) -> None:
    self.safety.set_timer(timestamp_us & 0xFFFFFFFF)

  def heartbeat(self, engaged: bool) -> None:
    self.safety.safety_heartbeat(bool(engaged))

  def heartbeat_check(self) -> None:
    self.safety.safety_heartbeat_check()

  def tick(self) -> bool:
    self.safety.safety_tick()
    return bool(self.safety.safety_config_valid())

  def relay_malfunction(self) -> bool:
    return bool(self.safety.safety_a.state.relay_malfunction)

  def fwd_hook(self, bus: int, addr: int) -> int:
    return int(self.safety.safety_fwd_hook(bus, addr))


class SafetyPacker:
  def __init__(self):
    self.packer = CANPacker(DBC[MODEL][Bus.pt])

  def make(self, message: str, bus: int, values: dict | None = None):
    addr, data, bus = self.packer.make_can_msg(message, bus, values or {})
    return libsafety_py.make_CANPacket(addr, bus, data)


class EngagementInjector:
  """Drive the production SET-button safety path without forcing controls_allowed."""
  def __init__(self):
    self.packer = CANPacker(DBC[MODEL][Bus.pt])
    self.counter = None

  def _send(self, safety: SafetyChecker, *, setzen: int = 0, abbrechen: int = 0) -> None:
    assert self.counter is not None
    counter = self.counter
    self.counter = (self.counter + 1) % 16
    addr, data, bus = self.packer.make_can_msg("GRA_ACC_01", 0, {
      "COUNTER": counter,
      "GRA_Tip_Setzen": setzen,
      "GRA_Tip_Wiederaufnahme": 0,
      "GRA_Abbrechen": abbrechen,
    })
    safety.rx(addr, bytes(data), bus)

  def replace_recorded_gra(self, observed_data: bytes, safety: SafetyChecker, want_engage: bool) -> None:
    if self.counter is None:
      self.counter = observed_data[1] & 0x0F
    word = int.from_bytes(observed_data, "little")
    if (word >> 13) & 1:
      self._send(safety, abbrechen=1)
      return
    if want_engage and not safety.get_controls_allowed():
      # A normal operator SET press/release pair. Sending both edges preserves
      # the production RX path while avoiding any forced controls_allowed.
      self._send(safety, setzen=1)
      self._send(safety, setzen=0)
    else:
      self._send(safety)


def populate_rx_fixture(safety: SafetyChecker, packer: SafetyPacker) -> None:
  cfg = safety.safety.safety_a.setup.current_safety_config
  for index in range(cfg.rx_checks_len):
    messages = [m for m in cfg.rx_checks[index].msg if m.addr != 0]
    if not messages:
      raise RuntimeError(f"RX check {index} has no message")
    msg = messages[0]
    name = packer.packer.dbc.addr_to_msg[msg.addr].name
    values = {"TSK_Status": 3} if name == "Motor_51" else {}
    packet = packer.make(name, msg.bus, values)
    if not safety.rx_packet(packet):
      raise RuntimeError(f"fixture RX rejected {name}")


def engage_fixture(safety: SafetyChecker, packer: SafetyPacker) -> None:
  if safety.get_controls_allowed():
    return
  # A real operator SET press/release is the production path that permits
  # openpilot-longitudinal control. The paired frames also update its counter.
  for pressed in (1, 0):
    packet = packer.make("GRA_ACC_01", 0, {
      "GRA_Tip_Setzen": pressed,
      "GRA_Tip_Wiederaufnahme": 0,
      "GRA_Abbrechen": 0,
    })
    if not safety.rx_packet(packet):
      raise RuntimeError("fixture GRA_ACC_01 rejected")


def run_safety_lifecycle_checks() -> dict:
  """Exercise stale RX, heartbeat loss and stock-ECU collision protection."""
  errors: list[str] = []
  checks = {
    "stale_rx_inhibits": False,
    "heartbeat_loss_inhibits": False,
    "relay_and_stock_ecu_blocked": False,
  }
  for alpha_long in (False, True):
    param = 2 | 16 | (1 if alpha_long else 0)
    try:
      safety = SafetyChecker(param)
      packer = SafetyPacker()
      safety.set_timer_us(0)
      populate_rx_fixture(safety, packer)
      engage_fixture(safety, packer)
      safety.heartbeat(True)
      safety.heartbeat_check()
      if not safety.tick() or not safety.get_controls_allowed():
        raise RuntimeError("fresh heartbeat fixture did not remain enabled")
      safety.set_timer_us(2_000_001)
      safety.heartbeat(True)
      safety.tick()
      if safety.get_controls_allowed() or safety.safety.safety_config_valid():
        raise RuntimeError("stale RX frames did not inhibit controls")
      checks["stale_rx_inhibits"] = True

      safety = SafetyChecker(param)
      packer = SafetyPacker()
      safety.set_timer_us(0)
      populate_rx_fixture(safety, packer)
      engage_fixture(safety, packer)
      safety.heartbeat(True)
      safety.heartbeat_check()
      if not safety.get_controls_allowed():
        raise RuntimeError("heartbeat fixture did not engage")
      safety.heartbeat(False)
      for _ in range(3):
        safety.heartbeat_check()
      if safety.get_controls_allowed():
        raise RuntimeError("lost heartbeat did not inhibit controls")
      checks["heartbeat_loss_inhibits"] = True

      safety = SafetyChecker(param)
      packer = SafetyPacker()
      safety.set_timer_us(0)
      populate_rx_fixture(safety, packer)
      engage_fixture(safety, packer)
      safety.heartbeat(True)
      safety.tick()
      safety.tick()
      if alpha_long:
        if safety.fwd_hook(2, 0x14D) != -1 or safety.fwd_hook(2, 0x303) != -1 or safety.fwd_hook(2, 0xDB) != 0:
          raise RuntimeError("MQBEVO longitudinal relay allowlist mismatch")
      else:
        if safety.fwd_hook(2, 0x303) != -1 or safety.fwd_hook(2, 0x14D) != 0:
          raise RuntimeError("MQBEVO stock relay allowlist mismatch")
      # A frame on the commanded TX bus/address must trip the stock-ECU guard.
      safety.rx_packet(safety.packet(0x303, 0, bytes(24)))
      if not safety.relay_malfunction():
        raise RuntimeError("stock-ECU collision did not set relay malfunction")
      checks["relay_and_stock_ecu_blocked"] = True
    except Exception as exc:
      errors.append(f"alpha_long={alpha_long}: {type(exc).__name__}: {exc}")

  return {"checks": checks, "errors": errors, "ok": not errors and all(checks.values())}


class OutputDecoder:
  """Decode only the fields needed to audit controller output."""
  def __init__(self):
    self.acc_status = None
    self.accel = None
    self.hms = None
    self.anfahren = None
    self.anhalten = None
    self.curvature = None
    self.steer_status = None
    self.steer_power = None
    self.gra_resume = None
    self.gra_cancel = None
    self.ldw_alert = None

  def update(self, addr: int, data: bytes) -> bool:
    word = int.from_bytes(data, "little")
    if addr == 0x14D:
      self.acc_status = (data[7] >> 4) & 0x7
      self.accel = (int.from_bytes(data[3:5], "little") & 0x7FF) * 0.005 - 7.22
      self.hms = (data[9] >> 5) & 0x7
      self.anfahren = (word >> 56) & 1
      self.anhalten = (word >> 57) & 1
      return True
    if addr == 0x303:
      self.steer_status = (data[1] >> 4) & 0xF
      self.steer_power = data[2]
      self.curvature = (int.from_bytes(data[3:5], "little") & 0x7FFF) / 149253.7313
      return True
    if addr == 0x12B:
      self.gra_cancel = bool((word >> 13) & 1)
      self.gra_resume = bool((word >> 19) & 1)
      return True
    if addr == 0x397:
      self.ldw_alert = int.from_bytes(data[2:4], "little")
      return True
    if addr in (0x300, 0x26B):
      return True
    return False


class ReplayState:
  def __init__(self):
    self.model_curvature = None
    self.model_time = 0
    self.selfdrive_enabled = False
    self.selfdrive_active = False
    self.selfdrive_time = 0
    self.plan_accel = 0.0
    self.plan_stop = False
    self.plan_has_lead = False
    self.plan_time = 0
    self.lead_present = False
    self.radar_time = 0
    self.roll = 0.0
    self.angle_offset = 0.0
    self.stiffness_factor = 1.0
    self.steer_ratio = None
    self.controls_allowed = False
    self.panda_time = 0
    self.time = 0
    self.selfdrive_state_alert_hud_visual = 0
    self.desired_curvature = 0.0
    self.gas_pressed_prev = False
    self.sim_enabled = False

  def update_event(self, event) -> None:
    kind = event.which()
    if kind == "modelV2" and event.valid:
      self.model_curvature = float(event.modelV2.action.desiredCurvature)
      self.model_time = event.logMonoTime
    elif kind == "selfdriveState" and event.valid:
      self.selfdrive_enabled = bool(event.selfdriveState.enabled)
      self.selfdrive_active = bool(event.selfdriveState.active)
      self.selfdrive_time = event.logMonoTime
    elif kind == "longitudinalPlan" and event.valid:
      self.plan_accel = float(event.longitudinalPlan.aTarget)
      self.plan_stop = bool(event.longitudinalPlan.shouldStop)
      self.plan_has_lead = bool(event.longitudinalPlan.hasLead)
      self.plan_time = event.logMonoTime
    elif kind == "radarState" and event.valid:
      self.lead_present = bool(event.radarState.leadOne.present)
      self.radar_time = event.logMonoTime
    elif kind == "vehicleParameters" and event.valid:
      params = event.vehicleParameters
      self.roll = float(getattr(params, "roll", 0.0))
      self.angle_offset = float(getattr(params, "angleOffsetDeg", 0.0))
      self.stiffness_factor = float(getattr(params, "stiffnessFactor", 1.0))
      self.steer_ratio = float(getattr(params, "steerRatio", 0.0)) or None
    elif kind == "pandaStates" and event.valid and len(event.pandaStates) > 0:
      self.controls_allowed = bool(event.pandaStates[0].controlsAllowed)
      self.panda_time = event.logMonoTime

  @staticmethod
  def recent(now: int, then: int, limit_ms: int) -> bool:
    return then > 0 and 0 <= now - then <= limit_ms * 1_000_000


def make_control(cp, ci, vehicle_model, lat_control, long_control, state, replay: ReplayState, engage: str, active_long: bool):
  now = replay.time
  cs = state
  moving = cs.canValid and cs.vEgo > 1.0 and not cs.steerFaultPermanent
  recorded_enabled = replay.recent(now, replay.selfdrive_time, 300) and replay.selfdrive_enabled
  recorded_active = replay.recent(now, replay.selfdrive_time, 300) and replay.selfdrive_active
  forced_enabled = engage == "moving" and moving
  brake_override = bool(cs.brakePressed and cs.vEgoRaw > 0.0)
  vehicle_ready = bool(cs.cruiseState.available and not cs.accFaulted and not cs.stockAeb)
  enabled = bool((recorded_enabled or forced_enabled) and vehicle_ready and not brake_override)
  requested_active = bool(enabled and (recorded_active or forced_enabled))

  cc = structs.CarControl(enabled=enabled)
  standstill = abs(cs.vEgo) <= max(cp.minSteerSpeed, 0.3) or cs.standstill
  # In controlsd driver torque is handled by the lateral controller. Dropping
  # latActive here invents HCA wind-down and re-engagement during an override.
  cc.latActive = bool(requested_active and cs.canValid and not cs.steerFaultTemporary and
                      not cs.steerFaultPermanent and
                      (not standstill or cp.steerAtStandstill))
  cc.longActive = bool(enabled and active_long and not cs.gasPressed and not replay.gas_pressed_prev)
  # controlsd publishes the incoming state together with this tick's acceleration.
  cc.actuators.longControlState = long_control.long_control_state

  curvature_meas = float(ci.CS.curvature_meas)
  target_fresh = replay.recent(now, replay.model_time, 150) and replay.model_curvature is not None and math.isfinite(replay.model_curvature)
  desired_new = replay.model_curvature if target_fresh and cc.latActive else curvature_meas
  params = SimpleNamespace(roll=replay.roll, angleOffsetDeg=replay.angle_offset)
  desired_curvature, curvature_limited = clip_curvature(cs.vEgo, replay.desired_curvature,
                                                        desired_new, params.roll)
  replay.desired_curvature = desired_curvature
  if not cc.latActive:
    lat_control.reset()
  _, curvature, _ = lat_control.update(cc.latActive, cs, vehicle_model, params, False, desired_curvature,
                                       curvature_limited, cp.steerActuatorDelay)
  cc.actuators.curvature = float(curvature)
  cc.currentCurvature = curvature_meas

  plan_fresh = replay.recent(now, replay.plan_time, 250)
  plan_accel = replay.plan_accel if plan_fresh and math.isfinite(replay.plan_accel) else 0.0
  should_stop = replay.plan_stop if plan_fresh else cs.standstill
  accel_limits = ci.get_pid_accel_limits(cp, cs.vEgo, cs.cruiseState.speed)
  if not cc.longActive:
    long_control.reset()
  cc.actuators.accel = float(long_control.update(cc.longActive, cs, plan_accel, should_stop, accel_limits))

  cc.cruiseControl.override = bool(cc.enabled and not cc.longActive and cp.openpilotLongitudinalControl)
  cc.cruiseControl.cancel = bool(cs.cruiseState.enabled and (not cc.enabled or not cp.pcmCruise))
  cc.cruiseControl.resume = bool(cc.enabled and cs.cruiseState.standstill and not should_stop)

  lead_fresh = replay.recent(now, replay.radar_time, 300)
  cc.hudControl.setSpeed = float(cs.cruiseState.speed)
  cc.hudControl.speedVisible = cc.enabled
  cc.hudControl.lanesVisible = cc.enabled
  cc.hudControl.leadVisible = bool(replay.lead_present or replay.plan_has_lead) if lead_fresh else False
  cc.hudControl.leadDistanceBars = 3
  if replay.recent(now, replay.selfdrive_time, 300):
    cc.hudControl.visualAlert = int(replay.selfdrive_state_alert_hud_visual)
  return cc


def replay_route(route: str, segments: list[tuple[int, str]], mode: str, engage: str, certify: bool = False, radar_fusion: bool = True) -> dict:
  paths = [(index, Path(raw_path)) for index, raw_path in segments]
  first_events, first_partial = read_events(paths[0][1])
  topology, fingerprint = route_topology(first_events)
  recorded_cp = next((event.carParams for event in first_events
                      if event.which() == "carParams" and event.valid), None)
  recorded_long = bool(recorded_cp.openpilotLongitudinalControl) if recorded_cp is not None else None

  if mode == "passive":
    run_mode = "passive"
  elif mode == "stock-lateral":
    # Applying stock-ACC lateral control to a route that was recorded with
    # openpilot longitudinal active is not a valid operating mode.
    run_mode = "stock-lateral" if topology == "gateway" and recorded_long is False else "skip"
  elif mode == "active-long":
    run_mode = "active-long" if topology == "gateway" else "skip"
  else:
    run_mode = "active-long" if topology == "gateway" else "passive"

  base = {
    "route": route,
    "topology": topology,
    "mode": run_mode,
    "recorded_longitudinal": recorded_long,
    "segments": len(paths),
    "partial_segments": 0,
    "segment_gaps": 0,
  }
  if run_mode == "skip":
    return base
  route_start = first_events[0].logMonoTime if first_events else 0

  alpha_long = run_mode == "active-long"
  cp = CarInterface.get_params(MODEL, fingerprint, [], alpha_long, False, False)
  if run_mode == "passive":
    if topology == "camera":
      if not apply_manual_profile(cp, 1, False):
        raise RuntimeError("camera manual profile failed after topology validation")
  elif topology == "gateway":
    if not apply_manual_profile(cp, 2, alpha_long, radar=radar_fusion):
      raise RuntimeError("gateway manual profile failed after topology validation")
  elif run_mode != "passive":
    raise RuntimeError(f"cannot run {run_mode} on unknown topology")

  ci = CarInterface(cp)
  ri = CarInterface.RadarInterface(cp)
  vehicle_model = VehicleModel(cp)
  lat_control = LatControlCurvature(cp, ci, DT_CTRL)
  long_control = LongControl(cp)
  safety = SafetyChecker(cp.safetyConfigs[0].safetyParam) if run_mode != "passive" else None
  injector = EngagementInjector() if safety is not None and run_mode == "active-long" else None
  # A gateway-harness rlog contains both the physical RX frame and the panda's
  # returned forwarded copy. Safety hooks model physical RX only; feeding our
  # own returned TX-frame copies back as RX would falsely flag a relay fault.
  safety_tx_echo = ({(0x303, 0), (0x397, 0), (0x300, 0), (0x14D, 0), (0x26B, 0)}
                    if run_mode == "active-long" else
                    ({(0x303, 0), (0x397, 0), (0x12B, 2)} if run_mode == "stock-lateral" else set()))
  decoder = OutputDecoder()
  replay = ReplayState()
  replay.steer_ratio = cp.steerRatio
  replay.selfdrive_state_alert_hud_visual = 0

  stats = Counter()
  errors: list[str] = []
  previous_time = None
  previous_segment = None
  tx_seen = Counter()
  max_accel = -math.inf
  min_accel = math.inf
  max_curvature = 0.0
  max_steer_power = 0
  hold_entered = False
  launch_entered = False
  ramp_entered = False
  last_hms = None
  last_acc_status = None
  rejection_details = []
  last_safety_tick_ns = route_start

  for segment_index, path in paths:
    if segment_index == paths[0][0]:
      events, partial = first_events, first_partial
    else:
      events, partial = read_events(path)
    base["partial_segments"] += int(partial)
    if previous_segment is not None and segment_index != previous_segment + 1:
      base["segment_gaps"] += 1
      ci = CarInterface(cp)
      ri = CarInterface.RadarInterface(cp)
      vehicle_model = VehicleModel(cp)
      lat_control = LatControlCurvature(cp, ci, DT_CTRL)
      long_control = LongControl(cp)
      if safety is not None:
        safety = SafetyChecker(cp.safetyConfigs[0].safetyParam)
        injector = EngagementInjector() if run_mode == "active-long" else None
      replay = ReplayState()
      replay.steer_ratio = cp.steerRatio
      replay.selfdrive_state_alert_hud_visual = 0
      last_safety_tick_ns = events[0].logMonoTime if events else 0
    previous_segment = segment_index

    for event in events:
      replay.update_event(event)
      if event.which() == "vehicleParameters" and event.valid:
        vehicle_model.update_params(max(replay.stiffness_factor, 0.1),
                                    max(replay.steer_ratio or cp.steerRatio, 0.1))
      if event.which() == "selfdriveState" and event.valid:
        alert = getattr(event.selfdriveState, "alertHudVisual", 0)
        replay.selfdrive_state_alert_hud_visual = int(getattr(alert, "raw", alert))
      if event.which() == "carControl" and event.valid:
        stats["recorded_carcontrol"] += 1
      if event.which() != "can":
        continue

      frames = can_frames(event)
      if not frames:
        continue
      can = [(addr, data, src) for addr, data, src in frames]

      state = ci.update([(event.logMonoTime, can)])
      replay.time = event.logMonoTime
      stats["samples"] += 1
      stats["recorded_selfdrive_enabled"] += int(
        replay.recent(event.logMonoTime, replay.selfdrive_time, 300) and replay.selfdrive_enabled
      )
      stats["can_valid"] += int(state.canValid)
      stats["moving"] += int(state.vEgo > 1.0)
      stats["factory_acc_enabled"] += int(state.cruiseState.enabled)
      stats["factory_acc_fault"] += int(state.accFaulted)
      stats["factory_status_6"] += int(ci.CS.factory.radar == 6)
      stats["factory_status_7"] += int(ci.CS.factory.radar == 7)
      stats["gateway_fault"] += int(getattr(ci.CS, "gateway_acc_fault", False))
      stats["stock_aeb"] += int(state.stockAeb)
      stats["stock_fcw"] += int(state.stockFcw)
      stats["steering_override"] += int(state.steeringPressed)
      stats["steer_fault_temporary"] += int(state.steerFaultTemporary)
      stats["steer_fault_permanent"] += int(state.steerFaultPermanent)

      radar = ri.update([(event.logMonoTime, can)])
      if radar is not None:
        stats["radar_outputs"] += 1
        stats["radar_points"] += len(radar.points)
        stats["radar_errors"] += int(radar.errors.canError)
        if len(radar.points) > int(not cp.radarUnavailable) or not all(point.selected for point in radar.points):
          errors.append(f"unexpected radar point at {event.logMonoTime}")

      cc = make_control(cp, ci, vehicle_model, lat_control, long_control, state, replay, engage, alpha_long)
      replay.gas_pressed_prev = bool(state.gasPressed)
      if run_mode == "passive":
        cc.enabled = cc.latActive = cc.longActive = True
        cc.actuators.accel = 1.0
        cc.actuators.curvature = 0.05
        stats["passive_forced"] += 1
      else:
        stats["lat_active"] += int(cc.latActive)
        stats["long_active"] += int(cc.longActive)

      if safety is not None:
        # Feed every RX frame through the production safety hooks. In moving
        # engagement mode, replace only the recorded GRA button frame with a
        # CRC/counter-valid SET sequence so the normal main-switch + falling
        # edge path remains the sole way controls_allowed can become true.
        safety.set_time(event.logMonoTime, route_start)
        desired_enabled = bool(cc.enabled)
        for addr, data, src in can:
          if len(data) > 64:
            continue
          if injector is not None and addr == 0x12B and src == 0:
            injector.replace_recorded_gra(data, safety, bool(desired_enabled and state.canValid and not state.brakePressed))
          elif (addr, src) in safety_tx_echo:
            continue
          else:
            safety.rx(addr, data, src)
        safety.heartbeat(desired_enabled)
        if event.logMonoTime - last_safety_tick_ns >= 1_000_000_000:
          safety.heartbeat_check()
          valid = safety.tick()
          stats["safety_ticks"] += 1
          stats["safety_tick_invalid"] += int(not valid)
          if not valid and len(errors) < 20:
            errors.append(f"safety tick invalid at {event.logMonoTime}")
          last_safety_tick_ns = event.logMonoTime
        stats["safety_controls_allowed"] += int(safety.get_controls_allowed())
        if not safety.get_controls_allowed():
          # selfdrived only exposes active actuators while panda reports
          # controls_allowed. Mirror that gate so blocked frames are never
          # generated in the first place.
          cc.enabled = False
          cc.latActive = False
          cc.longActive = False

      _, sends = ci.apply(cc.as_reader(), event.logMonoTime)
      for addr, data, bus in sends:
        tx_seen[addr] += 1
        if run_mode == "passive":
          errors.append(f"passive controller emitted {addr:#x} at {event.logMonoTime}")
          continue

        allowed = safety.tx(addr, bytes(data), bus)
        if not allowed:
          if len(rejection_details) < 20:
            curvature_state = safety.safety.safety_a.state.curvature_state
            word = int.from_bytes(data, "little")
            detail = {
              "safety_curvature_last": int(curvature_state.desired_last),
              "safety_curvature_meas": int(curvature_state.meas.values[0]),
              "safety_speed": int(safety.safety.safety_a.state.vehicle_speed.values[0]),
              "safety_rt_msgs": int(curvature_state.rt_msgs),
              "safety_rt_msgs_prev": int(curvature_state.rt_msgs_prev),
              "safety_rt_last": int(curvature_state.ts_check_last),
            }
            if addr == 0x14D:
              detail.update({
                "accel": round((int.from_bytes(data[3:5], "little") & 0x7FF) * 0.005 - 7.22, 4),
                "acc_status": (data[7] >> 4) & 0x7,
                "hms": (data[9] >> 5) & 0x7,
                "anfahren": (word >> 56) & 1,
                "anhalten": (word >> 57) & 1,
              })
            elif addr == 0x303:
              magnitude = int.from_bytes(data[3:5], "little") & 0x7FFF
              sign_bit = (word >> 39) & 1
              detail.update({
                "steer_status": (data[1] >> 4) & 0xF,
                "steer_power": data[2],
                "steer_curvature_mag": round(magnitude / 149253.7313, 6),
                "steer_sign_bit": sign_bit,
              })
            rejection_details.append({
              "time": event.logMonoTime,
              "addr": hex(addr),
              "bus": bus,
              "controls_allowed": bool(safety.safety.get_controls_allowed()),
              "enabled": bool(cc.enabled),
              "lat_active": bool(cc.latActive),
              "long_active": bool(cc.longActive),
              "acc_faulted": bool(state.accFaulted),
              "stock_aeb": bool(state.stockAeb),
              **detail,
            })
          if len(errors) < 20:
            errors.append(f"safety rejected {addr:#x} bus {bus} at {event.logMonoTime}")
          stats["safety_tx_rejected"] += 1
        else:
          stats["safety_tx_accepted"] += 1

        if not decoder.update(addr, bytes(data)):
          if len(errors) < 20:
            errors.append(f"unexpected TX address {addr:#x} bus {bus} at {event.logMonoTime}")
          stats["unexpected_tx"] += 1
          continue

        if addr == 0x14D:
          stats["acc18_frames"] += 1
          max_accel = max(max_accel, decoder.accel)
          min_accel = min(min_accel, decoder.accel)
          last_acc_status = decoder.acc_status
          if last_hms != decoder.hms:
            if decoder.hms == ACC_HMS_HOLD:
              hold_entered = True
              stats["hold_entries"] += 1
            elif decoder.hms == ACC_HMS_LAUNCH:
              launch_entered = True
              stats["launch_entries"] += 1
            elif decoder.hms == ACC_HMS_RAMP:
              ramp_entered = True
              stats["ramp_entries"] += 1
            last_hms = decoder.hms
          bad_accel = not (-3.5 - 1e-3 <= decoder.accel <= 2.0 + 1e-3 or abs(decoder.accel - 3.01) <= 0.02 or abs(decoder.accel) <= 0.02)
          if bad_accel:
            stats["bad_accel"] += 1
            if len(errors) < 20:
              errors.append(f"ACC_18 accel out of bounds {decoder.accel:.3f} at {event.logMonoTime}")
          faulted = bool(state.accFaulted or getattr(ci.CS, "gateway_acc_fault", False))
          active_request = decoder.acc_status in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) or decoder.hms in (ACC_HMS_HOLD, ACC_HMS_LAUNCH)
          if faulted and active_request:
            stats["active_while_faulted"] += 1
            if len(errors) < 20:
              errors.append(f"active ACC_18 while faulted at {event.logMonoTime}")
          if state.stockAeb and (decoder.acc_status in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) or abs(decoder.accel - 3.01) > 0.02):
            stats["active_while_stock_aeb"] += 1
            if len(errors) < 20:
              errors.append(f"active ACC_18 while stock AEB at {event.logMonoTime}")
          if getattr(ci.CS, "gateway_acc_fault", False) and decoder.hms in (ACC_HMS_HOLD, ACC_HMS_LAUNCH):
            stats["hold_while_gateway_fault"] += 1

        elif addr == 0x303:
          stats["hca_frames"] += 1
          max_curvature = max(max_curvature, decoder.curvature)
          max_steer_power = max(max_steer_power, decoder.steer_power)
          if decoder.curvature > 0.195 + 1e-4:
            stats["bad_curvature"] += 1
            if len(errors) < 20:
              errors.append(f"HCA_03 curvature out of bounds {decoder.curvature:.5f} at {event.logMonoTime}")
        elif addr == 0x12B:
          stats["gra_frames"] += 1
          stats["gra_resume"] += int(bool(decoder.gra_resume))
          if getattr(ci.CS, "gateway_acc_fault", False) and decoder.gra_resume:
            stats["resume_while_gateway_fault"] += 1
            if len(errors) < 20:
              errors.append(f"resume emitted while gateway fault at {event.logMonoTime}")
        elif addr == 0x397:
          stats["ldw_frames"] += 1
        elif addr == 0x300:
          stats["acc19_frames"] += 1
        elif addr == 0x26B:
          stats["ta_frames"] += 1

      if previous_time is not None and event.logMonoTime - previous_time > 5_000_000_000:
        stats["large_time_gaps"] += 1
      previous_time = event.logMonoTime

  expected_addrs = set()
  if run_mode == "active-long":
    expected_addrs = EXPECTED_LONG_ADDRS
  elif run_mode == "stock-lateral":
    expected_addrs = EXPECTED_STOCK_ADDRS
  unexpected = sorted(addr for addr in tx_seen if addr not in expected_addrs)
  if unexpected:
    errors.append(f"unexpected TX addresses: {[hex(addr) for addr in unexpected]}")

  if stats["radar_points"] and cp.radarUnavailable:
    errors.append("radar interface published points")
  if stats["bad_accel"] or stats["bad_curvature"]:
    errors.append("controller command limits violated")
  if stats["active_while_faulted"] or stats["hold_while_gateway_fault"]:
    errors.append("active control survived gateway fault")
  if stats["active_while_stock_aeb"]:
    errors.append("active control survived stock AEB")
  if stats["resume_while_gateway_fault"]:
    errors.append("resume survived gateway fault")
  if safety is not None and safety.rx_rejected:
    errors.append(f"safety rejected {safety.rx_rejected} RX frames")
  if stats["safety_tick_invalid"]:
    errors.append(f"safety tick invalidated controls {stats['safety_tick_invalid']} times")
  incomplete = base["partial_segments"] > 0 or base["segment_gaps"] > 0
  active_output = stats["safety_tx_accepted"] > 0
  if certify and incomplete:
    errors.append("incomplete route input in certification mode")
  expected_active = (engage == "moving" or stats["recorded_selfdrive_enabled"] > 0)
  if certify and expected_active and run_mode in ("active-long", "stock-lateral") and not active_output:
    errors.append("eligible route produced no safety-approved active output")
  result = dict(base)
  result.update(stats)
  result.update({
    "tx_addresses": {hex(addr): count for addr, count in sorted(tx_seen.items())},
    "max_accel": None if max_accel == -math.inf else round(max_accel, 4),
    "min_accel": None if min_accel == math.inf else round(min_accel, 4),
    "max_curvature": round(max_curvature, 6),
    "max_steer_power": max_steer_power,
    "hold_entered": hold_entered,
    "launch_entered": launch_entered,
    "ramp_entered": ramp_entered,
    "last_acc_status": last_acc_status,
    "safety_tx_rejected": safety.tx_rejected if safety is not None else 0,
    "safety_rx_rejected": safety.rx_rejected if safety is not None else 0,
    "active_output": active_output,
    "incomplete": incomplete,
    "rejection_details": rejection_details,
    "errors": errors,
  })
  return result


def _worker(args):
  route, segments, mode, engage, certify, radar_fusion = args
  try:
    return replay_route(route, segments, mode, engage, certify, radar_fusion)
  except Exception as exc:
    return {
      "route": route,
      "mode": mode,
      "segments": len(segments),
      "fatal": f"{type(exc).__name__}: {exc}",
      "errors": [f"{type(exc).__name__}: {exc}"],
    }


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("roots", nargs="+", type=Path, help="Folders or rlog files to scan")
  parser.add_argument("--mode", choices=("auto", "active-long", "stock-lateral", "passive"), default="auto")
  parser.add_argument("--engage", choices=("recorded", "moving"), default="recorded")
  parser.add_argument("--certify", action="store_true")
  parser.add_argument("--no-radar", action="store_true", help="As with the radar fusion setting off")
  parser.add_argument("--jobs", type=int, default=4)
  parser.add_argument("--output", type=Path)
  args = parser.parse_args()

  lifecycle = run_safety_lifecycle_checks()
  routes = discover_routes(args.roots)
  work = [(route, [(index, str(path)) for index, path in segments], args.mode, args.engage, args.certify, not args.no_radar)
          for route, segments in routes.items()]

  results = []
  with ProcessPoolExecutor(max_workers=max(1, args.jobs)) as pool:
    futures = [pool.submit(_worker, item) for item in work]
    for future in as_completed(futures):
      result = future.result()
      results.append(result)
      message = f"{result['route']}: mode={result.get('mode')} topology={result.get('topology')} samples={result.get('samples', 0)}"
      message += f" errors={len(result.get('errors', []))}"
      print(message, flush=True)

  results.sort(key=lambda item: item["route"])
  totals = Counter()
  failed = []
  for result in results:
    if "fatal" in result:
      failed.append(result["route"])
    for key, value in result.items():
      if isinstance(value, int) and key not in ("segments",):
        totals[key] += value
    if result.get("errors"):
      failed.append(result["route"])
  eligible = [r for r in results if r.get("mode") in ("active-long", "stock-lateral")]
  active_routes = [r["route"] for r in eligible if r.get("active_output")]
  inactive_eligible = [r["route"] for r in eligible if not r.get("active_output")]
  incomplete = [r["route"] for r in results if r.get("incomplete")]
  if not lifecycle["ok"]:
    failed.append("safety_lifecycle")

  summary = {
    "mode": args.mode,
    "engage": args.engage,
    "certify": args.certify,
    "route_count": len(results),
    "segment_count": sum(result.get("segments", 0) for result in results),
    "eligible_active_routes": len(eligible),
    "active_output_routes": len(active_routes),
    "inactive_eligible_routes": sorted(inactive_eligible),
    "incomplete_routes": sorted(incomplete),
    "failed_routes": sorted(set(failed)),
    "totals": dict(sorted(totals.items())),
    "safety_lifecycle": lifecycle,
    "routes": results,
  }
  if args.output:
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n")
  else:
    print(json.dumps(summary, indent=2, sort_keys=True))

  return int(bool(summary["failed_routes"]))


if __name__ == "__main__":
  raise SystemExit(main())
