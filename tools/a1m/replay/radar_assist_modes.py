"""Compare stock controls with the archived Shadow and Assist modes (eb6469c20) on recorded Tiguan rides offline."""

import argparse
import json
import math
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from types import SimpleNamespace

import capnp

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.lead_observer import ACC_LEAD_ADDR, ACC_LEAD_STALE_S
from opendbc.car.volkswagen.tiguan import apply_manual_profile
from opendbc.car.volkswagen.values import CAR, DBC, CanBus
from openpilot.a1m.radar_assist.tracking import EvidenceTracker
from openpilot.a1m.radar_assist.weather import WeatherTracker
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, RadarD
from openpilot.tools.lib.logreader import LogReader
from tools.a1m.replay.legacy_controls import LegacyLongitudinalPlanner, LegacyRadarD
from tools.a1m.replay.legacy_radar import Mode, PlannerAssist, RADAR_ONLY_A_MIN, RadarAssist
from tools.a1m.replay.legacy_radar.mode import KEY

WEATHER_NS = 1_000_000_000
STATE_MATCHED = 2
STATE_BRIDGE = 3
STATE_RADAR_ONLY = 4


class ReplayParams:
  def __init__(self, mode: Mode):
    self.mode = int(mode)

  def get(self, key):
    return self.mode if key == KEY else None


class ReplayRadarSM:
  def __init__(self, services, data, mono_times, car_frame):
    self.services = services
    self.data = data
    self.seen = dict.fromkeys(services, True)
    self.valid = dict.fromkeys(services, True)
    self.logMonoTime = mono_times
    self.recv_frame = {"carState": car_frame}

  def __getitem__(self, key):
    return self.data[key]

  def all_checks(self, services=None):
    return True


class PlannerSM:
  def __init__(self, data):
    self.data = data

  def __getitem__(self, key):
    return self.data[key]


def replay_cp():
  cp = CarInterface.get_params(CAR.VOLKSWAGEN_TIGUAN_MK3, gen_empty_fingerprint(), [], True, False, False)
  if not apply_manual_profile(cp, 2, True):
    raise RuntimeError("Tiguan gateway profile did not apply")
  return cp


def default_controls_state(active: bool):
  return log.ControlsState.new_message(longControlState="pid" if active else "off", forceDecel=False)


def default_selfdrive_state():
  return log.SelfdriveState.new_message(personality="standard")


def default_vehicle_parameters():
  return SimpleNamespace(roll=0.0)


class ModeRuntime:
  def __init__(self, cp, mode: Mode):
    self.mode = mode
    self.params = ReplayParams(mode)
    self.radar = RadarD(cp.radarDelay) if mode == Mode.OFF else LegacyRadarD(cp.radarDelay, RadarAssist(cp, self.params))
    self.planner = LegacyLongitudinalPlanner(cp, PlannerAssist(cp, self.params)) if mode == Mode.ASSIST else LongitudinalPlanner(cp)
    self.control = LongControl(cp)
    self.plan = None
    self.plan_time_ns = 0


class RouteSimulation:
  def __init__(self, route: str, segments: list[tuple[int, Path]]):
    self.route = route
    self.segments = segments
    self.cp = replay_cp()
    self.ci = CarInterface(self.cp)
    self.stats = defaultdict(float)
    self.state_counts = Counter()
    self.events = []
    self.event_counts = Counter()
    self.best = {}
    self.mode_names = {Mode.OFF: "off", Mode.SHADOW: "shadow", Mode.ASSIST: "assist"}
    self.runtimes = {mode: ModeRuntime(self.cp, mode) for mode in Mode}
    self._init_segment_state()

  def _init_segment_state(self):
    self.ext = CANParser(DBC[self.cp.carFingerprint][Bus.pt], [("ACC_19", float("nan"))], CanBus(self.cp).ext)
    self.pt = CANParser(
      DBC[self.cp.carFingerprint][Bus.pt],
      [("Licht_hinten_01", float("nan")), ("Gateway_72", float("nan"))],
      CanBus(self.cp).pt,
    )
    self.tracker = EvidenceTracker()
    self.weather = WeatherTracker()
    self.last_acc_ns = 0
    self.last_weather_ns = 0
    self.last_model_ns = 0
    self.car_frame = 0
    self.previous_event_ns = 0
    self.latest = {}
    self.latest_time = {}
    self.prev_plan = dict.fromkeys(Mode)
    self.prev_plan_time = dict.fromkeys(Mode, 0)
    self.prev_plan_active = dict.fromkeys(Mode, False)
    self.prev_control = dict.fromkeys(Mode)
    self.prev_control_time = dict.fromkeys(Mode, 0)
    self.prev_control_active = dict.fromkeys(Mode, False)

  def _reset_runtimes(self):
    self.runtimes = {mode: ModeRuntime(self.cp, mode) for mode in Mode}
    self._init_segment_state()

  def _note(self, kind: str, now: int, **fields):
    if self.event_counts[kind] >= 50:
      return
    self.event_counts[kind] += 1
    self.events.append({"kind": kind, "segment": getattr(self, "current_segment", -1), "time_s": round(now * 1e-9, 3), **fields})

  def _best(self, kind: str, value: float, now: int, **fields):
    current = self.best.get(kind)
    if current is None or value > current["value"]:
      self.best[kind] = {"kind": kind, "value": float(value), "segment": getattr(self, "current_segment", -1), "time_s": round(now * 1e-9, 3), **fields}

  def _fresh(self, kind: str, now: int, limit_ms: int) -> bool:
    return kind in self.latest_time and 0 <= now - self.latest_time[kind] <= limit_ms * 1_000_000

  def _is_active(self, now: int) -> bool:
    cc = self.latest.get("carControl")
    if cc is not None and self._fresh("carControl", now, 250):
      return bool(cc.longActive)
    sd = self.latest.get("selfdriveState")
    cs = self.latest.get("carState")
    if sd is not None and cs is not None and self._fresh("selfdriveState", now, 250):
      return bool(sd.enabled and not cs.brakePressed and not cs.gasPressed)
    return False

  def _planner_data(self, now: int, model, radar_state, active: bool):
    cs = self.latest["carState"]
    controls = self.latest.get("controlsState") if self._fresh("controlsState", now, 500) else None
    if controls is None:
      controls = default_controls_state(active)
    selfdrive = self.latest.get("selfdriveState") if self._fresh("selfdriveState", now, 500) else None
    if selfdrive is None:
      selfdrive = default_selfdrive_state()
    vehicle = self.latest.get("vehicleParameters") if self._fresh("vehicleParameters", now, 2000) else None
    if vehicle is None:
      vehicle = default_vehicle_parameters()
    return PlannerSM(
      {
        "carState": cs,
        "controlsState": controls,
        "selfdriveState": selfdrive,
        "vehicleParameters": vehicle,
        "modelV2": model,
        "radarState": radar_state,
      }
    )

  def _evidence_snapshot(self, now: int):
    ev = self.tracker.evidence
    fog_fresh = (
      "Licht_hinten_01" in self.pt.ts_nanos
      and self.pt.ts_nanos["Licht_hinten_01"].get("LH_Nebelschluss_aktiv", 0) > 0
      and 0 <= now - self.pt.ts_nanos["Licht_hinten_01"]["LH_Nebelschluss_aktiv"] <= WEATHER_NS
    )
    wiper_fresh = (
      "Gateway_72" in self.pt.ts_nanos
      and self.pt.ts_nanos["Gateway_72"].get("Wischer_vorne_aktiv", 0) > 0
      and 0 <= now - self.pt.ts_nanos["Gateway_72"]["Wischer_vorne_aktiv"] <= WEATHER_NS
    )
    fog_active = bool(self.pt.vl["Licht_hinten_01"]["LH_Nebelschluss_aktiv"]) if fog_fresh else False
    wiper_active = bool(self.pt.vl["Gateway_72"]["Wischer_vorne_aktiv"]) if wiper_fresh else False
    rear_fog, wipers = self.weather.update(now * 1e-9, fog_fresh, fog_active, wiper_fresh, wiper_active)
    return SimpleNamespace(
      present=bool(ev.present),
      fresh=bool(ev.fresh),
      canValid=bool(ev.can_valid),
      trackId=int(ev.track_id),
      dRel=float(ev.d_rel),
      vRel=float(ev.v_rel),
      trackAge=float(ev.track_age),
      movingFor=float(ev.moving_for),
      radarTimeNs=int(ev.radar_time_ns),
      rearFog=bool(rear_fog),
      wipers=bool(wipers),
    )

  @staticmethod
  def _lead_fields(lead):
    return (
      bool(lead.present),
      float(lead.dRel),
      float(lead.yRel),
      float(lead.vRel),
      float(lead.vLead),
      float(lead.vLeadK),
      float(lead.aLeadK),
      float(lead.modelProb),
      bool(lead.radar),
      int(lead.radarTrackId),
    )

  @staticmethod
  def _lead_equal(a, b, tol=1e-6):
    fields = RouteSimulation._lead_fields(a)
    other = RouteSimulation._lead_fields(b)
    return all(x == y if isinstance(x, (bool, int)) else abs(x - y) <= tol for x, y in zip(fields, other, strict=True))

  def _record_model(self, now: int, model):
    self.stats["model_frames"] += 1
    if "carState" not in self.latest or not self._fresh("carState", now, 150):
      self.stats["planner_skipped_no_carstate"] += 1
      return
    active = self._is_active(now)
    ev = self._evidence_snapshot(now)

    for mode, rt in self.runtimes.items():
      services = ["modelV2", "carState", "radarTracks"]
      data = {"modelV2": model, "carState": self.latest["carState"]}
      mono = {"modelV2": now, "carState": self.latest_time["carState"]}
      if mode != Mode.OFF:
        services.append("customReserved0")
        data["customReserved0"] = ev
        mono["customReserved0"] = now
      sm = ReplayRadarSM(services, data, mono, self.car_frame)
      rt.radar.update(sm, structs.RadarData())

    # Shadow must never alter the stock radar contract.
    off_lead = self.runtimes[Mode.OFF].radar.radar_state.leadOne
    shadow_lead = self.runtimes[Mode.SHADOW].radar.radar_state.leadOne
    off_lead_two = self.runtimes[Mode.OFF].radar.radar_state.leadTwo
    shadow_lead_two = self.runtimes[Mode.SHADOW].radar.radar_state.leadTwo
    self.stats["shadow_radar_mismatch"] += int(not self._lead_equal(off_lead, shadow_lead) or not self._lead_equal(off_lead_two, shadow_lead_two))

    planner_values = {}
    for mode, rt in self.runtimes.items():
      sm = self._planner_data(now, model, rt.radar.radar_state, active)
      try:
        rt.planner.update(sm)
      except Exception:
        self.stats[f"{self.mode_names[mode]}_planner_exception"] += 1
        continue
      solver_ok = rt.planner.mpc.solution_status == 0
      finite = all(
        math.isfinite(float(v))
        for v in (
          rt.planner.output_a_target,
          rt.planner.v_desired_trajectory[0],
          rt.planner.a_desired_trajectory[0],
        )
      )
      self.stats[f"{self.mode_names[mode]}_planner_frames"] += 1
      self.stats[f"{self.mode_names[mode]}_solver_fail"] += int(not solver_ok)
      self.stats[f"{self.mode_names[mode]}_nonfinite"] += int(not finite)
      rt.plan = {
        "a": float(rt.planner.output_a_target),
        "stop": bool(rt.planner.output_should_stop),
        "fcw": bool(rt.planner.fcw),
        "source": int(rt.planner.mpc.source),
      }
      rt.plan_time_ns = now
      planner_values[mode] = rt.plan

    if len(planner_values) != 3:
      return

    off, shadow, assist = (planner_values[m] for m in (Mode.OFF, Mode.SHADOW, Mode.ASSIST))
    self.stats["planner_frames"] += 1
    self.stats["active_planner_frames"] += int(active)
    self.stats["shadow_plan_delta_max"] = max(self.stats["shadow_plan_delta_max"], abs(shadow["a"] - off["a"]))
    self.stats["shadow_plan_mismatch"] += int(shadow != off)

    status = self.runtimes[Mode.ASSIST].radar.assist.status
    state = int(status["state"])
    applied = bool(status["applied"])
    self.state_counts[state] += 1

    # Verify camera-conservative inputs before they reach MPC.
    if state == STATE_MATCHED and applied:
      vm = model.leadsV3[0]
      vision_d = float(vm.x[0] - RADAR_TO_CAMERA) if len(vm.x) else math.nan
      lead = self.runtimes[Mode.ASSIST].radar.radar_state.leadOne
      if math.isfinite(vision_d) and float(lead.dRel) > vision_d + 1e-3:
        self.stats["matched_less_cautious_distance"] += 1
        self._note("matched_less_cautious", now, lead_d=float(lead.dRel), vision_d=vision_d)

    delta = assist["a"] - off["a"]
    if applied:
      self.stats["assist_applied"] += 1
      self.stats["assist_applied_active"] += int(active)
      self.stats[f"applied_state_{state}"] += 1
      self.stats[f"applied_state_{state}_active"] += int(active)
      self.stats["assist_minus_off_sum"] += delta
      if active:
        self.stats["assist_minus_off_active_sum"] += delta
      if delta > 1e-3:
        self.stats["assist_less_cautious"] += 1
        self.stats["assist_less_cautious_active"] += int(active)
        self.stats[f"less_cautious_state_{state}"] += 1
        self.stats["assist_less_cautious_max"] = max(self.stats["assist_less_cautious_max"], delta)
        if active:
          self.stats["assist_less_cautious_active_max"] = max(self.stats.get("assist_less_cautious_active_max", 0.0), delta)
        off_identity = RouteSimulation._lead_fields(self.runtimes[Mode.OFF].radar.radar_state.leadOne)
        assist_identity = RouteSimulation._lead_fields(self.runtimes[Mode.ASSIST].radar.radar_state.leadOne)
        self._best(
          "assist_less_cautious",
          delta,
          now,
          state=state,
          active=active,
          off=off["a"],
          assist=assist["a"],
          source=assist["source"],
          off_source=off["source"],
          lead_changed=off_identity != assist_identity,
          off_lead={"d": off_identity[1], "v": off_identity[3], "vLead": off_identity[4], "aLead": off_identity[6], "prob": off_identity[7]},
          assist_lead={"d": assist_identity[1], "v": assist_identity[3], "vLead": assist_identity[4], "aLead": assist_identity[6], "prob": assist_identity[7]},
        )
        if delta > 0.01:
          self._note("assist_less_cautious", now, state=state, active=active, off=off["a"], assist=assist["a"], delta=delta, source=assist["source"])
      elif delta < -1e-3:
        self.stats["assist_more_cautious"] += 1
        self.stats["assist_more_cautious_active"] += int(active)
        self.stats[f"more_cautious_state_{state}"] += 1
        self.stats["assist_more_cautious_max"] = max(self.stats["assist_more_cautious_max"], -delta)
        self._best("assist_more_cautious", -delta, now, state=state, active=active, off=off["a"], assist=assist["a"], source=assist["source"])
      else:
        self.stats["assist_same"] += 1
    elif abs(delta) > 1e-6:
      self.stats["assist_unexpected_delta"] += 1
      self._best("assist_unexpected_delta", abs(delta), now, state=state, active=active, off=off["a"], assist=assist["a"], source=assist["source"])
      self._note("assist_unexpected_delta", now, state=state, active=active, off=off["a"], assist=assist["a"], delta=delta, source=assist["source"])

    if state == STATE_RADAR_ONLY:
      self.stats["radar_only_frames"] += 1
      d_rel = float(status["fusedDRel"])
      self.stats["radar_only_d_min"] = min(self.stats.get("radar_only_d_min", 1e9), d_rel)
      self.stats["radar_only_d_max"] = max(self.stats.get("radar_only_d_max", -1e9), d_rel)
      if d_rel < 50.0:
        self.stats["radar_only_under_50m"] += 1
        self._note("radar_only_under_50m", now, d_rel=float(status["fusedDRel"]), active=active)
      if off["a"] > RADAR_ONLY_A_MIN + 1e-3 and assist["a"] < RADAR_ONLY_A_MIN - 1e-3:
        self.stats["radar_only_cap_violation"] += 1
        self._note("radar_only_cap_violation", now, off=off["a"], assist=assist["a"])
      if assist["stop"] and not off["stop"]:
        self.stats["radar_only_stop_added"] += 1
        self._note("radar_only_stop_added", now)
      if assist["fcw"] and not off["fcw"]:
        self.stats["radar_only_fcw_added"] += 1
        self._note("radar_only_fcw_added", now)

    if assist["stop"] and not off["stop"]:
      self.stats["assist_stop_added"] += 1
      self.stats["assist_stop_added_active"] += int(active)
    if assist["fcw"] and not off["fcw"]:
      self.stats["assist_fcw_added"] += 1
      self.stats["assist_fcw_added_active"] += int(active)

    # Planner acceleration smoothness, measured only while engaged.
    pair_steps = {}
    previous_plan = {mode: self.prev_plan[mode] for mode in Mode}
    previous_plan_time = {mode: self.prev_plan_time[mode] for mode in Mode}
    previous_plan_active = {mode: self.prev_plan_active[mode] for mode in Mode}
    for mode, value in planner_values.items():
      name = self.mode_names[mode]
      prev, prev_t = previous_plan[mode], previous_plan_time[mode]
      if active and previous_plan_active[mode] and prev is not None and 0 < now - prev_t <= 150_000_000:
        step = abs(value["a"] - prev["a"])
        pair_steps[mode] = step
        self.stats[f"{name}_planner_abs_step_sum"] += step
        self.stats[f"{name}_planner_step_n"] += 1
        self.stats[f"{name}_planner_step_max"] = max(self.stats[f"{name}_planner_step_max"], step)
        self._best(f"{name}_planner_step_max", step, now, state=state, active=active, a=value["a"], prev_a=prev["a"], source=value["source"])
        self.stats[f"{name}_planner_step_over_1"] += int(step > 1.0)
        self.stats[f"{name}_planner_step_over_0_5"] += int(step > 0.5)
        self.stats[f"{name}_planner_sign_change"] += int(value["a"] * prev["a"] < -0.0025)
      self.prev_plan[mode] = value
      self.prev_plan_time[mode] = now
      self.prev_plan_active[mode] = active

    if Mode.OFF in pair_steps and Mode.ASSIST in pair_steps:
      step_off, step_assist = pair_steps[Mode.OFF], pair_steps[Mode.ASSIST]
      if step_assist > step_off + 0.25 and step_assist > 0.25:
        self.stats["assist_planner_step_worse"] += 1
        self.stats["assist_planner_step_worse_over_0_5"] += int(step_assist > 0.5)
        self.stats["assist_planner_step_worse_max"] = max(self.stats["assist_planner_step_worse_max"], step_assist - step_off)
        self._best(
          "assist_planner_step_worse",
          step_assist - step_off,
          now,
          state=state,
          step_off=step_off,
          step_assist=step_assist,
          off=off["a"],
          assist=assist["a"],
          prev_off=previous_plan[Mode.OFF]["a"],
          prev_assist=previous_plan[Mode.ASSIST]["a"],
        )
        self._note("assist_planner_step_worse", now, state=state, step_off=step_off, step_assist=step_assist, off=off["a"], assist=assist["a"])
      if assist["a"] * previous_plan[Mode.ASSIST]["a"] < -0.0025 and not off["a"] * previous_plan[Mode.OFF]["a"] < -0.0025:
        self._note(
          "assist_planner_sign_change_added",
          now,
          state=state,
          off=off["a"],
          assist=assist["a"],
          prev_off=previous_plan[Mode.OFF]["a"],
          prev_assist=previous_plan[Mode.ASSIST]["a"],
        )

    self.stats["planner_a_min_assist"] = min(self.stats.get("planner_a_min_assist", 1e9), assist["a"])
    self.stats["planner_a_max_assist"] = max(self.stats.get("planner_a_max_assist", -1e9), assist["a"])
    self.stats["planner_a_min_off"] = min(self.stats.get("planner_a_min_off", 1e9), off["a"])
    self.stats["planner_a_max_off"] = max(self.stats.get("planner_a_max_off", -1e9), off["a"])
    self.last_model_ns = now

  def _record_control(self, now: int, cs):
    self.stats["carstate_frames"] += 1
    active = self._is_active(now)
    limits = self.ci.get_pid_accel_limits(self.cp, cs.vEgo, cs.vCruise * 0.2777777777777778)
    commands = {}
    pair_steps = {}
    previous_control = {mode: self.prev_control[mode] for mode in Mode}
    for mode, rt in self.runtimes.items():
      if rt.plan is None:
        continue
      cmd = float(rt.control.update(active, cs, rt.plan["a"], rt.plan["stop"], limits))
      commands[mode] = cmd
      name = self.mode_names[mode]
      if active:
        self.stats[f"{name}_control_active"] += 1
        self.stats[f"{name}_control_min"] = min(self.stats.get(f"{name}_control_min", 1e9), cmd)
        self.stats[f"{name}_control_max"] = max(self.stats.get(f"{name}_control_max", -1e9), cmd)
        prev, prev_t = self.prev_control[mode], self.prev_control_time[mode]
        if self.prev_control_active[mode] and prev is not None and 0 < now - prev_t <= 30_000_000:
          step = abs(cmd - prev)
          pair_steps[mode] = step
          self.stats[f"{name}_control_step_sum"] += step
          self.stats[f"{name}_control_step_n"] += 1
          self.stats[f"{name}_control_step_max"] = max(self.stats[f"{name}_control_step_max"], step)
          self._best(
            f"{name}_control_step_max",
            step,
            now,
            cmd=cmd,
            prev_cmd=prev,
            state=int(self.runtimes[Mode.ASSIST].radar.assist.status["state"]),
            plan=self.runtimes[mode].plan,
          )
          self.stats[f"{name}_control_step_over_0_5"] += int(step > 0.5)
          self.stats[f"{name}_control_sign_change"] += int(cmd * prev < -0.0025)
      self.prev_control[mode] = cmd
      self.prev_control_time[mode] = now
      self.prev_control_active[mode] = active
    if Mode.OFF in pair_steps and Mode.ASSIST in pair_steps:
      step_off, step_assist = pair_steps[Mode.OFF], pair_steps[Mode.ASSIST]
      if step_assist > step_off + 0.15 and step_assist > 0.15:
        self.stats["assist_control_step_worse"] += 1
        self.stats["assist_control_step_worse_over_0_5"] += int(step_assist > 0.5)
        self.stats["assist_control_step_worse_max"] = max(self.stats["assist_control_step_worse_max"], step_assist - step_off)
        self._best(
          "assist_control_step_worse",
          step_assist - step_off,
          now,
          state=int(self.runtimes[Mode.ASSIST].radar.assist.status["state"]),
          step_off=step_off,
          step_assist=step_assist,
          prev_off=previous_control[Mode.OFF],
          prev_assist=previous_control[Mode.ASSIST],
          cmd_off=commands[Mode.OFF],
          cmd_assist=commands[Mode.ASSIST],
          plan_off=self.runtimes[Mode.OFF].plan,
          plan_assist=self.runtimes[Mode.ASSIST].plan,
        )
        self._note("assist_control_step_worse", now, step_off=step_off, step_assist=step_assist)
    if active and len(commands) == 3:
      delta = commands[Mode.ASSIST] - commands[Mode.OFF]
      self.stats["assist_control_minus_off_sum"] += delta
      if delta > 0.05:
        self.stats["assist_control_less_cautious"] += 1
        self.stats["assist_control_less_cautious_max"] = max(self.stats["assist_control_less_cautious_max"], delta)
      elif delta < -0.05:
        self.stats["assist_control_more_cautious"] += 1
        self.stats["assist_control_more_cautious_max"] = max(self.stats["assist_control_more_cautious_max"], -delta)
      self.stats["shadow_control_delta_max"] = max(self.stats["shadow_control_delta_max"], abs(commands[Mode.SHADOW] - commands[Mode.OFF]))
      self.stats["shadow_control_mismatch"] += int(abs(commands[Mode.SHADOW] - commands[Mode.OFF]) > 1e-9)

  def run(self):
    self.stats["segments"] = len(self.segments)
    previous_segment = None
    try:
      for segment_index, path in self.segments:
        self.current_segment = segment_index
        if previous_segment is not None and segment_index != previous_segment + 1:
          self._reset_runtimes()
          self.stats["segment_gaps"] += 1
        previous_segment = segment_index
        try:
          now = 0
          events = LogReader(str(path), sort_by_time=True)
          for event in events:
            now = int(event.logMonoTime)
            if self.previous_event_ns and now - self.previous_event_ns > 2_000_000_000:
              self._reset_runtimes()
              self.stats["time_gaps"] += 1
            self.previous_event_ns = now
            kind = event.which()
            if kind == "can":
              if not event.valid:
                continue
              frames = [(int(f.address), bytes(f.dat), int(f.src)) for f in event.can if int(f.src) in (0, 1, 2)]
              if not frames:
                continue
              can_list = [(now, frames)]
              updated = self.ext.update(can_list)
              self.pt.update(can_list)
              if ACC_LEAD_ADDR in updated:
                self.stats["acc19_frames"] += 1
                t = self.ext.ts_nanos["ACC_19"]["Lead_Distance"] * 1e-9
                cs = self.latest.get("carState")
                self.tracker.update(t, self.ext.vl["ACC_19"]["Lead_Distance"], cs.vEgo if cs is not None else 0.0)
                self.last_acc_ns = now
            elif kind == "modelV2":
              if not event.valid:
                self.stats["invalid_model"] += 1
                continue
              if self.last_acc_ns and now - self.last_acc_ns > ACC_LEAD_STALE_S * 1e9:
                self.tracker.mark_stale()
              self._record_model(now, event.modelV2)
            elif kind == "longitudinalPlan":
              if event.valid and self.last_model_ns and 0 <= now - self.last_model_ns < 100_000_000:
                recorded = float(event.longitudinalPlan.aTarget)
                for mode, rt in self.runtimes.items():
                  if rt.plan_time_ns == self.last_model_ns and rt.plan is not None:
                    delta = abs(float(rt.plan["a"]) - recorded)
                    name = self.mode_names[mode]
                    self.stats[f"{name}_vs_recorded_abs_sum"] += delta
                    self.stats[f"{name}_vs_recorded_n"] += 1
                    self.stats[f"{name}_vs_recorded_abs_max"] = max(self.stats[f"{name}_vs_recorded_abs_max"], delta)
            elif kind in ("carState", "controlsState", "selfdriveState", "vehicleParameters", "carControl"):
              if not event.valid:
                continue
              self.latest[kind] = getattr(event, kind)
              self.latest_time[kind] = now
              if kind == "carState":
                self.car_frame += 1
                self._record_control(now, event.carState)
        except (capnp.KjException, RuntimeError, OSError):
          self.stats["segment_errors"] += 1
          self.stats["first_error_time_ns"] = self.stats.get("first_error_time_ns", now)
    except Exception as exc:
      self.stats["route_error"] = 1
      self.stats["error_text"] = str(exc)
    return self.result()

  def result(self):
    float_keys = {
      "shadow_plan_delta_max",
      "assist_minus_off_sum",
      "assist_minus_off_active_sum",
      "assist_less_cautious_max",
      "assist_more_cautious_max",
      "shadow_control_delta_max",
      "assist_control_minus_off_sum",
      "assist_control_less_cautious_max",
      "assist_control_more_cautious_max",
      "planner_a_min_assist",
      "planner_a_max_assist",
      "planner_a_min_off",
      "planner_a_max_off",
      "assist_planner_step_worse_max",
      "assist_control_step_worse_max",
      "off_planner_step_max",
      "shadow_planner_step_max",
      "assist_planner_step_max",
      "off_control_step_max",
      "shadow_control_step_max",
      "assist_control_step_max",
    }
    stats = {}
    error_text = None
    for key, value in self.stats.items():
      if isinstance(value, str):
        if key == "error_text":
          error_text = value
        continue
      if key in float_keys:
        stats[key] = float(value)
      elif isinstance(value, (int, bool)):
        stats[key] = int(value)
      else:
        stats[key] = float(value)
    return {
      "route": self.route,
      "segments": [idx for idx, _ in self.segments],
      "stats": stats,
      "states": dict(self.state_counts),
      "error_text": error_text,
      "events": self.events,
      "worst": self.best,
    }


def discover(roots: list[Path]):
  groups = defaultdict(list)
  priority = ("/tiguan-drives/logs/", "/gateway-2026-12-18/realdata/", "/gateway-2026-12-17/data/media/0/realdata/", "/park-101/raw/")
  for root in roots:
    files = [root] if root.is_file() else root.rglob("rlog.zst")
    for path in files:
      name = path.parent.name
      route, sep, segment = name.rpartition("--")
      if not sep or not segment.isdigit():
        continue
      text = str(path)
      rank = next((i for i, prefix in enumerate(priority) if prefix in text), len(priority))
      groups[(route, int(segment))].append((rank, text, path))
  by_route = defaultdict(list)
  duplicates = 0
  for (route, segment), candidates in groups.items():
    candidates.sort()
    duplicates += len(candidates) - 1
    by_route[route].append((segment, candidates[0][2]))
  return {r: sorted(v) for r, v in sorted(by_route.items())}, duplicates


def run_route(item):
  route, segments = item
  return RouteSimulation(route, segments).run()


def merge_totals(results):
  total = defaultdict(float)
  states = Counter()
  all_keys = {key for result in results for key in result["stats"]}
  max_keys = {key for key in all_keys if key.endswith("_max") or key.startswith("planner_a_max_")}
  min_keys = {key for key in all_keys if key.endswith("_min") or key.startswith("planner_a_min_")}
  for result in results:
    for key, value in result["stats"].items():
      if isinstance(value, (int, float)) and not isinstance(value, bool):
        if key in max_keys:
          total[key] = max(total[key], value) if key in total else value
        elif key in min_keys:
          total[key] = min(total[key], value) if key in total else value
        else:
          total[key] += value
    states.update(result["states"])
  return dict(total), dict(states)


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--root", action="append", type=Path)
  parser.add_argument("--jobs", type=int, default=4)
  parser.add_argument("--output", type=Path)
  parser.add_argument("--route")
  parser.add_argument("--segment", type=int)
  args = parser.parse_args()
  roots = args.root or [Path("/Users/alexandrupetraru/Documents/tiguan-drives")]
  routes, duplicates = discover(roots)
  if args.route:
    routes = {k: v for k, v in routes.items() if args.route in k}
  if args.segment is not None:
    routes = {k: [(idx, path) for idx, path in v if idx == args.segment] for k, v in routes.items()}
    routes = {k: v for k, v in routes.items() if v}
  items = list(routes.items())
  results = []
  if args.jobs <= 1:
    for item in items:
      result = run_route(item)
      results.append(result)
      print(f"{result['route']}: frames={result['stats'].get('planner_frames', 0)} applied={result['stats'].get('assist_applied', 0)}", flush=True)
  else:
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
      futures = {pool.submit(run_route, item): item[0] for item in items}
      for future in as_completed(futures):
        result = future.result()
        results.append(result)
        print(f"{result['route']}: frames={result['stats'].get('planner_frames', 0)} applied={result['stats'].get('assist_applied', 0)}", flush=True)
  results.sort(key=lambda r: r["route"])
  totals, states = merge_totals(results)
  output = {
    "routes_total": len(items),
    "duplicate_segments_ignored": duplicates,
    "totals": totals,
    "states": states,
    "routes": results,
  }
  if args.output:
    args.output.write_text(json.dumps(output, indent=2, sort_keys=True) + "\n")
  print(json.dumps({"routes": len(results), "totals": totals, "states": states}, indent=2, sort_keys=True))
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
