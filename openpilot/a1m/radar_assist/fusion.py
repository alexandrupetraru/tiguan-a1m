"""Camera-first fusion of ACC_19 evidence into openpilot's radarState contract."""

import math
from dataclasses import dataclass

import numpy as np

from openpilot.a1m.radar_assist.mode import Mode, enabled_for, read_mode
from openpilot.common.realtime import DT_MDL
from openpilot.cereal import messaging

RADAR_TO_CAMERA = 1.52
BRIDGE_S = 2.0
FAR_DIST = 80.0
MIN_AGE_S = 1.0
MOVING_S = 0.5
PATH_TOL = 1.0
PATH_X0_MIN, PATH_X0_MAX = 5.0, 15.0
LEAD_ACCEL_TAU = 1.5
EVIDENCE_STALE_S = 0.15
MATCH_MAX_LATERAL = 1.0

STATE_UNAVAILABLE = 0
STATE_VISION_ONLY = 1
STATE_MATCHED = 2
STATE_BRIDGE = 3
STATE_RADAR_ONLY = 4


def path_mismatch(model, d: float, v_ego: float) -> float:
  try:
    x = np.asarray(model.position.x, dtype=float)
    y = np.asarray(model.position.y, dtype=float)
  except (AttributeError, TypeError, ValueError):
    return math.inf
  if len(x) < 2 or len(x) != len(y) or not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)) or x[-1] < d:
    return math.inf
  x0 = float(np.clip(v_ego, PATH_X0_MIN, PATH_X0_MAX))
  near = (x >= 1.0) & (x <= max(x0, 20.0))
  if near.sum() < 2:
    return math.inf
  xn, yn = x[near], y[near]
  curvature = 2.0 * float(np.sum(yn * xn * xn) / np.sum(xn**4))
  return abs(float(np.interp(d, x, y)) - curvature * d * d / 2.0)


def conservative_merge(radar: dict, vision: dict) -> dict:
  out = dict(radar)
  out["dRel"] = min(radar["dRel"], vision["dRel"])
  out["vRel"] = min(radar["vRel"], vision["vRel"])
  out["vLead"] = min(radar["vLead"], vision["vLead"])
  out["vLeadK"] = min(radar["vLeadK"], vision["vLeadK"])
  if vision["aLeadK"] < radar["aLeadK"]:
    out["aLeadK"], out["aLeadTau"] = vision["aLeadK"], vision["aLeadTau"]
  out["yRel"] = vision["yRel"]
  out["modelProb"] = vision["modelProb"]
  return out


@dataclass(slots=True)
class _Meta:
  camera_t: float = -math.inf
  bias_d: float = 0.0
  bias_v: float = 0.0
  camera_yrel: float = 0.0
  camera_a: float = 0.0
  camera_a_tau: float = 0.3


class RadarAssist:
  """Lives inside radard. Computes a proposed fused lead and only applies it in Assist mode."""

  def __init__(self, CP, params=None):
    self.mode = read_mode(params) if enabled_for(CP) else Mode.OFF
    self.enabled = self.mode != Mode.OFF and enabled_for(CP)
    self.t = 0.0
    self.meta: dict[int, _Meta] = {}
    self.status = {
      "mode": int(self.mode),
      "state": STATE_UNAVAILABLE,
      "applied": False,
      "radarPresent": False,
      "radarTrackId": -1,
      "radarAge": 0.0,
      "radarDRel": 0.0,
      "radarVRel": 0.0,
      "visionLeadPresent": False,
      "fusedLeadPresent": False,
      "fusedDRel": 0.0,
      "fusedVRel": 0.0,
      "radarOnlyLimited": False,
      "rearFog": False,
      "wipers": False,
    }

  @staticmethod
  def _finite(values) -> bool:
    try:
      return len(values) > 0 and all(math.isfinite(float(v)) for v in values)
    except (TypeError, ValueError):
      return False

  def _read_evidence(self, sm):
    if "customReserved0" not in sm.services or not sm.seen.get("customReserved0", False):
      return None
    if not sm.valid.get("customReserved0", False):
      return None
    model_ns = sm.logMonoTime.get("modelV2", 0)
    ev_ns = sm.logMonoTime.get("customReserved0", 0)
    age = max(0.0, (model_ns - ev_ns) * 1e-9)
    if age > EVIDENCE_STALE_S:
      return None
    ev = sm["customReserved0"]
    if not ev.canValid:
      return None
    values = tuple(float(v) for v in (ev.dRel, ev.vRel, ev.trackAge, ev.movingFor))
    if not all(math.isfinite(v) for v in values):
      return None
    d_rel, v_rel, track_age, moving_for = values
    if not (0.1 <= d_rel <= 170.0 and abs(v_rel) <= 50.0 and track_age >= 0.0 and moving_for >= 0.0):
      return None
    return ev

  @staticmethod
  def _vision_lead(lead, lead_prob: float, v_ego: float, model_v_ego: float):
    if lead_prob <= 0.5 or lead is None:
      return None
    if not (RadarAssist._finite(lead.x) and RadarAssist._finite(lead.y) and RadarAssist._finite(lead.v)):
      return None
    d_rel = float(lead.x[0] - RADAR_TO_CAMERA)
    y_rel = float(-lead.y[0])
    v_rel = float(lead.v[0] - model_v_ego)
    v_lead = float(v_ego + v_rel)
    a_lead = float(lead.a[0]) if RadarAssist._finite(lead.a) else 0.0
    if d_rel <= 0.0 or not all(math.isfinite(v) for v in (d_rel, y_rel, v_rel, v_lead, a_lead)):
      return None
    return {
      "dRel": d_rel,
      "yRel": y_rel,
      "vRel": v_rel,
      "vLead": v_lead,
      "vLeadK": v_lead,
      "aLeadK": a_lead,
      "aLeadTau": 0.3,
      "present": True,
      "modelProb": float(lead_prob),
      "radar": False,
      "radarTrackId": -1,
    }

  def _radar_lead(self, ev, v_ego: float, track_id: int, y_rel: float, a_lead: float = 0.0, a_tau: float = LEAD_ACCEL_TAU) -> dict:
    v_lead = max(0.0, float(v_ego + ev.vRel))
    return {
      "dRel": float(ev.dRel),
      "yRel": float(y_rel),
      "vRel": float(ev.vRel),
      "vLead": v_lead,
      "vLeadK": v_lead,
      "aLeadK": float(a_lead),
      "aLeadTau": float(a_tau),
      "present": True,
      "modelProb": 0.0,
      "radar": True,
      "radarTrackId": int(track_id),
    }

  def update(self, rd, sm) -> None:
    self.status = {
      "mode": int(self.mode),
      "state": STATE_UNAVAILABLE,
      "applied": False,
      "radarPresent": False,
      "radarTrackId": -1,
      "radarAge": 0.0,
      "radarDRel": 0.0,
      "radarVRel": 0.0,
      "visionLeadPresent": False,
      "fusedLeadPresent": False,
      "fusedDRel": 0.0,
      "fusedVRel": 0.0,
      "radarOnlyLimited": False,
      "rearFog": False,
      "wipers": False,
    }
    if not self.enabled or not rd.ready:
      return

    self.t += DT_MDL
    leading_vision = self._vision_lead(
      sm["modelV2"].leadsV3[0] if len(sm["modelV2"].leadsV3) else None,
      rd.lead_prob_filters[0].x,
      rd.v_ego,
      sm["modelV2"].velocity.x[0] if len(sm["modelV2"].velocity.x) else rd.v_ego,
    )
    self.status["visionLeadPresent"] = leading_vision is not None

    ev = self._read_evidence(sm)
    if ev is None or not ev.present:
      if ev is not None:
        self.status["rearFog"] = bool(ev.rearFog)
        self.status["wipers"] = bool(ev.wipers)
        self.status["state"] = STATE_VISION_ONLY if leading_vision is not None else STATE_UNAVAILABLE
      return

    self.status.update(
      {
        "radarPresent": True,
        "radarTrackId": int(ev.trackId),
        "radarAge": float(ev.trackAge),
        "radarDRel": float(ev.dRel),
        "radarVRel": float(ev.vRel),
        "rearFog": bool(ev.rearFog),
        "wipers": bool(ev.wipers),
      }
    )
    track_id = int(ev.trackId)
    meta = self.meta.setdefault(track_id, _Meta())

    proposed = None
    if leading_vision is not None:
      vision_d = leading_vision["dRel"]
      vision_v = leading_vision["vRel"]
      dist_tol = max(5.0, 0.25 * max(vision_d, 0.0))
      lead_speed = max(0.0, rd.v_ego + float(ev.vRel))
      if (
        abs(float(leading_vision["yRel"])) <= MATCH_MAX_LATERAL
        and abs(float(ev.dRel) - vision_d) <= dist_tol
        and (abs(float(ev.vRel) - vision_v) < 10.0 or lead_speed > 3.0)
      ):
        meta.camera_t = self.t
        meta.bias_d = min(0.0, vision_d - float(ev.dRel))
        meta.bias_v = min(0.0, vision_v - float(ev.vRel))
        meta.camera_yrel = float(leading_vision["yRel"])
        # Never preserve an optimistic lead acceleration across a camera dropout.
        meta.camera_a = min(0.0, float(leading_vision["aLeadK"]))
        meta.camera_a_tau = float(leading_vision["aLeadTau"])
        radar = self._radar_lead(ev, rd.v_ego, track_id, meta.camera_yrel)
        proposed = conservative_merge(radar, leading_vision)
        state = STATE_MATCHED
      else:
        state = STATE_VISION_ONLY
    else:
      if self.t - meta.camera_t <= BRIDGE_S + 1e-9:
        proposed = self._radar_lead(ev, rd.v_ego, track_id, meta.camera_yrel, meta.camera_a, meta.camera_a_tau)
        proposed["dRel"] = max(float(proposed["dRel"]) + meta.bias_d, 0.1)
        proposed["vRel"] += meta.bias_v
        proposed["vLead"] = max(0.0, float(proposed["vLead"]) + meta.bias_v)
        proposed["vLeadK"] = proposed["vLead"]
        state = STATE_BRIDGE
      elif (
        float(ev.trackAge) >= MIN_AGE_S
        and float(ev.movingFor) >= MOVING_S
        and (float(ev.dRel) >= FAR_DIST or bool(ev.rearFog) or bool(ev.wipers))
        and path_mismatch(sm["modelV2"], float(ev.dRel), rd.v_ego) <= PATH_TOL
      ):
        proposed = self._radar_lead(ev, rd.v_ego, track_id, 0.0)
        state = STATE_RADAR_ONLY
      else:
        state = STATE_VISION_ONLY

    for old_id in [key for key, value in self.meta.items() if self.t - value.camera_t > 10.0 * BRIDGE_S]:
      if old_id != track_id:
        del self.meta[old_id]

    self.status["state"] = state
    self.status["fusedLeadPresent"] = proposed is not None
    if proposed is not None:
      self.status["fusedDRel"] = float(proposed["dRel"])
      self.status["fusedVRel"] = float(proposed["vRel"])
    self.status["radarOnlyLimited"] = state == STATE_RADAR_ONLY

    if proposed is not None and self.mode == Mode.ASSIST:
      out = rd.radar_state.leadOne
      for key, value in proposed.items():
        setattr(out, key, value)
      self.status["applied"] = True

  def publish(self, pm, valid: bool) -> None:
    if not self.enabled:
      return
    msg = messaging.new_message("customReserved1")
    msg.valid = valid
    out = msg.customReserved1
    out.schemaVersion = 1
    for key, value in self.status.items():
      setattr(out, key, value)
    pm.send("customReserved1", msg)
