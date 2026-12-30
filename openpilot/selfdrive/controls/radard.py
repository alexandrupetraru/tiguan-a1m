#!/usr/bin/env python3
import math
import numpy as np
from collections import deque
from typing import Any

import capnp
from openpilot.cereal import messaging, log
from opendbc.car.structs import car
from opendbc.car.volkswagen.values import CAR as VOLKSWAGEN
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL, Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.common.simple_kalman import KF1D


# Default lead acceleration decay set to 50% at 1s
_LEAD_ACCEL_TAU = 1.5

# radar tracks
SPEED, ACCEL = 0, 1     # Kalman filter states enum

# stationary qualification parameters
V_EGO_STATIONARY = 4.   # no stationary object flag below this speed

RADAR_TO_CAMERA = 1.52  # RADAR is ~ 1.5m ahead from center of mesh frame

# target selected by the car's own ACC
SELECTED_MAX_OFFSET = 1.2        # m from the planned path, closer than this is in our way
SELECTED_LAUNCH_SPEED = 1.0      # m/s
SELECTED_LAUNCH_AGREEMENT = 2.0  # m
FACTORY_BRAKING = -0.8           # m/s^2, when the car's own ACC asks for this, a vague camera lead is enough to confirm it
FACTORY_LEAD_PROB = 0.2
FACTORY_MAX_EXTRA = 1.25         # m/s^2 beyond the braking that is needed. Ignored for long enough, the request can grow to -3.5
FACTORY_MAX_NEW = 1.5            # m/s^2 while the speed of a new vehicle is not known yet
FACTORY_MIN_GAP = 4.             # m, to the vehicle once this car is no longer faster


class SelectedState:
  NONE = 0          # no radar target
  REJECTED = 1      # not trusted, camera only
  MATCHED = 2       # the camera sees a lead at the same distance
  LOW_SPEED = 3     # close ahead at low speed
  RADAR_ONLY = 4    # a moving vehicle in our path that the camera does not see


class KalmanParams:
  def __init__(self, dt: float):
    # Lead Kalman Filter params, calculating K from A, C, Q, R requires the control library.
    # hardcoding a lookup table to compute K for values of radar_ts between 0.01s and 0.2s
    assert dt > .01 and dt < .2, "Radar time step must be between .01s and 0.2s"
    self.A = [[1.0, dt], [0.0, 1.0]]
    self.C = [1.0, 0.0]
    #Q = np.matrix([[10., 0.0], [0.0, 100.]])
    #R = 1e3
    #K = np.matrix([[ 0.05705578], [ 0.03073241]])
    dts = [i * 0.01 for i in range(1, 21)]
    K0 = [0.12287673, 0.14556536, 0.16522756, 0.18281627, 0.1988689,  0.21372394,
          0.22761098, 0.24069424, 0.253096,   0.26491023, 0.27621103, 0.28705801,
          0.29750003, 0.30757767, 0.31732515, 0.32677158, 0.33594201, 0.34485814,
          0.35353899, 0.36200124]
    K1 = [0.29666309, 0.29330885, 0.29042818, 0.28787125, 0.28555364, 0.28342219,
          0.28144091, 0.27958406, 0.27783249, 0.27617149, 0.27458948, 0.27307714,
          0.27162685, 0.27023228, 0.26888809, 0.26758976, 0.26633338, 0.26511557,
          0.26393339, 0.26278425]
    self.K = [[np.interp(dt, dts, K0)], [np.interp(dt, dts, K1)]]


class Track:
  def __init__(self, identifier: int, v_lead: float, kalman_params: KalmanParams):
    self.identifier = identifier
    self.cnt = 0
    self.aLeadTau = FirstOrderFilter(_LEAD_ACCEL_TAU, 0.45, DT_MDL)
    self.K_A = kalman_params.A
    self.K_C = kalman_params.C
    self.K_K = kalman_params.K
    self.kf = KF1D([[v_lead], [0.0]], self.K_A, self.K_C, self.K_K)

  def update(self, d_rel: float, y_rel: float, v_rel: float, v_lead: float):
    # relative values, copy
    self.dRel = d_rel   # LONG_DIST
    self.yRel = y_rel   # -LAT_DIST
    self.vRel = v_rel   # REL_SPEED
    self.vLead = v_lead

    # computed velocity and accelerations
    if self.cnt > 0:
      self.kf.update(self.vLead)

    self.vLeadK = float(self.kf.x[SPEED][0])
    self.aLeadK = float(self.kf.x[ACCEL][0])

    # Learn if constant acceleration
    if abs(self.aLeadK) < 0.5:
      self.aLeadTau.x = _LEAD_ACCEL_TAU
    else:
      self.aLeadTau.update(0.0)

    self.cnt += 1

  def get_RadarState(self, model_prob: float = 0.0):
    return {
      "dRel": float(self.dRel),
      "yRel": float(self.yRel),
      "vRel": float(self.vRel),
      "vLead": float(self.vLead),
      "vLeadK": float(self.vLeadK),
      "aLeadK": float(self.aLeadK),
      "aLeadTau": float(self.aLeadTau.x),
      "present": True,
      "modelProb": model_prob,
      "radar": True,
      "radarTrackId": self.identifier,
    }

  def potential_low_speed_lead(self, v_ego: float):
    # stop for stuff in front of you and low speed, even without model confirmation
    # Radar points closer than 0.75, are almost always glitches on toyota radars
    return abs(self.yRel) < 1.0 and (v_ego < V_EGO_STATIONARY) and (0.75 < self.dRel < 25)

  def __str__(self):
    ret = f"x: {self.dRel:4.1f}  y: {self.yRel:4.1f}  v: {self.vRel:4.1f}  a: {self.aLeadK:4.1f}"
    return ret


class SelectedTrack(Track):
  """The one vehicle that the car's own ACC has selected. Its lateral position is only known while corroborated."""
  path_y = 0.

  def get_state(self, v_ego: float, corroborated: bool, model: capnp._DynamicStructReader, lead_probs: list[float]) -> int:
    if len(model.position.x):
      self.path_y = -float(np.interp(self.dRel + RADAR_TO_CAMERA, model.position.x, model.position.y))

    # The car keeps its old target while it leaves the lane
    if model.meta.laneChangeState != log.LaneChangeState.off:
      return SelectedState.REJECTED

    # The camera confirms that something is there. Its speed can be far off, so that is not compared.
    for lead, prob in zip(model.leadsV3, lead_probs, strict=False):
      if prob <= .5 or not len(lead.x):
        continue
      vision_dist = lead.x[0] - RADAR_TO_CAMERA
      if dist_sane(self.dRel, vision_dist):
        # The camera sees sooner that a stopped vehicle starts to move
        if v_ego < SELECTED_LAUNCH_SPEED and prob > .9 and abs(self.dRel - vision_dist) < SELECTED_LAUNCH_AGREEMENT:
          return SelectedState.REJECTED
        return SelectedState.MATCHED
    # Only now, not a moment ago. The car can hold on to a vehicle that has turned off and stopped being confirmed.
    if corroborated and abs(self.yRel - self.path_y) < SELECTED_MAX_OFFSET:
      return SelectedState.RADAR_ONLY
    if self.potential_low_speed_lead(v_ego):
      return SelectedState.LOW_SPEED
    return SelectedState.REJECTED


def uses_factory_radar(CP) -> bool:
  return CP.carFingerprint == VOLKSWAGEN.VOLKSWAGEN_TIGUAN_MK3 and not CP.radarUnavailable


def selected_lead(fusion: capnp._DynamicStructReader) -> capnp._DynamicStructBuilder | None:
  """The selected target as a lead for the planner, from the message of radard."""
  if not fusion.applied:
    return None
  return log.RadarState.LeadData.new_message(present=True, dRel=fusion.radarDRel, vLead=fusion.radarVLead, aLeadK=fusion.radarALead,
                                             aLeadTau=fusion.radarALeadTau)


def laplacian_pdf(x: float, mu: float, b: float):
  b = max(b, 1e-4)
  return math.exp(-abs(x-mu)/b)


def dist_sane(d_rel: float, vision_dist: float) -> bool:
  return abs(d_rel - vision_dist) < max(vision_dist * .25, 5.0)


def match_vision_to_track(v_ego: float, lead: capnp._DynamicStructReader, tracks: dict[int, Track]):
  offset_vision_dist = lead.x[0] - RADAR_TO_CAMERA

  def prob(c):
    prob_d = laplacian_pdf(c.dRel, offset_vision_dist, lead.xStd[0])
    prob_y = laplacian_pdf(c.yRel, -lead.y[0], lead.yStd[0])
    prob_v = laplacian_pdf(c.vRel + v_ego, lead.v[0], lead.vStd[0])

    # This isn't exactly right, but it's a good heuristic
    return prob_d * prob_y * prob_v

  track = max(tracks.values(), key=prob)

  # if no 'sane' match is found return -1
  # stationary radar points can be false positives
  vel_sane = (abs(track.vRel + v_ego - lead.v[0]) < 10) or (v_ego + track.vRel > 3)
  if dist_sane(track.dRel, offset_vision_dist) and vel_sane:
    return track
  else:
    return None


def get_RadarState_from_vision(lead_msg: capnp._DynamicStructReader, v_ego: float, model_v_ego: float, lead_prob: float):
  lead_v_rel_pred = lead_msg.v[0] - model_v_ego
  return {
    "dRel": float(lead_msg.x[0] - RADAR_TO_CAMERA),
    "yRel": float(-lead_msg.y[0]),
    "vRel": float(lead_v_rel_pred),
    "vLead": float(v_ego + lead_v_rel_pred),
    "vLeadK": float(v_ego + lead_v_rel_pred),
    "aLeadK": float(lead_msg.a[0]),
    "aLeadTau": 0.3,
    "modelProb": float(lead_prob),
    "present": True,
    "radar": False,
    "radarTrackId": -1,
  }


def get_lead(v_ego: float, ready: bool, tracks: dict[int, Track], lead_msg: capnp._DynamicStructReader,
             model_v_ego: float, lead_prob: float, low_speed_override: bool = True) -> dict[str, Any]:
  # Determine leads, this is where the essential logic happens
  if len(tracks) > 0 and ready and lead_prob > .5:
    track = match_vision_to_track(v_ego, lead_msg, tracks)
  else:
    track = None

  lead_dict = {'present': False}
  if track is not None:
    lead_dict = track.get_RadarState(lead_prob)
  elif (track is None) and ready and (lead_prob > .5):
    lead_dict = get_RadarState_from_vision(lead_msg, v_ego, model_v_ego, lead_prob)

  if low_speed_override:
    low_speed_tracks = [c for c in tracks.values() if c.potential_low_speed_lead(v_ego)]
    if len(low_speed_tracks) > 0:
      closest_track = min(low_speed_tracks, key=lambda c: c.dRel)

      # Only choose new track if it is actually closer than the previous one
      if (not lead_dict['present']) or (closest_track.dRel < lead_dict['dRel']):
        lead_dict = closest_track.get_RadarState()

  return lead_dict


class RadarD:
  def __init__(self, delay: float = 0.0):
    self.tracks: dict[int, Track] = {}
    self.selected: SelectedTrack | None = None
    self.selected_state = SelectedState.NONE
    self.selected_applied = False
    self.factory_acc = None
    self.factory_confirmed = False
    self.kalman_params = KalmanParams(DT_MDL)
    self.lead_prob_filters = [FirstOrderFilter(0.0, 0.2, DT_MDL) for _ in range(2)]

    self.v_ego = 0.0
    self.v_ego_hist = deque([0.0], maxlen=int(round(delay / DT_MDL))+1)
    self.last_v_ego_frame = -1

    self.radar_state: capnp._DynamicStructBuilder | None = None
    self.radar_state_valid = False

    self.ready = False

  def update(self, sm: messaging.SubMaster, rr: car.RadarData):
    self.ready = sm.seen['modelV2']

    if sm.recv_frame['carState'] != self.last_v_ego_frame:
      self.v_ego = sm['carState'].vEgo
      self.v_ego_hist.append(self.v_ego)
      self.last_v_ego_frame = sm.recv_frame['carState']

    ar_pts = {pt.trackId: [pt.dRel, pt.yRel, pt.vRel] for pt in rr.points if not pt.selected}

    # *** remove missing points from meta data ***
    for ids in list(self.tracks.keys()):
      if ids not in ar_pts:
        self.tracks.pop(ids, None)

    # *** compute the tracks ***
    for ids in ar_pts:
      rpt = ar_pts[ids]

      # align v_ego by a fixed time to align it with the radar measurement
      v_lead = rpt[2] + self.v_ego_hist[0]

      # create the track if it doesn't exist or it's a new track
      if ids not in self.tracks:
        self.tracks[ids] = Track(ids, v_lead, self.kalman_params)
      self.tracks[ids].update(rpt[0], rpt[1], rpt[2], v_lead)

    # Without news from the car neither an old target nor an old request may stay active
    alive = sm.alive['radarTracks']
    selected = next((pt for pt in rr.points if pt.selected), None) if alive else None
    self.selected_state, self.selected_applied = SelectedState.NONE, False
    self.factory_acc, self.factory_confirmed = rr.factoryAcc, False
    if selected is None:
      self.selected = None
    else:
      v_lead = selected.vRel + self.v_ego_hist[0]
      if self.selected is None or self.selected.identifier != selected.trackId:
        self.selected = SelectedTrack(selected.trackId, v_lead, self.kalman_params)
      self.selected.update(selected.dRel, selected.yRel, selected.vRel, v_lead)

    # *** publish radarState ***
    self.radar_state_valid = sm.all_checks()
    self.radar_state = log.RadarState.new_message()
    self.radar_state.mdMonoTime = sm.logMonoTime['modelV2']
    self.radar_state.radarErrors = rr.errors

    if len(sm['modelV2'].velocity.x):
      model_v_ego = sm['modelV2'].velocity.x[0]
    else:
      model_v_ego = self.v_ego
    leads_v3 = sm['modelV2'].leadsV3
    if len(leads_v3) > 1:
      for i in range(2):
        # Asymmetric filter on lead prob to keep lead when uncertain
        lead_prob = leads_v3[i].prob
        if lead_prob > self.lead_prob_filters[i].x:
          self.lead_prob_filters[i].x = lead_prob
        else:
          self.lead_prob_filters[i].update(lead_prob)

      self.radar_state.leadOne = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[0], model_v_ego, self.lead_prob_filters[0].x, low_speed_override=True)
      lead_two = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[1], model_v_ego, self.lead_prob_filters[1].x, low_speed_override=False)
      self.radar_state.leadTwo = lead_two

      # The planner follows the selected target next to both camera leads, so it can add braking and never take any away
      if self.selected is not None and selected is not None and self.ready:
        self.selected_state = self.selected.get_state(self.v_ego, selected.corroborated, sm['modelV2'], [f.x for f in self.lead_prob_filters])
        self.selected_applied = self.selected_state != SelectedState.REJECTED
        # The displays only know two leads
        if self.selected_applied and not lead_two['present']:
          lead = self.selected.get_RadarState()
          if not selected.corroborated:
            lead['yRel'] = self.selected.path_y
          self.radar_state.leadTwo = lead

      self.factory_confirmed = alive and self.ready and rr.factoryAcc.active and self.confirm_factory(rr.factoryAcc, sm['modelV2'])

  def confirm_factory(self, acc, model: capnp._DynamicStructReader) -> bool:
    """The car's own ACC is quick but also brakes for vehicles beside our path, so something else has to see the vehicle."""
    if model.meta.laneChangeState != log.LaneChangeState.off:
      return False
    if self.selected_state not in (SelectedState.NONE, SelectedState.REJECTED):
      return True
    min_prob = FACTORY_LEAD_PROB if acc.accel <= FACTORY_BRAKING else .5
    return any(f.x > min_prob and len(lead.x) and dist_sane(acc.distance, lead.x[0] - RADAR_TO_CAMERA)
               for lead, f in zip(model.leadsV3, self.lead_prob_filters, strict=False))

  def factory_limit(self) -> float:
    if self.selected is None:
      return -FACTORY_MAX_NEW
    closing = max(self.v_ego - self.selected.vLead, 0.)
    return -(FACTORY_MAX_EXTRA + closing ** 2 / (2. * max(self.selected.dRel - FACTORY_MIN_GAP, 1.)))

  def publish(self, pm: messaging.PubMaster):
    assert self.radar_state is not None

    radar_msg = messaging.new_message("radarState")
    radar_msg.valid = self.radar_state_valid
    radar_msg.radarState = self.radar_state
    pm.send("radarState", radar_msg)

  def selected_message(self) -> capnp._DynamicStructBuilder:
    assert self.radar_state is not None

    msg = messaging.new_message("customReserved1", valid=self.radar_state_valid)
    out = msg.customReserved1
    out.mode = 1
    out.state = self.selected_state
    out.applied = self.selected_applied
    out.visionLeadPresent = self.radar_state.leadOne.present
    out.fusedLeadPresent = self.radar_state.leadTwo.present
    if self.radar_state.leadTwo.present:
      out.fusedDRel, out.fusedVRel = self.radar_state.leadTwo.dRel, self.radar_state.leadTwo.vRel
    if self.selected is not None:
      out.radarPresent = True
      out.radarTrackId = self.selected.identifier
      out.radarAge = self.selected.cnt * DT_MDL
      out.radarDRel, out.radarVRel = self.selected.dRel, self.selected.vRel
      out.radarVLead, out.radarALead, out.radarALeadTau = self.selected.vLead, self.selected.aLeadK, self.selected.aLeadTau.x
    if self.factory_acc is not None and self.factory_acc.active:
      out.factoryConfirmed, out.factoryLimit = self.factory_confirmed, self.factory_limit()
      out.factoryAccel, out.factoryDistance, out.factoryGap = self.factory_acc.accel, self.factory_acc.distance, self.factory_acc.gap
    return msg

  def publish_selected(self, pm: messaging.PubMaster):
    pm.send("customReserved1", self.selected_message())


# fuses camera and radar data for best lead detection
def main() -> None:
  config_realtime_process(6, Priority.CTRL_LOW)

  # wait for stats about the car to come in from controls
  cloudlog.info("radard is waiting for CarParams")
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  cloudlog.info("radard got CarParams")

  # *** setup messaging
  sm = messaging.SubMaster(['modelV2', 'carState', 'radarTracks'], poll='modelV2')
  selected_radar = uses_factory_radar(CP)
  pm = messaging.PubMaster(['radarState'] + (['customReserved1'] if selected_radar else []))

  RD = RadarD(CP.radarDelay)

  while 1:
    sm.update()

    RD.update(sm, sm['radarTracks'])
    RD.publish(pm)
    if selected_radar:
      RD.publish_selected(pm)


if __name__ == "__main__":
  main()
