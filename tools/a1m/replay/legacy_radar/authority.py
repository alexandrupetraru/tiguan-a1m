"""Planner-side authority for radar-only leads."""

import math

from tools.a1m.replay.legacy_radar.mode import Mode, enabled_for, read_mode
from openpilot.common.realtime import DT_MDL

BRIDGE_S = 2.0
RADAR_ONLY_A_MIN = -1.0


class PlannerAssist:
  """Caps only the MPC candidate for an unconfirmed radar-only lead."""

  def __init__(self, CP, params=None):
    self.enabled = enabled_for(CP) and read_mode(params) == Mode.ASSIST
    self.t = 0.0
    self.camera_t: dict[int, float] = {}
    self.radar_only = False
    self.limited = False

  def update(self, sm) -> bool:
    self.t += DT_MDL
    self.radar_only = False
    self.limited = False
    if not self.enabled:
      return False
    lead = sm["radarState"].leadOne
    if not lead.present or not lead.radar:
      return False
    track_id = int(lead.radarTrackId)
    if lead.modelProb > 0.5:
      self.camera_t[track_id] = self.t
      for old_id in [key for key, value in self.camera_t.items() if self.t - value > 10.0 * BRIDGE_S]:
        del self.camera_t[old_id]
      return False
    self.radar_only = True
    self.limited = self.t - self.camera_t.get(track_id, -math.inf) > BRIDGE_S + 1e-9
    return self.limited

  def limit_mpc(self, a_target: float) -> float:
    return max(float(a_target), RADAR_ONLY_A_MIN) if self.enabled and self.limited else float(a_target)

  @property
  def fcw_allowed(self) -> bool:
    return not self.limited
