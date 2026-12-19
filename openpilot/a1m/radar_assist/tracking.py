"""ACC_19 evidence tracking. The factory message contains range only; speed is filtered."""

import math
from dataclasses import dataclass

from opendbc.car.volkswagen.lead_observer import (
  ACC_LEAD_MIN_DIST,
  ACC_LEAD_OFFSET,
  ACC_LEAD_STALE_S,
  AccLeadTracker,
)

MOVING_V = 4.0


@dataclass(slots=True)
class Evidence:
  present: bool = False
  fresh: bool = False
  can_valid: bool = False
  track_id: int = -1
  d_rel: float = 0.0
  v_rel: float = 0.0
  track_age: float = 0.0
  moving_for: float = 0.0
  radar_time_ns: int = 0
  rear_fog: bool = False
  wipers: bool = False


class EvidenceTracker:
  def __init__(self):
    self.tracker = AccLeadTracker()
    self.evidence = Evidence()
    self._track_id = -1
    self._first_t = 0.0
    self._last_out_t: float | None = None

  def reset(self) -> None:
    self.tracker.reset()
    self.evidence.present = False
    self.evidence.fresh = False
    self.evidence.track_id = self.tracker.track_id
    self.evidence.track_age = 0.0
    self.evidence.moving_for = 0.0
    self._last_out_t = None

  def update(self, t: float, raw_distance: float, v_ego: float) -> Evidence:
    out = self.tracker.update(t, raw_distance)

    if not (math.isfinite(raw_distance) and ACC_LEAD_MIN_DIST < raw_distance):
      self.evidence.present = False
      self.evidence.fresh = True
      self.evidence.track_age = 0.0
      self.evidence.moving_for = 0.0
      self._last_out_t = None
      return self.evidence

    if self.tracker.track_id != self._track_id:
      self._track_id = self.tracker.track_id
      self._first_t = t
      self._last_out_t = None
      self.evidence.moving_for = 0.0

    self.evidence.can_valid = True
    self.evidence.fresh = True
    self.evidence.track_id = self._track_id
    self.evidence.track_age = max(0.0, t - self._first_t)
    self.evidence.radar_time_ns = max(0, int(t * 1e9))

    if out is None:
      self.evidence.present = False
      return self.evidence

    distance, v_rel = out
    v_lead = max(0.0, v_ego + v_rel)
    if self._last_out_t is not None:
      dt = min(max(t - self._last_out_t, 0.0), 0.2)
      if v_lead >= MOVING_V:
        self.evidence.moving_for += dt
    self._last_out_t = t

    self.evidence.present = True
    self.evidence.d_rel = max(distance - ACC_LEAD_OFFSET, 0.1)
    self.evidence.v_rel = float(v_rel)
    return self.evidence

  def mark_stale(self) -> None:
    self.reset()

  @staticmethod
  def stale_after() -> float:
    return ACC_LEAD_STALE_S
