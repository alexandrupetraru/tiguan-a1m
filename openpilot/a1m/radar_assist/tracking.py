"""ACC_19 evidence tracking. The factory message contains range only; speed is filtered."""

from dataclasses import dataclass

from opendbc.car.volkswagen.tiguan_radar import RangeTracker, lead_range

MOVING_V = 4.0
STALE_S = 0.5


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
  """The tracker of the radar interface, on carState speed since this process has no wheel speeds."""

  def __init__(self):
    self.tracker = RangeTracker()
    self.evidence = Evidence()
    self._last_out_t: float | None = None

  def _lost(self) -> None:
    self.evidence.present = False
    self.evidence.track_age = 0.0
    self.evidence.moving_for = 0.0
    self._last_out_t = None

  def reset(self) -> None:
    self.tracker.reset()
    self._lost()
    self.evidence.fresh = False

  def update(self, t: float, raw_distance: float, v_ego: float) -> Evidence:
    ev = self.evidence
    ev.fresh = True
    distance = lead_range(raw_distance)
    self.tracker.drive(t, v_ego)
    self.tracker.measure(t, distance)
    if distance is None:
      self._lost()
      return ev

    if self.tracker.track_id != ev.track_id:
      ev.track_id = self.tracker.track_id
      self._lost()
    ev.can_valid = True
    ev.radar_time_ns = max(0, int(t * 1e9))

    target = self.tracker.target(t)
    state = self.tracker.x
    if target is None or state is None:
      ev.present = False
      return ev

    speed = state[1]  # signed, an oncoming object must not look stopped
    if self._last_out_t is not None and speed >= MOVING_V:
      ev.moving_for += min(max(t - self._last_out_t, 0.0), 0.2)
    self._last_out_t = t
    ev.present = True
    ev.track_age = target.age
    ev.d_rel = target.distance
    ev.v_rel = speed - v_ego
    return ev

  def mark_stale(self) -> None:
    self.reset()

  @staticmethod
  def stale_after() -> float:
    return STALE_S
