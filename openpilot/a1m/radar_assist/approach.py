"""Early driver advisories for what neither the camera nor the radar fusion brakes for. No control outputs."""

import math
from collections import deque

from opendbc.car.structs import CarState
from opendbc.car.volkswagen.tiguan_radar import SETTLE, lead_range
from openpilot.a1m.radar_assist.tracking import Evidence
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA

MS = 1_000_000
MAX_AGE = 150 * MS
DURATION = 1500 * MS
REARM = 3_000 * MS
STOPPED_CONFIRM = 300 * MS
STOPPED_SPEED = 3.    # m/s
STOPPED_GAP = 3.      # m, to the object once stopped
FIRM_BRAKING = 2.     # m/s^2
FORWARD = (CarState.GearShifter.drive, CarState.GearShifter.sport, CarState.GearShifter.eco, CarState.GearShifter.manumatic)


def driver_eligible(c) -> bool:
  return (c.canValid and c.cruiseState.available and c.cruiseState.enabled and c.gearShifter in FORWARD
          and not (c.standstill or c.gasPressed or c.brakePressed or c.accFaulted or c.carNotReady
                   or c.stockFcw or c.stockAeb or c.leftBlinker or c.rightBlinker or c.steeringPressed)
          and 8. <= c.vEgo <= 55. and abs(c.yawRate) <= .05 and abs(c.steeringAngleDeg) <= 10.)


class ApproachDetector:
  """Evaluate once per new ACC_19 receipt, in the optional evidence process only."""

  def __init__(self):
    self.history: deque[tuple[int, float]] = deque(maxlen=10)
    # Keep about 0.9 s of visual positions where available, without waiting
    # for a full window when a new lead appears.
    self.camera: deque[tuple[int, float]] = deque(maxlen=16)
    self.last_danger = 0
    self.clear()

  def clear(self) -> int:
    self.history.clear()
    self.track = -1
    return self._clear_camera()

  def _clear_camera(self) -> int:
    self.camera.clear()
    self.previous_image = self.previous_request = self.started = 0
    return 0

  def _closing(self, ego: float) -> bool:
    # Dashboard ranges can repeat for several packets or jump when the target changes.
    # Require three real decreases, direction continuity and a recent change in addition
    # to the settled tracker velocity. Repeated publications cannot build this history.
    start, first = self.history[0]
    end, last = self.history[-1]
    if end - start < 420 * MS or first - last < .5 * ego * (end - start) * 1e-9:
      return False
    changes = 0
    previous = first
    changed = start
    for ns, d in self.history:
      if d < previous:
        changes += 1
        changed = ns
      previous = d
    return changes >= 3 and end - changed <= 200 * MS

  def _camera_closing(self, closing: float) -> bool:
    # A slow vehicle in front and a parked car beside it can look like a
    # velocity error. Require the camera's *range* to also shrink rapidly.
    # Fit a line against distinct exposure times, not repeated CAN arrivals.
    if len(self.camera) < 3 or self.camera[-1][0] - self.camera[0][0] < 90 * MS:
      return False
    center = sum(t for t, _ in self.camera) / len(self.camera)
    drop = spread = 0.
    for t, x in self.camera:
      dt = (t - center) * 1e-9
      drop -= dt * x
      spread += dt * dt
    return drop >= (2. / 3.) * closing * spread

  def update(self, now: int, sm, ev: Evidence, raw: float, request_ns: int, request: float) -> int:
    """Return the original onset timestamp while the single prompt is relevant, otherwise zero."""
    t = ev.radar_time_ns
    distance = lead_range(raw)
    if not (distance is not None and ev.can_valid and ev.fresh and ev.track_id >= 0 and 0 < t <= now <= t + 100 * MS
            and 0 < request_ns <= now < request_ns + 60 * MS and -7.22 < request <= 3.
            and math.isfinite(ev.track_age)):
      return self.clear()
    if not all(sm.valid[k] and sm.alive[k] and 0 < sm.logMonoTime[k] <= now <= sm.logMonoTime[k] + age * MS
               for k, age in (("carState", 60), ("carControl", 60), ("modelV2", 120))):
      return self.clear()
    c, cc, md = sm["carState"], sm["carControl"], sm["modelV2"]
    a = cc.actuators.accel
    image = md.timestampEof
    if not (driver_eligible(c) and cc.enabled and cc.longActive and not md.meta.laneChangeState.raw
            and 0 < image <= sm.logMonoTime["modelV2"] and now - image <= MAX_AGE
            and not md.meta.hardBrakePredicted and len(md.leadsV3) and len(md.velocity.x)
            and -1. < a <= 3. and -1.5 < c.aEgo <= 5.):
      return self.clear()

    if self.history:
      prior_t, prior_d = self.history[-1]
      if t <= prior_t or image < self.previous_image or request_ns < self.previous_request:
        return self.clear()
      if ev.track_id != self.track or not (25 * MS < t - prior_t <= 100 * MS and 0 <= prior_d - distance <= max(4., .25 * c.vEgo)):
        self.clear()
    self.track = ev.track_id
    self.history.append((t, distance))

    lead = md.leadsV3[0]
    if not (len(lead.x) and len(lead.y) and len(lead.v) and lead.probTime == 0):
      return self.clear()
    x = lead.x[0] - RADAR_TO_CAMERA
    v = lead.v[0] - md.velocity.x[0]
    closing = -ev.v_rel
    if not (.5 < lead.prob <= 1. and 0. < x < 250. and abs(lead.y[0]) <= 1. and -55. <= v < 0.):
      return self._clear_camera()
    if self.camera:
      last_image, last_x = self.camera[-1]
      if not 0 <= image - last_image <= 120 * MS or abs(x - last_x) > max(5., last_x / 3.):
        self._clear_camera()
    if not self.camera or self.camera[-1][0] != image:
      self.camera.append((image, x))
    # The range band rejects gross mismatches but cannot certify target identity.
    # Allow for quantization and camera jitter at the boundary only after onset.
    tolerance = x / 3. + (2. if self.started else 0.)
    compatible = abs(x - distance) <= tolerance
    if not (compatible and ev.present and ev.track_age >= SETTLE and ev.d_rel > 0.1
            and 4. <= closing <= 1.2 * c.vEgo and request <= -.5 and a - request >= .5):
      self.previous_image = self.previous_request = self.started = 0
      return 0

    # Both estimates must describe approach. At least 1 m/s² of braking disagreement
    # and 4 m/s of closing disagreement for two separate camera and VW observations.
    danger = (a > -.5 and c.aEgo > -.8 and request <= -1. and a - request >= 1.
              and closing >= max(7., .5 * c.vEgo) and ev.d_rel <= 6. * closing
              and v + closing >= 4. and self._closing(c.vEgo) and (self.started != 0 or self._camera_closing(closing)))
    if danger:
      if (self.previous_image and image > self.previous_image and request_ns > self.previous_request
          and not self.started and (not self.last_danger or now - self.last_danger >= REARM)):
        self.started = now
      if self.started or (self.last_danger and now - self.last_danger < REARM):
        self.last_danger = now
      self.previous_image, self.previous_request = image, request_ns
    else:
      self.previous_image = self.previous_request = 0

    # Tolerate small velocity fluctuations during the prompt. Clear on recovery, a
    # changed target, driver intervention or stale data. Never restart on the same risk.
    if self.started and (now - self.started >= DURATION or v + closing < 2. or ev.d_rel > 7. * closing):
      self.started = 0
    return self.started


class StoppedDetector:
  """A stopped object ahead that the radar follows and the camera does not see.

  The fusion does not brake for these, since most of them are not in our way. One prompt for each.
  """

  def __init__(self):
    self.warned = -1
    self.clear()

  def clear(self) -> int:
    self.since = self.started = 0
    return 0

  def update(self, now: int, sm, ev: Evidence) -> int:
    """Only while the fusion rejects the target. Returns the onset timestamp like ApproachDetector."""
    c, cc = sm["carState"], sm["carControl"]
    if not (all(sm.valid[k] and sm.alive[k] and 0 <= now - sm.logMonoTime[k] <= age * MS
                for k, age in (("carState", 60), ("carControl", 60), ("modelV2", 120)))
            and ev.can_valid and ev.fresh and ev.present and 0 <= now - ev.radar_time_ns <= 100 * MS
            and ev.track_age >= .5 and abs(c.vEgo + ev.v_rel) < STOPPED_SPEED
            and driver_eligible(c) and cc.enabled and cc.longActive and cc.actuators.accel > -1.
            and not sm["modelV2"].meta.laneChangeState.raw):
      return self.clear()
    if self.started:
      return self.started if now - self.started < DURATION and ev.track_id == self.warned else self.clear()
    if ev.track_id == self.warned or c.vEgo ** 2 / 2. < FIRM_BRAKING * max(ev.d_rel - STOPPED_GAP, 1.):
      return self.clear()
    self.since = self.since or now
    if now - self.since >= STOPPED_CONFIRM:
      self.started, self.warned = now, ev.track_id
    return self.started
