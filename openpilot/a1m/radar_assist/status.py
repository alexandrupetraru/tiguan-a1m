"""Display-only loss of a previously matched camera lead. No object or hazard inference."""
import math
import time
from dataclasses import dataclass

from openpilot.a1m.radar_assist.mode import Mode, enabled_for, read_mode
from openpilot.cereal import messaging
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA

MS = 1_000_000
MAX_AGE = 150 * MS
CONFIRM = 500 * MS
DEBOUNCE = 200 * MS
EXPIRE = 2_000 * MS


@dataclass(frozen=True, slots=True)
class Range:
  ns: int
  track: int  # Local continuity token, not a VW object ID.
  distance: float
  speed: float  # Estimated from successive distances.

  def continues(self, prev: "Range") -> bool:
    dt = self.ns - prev.ns
    return (prev.track == self.track and 0 <= dt <= MAX_AGE and (dt != 0 or self == prev)
            and abs(self.distance - prev.distance - prev.speed * dt * 1e-9) <= 1.5)


class LeadTracker:
  def __init__(self):
    self.reset()

  def reset(self):
    self.previous: Range | None = None
    self.last_ns = self.start = self.confirmed = self.lost = 0

  def update(self, ns, r: Range | None, prob, second, distance, lateral, speed) -> bool:
    if (r is None or not 0 < r.ns <= ns <= r.ns + MAX_AGE or r.track < 0 or not 0.1 < r.distance < 170.
        or not abs(r.speed) <= 50. or not (0 <= prob <= 1 and 0 <= second <= 1)):
      self.reset()
      return False

    prev = self.previous
    if prev is not None and (not 0 < ns - self.last_ns <= 100 * MS or not r.continues(prev)):
      self.reset()
    self.previous, self.last_ns = r, ns

    if max(prob, second) > .5:
      match = (prob > .5 and 0. < distance <= 60. and abs(lateral) <= 1.
               and abs(distance - r.distance) <= max(2., .1 * distance) and abs(speed - r.speed) <= 2.)
      if self.lost:
        # Either lead returning ends the event. Require a new full match before another.
        self.start = self.confirmed = self.lost = 0
      if match and prob >= .9:
        self.start = self.start or r.ns
        if r.ns - self.start >= CONFIRM:
          self.confirmed = ns
      elif not (match and self.confirmed and ns - self.confirmed <= DEBOUNCE):
        self.start = self.confirmed = 0
      return False

    if not self.confirmed:
      self.start = 0
      return False

    self.lost = self.lost or ns
    if ns - self.lost >= EXPIRE:
      self.reset()
      return False
    return ns - self.lost >= DEBOUNCE


class LeadStatus:
  """One optional, nonblocking reader, scoped to a Display session on the gateway port."""
  SERVICES = ("modelV2", "carControl", "carState", "selfdriveState", "radarState")

  def __init__(self):
    self.session = self.sock = None
    self.tracker = LeadTracker()
    self.reset()

  def reset(self):
    self.tracker.reset()
    self.latest = self.previous = None
    self.model_ns = 0
    self.show = False

  def visible(self, sm, cp, params, session: float) -> bool:
    try:
      if session != self.session:
        self.session = session
        self.sock = None
        self.reset()
        if session > 0 and enabled_for(cp) and read_mode(params) in (Mode.DISPLAY, Mode.DISPLAY_VW):
          self.sock = messaging.sub_sock("customReserved0", conflate=True)
      return self.sock is not None and self._read(sm)
    except Exception:
      # An optional sensor or schema failure must never take down the onroad UI.
      self.sock = None
      self.reset()
      cloudlog.exception("Disabling lead status for this drive")
      return False

  def _read(self, sm):
    msg = messaging.recv_one_or_none(self.sock)
    now = time.monotonic_ns()
    if msg is not None:
      ev = msg.customReserved0
      if not (msg.valid and ev.schemaVersion == 1 and ev.canValid and ev.fresh and ev.present
              and math.isfinite(ev.trackAge) and ev.trackAge >= .5 and ev.trackId >= 0
              and .1 < ev.dRel < 170. and abs(ev.vRel) <= 50.
              and 0 < ev.radarTimeNs <= msg.logMonoTime <= now <= ev.radarTimeNs + MAX_AGE):
        self.reset()
        return False
      r = Range(ev.radarTimeNs, ev.trackId, ev.dRel, ev.vRel)
      if self.latest is not None and not r.continues(self.latest):
        self.reset()
      if self.latest != r:
        self.previous, self.latest = self.latest, r

    c, cc, md = sm["carState"], sm["carControl"], sm["modelV2"]
    if (self.latest is None or now - self.latest.ns > MAX_AGE or not c.canValid or c.standstill
        or not math.isfinite(c.vEgo) or c.vEgo < 4. or c.gasPressed or c.brakePressed or c.stockFcw or c.stockAeb or c.accFaulted
        or not (cc.enabled and cc.longActive and sm["selfdriveState"].enabled) or len(md.leadsV3) < 2
        or not all(sm.valid[k] and sm.alive[k] and 0 <= now - sm.logMonoTime[k] <= MAX_AGE for k in self.SERVICES)):
      self.reset()
      return False

    ns = sm.logMonoTime["modelV2"]
    if ns != self.model_ns:
      self.model_ns = ns
      lead = md.leadsV3[0]
      if not (len(lead.x) and len(lead.y) and len(lead.v) and len(md.velocity.x)
              and all(map(math.isfinite, (lead.x[0], lead.y[0], lead.v[0], md.velocity.x[0])))):
        self.reset()
        return False
      # Never match a CAN measurement newer than the model sample.
      r = self.latest if self.latest.ns <= ns else self.previous
      if r is not None and now - r.ns > MAX_AGE:
        r = None
      self.show = self.tracker.update(ns, r, lead.prob, md.leadsV3[1].prob, lead.x[0] - RADAR_TO_CAMERA,
                                      -lead.y[0], lead.v[0] - md.velocity.x[0])

    # The stock lead filter can retain a lead after its raw probability falls.
    radar = sm["radarState"]
    return self.show and not (radar.leadOne.present or radar.leadTwo.present)
