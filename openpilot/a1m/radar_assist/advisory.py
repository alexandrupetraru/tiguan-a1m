"""Presentation only. The optional subscriber is outside selfdrived's health checks."""
import math
import time

from openpilot.a1m.radar_assist.approach import DURATION, MAX_AGE, MS, driver_eligible
from openpilot.a1m.radar_assist.mode import Mode, enabled_for, read_mode
from openpilot.cereal import log, messaging
from openpilot.common.swaglog import cloudlog

SS = log.SelfdriveState
SOUND_WINDOW = 250 * MS


class ApproachAlert:
  def __init__(self, cp, params):
    self.sock = None
    self.seen = self.start = self.last = 0
    self.track = -1
    try:
      mode = read_mode(params) if enabled_for(cp) else Mode.OFF
      if mode in (Mode.DISPLAY, Mode.DISPLAY_VW):
        self.alert_type = "a1mApproachVw/warning" if mode == Mode.DISPLAY_VW else "a1mApproach/warning"
        language = str(params.get("LanguageSetting")).removeprefix("main_")
        self.text = "Pregătește-te să frânezi" if language == "ro" else "Prepare to brake"
        self.sock = messaging.sub_sock("customReserved0", conflate=True)
    except Exception:
      cloudlog.exception("Optional approach warning unavailable")

  def _read(self, now: int) -> bool:
    msg = messaging.recv_one_or_none(self.sock)
    if msg is not None:
      ev = msg.customReserved0
      onset = ev.approachWarningNs
      if not (msg.valid and ev.schemaVersion == 1 and ev.canValid and ev.fresh and ev.present
              and ev.trackId >= 0 and math.isfinite(ev.trackAge) and ev.trackAge >= .5
              and .1 < ev.dRel < 170. and -50. <= ev.vRel <= -4.
              and 0 < onset <= msg.logMonoTime <= now and 0 < ev.radarTimeNs <= msg.logMonoTime
              and self.last < ev.radarTimeNs and now - ev.radarTimeNs < MAX_AGE):
        self.start = 0
        return False
      self.last = ev.radarTimeNs
      if onset > self.seen:
        self.seen = onset
        self.track = ev.trackId
        self.start = onset if now - onset < MAX_AGE else 0
      elif onset != self.start or ev.trackId != self.track:
        self.start = 0
    return bool(self.start and 0 <= now - self.last < MAX_AGE and 0 <= now - self.start < DURATION)

  def apply(self, ss, cs) -> None:
    if self.sock is None:
      return
    try:
      # Consume even when another alert wins. Never queue a sound for later.
      now = time.monotonic_ns()
      if not (self._read(now) and ss.enabled and ss.active and driver_eligible(cs)
              and not (ss.alertType or ss.alertText1 or ss.alertText2 or ss.alertSize.raw
                       or ss.alertSound.raw or ss.alertHudVisual.raw or ss.alertStatus.raw)):
        self.start = 0
        return
      ss.alertText1 = self.text
      ss.alertSize = SS.AlertSize.small
      ss.alertStatus = SS.AlertStatus.userPrompt
      ss.alertType = self.alert_type
      # soundd finishes one-shot prompts. Release the sound field early so a
      # later stock prompt need not wait for the text to expire.
      if now - self.start < SOUND_WINDOW:
        ss.alertSound = SS.AudibleAlert.prompt
    except Exception:
      self.sock = None
      cloudlog.exception("Disabling optional approach alert for this drive")
