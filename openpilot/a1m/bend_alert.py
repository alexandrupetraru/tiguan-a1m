"""Early warning for a bend that needs more steering than the rack is trusted with. Presentation only.

It uses the sound of the A1M and the text and gong of the car's instrument cluster.
"""
import time

import numpy as np

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.bend_speed import LATERAL_ACCEL_WARNING, bend_mode, path_curvature

SS = log.SelfdriveState
ALERT_TYPE = "a1mBend/warning"

LOOK_AHEAD = 3.           # s
CONFIRM = 0.3             # s, frames below the limit only slow this down
LEAK = 0.5
REARM_MARGIN = 0.1        # m/s^2 below the limit
REARM = 2.                # s, one warning for each bend
SHOW = 2.5                # s
SOUND = 0.5               # s, several frames for the cluster
ACCEL_RANGE = (-3.5, 0.5) # m/s^2, speeding up is not expected to last


def needed_lateral_accel(distance: np.ndarray, curvature: np.ndarray, v_ego: float, accel: float, requested_curvature: float) -> float:
  """The most lateral acceleration that openpilot asks for now or will need within LOOK_AHEAD if the speed keeps changing like this."""
  ahead = distance <= LOOK_AHEAD * v_ego
  speed_sq = np.maximum(v_ego ** 2 + 2. * float(np.clip(accel, *ACCEL_RANGE)) * distance[ahead], 0.)
  return max(abs(requested_curvature) * v_ego ** 2, float(np.max(curvature[ahead] * speed_sq, initial=0.)))


class BendWarning:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.over = self.under = 0.
    self.active = False

  def update(self, needed: float, dt: float = DT_MDL) -> bool:
    """True once, when the warning starts."""
    if needed >= LATERAL_ACCEL_WARNING:
      self.over, self.under = self.over + dt, 0.
      if self.over >= CONFIRM - 1e-6 and not self.active:
        self.active = True
        return True
    else:
      self.over = max(self.over - LEAK * dt, 0.)
      if self.active and needed < LATERAL_ACCEL_WARNING - REARM_MARGIN:
        self.under += dt
        if self.under >= REARM:
          self.reset()
    return False


class BendAlert:
  def __init__(self, CP, params):
    self.enabled = False
    self.warning = BendWarning()
    self.start = -SHOW
    try:
      self.enabled = bool(bend_mode(CP, params)) and not CP.passive
      language = str(params.get("LanguageSetting")).removeprefix("main_")
      self.text = "Curbă strânsă: pregătește-te să preiei" if language == "ro" else "Sharp bend: prepare to take over"
    except Exception:
      cloudlog.exception("Bend warning unavailable")

  def _update(self, sm, cs, now: float) -> None:
    cc = sm["carControl"]
    if not (cc.latActive and cs.canValid and sm.valid["modelV2"]):
      self.warning.reset()
      self.start = -SHOW
    elif sm.updated["modelV2"]:
      # What AutoSpeed is about to do counts only while it controls the speed
      accel = sm["longitudinalPlan"].aTarget if cc.longActive and not cs.gasPressed else cs.aEgo
      if self.warning.update(needed_lateral_accel(*path_curvature(sm["modelV2"]), cs.vEgo, accel, sm["controlsState"].desiredCurvature)):
        self.start = now

  def apply(self, ss, cs, sm) -> None:
    if not self.enabled:
      return
    try:
      now = time.monotonic()
      self._update(sm, cs, now)
      # Other warnings go first. Silent information does not: "Changing Lanes" hid this one for two seconds on an exit
      # (drive 133), and selfdrived always has an alert without text while the driver is on the accelerator or the wheel.
      other = ss.alertStatus.raw or ss.alertSound.raw or ss.alertHudVisual.raw
      if other or not (now - self.start < SHOW and ss.enabled and ss.active):
        return
      ss.alertText1, ss.alertText2 = self.text, ""
      ss.alertSize = SS.AlertSize.small
      ss.alertStatus = SS.AlertStatus.userPrompt
      ss.alertType = ALERT_TYPE
      ss.alertHudVisual = car.CarControl.HUDControl.VisualAlert.steerRequired
      if now - self.start < SOUND:
        ss.alertSound = SS.AudibleAlert.prompt
    except Exception:
      self.enabled = False
      cloudlog.exception("Disabling the bend warning for this drive")
