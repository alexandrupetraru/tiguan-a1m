"""Make silent user-disable events visible without changing normal alerts."""
from __future__ import annotations

from opendbc.car.structs import car

from openpilot.selfdrive.selfdrived.events import (
  ET,
  Alert,
  AlertSize,
  AlertStatus,
  AudibleAlert,
  ImmediateDisableAlert,
  Priority,
  VisualAlert,
)

ButtonType = car.CarState.ButtonEvent.Type
GRACE_FRAMES = 5

# Keep these strings short enough for the 3X small alert banner.
_REASONS = {
  "pcmDisable": "Cruise Disabled",
  "parkBrake": "Parking Brake Engaged",
  "pedalPressed": "Pedal Pressed",
  "steerDisengage": "Steering Override",
  "wrongCarMode": "Adaptive Cruise Unavailable",
  "wrongCruiseMode": "Adaptive Cruise Disabled",
}


def _yellow_warning(reason: str, manual: bool) -> Alert:
  text = reason if reason.startswith("openpilot Disengaged") else f"openpilot Disengaged: {reason}"
  return Alert(
    text, "",
    AlertStatus.userPrompt, AlertSize.small,
    Priority.MID if manual else Priority.LOW,
    VisualAlert.none, AudibleAlert.disengage, 3.0,
  )


def _manual_reason(alert: Alert, CS) -> str | None:
  event_name = alert.alert_type.split("/", 1)[0]
  if event_name == "buttonCancel" or any(b.type == ButtonType.cancel for b in CS.buttonEvents):
    return "Cancel Pressed"
  if CS.brakePressed:
    return "Brake Pressed"
  return None


def _make_alert(alert: Alert, event_name: str, manual_reason: str | None, moving: bool) -> Alert:
  if manual_reason is not None:
    upgraded = _yellow_warning(manual_reason, manual=True)
  elif moving:
    upgraded = ImmediateDisableAlert(_REASONS.get(event_name, "openpilot Disengaged"))
    # AlertManager breaks priority ties by recency. A deferred banner must
    # never replace an ongoing FCW or AEB indication.
    upgraded.priority = Priority.HIGH
  else:
    upgraded = _yellow_warning(_REASONS.get(event_name, "openpilot Disengaged"), manual=False)
  upgraded.alert_type = alert.alert_type
  upgraded.event_type = DisengagementAlerts.CLEAR_ON_ENGAGE
  return upgraded


class DisengagementAlerts:
  """Defer moving unexpected alerts briefly so a late brake frame stays manual."""
  # Private AlertManager lifetime. Keep the published alert type and stock
  # USER_DISABLE alerts (including reverse gear) independent of this cleanup.
  CLEAR_ON_ENGAGE = "a1mDisengagement"

  def __init__(self):
    self._pending: tuple[int, list[Alert]] | None = None

  def update(self, alerts: list[Alert], CS, frame: int, enabled: bool) -> list[Alert]:
    if enabled:
      self._pending = None

    result = []
    if self._pending is not None:
      start_frame, pending = self._pending
      manual_reason = _manual_reason(pending[0], CS)
      if manual_reason is not None:
        result.extend(_make_alert(a, a.alert_type.split("/", 1)[0], manual_reason, False) for a in pending)
        self._pending = None
      elif frame - start_frame >= GRACE_FRAMES:
        result.extend(_make_alert(a, a.alert_type.split("/", 1)[0], None, True) for a in pending)
        self._pending = None

    deferred = []
    for alert in alerts:
      if alert.event_type != ET.USER_DISABLE or alert.alert_size != AlertSize.none:
        result.append(alert)
        continue

      manual_reason = _manual_reason(alert, CS)
      if manual_reason is not None or CS.vEgo <= 0.0:
        result.append(_make_alert(alert, alert.alert_type.split("/", 1)[0], manual_reason, False))
      else:
        deferred.append(alert)

    if deferred:
      if self._pending is None:
        self._pending = (frame, deferred)
      else:
        self._pending = (self._pending[0], self._pending[1] + deferred)

    return result
