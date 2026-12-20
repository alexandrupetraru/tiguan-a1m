import unittest
from types import SimpleNamespace

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.a1m.disengagement_alerts import (
  GRACE_FRAMES,
  DisengagementAlerts,
)
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.selfdrived.events import (
  ET,
  EVENT_NAME,
  EVENTS,
  AlertSize,
  AlertStatus,
  AudibleAlert,
  EventName,
  Events,
  VisualAlert,
)

ButtonType = structs.CarState.ButtonEvent.Type
State = log.SelfdriveState.OpenpilotState


def make_cs(v_ego=0.0, brake=False, cancel=False):
  button_events = [SimpleNamespace(type=ButtonType.cancel, pressed=True)] if cancel else []
  return SimpleNamespace(vEgo=v_ego, brakePressed=brake, buttonEvents=button_events)


def make_alerts(*events):
  ev = Events()
  for event in events:
    ev.add(event)
  return ev.create_alerts([ET.USER_DISABLE])


def run_policy(alerts, cs):
  policy = DisengagementAlerts()
  out = policy.update(alerts, cs, frame=0, enabled=False)
  if out:
    return out
  for frame in range(1, GRACE_FRAMES + 1):
    out = policy.update([], cs, frame=frame, enabled=False)
    if out:
      return out
  return out


class TestDisengagementAlerts(unittest.TestCase):
  def test_brake_is_yellow_with_existing_sound(self):
    CS = make_cs(v_ego=10.0, brake=True)
    alerts = run_policy(make_alerts(EventName.pedalPressed), CS)
    self.assertEqual(len(alerts), 1)
    alert = alerts[0]
    self.assertEqual(alert.alert_status, AlertStatus.userPrompt)
    self.assertEqual(alert.alert_size, AlertSize.small)
    self.assertIn("Brake Pressed", alert.alert_text_1)
    self.assertEqual(alert.audible_alert, AudibleAlert.disengage)
    self.assertEqual(alert.visual_alert, VisualAlert.none)

  def test_cancel_is_yellow_even_when_wrong_car_mode_coincides(self):
    CS = make_cs(v_ego=10.0, cancel=True)
    alerts = run_policy(
      make_alerts(EventName.wrongCarMode, EventName.buttonCancel), CS
    )
    self.assertEqual(len(alerts), 2)
    for alert in alerts:
      self.assertEqual(alert.alert_status, AlertStatus.userPrompt)
      self.assertEqual(alert.alert_size, AlertSize.small)
      self.assertIn("Cancel Pressed", alert.alert_text_1)
      self.assertEqual(alert.audible_alert, AudibleAlert.disengage)
      self.assertEqual(alert.visual_alert, VisualAlert.none)

  def test_unexpected_moving_disable_is_red_and_routes_to_car_hud(self):
    CS = make_cs(v_ego=8.0)
    alerts = run_policy(make_alerts(EventName.wrongCarMode), CS)
    self.assertEqual(len(alerts), 1)
    alert = alerts[0]
    self.assertEqual(alert.alert_status, AlertStatus.critical)
    self.assertEqual(alert.alert_size, AlertSize.full)
    self.assertEqual(alert.alert_text_1, "TAKE CONTROL IMMEDIATELY")
    self.assertEqual(alert.alert_text_2, "Adaptive Cruise Unavailable")
    self.assertEqual(alert.audible_alert, AudibleAlert.warningImmediateSystem)
    self.assertEqual(alert.visual_alert, VisualAlert.steerRequired)

  def test_unexpected_stationary_disable_is_yellow_not_red(self):
    CS = make_cs(v_ego=0.0)
    alerts = run_policy(make_alerts(EventName.wrongCarMode), CS)
    self.assertEqual(len(alerts), 1)
    alert = alerts[0]
    self.assertEqual(alert.alert_status, AlertStatus.userPrompt)
    self.assertEqual(alert.alert_size, AlertSize.small)
    self.assertEqual(alert.audible_alert, AudibleAlert.disengage)
    self.assertEqual(alert.visual_alert, VisualAlert.none)
    self.assertIn("Adaptive Cruise Unavailable", alert.alert_text_1)

  def test_gas_override_disable_moving_follows_red_policy(self):
    CS = make_cs(v_ego=5.0)
    alerts = run_policy(make_alerts(EventName.pedalPressed), CS)
    alert = alerts[0]
    self.assertEqual(alert.alert_status, AlertStatus.critical)
    self.assertEqual(alert.alert_text_2, "Pedal Pressed")

  def test_all_nonmanual_moving_disable_events_are_red(self):
    for event in (EventName.pcmDisable, EventName.parkBrake, EventName.steerDisengage,
                  EventName.wrongCarMode, EventName.wrongCruiseMode):
      alert = run_policy(make_alerts(event), make_cs(v_ego=5.0))[0]
      self.assertEqual(alert.alert_status, AlertStatus.critical, EVENT_NAME[event])
      self.assertEqual(alert.alert_size, AlertSize.full, EVENT_NAME[event])
      self.assertEqual(alert.visual_alert, VisualAlert.steerRequired, EVENT_NAME[event])

  def test_existing_visible_and_non_user_disable_alerts_are_unchanged(self):
    CS = make_cs(v_ego=5.0)
    alerts = make_alerts(EventName.reverseGear)
    original = alerts[0]
    upgraded = run_policy(alerts, CS)[0]
    self.assertIs(upgraded, original)

    ev = Events()
    ev.add(EventName.sensorDataInvalid)
    soft = ev.create_alerts([ET.SOFT_DISABLE], [None, None, None, False, 100, None])[0]
    self.assertIs(run_policy([soft], CS)[0], soft)

  def test_alert_manager_shows_yellow_cancel_warning(self):
    CS = make_cs(v_ego=10.0, cancel=True)
    alerts = run_policy(
      make_alerts(EventName.wrongCarMode, EventName.buttonCancel), CS
    )
    am = AlertManager()
    am.add_many(0, alerts)
    am.process_alerts(0, set())
    self.assertEqual(am.current_alert.alert_status, AlertStatus.userPrompt)
    self.assertIn("Cancel Pressed", am.current_alert.alert_text_1)
    self.assertEqual(am.current_alert.audible_alert, AudibleAlert.disengage)

  def test_state_machine_to_alert_manager_end_to_end(self):
    for speed, brake, expected_status, expected_size in (
      (10.0, True, AlertStatus.userPrompt, AlertSize.small),
      (10.0, False, AlertStatus.critical, AlertSize.full),
      (0.0, False, AlertStatus.userPrompt, AlertSize.small),
    ):
      CS = make_cs(v_ego=speed, brake=brake)
      events = Events()
      events.add(EventName.wrongCarMode)
      if brake:
        events.add(EventName.pedalPressed)

      machine = StateMachine()
      machine.state = State.enabled
      enabled, active = machine.update(events)
      self.assertFalse(enabled)
      self.assertFalse(active)
      self.assertIn(ET.USER_DISABLE, machine.current_alert_types)

      alerts = run_policy(events.create_alerts(machine.current_alert_types), CS)
      am = AlertManager()
      am.add_many(0, alerts)
      am.process_alerts(0, set())
      self.assertEqual(am.current_alert.alert_status, expected_status)
      self.assertEqual(am.current_alert.alert_size, expected_size)

  def test_no_blank_user_disable_mapping_remains(self):
    silent = []
    for event, mapping in EVENTS.items():
      if ET.USER_DISABLE not in mapping:
        continue
      alert = mapping[ET.USER_DISABLE]
      if hasattr(alert, "duration") and alert.alert_size == AlertSize.none:
        alert.alert_type = f"{EVENT_NAME[event]}/{ET.USER_DISABLE}"
        alert.event_type = ET.USER_DISABLE
        upgraded = run_policy([alert], make_cs(v_ego=10.0))[0]
        if upgraded.alert_size == AlertSize.none:
          silent.append(EVENT_NAME[event])
    self.assertEqual(silent, [])

  def test_late_brake_frame_stays_yellow_manual(self):
    policy = DisengagementAlerts()
    moving_cs = make_cs(v_ego=8.0)
    alerts = make_alerts(EventName.wrongCarMode)
    self.assertEqual(policy.update(alerts, moving_cs, frame=0, enabled=False), [])

    brake_cs = make_cs(v_ego=8.0, brake=True)
    emitted = policy.update([], brake_cs, frame=1, enabled=False)
    self.assertEqual(len(emitted), 1)
    self.assertEqual(emitted[0].alert_status, AlertStatus.userPrompt)
    self.assertIn("Brake Pressed", emitted[0].alert_text_1)
    self.assertEqual(emitted[0].audible_alert, AudibleAlert.disengage)

  def test_unconfirmed_moving_disable_becomes_red_after_grace(self):
    policy = DisengagementAlerts()
    moving_cs = make_cs(v_ego=8.0)
    alerts = make_alerts(EventName.wrongCarMode)
    self.assertEqual(policy.update(alerts, moving_cs, frame=0, enabled=False), [])
    for frame in range(1, GRACE_FRAMES):
      self.assertEqual(policy.update([], moving_cs, frame=frame, enabled=False), [])

    emitted = policy.update([], moving_cs, frame=GRACE_FRAMES, enabled=False)
    self.assertEqual(len(emitted), 1)
    self.assertEqual(emitted[0].alert_status, AlertStatus.critical)
    self.assertEqual(emitted[0].visual_alert, VisualAlert.steerRequired)
    self.assertEqual(emitted[0].audible_alert, AudibleAlert.warningImmediateSystem)

  def test_reengage_clears_pending_alert(self):
    policy = DisengagementAlerts()
    moving_cs = make_cs(v_ego=8.0)
    policy.update(make_alerts(EventName.wrongCarMode), moving_cs, frame=0, enabled=False)
    self.assertEqual(policy.update([], moving_cs, frame=1, enabled=True), [])
    self.assertEqual(policy.update([], moving_cs, frame=GRACE_FRAMES + 1, enabled=False), [])


if __name__ == "__main__":
  unittest.main()
