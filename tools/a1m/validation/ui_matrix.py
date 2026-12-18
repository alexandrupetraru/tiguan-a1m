"""Render the comma 3X UI state and alert matrix on the host.

The driving values can be sampled from a real rlog segment. The script uses
isolated params, a synthetic SubMaster, and no device sockets.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import time
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import capnp
import zstandard

os.environ.setdefault("OFFSCREEN", "1")


def sample_drive(path: Path) -> dict:
  from openpilot.cereal import log

  with path.open("rb") as f, zstandard.ZstdDecompressor().stream_reader(f) as stream:
    raw = stream.read()

  latest = {}
  best = None
  reader = iter(log.Event.read_multiple_bytes(raw))
  while True:
    try:
      event = next(reader)
    except StopIteration:
      break
    except capnp.KjException:
      break
    if not event.valid:
      continue
    kind = event.which()
    if kind in ("carState", "controlsState", "selfdriveState", "carControl", "radarState", "vehicleParameters", "modelV2"):
      latest[kind] = event
    if not all(key in latest for key in ("carState", "controlsState", "selfdriveState", "carControl", "radarState")):
      continue
    cs = latest["carState"].carState
    controls = latest["controlsState"].controlsState
    state = latest["selfdriveState"].selfdriveState
    if not (state.enabled and state.active and cs.vEgo > 5.0):
      continue
    lateral = controls.lateralControlState
    if lateral.which() != "curvatureState":
      continue
    curvature = lateral.curvatureState
    # TorqueBar is driven by desired lateral acceleration; prefer a real
    # non-override frame with a visible steering-usage demand.
    score = abs(curvature.desiredCurvature) * cs.vEgo ** 2
    score += 0.5 if latest["radarState"].radarState.leadOne.present else 0.0
    score += 10.0 if not cs.steeringPressed else -10.0
    if best is None or score > best[0]:
      best = (score, event.logMonoTime)
      latest["sample"] = {
        "time_ns": event.logMonoTime,
        "v_ego": float(cs.vEgo),
        "v_cruise_cluster": float(cs.vCruiseCluster),
        "steering_angle_deg": float(cs.steeringAngleDeg),
        "steering_torque": float(cs.steeringTorque),
        "steering_pressed": bool(cs.steeringPressed),
        "stock_aeb": bool(cs.stockAeb),
        "stock_fcw": bool(cs.stockFcw),
        "curvature": float(curvature.actualCurvature),
        "desired_curvature": float(curvature.desiredCurvature),
        "output_curvature": float(curvature.output),
        "lead_present": bool(latest["radarState"].radarState.leadOne.present),
        "lead_distance": float(latest["radarState"].radarState.leadOne.dRel),
        "lead_speed": float(latest["radarState"].radarState.leadOne.vRel),
      }
      if "vehicleParameters" in latest:
        latest["sample"]["roll"] = float(latest["vehicleParameters"].vehicleParameters.roll)

  if best is None or "sample" not in latest:
    raise RuntimeError(f"no active driving sample found in {path}")
  return latest["sample"]


def default_sample() -> dict:
  return {
    "time_ns": 0,
    "v_ego": 15.0,
    "v_cruise_cluster": 60.0,
    "steering_angle_deg": 120.0,
    "steering_torque": 0.0,
    "steering_pressed": False,
    "stock_aeb": False,
    "stock_fcw": False,
    "curvature": 0.01,
    "desired_curvature": 0.012,
    "output_curvature": 0.011,
    "lead_present": True,
    "lead_distance": 28.0,
    "lead_speed": 18.0,
    "roll": 0.0,
  }


def run(output: Path | None, background: Path | None, sample: dict):
  import raylib_nb as rl
  from openpilot.cereal import log, messaging
  from openpilot.common.hardware import PC
  from opendbc.car.structs import CarParams, CarState
  from openpilot.a1m.ui.overlay import Instruments
  from openpilot.a1m.ui import overlay as overlay_module
  from openpilot.selfdrive.ui.layouts.home import HomeLayout
  from openpilot.selfdrive.ui.layouts.settings.settings import PanelType, SettingsLayout
  from openpilot.selfdrive.ui.onroad.alert_renderer import AlertRenderer, get_alert
  from openpilot.selfdrive.ui.onroad.hud_renderer import HudRenderer
  from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state
  from openpilot.system.ui.lib.application import gui_app

  if not PC or (gui_app.width, gui_app.height) != (2160, 1080):
    raise RuntimeError("Host test only, requires full 3X viewport")

  gui_app.init_window("3X UI matrix", fps=20)
  settings = SettingsLayout()
  home = HomeLayout()
  instruments = Instruments()
  hud, alerts = HudRenderer(), AlertRenderer()
  rect = rl.Rectangle(0, 0, 2160, 1080)
  sm = ui_state.sm
  backdrop = gui_app.texture(str(background.resolve(strict=True))) if background else None
  if output:
    output.mkdir(parents=True, exist_ok=True)

  def reader(service: str, configure):
    msg = messaging.new_message(service)
    msg.valid = True
    configure(msg)
    return getattr(msg.as_reader(), service)

  def set_sm(active: bool, enabled: bool, alert_size="none", alert_status="normal",
             alert_text1="", alert_text2="", hud_alert=0, steering_pressed=False, steering_angle=None):
    sm.alive.update(dict.fromkeys(sm.alive, True))
    sm.valid.update(dict.fromkeys(sm.valid, True))
    sm.updated.update(dict.fromkeys(sm.updated, True))
    for service in sm.recv_frame:
      sm.recv_frame[service] = max(sm.recv_frame[service], 1)
      sm.recv_time[service] = time.monotonic()

    v_ego = sample["v_ego"]
    angle = sample["steering_angle_deg"] if steering_angle is None else steering_angle
    curvature = sample["curvature"]
    desired = sample["desired_curvature"]
    sm.data["carState"] = CarState(
      vEgo=v_ego,
      vEgoRaw=v_ego,
      vEgoCluster=v_ego,
      vCruiseCluster=sample["v_cruise_cluster"],
      steeringAngleDeg=angle,
      steeringTorque=2.0 if steering_pressed else sample["steering_torque"],
      steeringPressed=steering_pressed,
      stockAeb=sample["stock_aeb"],
      stockFcw=sample["stock_fcw"],
    )

    def controls(msg):
      c = msg.controlsState
      c.curvature = curvature
      c.desiredCurvature = desired
      lateral = c.lateralControlState.init("curvatureState")
      lateral.active = active
      lateral.actualCurvature = curvature
      lateral.desiredCurvature = desired
      lateral.output = sample["output_curvature"]

    sm.data["controlsState"] = reader("controlsState", controls)

    def selfdrive(msg):
      s = msg.selfdriveState
      s.enabled = enabled
      s.active = active
      s.alertSize = alert_size
      s.alertStatus = alert_status
      s.alertText1 = alert_text1
      s.alertText2 = alert_text2
      s.alertHudVisual = hud_alert
      s.personality = log.LongitudinalPersonality.standard

    sm.data["selfdriveState"] = reader("selfdriveState", selfdrive)

    def car_control(msg):
      c = msg.carControl
      c.enabled = enabled
      c.latActive = active
      c.longActive = enabled
      c.actuators.curvature = sample["output_curvature"]
      c.actuators.accel = 0.2 if active else 0.0
      c.hudControl.setSpeed = sample["v_cruise_cluster"] / 3.6
      c.hudControl.speedVisible = enabled
      c.hudControl.leadVisible = sample["lead_present"]
      c.hudControl.leadDistanceBars = 3
      c.hudControl.visualAlert = hud_alert

    sm.data["carControl"] = reader("carControl", car_control)
    sm.data["carOutput"] = reader("carOutput", lambda msg: setattr(msg.carOutput.actuatorsOutput, "torque", 0.4 if active else 0.0))

    def radar(msg):
      lead = msg.radarState.leadOne
      lead.present = sample["lead_present"]
      lead.dRel = sample["lead_distance"]
      lead.vRel = sample["lead_speed"]

    sm.data["radarState"] = reader("radarState", radar)

    def model(msg):
      m = msg.modelV2
      m.meta.disengagePredictions.brakeDisengageProbs = [0.01]
      m.meta.disengagePredictions.steerOverrideProbs = [0.01]

    sm.data["modelV2"] = reader("modelV2", model)
    sm.data["vehicleParameters"] = reader("vehicleParameters",
                                          lambda msg: setattr(msg.vehicleParameters, "roll", sample.get("roll", 0.0)))
    sm.data["gpsLocation"] = reader("gpsLocation", lambda msg: setattr(msg.gpsLocation, "hasFix", True))

    def dm(msg):
      d = msg.driverMonitoringState
      d.activePolicy = log.DriverMonitoringState.MonitoringPolicy.vision
      d.isRHD = False
      d.visionPolicyState.faceDetected = True
      d.visionPolicyState.awarenessPercent = 100

    sm.data["driverMonitoringState"] = reader("driverMonitoringState", dm)
    sm.data["driverStateV2"] = reader("driverStateV2", lambda _msg: None)
    ui_state.is_metric = True
    ui_state.started = True
    ui_state.has_longitudinal_control = True
    ui_state.always_on_dm = False
    ui_state.status = UIStatus.ENGAGED if active else UIStatus.DISENGAGED

  def draw_drive():
    if backdrop:
      scale = max(rect.width / backdrop.width, rect.height / backdrop.height)
      origin = rl.Vector2((rect.width - scale * backdrop.width) / 2, (rect.height - scale * backdrop.height) / 2)
      rl.draw_texture_ex(backdrop, origin, 0., scale, rl.WHITE)
    hud.render(rect)
    instruments.render(rect)
    alerts.render(rect)

  frames = iter(gui_app.render())
  evidence = {}

  def step():
    sm.frame += 1
    next(frames)

  def capture(name: str):
    screen = rl.cpu.screen()
    height, width = screen.shape[:2]
    if width != height * 2 or width < 2160:
      raise RuntimeError(f"incorrect preview size {screen.shape}")
    if float(screen.std()) < 1.0:
      raise RuntimeError(f"blank preview for {name}")
    if output:
      subprocess.run(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{width}x{height}",
         "-i", "pipe:0", "-vf", "vflip,scale=2160:1080", "-frames:v", "1", str(output / f"{name}.png")],
        input=screen.tobytes(), check=True,
      )
    evidence[name] = {"width": 2160, "height": 1080, "std": round(float(screen.std()), 2)}

  def status_weights():
    from openpilot.selfdrive.ui.ui_state import UIStatus
    return {
      UIStatus.ENGAGED.name: round(float(instruments.torque._status.weight(UIStatus.ENGAGED)), 3),
      UIStatus.OVERRIDE.name: round(float(instruments.torque._status.weight(UIStatus.OVERRIDE)), 3),
      UIStatus.DISENGAGED.name: round(float(instruments.torque._status.weight(UIStatus.DISENGAGED)), 3),
    }

  # Offroad home and A1M settings.
  ui_state.started = False
  ui_state.CP = CarParams(passive=True, dashcamOnly=True)
  for _ in range(3):
    step()
    home.render(rect)
  capture("home")
  for _ in range(3):
    step()
    settings._current_panel = PanelType.A1M
    settings.render(rect)
  capture("settings")

  # Passive receiving profile: no active-control instruments or badge.
  set_sm(active=False, enabled=False)
  ui_state.CP = CarParams(passive=True, dashcamOnly=True)
  for _ in range(6):
    step()
    draw_drive()
  with patch.object(instruments.indicator, "render") as indicator, \
       patch.object(instruments.wheel, "render_steering_wheel") as wheel, \
       patch.object(instruments.torque, "render") as torque, \
       patch.object(instruments.confidence, "render") as confidence, \
       patch.object(overlay_module, "gui_label", wraps=overlay_module.gui_label) as badge:
    draw_drive()
    indicator.assert_not_called()
    wheel.assert_not_called()
    torque.assert_not_called()
    confidence.assert_not_called()
    passive_text = overlay_module.tr("Passive only")
    self_badge_calls = [call.args[1] for call in badge.call_args_list if len(call.args) > 1]
    if passive_text not in self_badge_calls:
      raise RuntimeError("passive badge was not rendered")
  capture("passive")

  # Active, engaged turn with a lead: wheel, torque bar, long indicator, confidence and DM.
  active_angle = sample["steering_angle_deg"]
  if abs(active_angle) < 20.0:
    active_angle = 45.0
  set_sm(active=True, enabled=True, steering_angle=active_angle)
  ui_state.CP = CarParams(passive=False, dashcamOnly=False, maxLateralAccel=3.0)
  ui_state.status = UIStatus.ENGAGED
  for _ in range(35):
    step()
    draw_drive()
  with patch.object(instruments.indicator, "render", wraps=instruments.indicator.render) as indicator, \
       patch.object(instruments.wheel, "render_steering_wheel", wraps=instruments.wheel.render_steering_wheel) as wheel, \
       patch.object(instruments.torque, "render", wraps=instruments.torque.render) as torque, \
       patch.object(instruments.confidence, "render", wraps=instruments.confidence.render) as confidence:
    draw_drive()
    indicator.assert_called_once()
    wheel.assert_called_once()
    torque.assert_called_once()
    confidence.assert_called_once()
  if abs(instruments.torque._torque_filter.x) < 0.1:
    raise RuntimeError("steering usage bar did not animate")
  if not instruments.indicator._has_lead:
    raise RuntimeError("longitudinal lead indicator was not populated")
  engaged_weights = status_weights()
  if engaged_weights[UIStatus.ENGAGED.name] < 0.95:
    raise RuntimeError(f"engaged styling did not settle: {engaged_weights}")
  capture("active_engaged")
  evidence["active_engaged"]["status_weights"] = engaged_weights

  # Steering override state keeps the active instruments visible.
  set_sm(active=False, enabled=True, steering_pressed=True, steering_angle=-35.0)
  ui_state.status = UIStatus.OVERRIDE
  for _ in range(12):
    step()
    draw_drive()
  override_weights = status_weights()
  if override_weights[UIStatus.OVERRIDE.name] < 0.9:
    raise RuntimeError(f"override styling did not settle: {override_weights}")
  capture("active_override")
  evidence["active_override"]["status_weights"] = override_weights

  # Disengaged active profile (not passive) still renders the 3X controls dimmed.
  set_sm(active=False, enabled=False, steering_angle=0.0)
  ui_state.status = UIStatus.DISENGAGED
  for _ in range(12):
    step()
    draw_drive()
  disengaged_weights = status_weights()
  if disengaged_weights[UIStatus.DISENGAGED.name] < 0.9:
    raise RuntimeError(f"disengaged styling did not settle: {disengaged_weights}")
  if disengaged_weights[UIStatus.ENGAGED.name] >= engaged_weights[UIStatus.ENGAGED.name]:
    raise RuntimeError("engaged styling did not clear after disengagement")
  capture("active_disengaged")
  evidence["active_disengaged"]["status_weights"] = disengaged_weights

  # Alert matrix: small, mid, full, and FCW HUD state.
  alert_cases = [
    ("alert_small_prompt", "small", "userPrompt", "Steering Required", "", 0),
    ("alert_mid_normal", "mid", "normal", "openpilot Unavailable", "Waiting to start", 0),
    ("alert_fcw", "mid", "userPrompt", "BRAKE!", "Front Assist", 1),
    ("alert_full_critical", "full", "critical", "TAKE CONTROL IMMEDIATELY", "System Unresponsive", 0),
  ]
  set_sm(active=True, enabled=True)
  ui_state.CP = CarParams(passive=False, dashcamOnly=False, maxLateralAccel=3.0)
  for name, size, status, text1, text2, hud_alert in alert_cases:
    set_sm(active=True, enabled=True, alert_size=size, alert_status=status,
           alert_text1=text1, alert_text2=text2, hud_alert=hud_alert)
    with patch.object(alerts, "render", wraps=alerts.render) as alert_render:
      for _ in range(8):
        step()
        draw_drive()
      if alert_render.call_count != 8:
        raise RuntimeError(f"alert renderer call count unexpected for {name}: {alert_render.call_count}")
    alert = get_alert(sm)
    if alert is None or alert.text1 != text1:
      raise RuntimeError(f"alert renderer did not receive {name}")
    capture(name)

  # The same alert cases must suppress the active instruments.
  set_sm(active=True, enabled=True, alert_size="mid", alert_status="userPrompt",
         alert_text1="BRAKE!", alert_text2="Front Assist", hud_alert=1)
  for _ in range(4):
    step()
    draw_drive()
  with patch.object(instruments.indicator, "render") as indicator, \
       patch.object(instruments.wheel, "render_steering_wheel") as wheel, \
       patch.object(instruments.torque, "render") as torque, \
       patch.object(instruments.confidence, "render") as confidence, \
       patch.object(instruments.driver, "render") as driver:
    draw_drive()
    indicator.assert_not_called()
    wheel.assert_not_called()
    torque.assert_not_called()
    confidence.assert_not_called()
    driver.assert_not_called()

  # Navigation narrows the content area; TorqueBar must stay inside it.
  set_sm(active=True, enabled=True)
  ui_state.CP = CarParams(passive=False, dashcamOnly=False, maxLateralAccel=3.0)
  ui_state.navigation_enabled = True
  ui_state.nav_destination_set = True
  with patch.object(overlay_module, "navigation_capable", return_value=True), \
       patch("openpilot.selfdrive.ui.mici.onroad.navigation.NavigationPanel._update_state", lambda _self: None):
    for _ in range(3):
      step()
      draw_drive()
    with patch.object(instruments.torque, "render", wraps=instruments.torque.render) as torque, \
         patch.object(instruments.navigation, "render", wraps=instruments.navigation.render) as navigation:
      draw_drive()
      torque.assert_called_once()
      navigation.assert_called_once()
      torque_rect = torque.call_args.args[0]
      nav_rect = navigation.call_args.args[0]
      if abs(torque_rect.width - (rect.width - 261)) > 0.1:
        raise RuntimeError(f"torque bar overlaps navigation panel: {torque_rect.width}")
      if abs(nav_rect.width - 261) > 0.1:
        raise RuntimeError(f"navigation panel width unexpected: {nav_rect.width}")
  capture("active_navigation")
  evidence["active_navigation"]["torque_width"] = int(rect.width - 261)
  evidence["active_navigation"]["navigation_width"] = 261
  ui_state.navigation_enabled = False
  ui_state.nav_destination_set = False

  instruments.close()
  gui_app.close()
  return evidence


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--output", type=Path, help="Directory for PNG captures")
  parser.add_argument("--background", type=Path, help="Optional road still, used only as a local backdrop")
  parser.add_argument("--drive", type=Path, help="Recorded rlog segment to sample UI values from")
  parser.add_argument("--json", type=Path, help="Write the capture manifest and sampled values here")
  args = parser.parse_args()
  sample = sample_drive(args.drive) if args.drive else default_sample()
  with TemporaryDirectory() as root:
    os.environ.update(PARAMS_ROOT=root, BIG="1", SCALE="1")
    evidence = run(args.output, args.background, sample)
  manifest = {"sample": sample, "captures": evidence}
  if args.json:
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
  print(json.dumps({"captures": len(evidence), "json": str(args.json) if args.json else None}, sort_keys=True))
