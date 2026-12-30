import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from opendbc.car import structs
from jetlink.openpilot.testing import check_adapter, check_fallback, check_seam
from openpilot.a1m import jetlink_adapter as link
from openpilot.a1m.device.preflight import blockers, CHECKS, REQUIRED_AGNOS
from openpilot.a1m.integration import navigation as nav
from openpilot.a1m.integration import settings as a1m_settings
from openpilot.a1m.integration.settings import navigation_capable, set_link
from openpilot.a1m.integration.startup import startup_registered

ROOT = Path(__file__).resolve().parents[3]


class TestA1M(unittest.TestCase):
  def test_seam(self):
    self.assertFalse(check_adapter(link))
    self.assertFalse(check_fallback(link._Off(), link.HOOK_NAMES))
    self.assertFalse(check_seam(ROOT / "openpilot/selfdrive/modeld/modeld.py"))
    self.assertIsNone(link.adapter().camera_clients())

  def test_port(self):
    with TemporaryDirectory() as d, patch.object(link, "_params_dir", return_value=Path(d)):
      self.assertEqual(link.link_mode(), "off")
      for index, mode in enumerate(link.MODES):
        (Path(d) / link.KEYS.link).write_text(str(index))
        self.assertEqual(link.link_mode(), mode)
        self.assertEqual(link.link_holds_port(), index in (1, 2))
        self.assertEqual(link.charge_phone_applies(), index == 2)
      for invalid in ("-1", "5", "", "usb"):
        (Path(d) / link.KEYS.link).write_text(invalid)
        self.assertFalse(link.link_on())

  def test_offroad_only(self):
    p = Mock()
    p.get_bool.return_value = False
    self.assertFalse(set_link(p, 1))
    self.assertFalse(a1m_settings.set_lead_status_mode(p, 1))
    self.assertFalse(a1m_settings.set_lead_status_mode(p, 3))
    p.get_bool.return_value = True
    self.assertFalse(set_link(p, 3))
    self.assertFalse(a1m_settings.set_lead_status_mode(p, 4))
    p.put.assert_not_called()
    self.assertTrue(set_link(p, 2))
    p.put_bool.assert_called_once_with("AdbEnabled", False, block=True)
    p.put.assert_called_once_with("JetlinkLink", 2, block=True)
    p.reset_mock()
    self.assertTrue(a1m_settings.set_lead_status_mode(p, 1))
    p.put.assert_called_once_with("A1mLeadStatusMode", 1, block=True)

  def test_lead_banner_uses_small_normal_style_and_yields_to_stock_alerts(self):
    from openpilot.a1m.ui import overlay
    from openpilot.selfdrive.ui.onroad.alert_renderer import ALERT_CRITICAL_TIMEOUT, ALERT_STARTUP_PENDING

    view = Mock()
    view.lead_status.visible.return_value = True
    rect = overlay.rl.Rectangle(30, 30, 2100, 1020)
    state = SimpleNamespace(alertSize=overlay.AlertSize.none)
    ui = Mock(navigation_enabled=False, CP=SimpleNamespace(passive=False, dashcamOnly=False))
    ui.sm = Mock(alive={"selfdriveState": True}, __getitem__=Mock(return_value=state))
    with patch.object(overlay, "ui_state", ui), patch.object(overlay, "get_alert", return_value=None) as current:
      overlay.Instruments.render(view, rect)
      view.lead_banner.render.assert_called_once()
      view.driver.render.assert_not_called()
      overlay.LeadStatusBanner._render(view.lead_banner, view.lead_banner.render.call_args.args[0])
      alert = view.lead_banner._draw_text.call_args.args[1]
      self.assertEqual((alert.size, alert.status), (overlay.AlertSize.small, overlay.AlertStatus.normal))
      view.reset_mock()
      for existing in (ALERT_STARTUP_PENDING, ALERT_CRITICAL_TIMEOUT):
        current.return_value = existing
        overlay.Instruments.render(view, rect)
      current.return_value = None
      for size in (overlay.AlertSize.small, overlay.AlertSize.mid, overlay.AlertSize.full):
        state.alertSize = size
        overlay.Instruments.render(view, rect)
      view.lead_banner.render.assert_not_called()

  def test_reset_both_halves(self):
    from tinygrad import Tensor
    small = SimpleNamespace(input_queues={'memory': Tensor.ones(8).contiguous().realize()},
                            outputs={'next_memory': Tensor.ones(8).contiguous().realize()},
                            packed_input=np.ones(10), state_pairs={'memory': 'next_memory'})
    reset = link.adapter().small_reset(small)
    for _ in range(2):
      a, b = small.input_queues['memory'], small.outputs['next_memory']
      a.assign(1).realize()
      b.assign(2).realize()
      small.packed_input.fill(1.)
      reset()
      self.assertFalse(np.any(a.numpy()) or np.any(b.numpy()) or np.any(small.packed_input))
      small.input_queues['memory'], small.outputs['next_memory'] = b, a

  def test_optional_helpers_cannot_disable_or_hide_a_required_failure(self):
    from openpilot.a1m.integration.processes import EVIDENCE_PROCESS, missing_processes
    from openpilot.selfdrive.selfdrived.events import process_not_running_alert
    from openpilot.system.manager.process_config import managed_processes

    self.assertEqual(managed_processes[EVIDENCE_PROCESS].module, "openpilot.a1m.radar_assist.evidenced")
    optional = {EVIDENCE_PROCESS, link.OWNER}
    state = SimpleNamespace(processes=[SimpleNamespace(name=name, running=False, shouldBeRunning=True) for name in optional])
    self.assertEqual(missing_processes(state), [])
    for name in sorted(set(managed_processes) - optional):
      proc = SimpleNamespace(name=name, running=False, shouldBeRunning=True)
      state.processes.append(proc)
      self.assertEqual(missing_processes(state), [name])
      proc.running = True
      self.assertEqual(missing_processes(state), [])
    state.processes.append(SimpleNamespace(name="modeld", running=False, shouldBeRunning=True))
    alert = process_not_running_alert(None, None, {"managerState": state}, True, 0, None)
    self.assertEqual(alert.alert_text_2, "modeld")

  def test_fallback(self):
    small, joined = Mock(), Mock()
    with patch.object(link, "_cloudlog"):
      result = link.small_takes_over(joined, small, {}, {}, {})
    small.a1m_reset.assert_called_once()
    self.assertIs(result, small.run.return_value)

  def test_nav_gate(self):
    with patch.object(a1m_settings, "MAPBOX_TOKEN_FILE", "/nonexistent-mapbox-token"):
      with patch.dict(os.environ, {"MAPBOX_TOKEN": ""}):
        self.assertFalse(navigation_capable())
      with patch.dict(os.environ, {"MAPBOX_TOKEN": "fixture"}):
        self.assertTrue(navigation_capable())

  def test_manual_selection_settings(self):
    from openpilot.a1m.ui import settings
    p = Mock()
    values = {"A1mHarness": 2, "A1mVehicle": 1, "JetlinkLink": 2}
    p.get.side_effect = lambda key: values.get(key, 0)
    p.get_bool.return_value = True
    active_cp = SimpleNamespace(
      passive=False, dashcamOnly=False, carFingerprint="VOLKSWAGEN_TIGUAN_MK3",
      safetyConfigs=[SimpleNamespace(safetyModel=structs.CarParams.SafetyModel.volkswagenMqbEvo)],
    )
    with patch.object(settings.ui_state, "params", p), patch.object(settings.ui_state, "CP", active_cp), \
         patch.object(settings.ui_state, "is_offroad", return_value=True), \
         patch.object(settings, "tr", side_effect=lambda text: text):
      layout = object.__new__(settings.A1mLayout)
      self.assertEqual(layout._mode_text(), "Gateway: controls active")
      p.get_bool.return_value = False
      self.assertEqual(layout._mode_text(), "Gateway selected (restart required)")
      values["A1mVehicle"] = 0
      self.assertEqual(layout._mode_text(), "Select Tiguan Mk3 for gateway controls")
      values.update(A1mVehicle=1, A1mHarness=1)
      self.assertEqual(layout._mode_text(), "Camera: receive only")
      values["A1mHarness"] = 2
      p.get_bool.return_value = True
      settings.A1mLayout.write("A1mVehicle", 1)
      p.put.assert_called_once_with("A1mVehicle", 1, block=True)
      p.reset_mock()
      p.get_bool.return_value = False
      settings.A1mLayout.write("A1mHarness", 1)
      p.put.assert_not_called()

  def test_radar_fusion_setting(self):
    from openpilot.a1m.ui import settings
    self.assertIn('{"A1mRadarFusion", {PERSISTENT, BOOL, "1"}}', (ROOT / "openpilot/common/params_keys.h").read_text())
    p = Mock()
    p.get.return_value = 0
    p.get_bool.side_effect = lambda key: key in ("A1mRadarFusion", "IsOffroad")
    built = {}

    def toggle(title, *args, **kwargs):
      built[title()] = kwargs
      return Mock()

    widgets = {name: Mock() for name in ("multiple_button_item", "button_item", "text_item", "Scroller")}
    with patch.multiple(settings, tr=lambda text: text, toggle_item=toggle, **widgets), patch.object(settings.ui_state, "params", p), \
         patch.object(settings.ui_state, "is_offroad", return_value=True) as offroad:
      layout = settings.A1mLayout()
      self.assertIn(layout.radar_fusion, widgets["Scroller"].call_args.args[0])
      item = built["Radar fusion"]
      self.assertTrue(item["initial_state"])
      self.assertTrue(item["enabled"]())
      item["callback"](False)
      p.put.assert_called_once_with("A1mRadarFusion", False, block=True)
      p.reset_mock()
      offroad.return_value = False
      self.assertFalse(item["enabled"]())
      item["callback"](True)
      p.put.assert_not_called()

  def test_bend_setting(self):
    from openpilot.a1m.ui import settings
    self.assertIn('{"A1mBendMode", {PERSISTENT, INT, "1"}}', (ROOT / "openpilot/common/params_keys.h").read_text())
    p = Mock()
    p.get.side_effect = lambda key: {"A1mBendMode": 1}.get(key, 0)
    p.get_bool.side_effect = lambda key: key == "IsOffroad"
    built = {}

    def buttons(title, description, names, selected, *args, **kwargs):
      item = Mock()
      built[title() if callable(title) else title] = (item, description, names, selected, kwargs["callback"])
      return item

    widgets = {name: Mock() for name in ("toggle_item", "button_item", "text_item", "Scroller")}
    with patch.multiple(settings, tr=lambda text: text, multiple_button_item=buttons, **widgets), patch.object(settings.ui_state, "params", p), \
         patch.object(settings.ui_state, "is_offroad", return_value=True) as offroad:
      layout = settings.A1mLayout()
      item, description, names, selected, callback = built["Slow down for bends"]
      self.assertIs(layout.bend_mode, item)
      self.assertIn(item, widgets["Scroller"].call_args.args[0])
      item.action_item.set_enabled.assert_called_once_with(settings.ui_state.is_offroad)
      self.assertEqual(([name() for name in names], selected), (["Off", "Normal", "Aggressive"], 1))
      for text in ("Normal (1.9)", "Aggressive (2.0)", "Off: no slowdown and no warning", "None of them rules out"):
        self.assertIn(text, description())
      callback(2)
      p.put.assert_called_once_with("A1mBendMode", 2, block=True)
      p.reset_mock()
      offroad.return_value = False
      callback(0)
      p.put.assert_not_called()

  def test_destination_description(self):
    from openpilot.a1m.ui import settings
    p = Mock()
    values = {"NavDestination": None}
    p.get.side_effect = lambda key: values.get(key)
    layout = object.__new__(settings.A1mLayout)
    layout._destination_status = ""
    with patch.object(settings.ui_state, "params", p), patch.object(settings, "tr", side_effect=lambda text: text):
      self.assertEqual(layout._destination_button_text(), "SET")
      self.assertIn("Not set", layout._destination_description())
      values["NavDestination"] = {"latitude": 44.4268, "longitude": 26.1025, "name": "Bucharest"}
      self.assertEqual(layout._destination_button_text(), "CHANGE")
      self.assertIn("Bucharest", layout._destination_description())

  def test_a1m_unregistered_startup_gate(self):
    p = Mock()
    p.get.return_value = "UnregisteredDevice"
    p.get_bool.return_value = False
    self.assertFalse(startup_registered(p, "UnregisteredDevice"))
    p.get_bool.return_value = True
    self.assertTrue(startup_registered(p, "UnregisteredDevice"))
    p.get.return_value = "registered-dongle"
    p.get_bool.return_value = False
    self.assertTrue(startup_registered(p, "UnregisteredDevice"))

  def test_deployment_block(self):
    inventory = dict.fromkeys(CHECKS, True)
    inventory.update(device="tizi", road_sensor="ox03c10", panda="tres", agnos=REQUIRED_AGNOS)
    self.assertEqual(len(blockers(inventory)), 1)
    inventory['agnos'] = "20.6"
    self.assertEqual(len(blockers(inventory)), 2)
    script = (ROOT / 'launch_chffrplus.sh').read_text()
    self.assertLess(script.index('exit 78'), script.index('source "$DIR/launch_env.sh"'))
    self.assertIn('/data/tiguan-a1m-staged', script)
    self.assertIn('TIGUAN_ALLOW_AGNOS_UPDATE', script)
    self.assertIn('ln -sfn jetlink_repo/jetlink jetlink', script)
    self.assertIn('sudo -n bash jetlink/comma/jetlink-root.sh boot /data/params/d/JetlinkLink &', script)
    self.assertIn('sudo chgrp audio /dev/snd/*C*', script)

  def test_konik_stable_launch_environment(self):
    script = (ROOT / "launch_openpilot.sh").read_text()
    self.assertIn("export API_HOST=https://api.konik.ai/", script)
    self.assertIn("export ATHENA_HOST=wss://athena.konik.ai", script)
    self.assertIn("export UPLOADER_SKIP_PREFIXES=crash/", script)
    self.assertIn("exec ./launch_chffrplus.sh", script)

  def test_radar_assist_param_registered(self):
    keys = (ROOT / "openpilot/common/params_keys.h").read_text()
    self.assertIn('{"A1mLeadStatusMode", {PERSISTENT, INT, "0"}}', keys)
    self.assertIn('{"A1mRadarAssistMode", {PERSISTENT, INT, "0"}}', keys)

  def test_jetlink_attaches_on_active_gateway_sessions(self):
    modeld = (ROOT / "openpilot/selfdrive/modeld/modeld.py").read_text()
    self.assertNotIn("session.passive", modeld)
    self.assertIn("jetlink_adapter.prepare(CHESTNUT)", modeld)
    self.assertIn("jetlink_adapter.attach(model, small_model, cam_w, cam_h)", modeld)


class TestA1MNavigation(unittest.TestCase):
  def test_mapbox_token_file(self):
    with TemporaryDirectory() as d, patch.dict(os.environ, {"MAPBOX_TOKEN": ""}, clear=False):
      token_path = Path(d) / "mapbox_token"
      token_path.write_text("pk.file-token\n", encoding="utf-8")
      with patch.object(a1m_settings, "MAPBOX_TOKEN_FILE", str(token_path)):
        self.assertEqual(a1m_settings.mapbox_token(), "pk.file-token")
        self.assertTrue(navigation_capable())
      token_path.unlink()
      with patch.object(a1m_settings, "MAPBOX_TOKEN_FILE", str(token_path)):
        self.assertEqual(a1m_settings.mapbox_token(), "")
        self.assertFalse(navigation_capable())

  def test_parse_coordinates(self):
    self.assertEqual(nav.parse_coordinates("44.4268, 26.1025"), (44.4268, 26.1025))
    self.assertEqual(nav.parse_coordinates("  44.4268   26.1025 "), (44.4268, 26.1025))
    self.assertIsNone(nav.parse_coordinates("Bucharest"))
    self.assertIsNone(nav.parse_coordinates("91, 26"))
    self.assertIsNone(nav.parse_coordinates("44, -181"))

  def test_resolve_coordinates(self):
    self.assertEqual(nav.resolve_destination("44.4268, 26.1025")[0:2], (44.4268, 26.1025))
    with self.assertRaisesRegex(ValueError, "Mapbox token"):
      nav.resolve_destination("Piata Unirii, Bucuresti", token="")

  def test_geocode_destination(self):
    response = Mock(status_code=200)
    response.json.return_value = {"features": [{
      "geometry": {"coordinates": [26.1025, 44.4268]},
      "place_name": "Piata Unirii, Bucuresti, Romania",
    }]}
    with patch.object(nav.requests, "get", return_value=response) as get:
      result = nav.resolve_destination("Piata Unirii, Bucuresti", token="pk.test")
    self.assertEqual(result, (44.4268, 26.1025, "Piata Unirii, Bucuresti, Romania"))
    self.assertIn("/Piata%20Unirii%2C%20Bucuresti.json", get.call_args.args[0])
    self.assertEqual(get.call_args.kwargs["params"]["access_token"], "pk.test")

  def test_set_clear_destination(self):
    params = Mock()
    nav.set_destination(params, 44.4268, 26.1025, "Bucharest")
    params.put.assert_called_once_with(
      "NavDestination", {"latitude": 44.4268, "longitude": 26.1025, "name": "Bucharest"}, block=True)
    nav.clear_destination(params)
    params.remove.assert_called_once_with("NavDestination")
    self.assertEqual(nav.destination_text({"latitude": 44.4268, "longitude": 26.1025}), "44.42680, 26.10250")
    with self.assertRaises(ValueError):
      nav.set_destination(params, 95, 26)
