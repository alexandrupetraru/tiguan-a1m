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
    p.get_bool.return_value = True
    self.assertFalse(set_link(p, 3))
    p.put.assert_not_called()
    self.assertTrue(set_link(p, 2))
    p.put_bool.assert_called_once_with("AdbEnabled", False, block=True)
    p.put.assert_called_once_with("JetlinkLink", 2, block=True)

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

  def test_fallback(self):
    small, joined = Mock(), Mock()
    with patch.object(link, "_cloudlog"):
      result = link.small_takes_over(joined, small, {}, {}, {})
    small.a1m_reset.assert_called_once()
    self.assertIs(result, small.run.return_value)

  def test_nav_gate(self):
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
