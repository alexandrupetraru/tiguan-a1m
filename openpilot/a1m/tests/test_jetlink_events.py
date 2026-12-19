import unittest

from jetlink.openpilot.events import HANDBACK_S, OFFER_S, SWITCHING_S, SwapEvents
from openpilot.a1m.jetlink_events import JetlinkEvents, SWITCH_SERVICES
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import ET, Events, EventName


class _Tracker:
  def __init__(self):
    self.events = SwapEvents(DT_CTRL)
    self.state = "joining"

  @property
  def settling(self):
    return self.events.settling

  def update(self, fresh, big, in_control):
    return self.events.update(fresh, big, in_control, self.state)


class _Model:
  def __init__(self, big):
    self.big = big


class _SM:
  def __init__(self):
    self.services = ["modelV2", "carState", "deviceMotion", "pandaStates"]
    self.ok = dict.fromkeys(self.services, True)
    self.big = False
    self.seen = dict.fromkeys(self.services, True)

  @property
  def alive(self):
    return {"modelV2": self.ok["modelV2"]}

  @property
  def valid(self):
    return {"modelV2": self.ok["modelV2"]}

  def __getitem__(self, service):
    assert service == "modelV2"
    return _Model(self.big)

  def all_checks(self, services=None):
    return all(self.ok[s] for s in (services or self.services))


class TestJetlinkEvents(unittest.TestCase):
  def setUp(self):
    self.je = JetlinkEvents()
    self.je.swap = _Tracker()
    self.sm = _SM()

  def _tick(self, in_control, count=1):
    events = Events()
    for _ in range(count):
      events.clear()
      self.je.update(self.sm, in_control, events)
    return events

  def _drive_big(self):
    self.je.swap.state = "running"
    self.sm.big = True
    self._tick(False, int(SWITCHING_S / DT_CTRL) + 5)

  def test_offer_only_while_in_control(self):
    self.je.swap.state = "ready"
    events = self._tick(True)
    self.assertIn(EventName.bigModelAvailable, events.names)
    self.assertFalse(self.je.swap.settling)

    idle = JetlinkEvents()
    idle.swap = _Tracker()
    idle.swap.state = "ready"
    for _ in range(int(OFFER_S / DT_CTRL) + 5):
      events = Events()
      idle.update(self.sm, False, events)
      self.assertNotIn(EventName.bigModelAvailable, events.names)

  def test_swap_is_no_entry_then_chime(self):
    self.je.swap.state = "running"
    self.sm.big = True
    events = self._tick(False)
    self.assertIn(EventName.bigModelLoading, events.names)
    self.assertTrue(self.je.no_entry)
    self.assertTrue(events.contains(ET.NO_ENTRY))
    self.assertFalse(events.contains(ET.SOFT_DISABLE))
    self.assertFalse(events.contains(ET.IMMEDIATE_DISABLE))

    chimed = False
    for _ in range(int(SWITCHING_S / DT_CTRL) + 5):
      events = self._tick(False)
      chimed |= EventName.bigModelReady in events.names
    self.assertTrue(chimed)
    self.assertFalse(self.je.no_entry)

  def test_link_lost_is_warning_only(self):
    self._drive_big()
    self.sm.big = False
    events = self._tick(True)
    self.assertIn(EventName.bigModelLinkLost, events.names)
    self.assertTrue(self.je.link_lost)
    self.assertTrue(events.contains(ET.WARNING))
    self.assertFalse(events.contains(ET.SOFT_DISABLE))
    self.assertFalse(events.contains(ET.IMMEDIATE_DISABLE))
    self.assertFalse(events.contains(ET.NO_ENTRY))

    ticks = 1
    while self.je.link_lost and ticks < 2 * HANDBACK_S / DT_CTRL:
      self._tick(True)
      ticks += 1
    self.assertAlmostEqual(ticks * DT_CTRL, HANDBACK_S, delta=0.05)

  def test_settling_holds_only_switch_services(self):
    self._drive_big()
    self.sm.big = False
    self._tick(True)
    self.assertTrue(self.je.settling)
    self.sm.ok["modelV2"] = self.sm.ok["deviceMotion"] = False
    self.assertTrue(self.je.comm_ok(self.sm))
    self.sm.ok["carState"] = False
    self.assertFalse(self.je.comm_ok(self.sm))
    self.sm.ok["carState"] = True

    self.sm.ok["modelV2"] = True
    self._tick(True, int(SWITCHING_S / DT_CTRL) + 5)
    self.sm.ok["modelV2"] = False
    self.assertFalse(self.je.settling)
    self.assertFalse(self.je.comm_ok(self.sm))

  def test_switch_services_are_model_downstream_only(self):
    for service in ("carState", "carControl", "controlsState", "pandaStates", "carOutput",
                    "deviceState", "driverMonitoringState", "managerState", "radarState"):
      self.assertNotIn(service, SWITCH_SERVICES)

  def test_no_tracker_is_inert(self):
    je = JetlinkEvents()
    je.swap = None
    events = Events()
    je.update(self.sm, True, events)
    self.assertEqual(len(events), 0)
    self.assertFalse(je.settling)
    self.assertFalse(je.comm_ok(self.sm))


if __name__ == "__main__":
  unittest.main()
