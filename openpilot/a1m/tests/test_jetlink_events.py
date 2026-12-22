import unittest
from unittest.mock import MagicMock, Mock, patch

from jetlink.openpilot.events import HANDBACK_S, OFFER_S, SWITCHING_S, SwapEvents
from openpilot.a1m.jetlink_events import JetlinkEvents
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, EVENT_NAME, Events, EventName


class _Tracker:
  def __init__(self):
    self.events = SwapEvents(DT_CTRL)
    self.state = "joining"

  def update(self, fresh, big, in_control):
    return self.events.update(fresh, big, in_control, self.state)


class _Model:
  def __init__(self, big):
    self.big = big


class _SM:
  def __init__(self):
    self.big = False
    self.seen = {"modelV2": True}
    self.alive = {"modelV2": True}
    self.valid = {"modelV2": True}

  def __getitem__(self, service):
    assert service == "modelV2"
    return _Model(self.big)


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

  def test_missing_model_never_claims_a_handback_or_rejoin(self):
    self._drive_big()
    for flag in (self.sm.seen, self.sm.alive, self.sm.valid):
      flag["modelV2"] = False
      self.sm.big = False
      for _ in range(3):
        self.assertEqual(len(self._tick(True)), 0)
        self.assertFalse(self.je.link_lost)
      flag["modelV2"] = True
      self.sm.big = True
      self.assertEqual(len(self._tick(True)), 0)
      self.assertFalse(self.je.no_entry)

  def test_handback_waits_for_valid_small_model(self):
    self._drive_big()
    self.sm.big = False
    self.sm.valid["modelV2"] = False
    self.assertEqual(len(self._tick(True)), 0)
    self.sm.valid["modelV2"] = True
    events = self._tick(True)
    self.assertIn(EventName.bigModelLinkLost, events.names)
    self.assertTrue(self.je.link_lost)

  def test_stale_model_cannot_offer_or_chime(self):
    self.je.swap.state = "ready"
    self.sm.alive["modelV2"] = False
    self.assertEqual(len(self._tick(True)), 0)
    self.sm.alive["modelV2"] = self.sm.big = True
    self.je.swap.state = "running"
    self._tick(False, int(SWITCHING_S / DT_CTRL))
    self.sm.alive["modelV2"] = False
    self.assertEqual(len(self._tick(False)), 0)
    self.sm.alive["modelV2"] = True
    self.assertIn(EventName.bigModelReady, self._tick(False).names)

  def test_stock_takeover_and_driver_alerts_win_in_either_order(self):
    stock = (EventName.commIssue, EventName.steerSaturated, EventName.driverDistracted1, EventName.driverDistracted2,
             EventName.laneChangeBlocked, EventName.resumeRequired, EventName.fcw, EventName.stockAeb)
    for status in (EventName.bigModelAvailable, EventName.bigModelReady, EventName.bigModelLinkLost):
      for prompt in stock:
        # A newer alert wins priority ties. Exercise both orders and the same tick.
        for first in (prompt, status, None):
          with self.subTest(status=EVENT_NAME[status], prompt=EVENT_NAME[prompt], first=first):
            manager = AlertManager()
            events = Events()
            for frame, names in enumerate(((first,) if first is not None else (), (status, prompt))):
              events.clear()
              for name in names:
                events.add(name)
              alerts = events.create_alerts([ET.PERMANENT, ET.WARNING, ET.SOFT_DISABLE], [None, None, None, True, 300, None])
              manager.add_many(frame, alerts)
              manager.process_alerts(frame, set())
            self.assertEqual(manager.current_alert.alert_type.split("/")[0], EVENT_NAME[prompt])

  def test_no_tracker_is_inert(self):
    je = JetlinkEvents()
    je.swap = None
    events = Events()
    je.update(self.sm, True, events)
    self.assertEqual(len(events), 0)


class TestModeldHandover(unittest.TestCase):
  def test_switch_and_exception_preserve_camera_drop_history(self):
    from jetlink.openpilot.joining import DROP_LIMIT
    from openpilot.a1m import jetlink_adapter as link
    from openpilot.selfdrive.modeld import modeld

    # Drop frames just before promotion, immediately after it and after an escaped link error.
    frames = iter([*range(1, 14), 17, 20, 21, 22, 23, 27])
    camera = Mock()
    camera.available_streams.return_value = {modeld.VisionStreamType.VISION_STREAM_NARROW_ROAD}
    feed = camera.return_value
    small = Mock(chestnut=False, vision_input_names=())
    joined = Mock(chestnut=False, vision_input_names=(), handovers=0)
    ratios = {}
    link_ratios = {}

    def recv():
      feed.frame_id = next(frames)
      feed.timestamp_sof = feed.timestamp_eof = feed.frame_id * 50_000_000
      return feed.frame_id

    def run(*args):
      link_ratios[feed.frame_id] = joined.frame_drop_ratio
      if feed.frame_id in (17, 20, 21):
        joined.handovers += 1
        joined.chestnut = not joined.chestnut
      if feed.frame_id == 23:
        raise RuntimeError("joined model failed")
      return {}

    def record(msg, output, action, state, frame, extra, camera_frame, ratio, *args):
      msg.modelV2.meta.desireState = [0.] * 8
      ratios[frame] = ratio

    sm = MagicMock(updated={"extrinsicsCalibration": False})
    sm.__getitem__.side_effect = lambda name: getattr(modeld.messaging.new_message(name), name)
    feed.recv.side_effect = recv
    joined.run.side_effect = run
    with patch.multiple(modeld, chestnut_compiled=lambda: False, Params=Mock(), gc=Mock(), cloudlog=Mock(), config_realtime_process=Mock(),
                        VisionIpcClient=camera, ModelState=Mock(return_value=small), PubMaster=Mock(), SubMaster=Mock(return_value=sm),
                        get_demo_car_params=lambda: Mock(brand="vw", longitudinalActuatorDelay=0.2), get_action_from_model=Mock(),
                        fill_model_msg=record, fill_driving_model_data=Mock(), fill_pose_msg=Mock()), \
         patch.multiple(link, _hooks=link._guard(), prepare=Mock(), attach=Mock(return_value=joined), _cloudlog=Mock()), \
         self.assertRaises(StopIteration):
      modeld.main(demo=True)

    small.a1m_reset.assert_called_once_with()
    self.assertEqual(small.run.call_count, 2)
    self.assertEqual(ratios[13], 0.)
    self.assertGreater(ratios[17], .01)
    self.assertGreater(ratios[20], ratios[17])
    self.assertGreater(ratios[23], ratios[17])
    self.assertGreater(ratios[27], ratios[20])
    self.assertEqual(link_ratios[17], 0.)
    self.assertGreater(link_ratios[20], DROP_LIMIT)
    self.assertEqual(link_ratios[22], 0.)


if __name__ == "__main__":
  unittest.main()
