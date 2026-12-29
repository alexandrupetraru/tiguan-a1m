import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car.volkswagen.values import NetworkLocation, VolkswagenFlags
from openpilot.a1m.radar_assist import evidenced, status
from openpilot.a1m.radar_assist.mode import KEY, Mode, read_mode, set_mode, should_run
from openpilot.a1m.radar_assist.status import MS, LeadStatus
from openpilot.cereal import messaging


def gateway(**kwargs):
  options = {"carFingerprint": "VOLKSWAGEN_TIGUAN_MK3", "flags": int(VolkswagenFlags.MQB_EVO_GEN2),
             "networkLocation": NetworkLocation.gateway, "openpilotLongitudinalControl": True, "passive": False, "dashcamOnly": False,
             "radarUnavailable": True}
  return SimpleNamespace(**(options | kwargs))


class Inputs(dict):
  def __init__(self):
    super().__init__((k, getattr(messaging.new_message(k), k)) for k in LeadStatus.SERVICES)
    self.valid = dict.fromkeys(self, True)
    self.alive = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, 0)
    self["carState"].canValid = True
    self["carState"].vEgo = 12.
    self["carControl"].enabled = self["carControl"].longActive = self["selfdriveState"].enabled = True
    self["modelV2"].velocity.x = [12.]
    self.lead, self.second = self["modelV2"].init("leadsV3", 2)
    self.lead.x, self.lead.y, self.lead.v = [31.52], [0.], [12.]


class TestLeadStatus(unittest.TestCase):
  def setUp(self):
    self.clock = self.enterContext(patch.object(status, "time"))
    self.socket = self.enterContext(patch.object(messaging, "sub_sock"))
    self.recv = self.enterContext(patch.object(messaging, "recv_one_or_none"))
    self.view, self.sm = LeadStatus(), Inputs()
    self.params, self.cp = {KEY: 2}, gateway()
    self.now = 10_000 * MS

  def tick(self, prob=0., second=0., dt=50, new_model=True, age=0, **overrides):
    self.now += dt * MS
    self.clock.monotonic_ns.return_value = self.now
    if new_model:
      self.sm.lead.prob, self.sm.second.prob = prob, second
      self.sm.logMonoTime = dict.fromkeys(self.sm, self.now)
    msg = messaging.new_message("customReserved0", valid=True, logMonoTime=self.now)
    ev = msg.customReserved0
    fields = {"schemaVersion": 1, "canValid": True, "fresh": True, "present": True, "trackId": 1,
              "trackAge": 2., "dRel": 30., "vRel": 0., "radarTimeNs": self.now - age * MS}
    for k, v in (fields | overrides).items():
      setattr(ev, k, v)
    self.recv.return_value = msg.as_reader()
    return self.view.visible(self.sm, self.cp, self.params, 1.)

  def prime(self):
    for _ in range(11):
      self.assertFalse(self.tick(.99))

  def show(self):
    self.prime()
    for _ in range(4):
      self.assertFalse(self.tick())
    self.assertTrue(self.tick())

  def test_settings_isolated_and_fail_closed(self):
    old = {"A1mRadarAssistMode": 2}
    self.assertEqual(read_mode({}), Mode.OFF)
    self.assertEqual(read_mode(old), Mode.OFF)
    for value in (None, b"bad", b"\xff", 4, -1, math.inf, 0, 1):
      self.params = old | {KEY: value}
      self.view = LeadStatus()
      self.assertFalse(self.tick())
      self.assertEqual(should_run(True, self.params, self.cp), value == 1)
    self.socket.assert_not_called()
    self.assertFalse(set_mode(old, -1))
    self.assertFalse(should_run(False, {KEY: 2}, self.cp))

  def test_other_vehicles_and_receive_only(self):
    for flags in ({"carFingerprint": "OTHER"}, {"flags": 0}, {"networkLocation": NetworkLocation.fwdCamera}, {"openpilotLongitudinalControl": False},
                  {"passive": True}, {"dashcamOnly": True}):
      self.cp, self.view = gateway(**flags), LeadStatus()
      self.assertFalse(should_run(True, self.params, self.cp))
      self.assertFalse(self.tick())
    self.socket.assert_not_called()

  def test_arming_debounce_expiry_and_recovery(self):
    self.show()
    self.socket.assert_called_once_with("customReserved0", conflate=True)
    self.assertTrue(self.tick(dt=10, new_model=False))
    self.assertFalse(self.tick(second=.55))
    self.assertFalse(self.tick(.99))
    self.assertFalse(any(self.tick() for _ in range(8)))
    self.show()
    for _ in range(35):
      self.assertTrue(self.tick())
    for _ in range(12):
      self.assertFalse(self.tick())
    self.show()
    self.assertFalse(self.tick(.99))

  def test_no_new_model_does_not_count_and_stale_display_clears(self):
    self.prime()
    self.assertFalse(self.tick())
    for _ in range(6):
      self.assertFalse(self.tick(new_model=False))
    self.show()
    self.assertFalse(self.tick(dt=151, new_model=False))
    self.assertFalse(any(self.tick() for _ in range(6)))

  def test_range_faults_cancel_immediately_even_between_model_frames(self):
    for change in ({"fresh": False}, {"present": False}, {"trackId": 2}, {"trackId": -1},
                   {"trackAge": .2}, {"trackAge": math.nan}, {"canValid": False}, {"schemaVersion": 2},
                   {"age": 151}, {"age": -1}, {"age": 10, "dRel": 30.1}, {"dRel": 32.}, {"vRel": math.inf}):
      with self.subTest(change=change):
        self.show()
        self.assertFalse(self.tick(dt=10, new_model=False, **change))
        self.assertFalse(any(self.tick() for _ in range(6)))

  def test_override_or_bad_session_clears(self):
    for service, name, value in (("carControl", "longActive", False), ("carControl", "enabled", False),
                                 ("selfdriveState", "enabled", False), ("carState", "standstill", True),
                                 ("carState", "gasPressed", True), ("carState", "brakePressed", True),
                                 ("carState", "accFaulted", True), ("carState", "stockAeb", True), ("carState", "stockFcw", True),
                                 ("carState", "canValid", False), ("carState", "vEgo", 3.99)):
      with self.subTest(field=name):
        self.show()
        setattr(self.sm[service], name, value)
        self.assertFalse(self.tick())
        self.sm = Inputs()
    self.show()
    self.assertFalse(self.view.visible(self.sm, self.cp, self.params, 2.))

  def test_no_camera_match_no_badge(self):
    for name, value in (("x", 41.), ("x", math.nan), ("y", 1.1), ("v", 8.)):
      with self.subTest(field=name):
        self.sm = Inputs()
        setattr(self.sm.lead, name, [value])
        self.prime()
        self.assertFalse(any(self.tick() for _ in range(12)))
    self.sm = Inputs()
    self.assertFalse(any(self.tick(.89) for _ in range(16)))
    self.assertFalse(any(self.tick() for _ in range(12)))

  def test_stock_leads_take_priority(self):
    for lead in (self.sm["radarState"].leadOne, self.sm["radarState"].leadTwo):
      self.prime()
      lead.present = True
      self.assertFalse(any(self.tick() for _ in range(7)))
      lead.present = False
      self.assertTrue(self.tick())
      self.assertFalse(self.tick(.98))

  def test_unhealthy_or_missing_services(self):
    for k in self.sm:
      self.show()
      self.sm.valid[k] = False
      self.assertFalse(self.tick())
      self.sm.valid[k] = True
      self.show()
      self.sm.alive[k] = False
      self.assertFalse(self.tick())
      self.sm.alive[k] = True
    self.show()
    self.recv.return_value = None
    self.clock.monotonic_ns.return_value = self.now + 151 * MS
    self.assertFalse(self.view.visible(self.sm, self.cp, self.params, 1.))

  def test_optional_reader_failure_isolated_until_next_session(self):
    self.socket.side_effect = RuntimeError("unavailable")
    with patch.object(status.cloudlog, "exception") as log:
      self.assertFalse(self.tick())
      self.assertFalse(self.tick())
      log.assert_called_once()
    self.socket.assert_called_once()
    self.recv.assert_not_called()


class TestEvidenceTiming(unittest.TestCase):
  def test_publish_on_new_measurement_and_heartbeat_without_control_outputs(self):
    # A range arriving just after the heartbeat must be visible immediately.
    clock = self.enterContext(patch.object(evidenced, "time"))
    self.enterContext(patch.object(evidenced, "config_realtime_process"))
    params = SimpleNamespace(get=lambda key, **kw: 2 if key == KEY else b"")
    self.enterContext(patch.object(evidenced, "Params", return_value=params))
    self.enterContext(patch.object(evidenced, "CanBus", return_value=SimpleNamespace(ext=2, pt=0)))
    self.enterContext(patch.object(evidenced, "CANParser"))
    parser = self.enterContext(patch.object(evidenced, "TiguanParser")).return_value
    self.enterContext(patch.object(evidenced, "can_capnp_to_list", return_value=[]))
    parser.update.return_value = {evidenced.ACC_LEAD_ADDR}
    parser.ts_nanos = {"ACC_19": {"Lead_Distance": 10_010 * MS}}
    parser.vl = {"ACC_19": {"Lead_Distance": 30.}, "ACC_18": {"ACC_Status_ACC": 0}}
    data = self.enterContext(patch.object(evidenced, "messaging"))
    data.log_from_bytes.return_value = gateway()
    data.new_message.side_effect = messaging.new_message
    data.SubMaster.return_value.__getitem__.return_value = SimpleNamespace(vEgo=12.)
    data.drain_sock_raw.side_effect = [[], [b"new"], [], []]
    clock.monotonic.side_effect = [10., 10.01, 10.01, 10.02, 10.12]
    rk = self.enterContext(patch.object(evidenced, "Ratekeeper")).return_value
    rk.keep_time.side_effect = [None, None, None, RuntimeError("end of replay")]
    with self.assertRaisesRegex(RuntimeError, "end of replay"):
      evidenced.main()
    data.PubMaster.assert_called_once_with(["customReserved0"])
    sent = data.PubMaster.return_value.send.call_args_list
    self.assertEqual([v.args[0] for v in sent], ["customReserved0"] * 3)
    self.assertEqual([v.args[1].customReserved0.radarTimeNs for v in sent], [0, 10_010 * MS, 10_010 * MS])
