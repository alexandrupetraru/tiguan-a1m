import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.volkswagen.tiguan_acc import TiguanParser
from opendbc.car.volkswagen.tiguan_radar import DBC_SCALE, RANGE_OFFSET, RANGE_SCALE
from opendbc.car.volkswagen.values import CAR, DBC
from openpilot.a1m.radar_assist import advisory
from openpilot.a1m.radar_assist.advisory import ApproachAlert, SS
from openpilot.a1m.radar_assist.approach import ApproachDetector, DURATION, MAX_AGE, MS, StoppedDetector
from openpilot.a1m.radar_assist.evidenced import approach_warning, warning
from openpilot.a1m.radar_assist.mode import KEY, Mode, read_mode, set_mode
from openpilot.a1m.radar_assist.tracking import EvidenceTracker
from openpilot.a1m.tests.test_lead_status import Inputs, gateway
from openpilot.cereal import messaging
from openpilot.selfdrive.controls.radard import SelectedState


class Approach:
  def __init__(self):
    self.ds = ApproachDetector()
    self.tracker = EvidenceTracker()
    self.sm = Inputs()
    self.cs = self.sm["carState"]
    self.cc = self.sm["carControl"]
    self.md = self.sm["modelV2"]
    self.cs.vEgo = 18.
    self.cs.cruiseState.available = self.cs.cruiseState.enabled = True
    self.cs.gearShifter = "eco"
    self.cc.actuators.accel = -.15
    self.md.velocity.x = [18.]
    self.lead = self.sm.lead
    self.lead.v = [14.]
    self.lead.prob = .8
    self.range = 90.5
    self.speed = 16.
    self.blind = StoppedDetector()
    self.t = 10_000 * MS
    for _ in range(5):
      self.t += 60 * MS
      self.tracker.update(self.t * 1e-9, 0., self.cs.vEgo)

  @property
  def raw(self):
    return (self.range + RANGE_OFFSET) / RANGE_SCALE * DBC_SCALE

  def sample(self, dt=60, drop=.96, exposure=50, x_ratio=1.2):
    self.t += dt * MS
    self.range -= drop
    self.sm.logMonoTime = dict.fromkeys(self.sm, self.t)
    self.md.timestampEof = self.t - exposure * MS
    self.md.frameId += 1
    self.lead.x = [self.range * x_ratio + 1.52]
    return self.tracker.update(self.t * 1e-9, self.raw, self.cs.vEgo)

  def tick(self, request=-1.75, age=0, **kwargs):
    ev = self.sample(**kwargs)
    return self.ds.update(self.t, self.sm, ev, self.raw, self.t - age * MS, request)


class TestApproach(unittest.TestCase):
  def test_confident_but_optimistic_camera_and_stepped_vw_range(self):
    a = Approach()
    # Quantized VW distance can hold several reports between changes.
    results = [a.tick(drop=2.21 if i % 2 else 0.) for i in range(15)]
    self.assertFalse(any(results[:9]))
    self.assertTrue(all(results[9:]))
    self.assertEqual(len(set(results[9:])), 1)
    self.assertAlmostEqual(a.tracker.evidence.v_rel, -18., delta=2.)
    self.assertEqual(a.tick(x_ratio=1.51), results[-1])  # small range jitter after onset
    self.assertEqual(a.tick(x_ratio=1.75), 0)

  def test_one_prompt_then_rearm_after_clear(self):
    a = Approach()
    first = [a.tick() for _ in range(68)]
    onset = first[9]
    self.assertTrue(onset)
    self.assertEqual(set(first), {0, onset})
    self.assertEqual(first.count(onset), DURATION // (60 * MS))
    for _ in range(60):
      self.assertEqual(a.tick(request=0., drop=0.), 0)
    a.range = 87.5
    self.assertTrue(any(a.tick() for _ in range(16)))

  def test_distinct_frames_required(self):
    a = Approach()
    for _ in range(9):
      self.assertFalse(a.tick())
    self.assertFalse(a.tick(exposure=110))  # same camera exposure
    self.assertTrue(a.tick())
    self.assertFalse(a.tick(dt=0))
    self.assertFalse(any(a.tick() for _ in range(6)))
    for args in ({"age": 60}, {"age": -1}, {"dt": 110}, {"exposure": 151}, {"exposure": -1}):
      with self.subTest(args=args):
        a = Approach()
        self.assertTrue(any(a.tick() for _ in range(12)))
        self.assertFalse(a.tick(**args))

  def test_incomplete_or_disagreeing_measurements_do_not_accumulate(self):
    for args in ({"drop": 0.}, {"drop": .3}, {"drop": 1.8}, {"drop": -1.}, {"x_ratio": .5}, {"x_ratio": 1.51},
                 {"request": -.95}, {"request": 3.01}, {"request": -7.22}, {"request": math.nan}):
      with self.subTest(args=args):
        a = Approach()
        self.assertFalse(any(a.tick(**args) for _ in range(18)))
    a = Approach()
    self.assertFalse(any(a.tick(request=-2. if i % 2 else 0.) for i in range(30)))
    self.assertFalse(any(a.tick(drop=6. if i % 4 == 0 else 0.) for i in range(20)))

  def test_a_slower_camera_target_cannot_confirm_fast_vw_motion(self):
    a = Approach()
    # The current visual position stays inside the broad match band. Its
    # history is inconsistent with VW's 16 m/s closing speed.
    for i in range(26):
      ev = a.sample()
      a.lead.x = [91. - i * .24]
      self.assertEqual(a.ds.update(a.t, a.sm, ev, a.raw, a.t, -2.), 0)
    self.assertFalse(a.ds._camera_closing(16.))

  def test_a_new_target_needs_its_own_history(self):
    a = Approach()
    for _ in range(9):
      self.assertFalse(a.tick())
    a.range -= 25.
    self.assertFalse(any(a.tick() for _ in range(9)))
    self.assertTrue(a.tick())
    a.lead.prob = .1
    self.assertFalse(a.tick())
    a.lead.prob = .9
    self.assertFalse(any(a.tick() for _ in range(15)))

  def test_invalid_inputs_and_intervention_clear_immediately(self):
    for target, name, value in (
      ("cs", "gasPressed", True), ("cs", "brakePressed", True), ("cs", "stockFcw", True), ("cs", "stockAeb", True),
      ("cs", "accFaulted", True), ("cs", "carNotReady", True), ("cs", "canValid", False), ("cs", "standstill", True),
      ("cs", "leftBlinker", True), ("cs", "rightBlinker", True), ("cs", "steeringPressed", True), ("cs", "gearShifter", "reverse"),
      ("cs", "yawRate", .08), ("cs", "steeringAngleDeg", 15.), ("cs", "aEgo", -1.7), ("cs", "vEgo", math.nan), ("cs", "vEgo", 6.),
      ("cc", "enabled", False), ("cc", "longActive", False), ("cc.actuators", "accel", -1.6), ("cc.actuators", "accel", math.nan),
      ("md.meta", "hardBrakePredicted", True), ("md.meta", "laneChangeState", "laneChangeStarting"),
      ("lead", "prob", .4), ("lead", "probTime", 2.), ("lead", "y", [1.5]), ("lead", "v", [2.]), ("lead", "v", [20.]),
      ("lead", "y", [math.nan]), ("lead", "v", []), ("md.velocity", "x", []), ("cs.cruiseState", "enabled", False),
    ):
      with self.subTest(target=target, name=name, value=value):
        a = Approach()
        self.assertTrue(any(a.tick() for _ in range(12)))
        obj = a
        for field in target.split("."):
          obj = getattr(obj, field)
        setattr(obj, name, value)
        self.assertEqual(a.tick(), 0)

  def test_stale_dropped_or_future_input(self):
    for key in ("carControl", "modelV2", "carState"):
      for kind in ("missing", "invalid", "stale", "future"):
        with self.subTest(key=key, kind=kind):
          a = Approach()
          self.assertTrue(any(a.tick() for _ in range(12)))
          ev = a.sample()
          if kind == "invalid":
            a.sm.valid[key] = False
          elif kind == "missing":
            a.sm.alive[key] = False
          else:
            a.sm.logMonoTime[key] = a.t - 200 * MS if kind == "stale" else a.t + MS
          self.assertFalse(a.ds.update(a.t, a.sm, ev, a.raw, a.t, -2.))

  def test_parser_rejects_bad_batches_and_non_regulating_requests(self):
    dbc = DBC[CAR.VOLKSWAGEN_TIGUAN_MK3][Bus.pt]
    for failure in ("none", "wrong bus", "inactive", "launch", "limiter", "stale", "mixed", "counter", "checksum"):
      with self.subTest(failure=failure):
        a = Approach()
        packer = CANPacker(dbc)
        parser = TiguanParser(dbc, [("ACC_18", math.nan), ("ACC_19", math.nan)], 2)
        onsets = []
        for i in range(20):
          ev = a.sample()
          acc = packer.make_can_msg("ACC_18", 0 if failure == "wrong bus" else 2, {
            "ACC_Status_ACC": 5 if failure == "inactive" else 3, "ACC_Anfahren": int(failure == "launch"),
            "ACC_Sollbeschleunigung_02": -2., "COUNTER": 1 if failure == "counter" else i % 16})
          display = packer.make_can_msg("ACC_19", 2, {"Lead_Distance": a.raw, "ACC_Limiter_Mode": int(failure == "limiter")})
          bad = (acc[0], bytes([acc[1][0] ^ 1]) + acc[1][1:], acc[2])
          req = {"mixed": [bad, acc], "checksum": [bad], "stale": []}.get(failure, [acc])
          parser.update([(a.t, [*req, display])])
          ev.can_valid = parser.can_valid
          onsets.append(approach_warning(a.ds, parser, a.sm, ev, a.t))
        self.assertEqual(any(onsets), failure == "none")


class TestWithFusion(unittest.TestCase):
  """The radar fusion acts on most targets. Only what it leaves to the driver may prompt."""

  def stopped(self, distance=45., speed=14.):
    a = Approach()
    a.cs.vEgo, a.range, a.lead.prob, a.speed = speed, distance, .02, speed
    a.cc.actuators.accel = 0.
    return a

  def tick(self, a, state=SelectedState.REJECTED, applied=False, age=0, fusion=True):
    ev = a.sample(drop=a.speed * .06)
    msg = messaging.new_message("customReserved1").customReserved1
    msg.state, msg.applied = state, applied
    a.sm["customReserved1"] = msg
    a.sm.valid["customReserved1"] = a.sm.alive["customReserved1"] = True
    a.sm.logMonoTime["customReserved1"] = a.t - age * MS
    with patch("openpilot.a1m.radar_assist.evidenced.approach_warning", return_value=getattr(a, "approach", 0)):
      return warning(a.ds, a.blind, fusion, None, a.sm, ev, a.t)

  def test_one_prompt_for_a_stopped_object_the_camera_misses(self):
    a = self.stopped()
    onsets = [self.tick(a) for _ in range(40)]
    onset = max(onsets)
    self.assertTrue(onset)
    self.assertEqual(set(onsets), {0, onset})
    self.assertAlmostEqual(onsets.count(onset) * 60 * MS, DURATION, delta=61 * MS)
    # Firm braking is needed, but there is still room for it
    seen = 45. - 14. * .06 * (onsets.index(onset) + 1)
    self.assertGreater(14. ** 2 / 2. / (seen - 3.), 2.)
    self.assertLess(14. ** 2 / 2. / (seen - 3.), 5.)

  def test_silent_when_handled_far_moving_or_driver_acts(self):
    for name, change in (
      ("applied", {"applied": True, "state": SelectedState.MATCHED}), ("no target", {"state": SelectedState.NONE}),
      ("matched but not applied", {"state": SelectedState.MATCHED}), ("stale", {"age": 151}), ("off", {"fusion": False}),
    ):
      with self.subTest(name):
        a = self.stopped()
        self.assertFalse(any(self.tick(a, **change) for _ in range(25)))
    for name, target, field, value in (
      ("brake", "cs", "brakePressed", True), ("gas", "cs", "gasPressed", True), ("blinker", "cs", "leftBlinker", True),
      ("bend", "cs", "yawRate", .08), ("disengaged", "cc", "longActive", False), ("lane change", "md.meta", "laneChangeState", "preLaneChange"),
      ("already braking", "cc.actuators", "accel", -1.5),
    ):
      with self.subTest(name):
        a = self.stopped()
        obj = a
        for part in target.split("."):
          obj = getattr(obj, part)
        setattr(obj, field, value)
        self.assertFalse(any(self.tick(a) for _ in range(25)))
    a = self.stopped(distance=120.)
    self.assertFalse(any(self.tick(a) for _ in range(25)))
    for closing in (8., 24.):  # a slower vehicle, an oncoming one
      a = self.stopped(distance=45.)
      a.speed = closing
      self.assertFalse(any(self.tick(a) for _ in range(20)))

  def test_approach_prompt_is_silent_while_the_fusion_brakes(self):
    a = self.stopped(distance=120.)
    a.approach = 5
    self.assertEqual(self.tick(a, state=SelectedState.MATCHED), 5)
    self.assertEqual(self.tick(a, state=SelectedState.MATCHED, applied=True), 0)
    self.assertEqual(self.tick(a, state=SelectedState.MATCHED, applied=True, age=200), 5)


class TestApproachAlert(unittest.TestCase):
  def setUp(self):
    self.clock = self.enterContext(patch.object(advisory, "time"))
    self.socket = self.enterContext(patch.object(messaging, "sub_sock"))
    self.recv = self.enterContext(patch.object(messaging, "recv_one_or_none"))
    self.cs = Approach().cs
    self.now = self.onset = 20_000 * MS
    self.display = ApproachAlert(gateway(), {KEY: Mode.DISPLAY})

  def render(self, dt=0, vacancy=False, valid=True, current=None, **extra):
    self.now += dt * MS
    self.clock.monotonic_ns.return_value = self.now
    msg = messaging.new_message("customReserved0", valid=valid, logMonoTime=self.now)
    m = msg.customReserved0
    info = {"trackId": 2, "trackAge": .8, "canValid": True, "fresh": True, "present": True, "dRel": 70., "vRel": -15.,
            "radarTimeNs": self.now, "approachWarningNs": self.onset}
    for k, v in (info | extra).items():
      setattr(m, k, v)
    self.recv.return_value = None if vacancy else msg.as_reader()
    ss = messaging.new_message("selfdriveState").selfdriveState
    ss.enabled = ss.active = True
    for k, v in (current or {}).items():
      setattr(ss, k, v)
    self.display.apply(ss, self.cs)
    return ss

  def test_off_log_other_cars_and_passive_have_no_reader(self):
    self.socket.reset_mock()
    for cp, mode in ((gateway(), 0), (gateway(), 1), (gateway(), 4), (gateway(passive=True), 3),
                     (gateway(carFingerprint="OTHER"), 3), (gateway(openpilotLongitudinalControl=False), 3)):
      self.display = ApproachAlert(cp, {KEY: mode})
      self.assertEqual(self.render().alertSize, SS.AlertSize.none)
    self.socket.assert_not_called()
    self.recv.assert_not_called()

  def test_dashboard_opt_in_and_localization(self):
    values = {KEY: 2, "LanguageSetting": "main_ro"}
    p = SimpleNamespace(get=values.get, get_bool=lambda _: False, put=lambda k, v, block: values.update({k: v}))
    self.assertFalse(set_mode(p, 3))
    self.assertEqual(read_mode(p), Mode.DISPLAY)
    p.get_bool = lambda _: True
    self.assertTrue(set_mode(p, 3))
    self.assertEqual(read_mode(p), Mode.DISPLAY_VW)
    self.display = ApproachAlert(gateway(), p)
    ss = self.render()
    self.assertEqual(ss.alertType, "a1mApproachVw/warning")
    self.assertEqual(ss.alertText1, "Pregătește-te să frânezi")
    self.assertEqual(ss.alertHudVisual.raw, 0)
    self.assertEqual(ss.alertSound, SS.AudibleAlert.prompt)

  def test_short_tone_while_text_stays_visible(self):
    ss = self.render()
    self.assertEqual(ss.alertText1, "Prepare to brake")
    self.assertEqual(ss.alertType, "a1mApproach/warning")
    self.assertEqual(ss.alertSize, SS.AlertSize.small)
    self.assertEqual(ss.alertStatus, SS.AlertStatus.userPrompt)
    self.assertTrue(ss.active and ss.enabled)
    self.assertFalse(ss.alertHudVisual.raw)
    for i in range(1, 25):
      ss = self.render(dt=60)
      self.assertEqual(ss.alertText1, "Prepare to brake")
      self.assertEqual(ss.alertSound, SS.AudibleAlert.prompt if i <= 4 else SS.AudibleAlert.none)
    self.assertFalse(self.render(dt=60).alertType)

  def test_hud_routing_is_specific_to_the_vw_option(self):
    from opendbc.car.structs import CarParams
    from openpilot.cereal import log
    from openpilot.selfdrive.controls.controlsd import Controls

    sm = Inputs()
    sm["carState"] = self.cs
    for k in ("driverAssistance", "driverMonitoringState", "carOutput", "longitudinalPlan"):
      sm[k] = getattr(messaging.new_message(k), k)
      sm.valid[k] = True
      sm.logMonoTime[k] = self.now
    cm = Controls.__new__(Controls)
    cm.CP = CarParams(steerControlType="curvature", openpilotLongitudinalControl=True, pcmCruise=False)
    cm.sm = sm
    cm.curvature = cm.desired_curvature = 0.
    cm.calibrated_pose = None
    cm.LoC = SimpleNamespace(long_control_state="pid", pid=SimpleNamespace(p=0., i=0., f=0.))
    out = {}
    cm.pm = SimpleNamespace(send=lambda k, m: out.update({k: getattr(m.as_reader(), k)}))
    baseline = None
    for mode, valid, alive, stock in ((2, True, True, False), (3, True, True, False), (3, False, True, False),
                                      (3, True, False, False), (3, True, True, True)):
      with self.subTest(mode=mode, valid=valid, alive=alive, stock=stock):
        self.display = ApproachAlert(gateway(), {KEY: mode})
        sm["selfdriveState"] = self.render(current={"alertType": "stock/warning", "alertSound": "prompt"} if stock else {})
        sm.valid["selfdriveState"], sm.alive["selfdriveState"] = valid, alive
        cc = messaging.new_message("carControl").carControl
        cc.enabled = cc.longActive = True
        cc.actuators.accel = -.25
        cm.publish(cc, log.ControlsState.LateralCurvatureState.new_message())
        actual = out["carControl"].to_dict()
        chime = actual["hudControl"].pop("audibleAlert")
        self.assertEqual(chime, "prompt" if mode == 3 and valid and alive and not stock else "none")
        self.assertEqual(actual["hudControl"]["visualAlert"], "none")
        self.assertTrue(actual["cruiseControl"]["cancel"])
        baseline = baseline or actual
        self.assertEqual(actual, baseline)

  def test_stock_alerts_preempt_and_never_queue(self):
    for field in ({"alertType": "stock/warning"}, {"alertStatus": "critical"}, {"alertSize": "mid"}, {"alertText2": "Stock"},
                  {"alertText1": "BRAKE!"}, {"alertHudVisual": "fcw"}, {"alertSound": "warningImmediateSystem"},
                  {"active": False}, {"enabled": False}):
      with self.subTest(field=field):
        self.onset = self.now
        self.display = ApproachAlert(gateway(), {KEY: 3})
        ss = self.render(current=field)
        k, v = next(iter(field.items()))
        self.assertEqual(str(getattr(ss, k)), str(v))
        self.assertFalse(self.render(dt=60).alertType)
    self.onset = self.now + 60 * MS
    self.assertTrue(self.render(dt=60).alertType)
    ss = self.render(dt=10, vacancy=True, current={"alertText1": "BRAKE!", "alertSound": "warningImmediateSystem"})
    self.assertEqual(ss.alertText1, "BRAKE!")
    self.assertEqual(ss.alertSound, SS.AudibleAlert.warningImmediateSystem)
    self.assertFalse(self.render(dt=50).alertType)

  def test_silence_on_intervention_stale_duplicate_or_late_data(self):
    for kw in ({"valid": False}, {"trackId": 3}, {"trackAge": math.nan}, {"dRel": math.nan}, {"vRel": 2.}, {"schemaVersion": 9},
               {"fresh": False}, {"canValid": False}, {"present": False}, {"approachWarningNs": 0}):
      with self.subTest(kw=kw):
        self.display = ApproachAlert(gateway(), {KEY: 2})
        self.onset = self.now
        self.assertTrue(self.render().alertType)
        self.assertFalse(self.render(dt=60, **kw).alertType)
        self.assertFalse(self.render(dt=60).alertType)
    self.onset = self.now + MS
    self.assertTrue(self.render(dt=1).alertType)
    self.assertFalse(self.render(dt=20, radarTimeNs=self.onset).alertType)
    self.onset = self.now + 10 * MS
    self.assertTrue(self.render(dt=10).alertType)
    self.assertFalse(self.render(dt=MAX_AGE // MS, vacancy=True).alertType)
    self.onset = self.now + MS
    self.assertFalse(self.render(dt=200).alertType)
    self.onset = self.now + MS
    self.assertTrue(self.render(dt=1).alertType)
    self.cs.brakePressed = True
    self.assertFalse(self.render(dt=10, vacancy=True).alertType)
    self.cs.brakePressed = False
    self.assertFalse(self.render(dt=50).alertType)

  def test_optional_reader_fault_is_local(self):
    self.recv.side_effect = ValueError("unreadable message")
    with patch.object(advisory.cloudlog, "exception") as report:
      ss = self.render()
      self.assertTrue(ss.enabled and ss.active)
      self.assertFalse(ss.alertType)
      self.assertIsNone(self.display.sock)
      self.assertFalse(self.render().alertType)
      report.assert_called_once()
