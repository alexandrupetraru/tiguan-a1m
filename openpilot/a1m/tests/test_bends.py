"""Slowing down for bends, the warning when that is not enough, and its way to the instrument cluster."""
import unittest
from collections import defaultdict
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from opendbc.car import structs
from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.volkswagen.values import CAR
from openpilot.a1m import bend_alert
from openpilot.a1m.bend_alert import ALERT_TYPE, SHOW, SOUND, BendAlert, BendWarning, needed_lateral_accel
from openpilot.a1m.tests.test_radar_fusion import SM
from openpilot.cereal import log, messaging
from openpilot.common.params import ParamKeyType, Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.bend_speed import (
  APPLY_JERK, LATERAL_ACCEL, LATERAL_ACCEL_WARNING, MAX_BRAKE, PARAM, RELEASE_JERK, ROAD, SETTLE, SETTLE_UP, SPEED_UP_JERK, BendSpeed, bend_mode,
  needed_accel, path_curvature,
)
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.selfdrived.events import ET, Alert, Events, Priority

EventName = log.OnroadEvent.EventName
TIGUAN = structs.CarParams(carFingerprint=CAR.VOLKSWAGEN_TIGUAN_MK3, openpilotLongitudinalControl=True)
TIMES = np.array(ModelConstants.T_IDXS)
SEEN = np.interp(TIMES, [1., 1.4, 2.8, 4.2, 10.], [1., .97, .87, .65, .4])  # share of the curvature that the model sees in a long bend


def model(v_ego, bend_at=None, radius=100., length=80., left=True):
  """A straight road with one bend, seen from here at a constant speed."""
  x = v_ego * TIMES
  curvature = np.zeros(len(x)) if bend_at is None else np.where((x >= bend_at) & (x <= bend_at + length), 1. / radius, 0.)
  return SimpleNamespace(position=SimpleNamespace(t=TIMES.tolist()), velocity=SimpleNamespace(x=[float(v_ego)] * len(x)),
                         orientationRate=SimpleNamespace(z=(curvature * v_ego * (1. if left else -1.)).tolist()))


class FakeParams(dict):
  def get(self, key, *args, **kwargs):
    return super().get(key)


class TestMode(unittest.TestCase):
  def test_only_the_tiguan_and_known_modes(self):
    self.assertEqual([bend_mode(TIGUAN, FakeParams({PARAM: m})) for m in (0, 1, 2, 3, -1, None)], [0, 1, 2, 0, 0, 0])
    self.assertEqual(bend_mode(structs.CarParams(carFingerprint=CAR.VOLKSWAGEN_ID4_MK1), FakeParams({PARAM: 1})), 0)

  def test_normal_is_the_default_and_the_more_careful_one(self):
    self.assertEqual(Params().get_default_value(PARAM), 1)
    self.assertEqual(Params().get_type(PARAM), ParamKeyType.INT)
    self.assertLess(LATERAL_ACCEL[1], LATERAL_ACCEL[2])
    self.assertLess(LATERAL_ACCEL[2], LATERAL_ACCEL_WARNING)


class TestBendSpeed(unittest.TestCase):
  def drive(self, v_ego, radius, lateral_accel=1.9, bend_at=150., seconds=20., left=True, start_accel=0.):
    """The car follows the request 0.3 s late. Returns time, position, speed and request."""
    bend, x, v, a, queue, out = BendSpeed(lateral_accel), 0., v_ego, start_accel, [0.] * 6, []
    for i in range(round(seconds / DT_MDL)):
      path = path_curvature(model(max(v, 1.), bend_at - x, radius, left=left))
      request = bend.update(*path, v, False, a)
      out.append((i * DT_MDL, x, v, min(request, 0.)))
      queue.append(min(request, 0.))
      a += (queue.pop(0) - a) * DT_MDL / .2
      v = max(v + a * DT_MDL, 0.)
      x += v * DT_MDL
    return np.array(out).T

  def test_reaches_the_speed_before_the_bend(self):
    for v_ego, radius in ((18., 90.), (18., 120.), (25., 200.), (33., 350.), (12., 40.)):
      for left in (True, False):
        for lateral_accel in LATERAL_ACCEL.values():
          with self.subTest(v_ego=v_ego, radius=radius, left=left, lateral_accel=lateral_accel):
            _, x, v, request = self.drive(v_ego, radius, lateral_accel, left=left)
            self.assertGreater(v_ego ** 2 / radius, 2.5)  # too fast without it
            inside = (x >= 150.) & (x <= 230.)
            self.assertLess((v[inside] ** 2 / radius).max(), lateral_accel + .2)
            self.assertGreater((v[inside] ** 2 / radius).min(), lateral_accel * .8)  # and no crawling
            self.assertGreaterEqual(request.min(), -MAX_BRAKE)

  def test_nothing_on_a_straight_or_in_an_easy_bend(self):
    for m in (model(30.), model(30., 60., radius=640.), model(14., 20., radius=140.)):
      bend = BendSpeed(1.9)
      for _ in range(40):
        accel = bend.update(*path_curvature(m), m.velocity.x[0], False, 0.)
      self.assertGreater(accel, 0.)
    self.assertEqual(BendSpeed(1.9).update(*path_curvature(model(30.)), 30., False, 0.), ACCEL_MAX)

  def test_limited_jerk(self):
    bend, out = BendSpeed(1.9), [0.]
    for bend_at in [30.] * 60 + [None] * 100:
      out.append(bend.update(*path_curvature(model(20., bend_at, 60.)), 20., False, out[-1]))
    out, change = np.array(out), np.diff(out)
    self.assertAlmostEqual(change[0], -APPLY_JERK * DT_MDL)
    self.assertAlmostEqual(change.min(), -APPLY_JERK * DT_MDL)
    self.assertAlmostEqual(min(out), -MAX_BRAKE, places=2)
    self.assertAlmostEqual(change[out[:-1] < 0.].max(), RELEASE_JERK * DT_MDL)
    self.assertAlmostEqual(change[out[:-1] >= 0.].max(), SPEED_UP_JERK * DT_MDL)
    self.assertGreater(out[60 + round((MAX_BRAKE / RELEASE_JERK + .2) / DT_MDL)], 0.)  # off the brakes soon after the bend is gone
    self.assertGreater(out[-1], ACCEL_MAX - .1)  # nothing left of the bend

  def test_long_bend_is_driven_at_a_steady_speed(self):
    # The model's curvature flickers from frame to frame, as in the loops of drive 133, where the car braked 11 times in 46 s
    for seed in range(5):
      for flicker in (.05, .1):
        with self.subTest(seed=seed, flicker=flicker):
          rng, bend, v, a, plan, queue, out = np.random.default_rng(seed), BendSpeed(1.9), 7.5, 0., 0., [0.] * 4, []
          for _ in range(400):
            distance, curvature = path_curvature(model(v, 0., 27., length=500.))
            curvature = curvature * SEEN * (1. + flicker * (rng.normal() + rng.normal(size=len(curvature))) / np.sqrt(2.))
            plan = min(bend.update(distance, curvature, v, False, plan), .25)  # the model alone would speed up
            queue.append(plan)
            a += (queue.pop(0) - a) * DT_MDL / .15
            v += a * DT_MDL
            out.append((plan, v))
          plan, v = np.array(out[100:]).T
          self.assertLess(np.abs(plan).max(), .2)
          self.assertLess(np.abs(np.diff(plan)).max(), .1)
          self.assertLess(((plan[1:] < -.1) & (plan[:-1] >= -.1)).sum(), 5)  # brake touches in 15 s
          self.assertLess(np.ptp(v) * 3.6, 1.)
          self.assertAlmostEqual((v ** 2 / 27.).mean(), 1.9, delta=.2)

  def test_every_place_of_the_road_is_remembered(self):
    bend = BendSpeed(1.9)
    for i in range(20):  # a bend from 60 to 90 m, and the car comes closer by 1 m in each frame
      bend.update(*path_curvature(model(20., 60. - i, 100., length=30.)), 20., False, 0.)
    self.assertEqual(ROAD[np.argmax(bend.road > .005)], 41.)
    bend.update(*path_curvature(model(20., 40., 95., length=30.)), 20., False, 0.)  # 5 % tighter
    self.assertLess(bend.road[50], .0101)
    for _ in range(4):
      bend.update(*path_curvature(model(20., 40., 50., length=30.)), 20., False, 0.)  # twice as tight is no flicker
    self.assertGreater(bend.road[50], .017)
    for _ in range(6):
      bend.update(*path_curvature(model(20.)), 20., False, 0.)
    self.assertLess(bend.road.max(), .001)
    bend.update(*path_curvature(model(20., 40., 50.)), 20., True, 0.)  # also while the driver is on the accelerator
    self.assertGreater(bend.road.max(), .009)

  def test_a_car_that_does_not_follow_exactly(self):
    for gain, offset in ((.85, 0.), (1.15, 0.), (1., .2), (1., -.2)):
      with self.subTest(gain=gain, offset=offset):
        bend, x, v, a, plan, queue, out = BendSpeed(2.), 0., 14., 0., 0., [0.] * 6, []
        for _ in range(400):
          distance, curvature = path_curvature(model(v, 80. - x, 30., length=400.))
          plan = min(bend.update(distance, curvature * SEEN, v, False, plan), .25)
          queue.append(plan)
          a += (queue.pop(0) * gain + offset - a) * DT_MDL / .2
          v += a * DT_MDL
          x += v * DT_MDL
          out.append((x, v ** 2 / 30.))
        x_, lateral = np.array(out).T
        self.assertLess(lateral[x_ > 80.].max(), 2.4)
        self.assertGreater(lateral[x_ > 80.].min(), 1.4)

  def test_what_is_under_way_counts(self):
    path = path_curvature(model(20., 60., 130.))
    asked = [needed_accel(20., *path, 1.9, accel) for accel in (1., 0., -1., -2.)]
    self.assertTrue(all(np.diff(asked) > 0.))

  def test_a_far_bend_is_expected_to_be_tighter(self):
    # 72 km/h, and the bend looks like 70 km/h. Seen from 4 s away it needs more than these 2 km/h
    far = needed_accel(20., *path_curvature(model(20., 80., 200.)), 1.9)
    self.assertLess(far, 2. * (1.9 * 200. - 20. ** 2) / (2. * 80.))
    self.assertGreater(far, -.6)

  def test_small_differences_are_settled_gently(self):
    # 2 km/h too fast 12 m before the bend, and too fast or too slow inside it
    speed = np.sqrt(1.9 * 100.)
    self.assertGreater(needed_accel(speed + .55, *path_curvature(model(speed + .55, 12., 100.)), 1.9), -1.3)
    inside = [needed_accel(speed + dv, *path_curvature(model(speed + dv, 0., 100., length=5.)), 1.9) for dv in (.3, -.3)]
    self.assertAlmostEqual(inside[0], -.3 / SETTLE, delta=.05)
    self.assertAlmostEqual(inside[1], .3 / SETTLE_UP, delta=.05)
    self.assertLess(3. * inside[1], -inside[0])  # speeding up more gently than braking

  def test_wrong_frames_are_forgotten(self):
    for frames, worst in ((1, -.3), (2, -.5)):
      bend, out = BendSpeed(1.9), []
      for i in range(60):
        out.append(bend.update(*path_curvature(model(20., 20. if 10 <= i < 10 + frames else None, 50.)), 20., False, 0.))
      self.assertGreater(min(out), worst)
      self.assertTrue(all(x > 0. for x in out[10 + frames + 8:]))  # 0.4 s
    for value in (np.nan, np.inf, 1e9):
      bend, broken = BendSpeed(1.9), model(20.)
      broken.orientationRate.z[20] = value
      out = [bend.update(*path_curvature(broken if i == 10 else model(20.)), 20., False, 0.) for i in range(60)]
      self.assertTrue(np.isfinite(out).all())
      self.assertGreater(min(out[40:]), 1.)

  def test_driver_low_speed_and_missing_path(self):
    bend, path = BendSpeed(1.9), path_curvature(model(20., 30., 60.))
    self.assertIsNone(bend.update(*path, 20., True, 0.))
    self.assertIsNone(bend.update(*path, 2., False, 0.))
    empty = SimpleNamespace(position=SimpleNamespace(t=[]), velocity=SimpleNamespace(x=[]), orientationRate=SimpleNamespace(z=[]))
    self.assertEqual(bend.update(*path_curvature(empty), 20., False, 0.), ACCEL_MAX)
    self.assertIsNone(bend.road)


class TestWarning(unittest.TestCase):
  def test_need_depends_on_who_controls_the_speed(self):
    path = path_curvature(model(18., 40., 100.))
    self.assertAlmostEqual(needed_lateral_accel(*path, 18., 0., 0.), 3.24, places=2)
    self.assertLess(needed_lateral_accel(*path, 18., -2., 0.), LATERAL_ACCEL_WARNING)  # AutoSpeed brakes enough
    self.assertLess(needed_lateral_accel(*path_curvature(model(18., 80., 100.)), 18., 0., 0.), .1)  # not within 3 s
    self.assertAlmostEqual(needed_lateral_accel(*path_curvature(model(18.)), 18., 0., -.008), 2.592, places=3)

  def test_one_warning_for_each_bend(self):
    w = BendWarning()
    starts = [w.update(2.6) for _ in range(40)]
    self.assertEqual(sum(starts), 1)
    self.assertAlmostEqual((starts.index(True) + 1) * DT_MDL, .3)
    self.assertFalse(any(w.update(x) for x in [2.3] * 20 + [2.6] * 20))  # still the same bend
    self.assertTrue(any(w.update(x) for x in [1.] * 60 + [2.6] * 20))
    self.assertFalse(any(BendWarning().update(x) for x in [2.6, 1.] * 40))


class TestAlert(unittest.TestCase):
  def setUp(self):
    self.now = 100.
    clock = patch.object(bend_alert.time, "monotonic", side_effect=lambda: self.now)
    clock.start()
    self.addCleanup(clock.stop)

  def run_alert(self, seconds=1., lat=True, long=False, gas=True, a_target=0., mode=1, stock=None, path=None, cp=TIGUAN, language="main_en"):
    alert = BendAlert(cp, FakeParams({PARAM: mode, "LanguageSetting": language}))
    values = {"modelV2": path or model(18., 40., 100.), "carControl": SimpleNamespace(latActive=lat, longActive=long),
              "longitudinalPlan": SimpleNamespace(aTarget=a_target), "controlsState": SimpleNamespace(desiredCurvature=0.)}
    cs = SimpleNamespace(vEgo=18., aEgo=0., canValid=True, gasPressed=gas)
    out = []
    for i in range(round(seconds * 100)):
      sm = SimpleNamespace(updated={"modelV2": i % 5 == 0}, valid={"modelV2": True}, __getitem__=None)
      ss = log.SelfdriveState.new_message(enabled=True, active=True)
      if stock is not None:  # as selfdrived fills it
        ss.alertText1, ss.alertText2, ss.alertSize, ss.alertStatus = stock.alert_text_1, stock.alert_text_2, stock.alert_size, stock.alert_status
        ss.alertType, ss.alertSound, ss.alertHudVisual = stock.alert_type, stock.audible_alert, stock.visual_alert
      alert.apply(ss, cs, Messages(values, sm.updated, sm.valid))
      out.append(ss)
      self.now += .01
    return out

  def test_text_and_sound(self):
    out = self.run_alert(4.)
    shown = [ss for ss in out if ss.alertType == ALERT_TYPE]
    self.assertAlmostEqual(len(shown) / 100., SHOW, delta=.03)
    self.assertAlmostEqual(sum(str(ss.alertSound) == "prompt" for ss in shown) / 100., SOUND, delta=.03)
    self.assertEqual({str(ss.alertHudVisual) for ss in shown}, {"steerRequired"})
    self.assertEqual({ss.alertText1 for ss in shown}, {"Sharp bend: prepare to take over"})
    self.assertIn("preiei", next(ss for ss in self.run_alert(language="main_ro") if ss.alertType).alertText1)

  def test_silent_when_it_should_be(self):
    for name, change in {"AutoSpeed slows down enough": {"long": True, "gas": False, "a_target": -2.}, "not steering": {"lat": False}, "off": {"mode": 0},
                         "straight": {"path": model(18.)}, "another car": {"cp": structs.CarParams(carFingerprint=CAR.VOLKSWAGEN_ID4_MK1)}}.items():
      with self.subTest(name):
        self.assertFalse(any(ss.alertType for ss in self.run_alert(2., **change)))

  def test_speaks_up_when_autospeed_is_not_enough(self):
    self.assertTrue(any(ss.alertType == ALERT_TYPE for ss in self.run_alert(long=True, gas=False, a_target=-.3)))

  @staticmethod
  def stock_alert(event, kind):
    events = Events()
    events.add(event)
    alert, = events.create_alerts([kind])
    return alert

  def test_other_warnings_go_first(self):
    for event, kind in ((EventName.fcw, ET.PERMANENT), (EventName.steerSaturated, ET.WARNING), (EventName.driverDistracted1, ET.PERMANENT),
                        (EventName.driverUnresponsive1, ET.PERMANENT), (EventName.laneChangeBlocked, ET.WARNING)):
      stock = self.stock_alert(event, kind)
      self.assertEqual({ss.alertType for ss in self.run_alert(stock=stock)}, {stock.alert_type})
    # The approach warning of the radar, after its sound
    stock = Alert("Brake: slower vehicle ahead", "", log.SelfdriveState.AlertStatus.userPrompt, log.SelfdriveState.AlertSize.small,
                  Priority.LOW, structs.CarControl.HUDControl.VisualAlert.none, log.SelfdriveState.AudibleAlert.none, 1.)
    stock.alert_type = "a1mApproach/warning"
    self.assertEqual({ss.alertType for ss in self.run_alert(stock=stock)}, {stock.alert_type})

  def test_silent_information_does_not_hide_it(self):
    # selfdrived has an override alert all the time while the driver is on the accelerator or the wheel, and "Changing Lanes" on an exit
    for event, kind in ((EventName.gasPressedOverride, ET.OVERRIDE_LONGITUDINAL), (EventName.steerOverride, ET.OVERRIDE_LATERAL),
                        (EventName.laneChange, ET.WARNING), (EventName.preLaneChangeRight, ET.WARNING), (EventName.fanMalfunction, ET.PERMANENT)):
      shown = [ss for ss in self.run_alert(stock=self.stock_alert(event, kind)) if ss.alertType == ALERT_TYPE]
      self.assertTrue(shown)
      self.assertEqual((str(shown[0].alertSound), str(shown[0].alertHudVisual)), ("prompt", "steerRequired"))
      self.assertEqual((shown[0].alertText1, shown[0].alertText2), ("Sharp bend: prepare to take over", ""))

  def test_way_to_the_instrument_cluster(self):
    from openpilot.selfdrive.controls.controlsd import Controls
    names = ("carState", "driverAssistance", "driverMonitoringState", "carOutput", "longitudinalPlan")
    shown = self.run_alert(1.)[60:]
    for ss, sound in ((shown[-1], "none"), (next(ss for ss in self.run_alert() if ss.alertType), "promptRepeat")):
      sm = Messages({k: getattr(messaging.new_message(k), k) for k in names} | {"selfdriveState": ss}, {}, defaultdict(lambda: True))
      sm.alive, sm.logMonoTime, sm.recv_frame, sm.all_checks = defaultdict(lambda: True), defaultdict(int), defaultdict(int), lambda *a, **k: True
      controls, out = Controls.__new__(Controls), {}
      controls.CP = structs.CarParams(steerControlType="curvature", openpilotLongitudinalControl=True, pcmCruise=False)
      controls.sm, controls.calibrated_pose, controls.curvature, controls.desired_curvature = sm, None, 0., 0.
      controls.LoC = SimpleNamespace(long_control_state="pid", pid=SimpleNamespace(p=0., i=0., f=0.))
      controls.pm = SimpleNamespace(send=lambda k, m, out=out: out.update({k: m}))
      cc = messaging.new_message("carControl").carControl
      cc.enabled = cc.latActive = True  # the driver is on the accelerator
      controls.publish(cc, log.ControlsState.LateralCurvatureState.new_message())
      hud = out["carControl"].carControl.hudControl
      self.assertEqual((str(hud.visualAlert), str(hud.audibleAlert)), ("steerRequired", sound))


class TestPlanner(unittest.TestCase):
  @staticmethod
  def plan(v_ego, path, bend, frames=30, gas=False):
    sm = SM(v_ego)
    m = sm["modelV2"].as_builder()
    m.position.t, m.velocity.x, m.orientationRate.t = TIMES.tolist(), path.velocity.x, TIMES.tolist()
    m.orientationRate.z = path.orientationRate.z
    m.action.desiredAcceleration = 0.
    sm["modelV2"] = m.as_reader()
    cs = sm["carState"].as_builder()
    cs.gasPressed = gas
    sm["carState"], sm["radarState"] = cs.as_reader(), log.RadarState.new_message()
    planner = LongitudinalPlanner(structs.CarParams(openpilotLongitudinalControl=True, longitudinalActuatorDelay=.3), v_ego, bend_lateral_accel=bend)
    for _ in range(frames):
      planner.update(sm)
    return planner

  def test_only_slows_down_and_only_for_bends(self):
    for v_ego in (4., 12., 20., 30.):
      for path in (model(v_ego), model(v_ego, 40., 70.), model(v_ego, 60., 200., left=False)):
        without, normal, aggressive = (self.plan(v_ego, path, bend) for bend in (None, 1.9, 2.0))
        self.assertLessEqual(normal.output_a_target, aggressive.output_a_target + .02)
        self.assertLessEqual(aggressive.output_a_target, without.output_a_target + .02)
        self.assertEqual(normal.output_should_stop, without.output_should_stop)
        if not any(path.orientationRate.z):
          self.assertAlmostEqual(normal.output_a_target, without.output_a_target, places=6)
    self.assertLess(self.plan(20., model(20., 40., 70.), 1.9).output_a_target, -2.)
    gas = [self.plan(20., model(20., 40., 70.), bend, gas=True).output_a_target for bend in (None, 1.9)]
    self.assertAlmostEqual(*gas, places=6)


class Messages(dict):
  def __init__(self, values, updated, valid):
    super().__init__(values)
    self.updated, self.valid = updated, valid


if __name__ == "__main__":
  unittest.main()
