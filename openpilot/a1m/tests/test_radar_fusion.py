"""The radar target in radard: when it is trusted, and that it can only ever add braking."""
import itertools
import unittest
from types import SimpleNamespace

import numpy as np

from opendbc.car import structs
from opendbc.car.volkswagen.values import CAR
from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.factory_acc import APPLY_JERK, GAP_GAIN, RELEASE_JERK, FactoryBrake, convert
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, RadarD, SelectedState, selected_lead
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName

NO_LEAD = (100., 20., 0.)
STANDARD = log.LongitudinalPersonality.standard


class SM(dict):
  """camera and second are the leads of the model: distance, speed, probability and optionally a constant acceleration."""
  def __init__(self, v_ego, camera=NO_LEAD, second=NO_LEAD, lane_change="off", curve=0.):
    super().__init__()
    self.seen = {"modelV2": True}
    self.alive = {"radarTracks": True}
    self.recv_frame = {"carState": 0}
    self.logMonoTime = {"modelV2": 1, "carState": 1}
    model = messaging.new_message("modelV2").modelV2
    t = np.array(ModelConstants.T_IDXS)
    x = max(v_ego, 10.) * t
    model.position.x, model.position.y, model.position.t = x.tolist(), (curve * x ** 2 / 2.).tolist(), t.tolist()
    model.velocity.x, model.velocity.t = [float(v_ego)] * len(t), t.tolist()
    model.acceleration.x = [0.] * len(t)
    model.meta.laneChangeState = lane_change
    leads = model.init("leadsV3", 3)
    for lead, (distance, speed, prob, *accel) in zip(leads, (camera, second, NO_LEAD), strict=True):
      times, a = np.array(ModelConstants.LEAD_T_IDXS), accel[0] if accel else 0.
      moving = np.minimum(times, -speed / a) if a < 0. else times
      lead.x = (distance + RADAR_TO_CAMERA + speed * moving + a * moving ** 2 / 2.).tolist()
      lead.y, lead.v, lead.a = [0.] * len(times), (speed + a * moving).tolist(), np.where(moving == times, a, 0.).tolist()
      lead.t = times.tolist()
      lead.xStd = lead.yStd = lead.vStd = lead.aStd = [1.] * len(times)
      lead.prob = float(prob)
    self["modelV2"] = model.as_reader()
    cs = messaging.new_message("carState").carState
    cs.vEgo, cs.vCruise = v_ego, 145.
    self["carState"] = cs.as_reader()
    self["vehicleParameters"] = SimpleNamespace(roll=0.)
    self["controlsState"] = log.ControlsState.new_message(longControlState="pid")
    self["selfdriveState"] = log.SelfdriveState.new_message(personality="standard", enabled=True)

  def all_checks(self, services=None):
    return True


def radar(distance=None, speed=0., v_ego=20., y=None, selected=True, track=3):
  rr = structs.RadarData()
  if distance is not None:
    point = structs.RadarData.RadarPoint()
    point.trackId, point.dRel, point.vRel = track, distance, speed - v_ego
    point.yRel, point.corroborated, point.selected = y or 0., y is not None and selected, selected
    rr.points = [point]
  return rr


def with_request(rr, accel, distance, gap=40.):
  acc = structs.RadarData.FactoryAcc()
  acc.active, acc.accel, acc.distance, acc.gap = True, accel, distance, gap
  rr.factoryAcc = acc
  return rr


def settle(sm, rr, frames=12):
  rd = RadarD()
  for _ in range(frames):
    sm.recv_frame["carState"] += 1
    rd.update(sm, rr)
  return rd


class TestSelectedTarget(unittest.TestCase):
  def check(self, state, applied, sm, *args, **kwargs):
    rr = radar(*args, v_ego=sm["carState"].vEgo, **kwargs)
    rd, camera = settle(sm, rr), settle(sm, radar())
    self.assertEqual((rd.selected_state, rd.selected_applied), (state, applied))
    # Whatever happens, the camera's leads stay. The second place is only used for the displays, when it is free
    self.assertEqual(rd.radar_state.leadOne.to_dict(), camera.radar_state.leadOne.to_dict())
    shown = rd.radar_state.leadTwo
    if applied and not camera.radar_state.leadTwo.present:
      self.assertTrue(shown.present and shown.radar)
      self.assertEqual(shown.modelProb, 0.)
      self.assertAlmostEqual(shown.dRel, args[0], places=3)
    else:
      self.assertEqual(shown.to_dict(), camera.radar_state.leadTwo.to_dict())
    lead = selected_lead(rd.selected_message().customReserved1)
    self.assertEqual(lead is not None, applied)
    if lead is not None:
      self.assertTrue(lead.present)
      self.assertEqual(lead.modelProb, 0.)
      self.assertAlmostEqual(lead.dRel, args[0], places=3)
      self.assertAlmostEqual(lead.vLead, rd.selected.vLead, places=3)
      self.assertAlmostEqual(lead.aLeadK, rd.selected.aLeadK, places=3)
      self.assertAlmostEqual(lead.aLeadTau, rd.selected.aLeadTau.x, places=3)
    return rd

  def test_no_target(self):
    rd = self.check(SelectedState.NONE, False, SM(20., (40., 15., .9)))
    self.assertIsNone(rd.selected)

  def test_camera_sees_it_with_the_wrong_speed(self):
    # The railway crossing: a stopped queue that the camera had at 50 km/h
    sm = SM(17., (80., 14., .9))
    rd = self.check(SelectedState.MATCHED, True, sm, 78., 0.)
    self.assertAlmostEqual(rd.radar_state.leadTwo.vLead, 0., places=3)
    # The second camera lead confirms as well
    self.check(SelectedState.MATCHED, True, SM(17., (30., 17., .1), (80., 14., .9)), 78., 0.)

  def test_other_distance_is_another_vehicle(self):
    self.check(SelectedState.REJECTED, False, SM(17., (40., 14., .9)), 78., 0.)
    self.check(SelectedState.REJECTED, False, SM(17., (80., 14., .4)), 78., 0.)

  def test_the_second_camera_lead_stays(self):
    # another vehicle, or the same one of which the camera already knows that it brakes
    self.check(SelectedState.MATCHED, True, SM(20., (60., 20., .9), (25., 20., .9, -4.)), 58., 15.)
    self.check(SelectedState.MATCHED, True, SM(20., (100., 20., .1), (25., 20., .9, -4.)), 25., 20.)

  def test_nothing_old_when_the_car_state_stops_coming(self):
    sm, rr = SM(20., (60., 15., .9)), with_request(radar(60., 15.), -1., 60.)
    rd = settle(sm, rr)
    self.assertTrue(rd.selected_applied and rd.factory_confirmed)
    sm.alive["radarTracks"] = False
    rd.update(sm, rr)
    self.assertEqual((rd.selected, rd.selected_state, rd.selected_applied, rd.factory_confirmed), (None, SelectedState.NONE, False, False))
    self.assertIsNone(selected_lead(rd.selected_message().customReserved1))

  def test_model_leads_without_points(self):
    # Fine for the camera leads as long as they are unlikely, so it has to be here as well
    sm = SM(20.)
    model = sm["modelV2"].as_builder()
    for lead in model.leadsV3:
      lead.x = []
    sm["modelV2"] = model.as_reader()
    rd = settle(sm, with_request(radar(60., 15.), -1., 60.))
    self.assertEqual((rd.selected_state, rd.factory_confirmed), (SelectedState.REJECTED, False))

  def test_moving_vehicle_the_camera_misses_needs_the_object_lists(self):
    self.check(SelectedState.RADAR_ONLY, True, SM(25.), 60., 15., y=.3)
    self.check(SelectedState.REJECTED, False, SM(25.), 60., 15.)
    for y in (-1.6, 1.6, 3.5):
      self.check(SelectedState.REJECTED, False, SM(25.), 60., 15., y=y)

  def test_path_follows_the_bend(self):
    # Model y is positive to the right, radar y to the left
    offset = .002 * (60. + RADAR_TO_CAMERA) ** 2 / 2.
    self.check(SelectedState.RADAR_ONLY, True, SM(20., curve=.002), 60., 12., y=-offset)
    self.check(SelectedState.REJECTED, False, SM(20., curve=.002), 60., 12., y=offset)
    self.check(SelectedState.REJECTED, False, SM(20., curve=.002), 60., 12., y=0.)

  def test_stopped_object_the_camera_misses_is_not_braked_for(self):
    self.check(SelectedState.REJECTED, False, SM(14.), 45., 0.)

  def test_close_at_low_speed(self):
    self.check(SelectedState.LOW_SPEED, True, SM(3.), 6., 0.)
    self.check(SelectedState.REJECTED, False, SM(3.), 26., 0.)
    self.check(SelectedState.REJECTED, False, SM(5.), 6., 0.)

  def test_lane_change_is_left_to_the_camera(self):
    for state in ("preLaneChange", "laneChangeStarting", "laneChangeFinishing"):
      self.check(SelectedState.REJECTED, False, SM(25., (40., 24., .9), lane_change=state), 38., 15.)

  def test_launch_is_left_to_the_camera(self):
    # The range is late when the vehicle ahead pulls away
    self.check(SelectedState.REJECTED, False, SM(0., (4.5, 1.2, .99)), 4., 0.)
    self.check(SelectedState.MATCHED, True, SM(0., (4.5, 1.2, .8)), 4., 0.)
    self.check(SelectedState.MATCHED, True, SM(0., (7., 1.2, .99)), 4., 0.)
    self.check(SelectedState.MATCHED, True, SM(3., (4.5, 3.2, .99)), 4., 2.)

  def test_a_new_track_starts_over(self):
    sm = SM(20., (50., 15., .9))
    rd = settle(sm, radar(48., 10.))
    old = rd.selected
    rd.update(sm, radar(46., 14., track=4))
    self.assertIsNot(rd.selected, old)
    self.assertAlmostEqual(rd.selected.vLeadK, 14.)
    rd.update(sm, radar())
    self.assertIsNone(rd.selected)
    self.assertFalse(rd.selected_applied)

  def test_ordinary_radars_are_unchanged(self):
    sm = SM(20., (50., 15., .9))
    rd = settle(sm, radar(49., 15., selected=False))
    self.assertEqual((rd.selected_state, rd.selected_applied), (SelectedState.NONE, False))
    self.assertTrue(rd.radar_state.leadOne.radar)
    self.assertEqual(rd.radar_state.leadOne.radarTrackId, 3)
    self.assertFalse(rd.radar_state.leadTwo.present)
    # and the selected target never enters their matching
    self.assertFalse(settle(sm, radar(49., 15.)).tracks)

  def test_radar_errors_reach_radar_state(self):
    rr = radar()
    rr.errors.canError = True
    rd = settle(SM(20., (50., 15., .9)), rr)
    self.assertTrue(rd.radar_state.radarErrors.canError)

  def test_a_radar_error_disengages_and_blocks_entry(self):
    # selfdrived turns radarErrors.canError into this event
    state, events = StateMachine(), Events()
    events.add(EventName.pcmEnable)
    self.assertEqual(state.update(events), (True, True))
    events.clear()
    events.add(EventName.canError)
    self.assertEqual(state.update(events), (False, False))
    self.assertIn(ET.IMMEDIATE_DISABLE, state.current_alert_types)
    events.add(EventName.pcmEnable)
    self.assertEqual(state.update(events), (False, False))
    self.assertIn(ET.NO_ENTRY, state.current_alert_types)

  def test_published_evidence(self):
    rd = settle(SM(17., (80., 14., .9)), radar(78., 0., 17.))
    sent = {}
    rd.publish_selected(SimpleNamespace(send=lambda name, msg: sent.update({name: msg})))
    out = messaging.log_from_bytes(sent["customReserved1"].to_bytes()).customReserved1
    self.assertEqual((out.schemaVersion, out.mode, out.state, out.applied, out.radarPresent, out.radarTrackId), (4, 1, SelectedState.MATCHED, True, True, 3))
    self.assertFalse(out.factoryConfirmed)
    self.assertAlmostEqual(out.radarDRel, 78., places=3)
    self.assertAlmostEqual(out.radarVRel, -17., places=3)


class TestFactoryRequest(unittest.TestCase):
  def confirmed(self, accel, distance, *args, lane_change="off", rr=None):
    return settle(SM(20., *args, lane_change=lane_change), with_request(rr or radar(), accel, distance)).factory_confirmed

  def test_something_else_has_to_see_the_vehicle(self):
    self.assertTrue(self.confirmed(-.3, 62., (60., 15., .9)))
    self.assertTrue(self.confirmed(-.3, 62., NO_LEAD, (60., 15., .9)))
    self.assertFalse(self.confirmed(-3., 62.))
    self.assertFalse(self.confirmed(-3., 62., (90., 15., .9)))
    self.assertFalse(self.confirmed(-3., 62., (60., 15., .9), lane_change="laneChangeStarting"))
    # the object lists have it in our path
    self.assertTrue(self.confirmed(-.3, 60., rr=radar(60., 14., y=.2)))
    self.assertFalse(self.confirmed(-3., 60., rr=radar(60., 0.)))

  def test_a_vague_camera_lead_only_confirms_firm_braking(self):
    self.assertTrue(self.confirmed(-1.2, 62., (60., 15., .3)))
    self.assertFalse(self.confirmed(-.5, 62., (60., 15., .3)))
    self.assertFalse(self.confirmed(-3., 62., (60., 15., .1)))

  def test_limit_depends_on_what_the_vehicle_needs(self):
    same_speed = settle(SM(20., (60., 20., .9)), with_request(radar(60., 20.), -3.5, 60.))
    stopped = settle(SM(20., (60., 20., .9)), with_request(radar(60., 0.), -3.5, 60.))
    new = settle(SM(20., (60., 20., .9)), with_request(radar(), -3.5, 60.))
    self.assertAlmostEqual(same_speed.factory_limit(), -1.25, delta=.05)
    self.assertLess(stopped.factory_limit(), -4.)
    self.assertAlmostEqual(new.factory_limit(), -1.5)

  def test_conversion_to_our_distance(self):
    own = STOP_DISTANCE + get_T_FOLLOW() * 20.
    self.assertAlmostEqual(convert(-1., 30., own, 20., STANDARD), -1.)
    self.assertAlmostEqual(convert(-1., 30., own + 20., 20., STANDARD), -1. + GAP_GAIN)
    self.assertEqual(convert(-1., 30., own - 10., 20., STANDARD), -1.)  # never harder
    self.assertEqual(convert(-1., 200., own + 20., 20., STANDARD), -1.)  # far away, the distance does not matter

  @staticmethod
  def follow(brake, seconds, accel=-2., v_ego=20., limit=-4., confirmed=True, gas=False, a_target=0.):
    own = STOP_DISTANCE + get_T_FOLLOW() * v_ego
    request = SimpleNamespace(factoryConfirmed=confirmed, factoryAccel=accel, factoryDistance=30., factoryGap=own, factoryLimit=limit)
    return [brake.update(request, v_ego, gas, a_target, STANDARD) for _ in range(round(seconds / DT_MDL))]

  def test_limited_jerk_both_ways(self):
    brake = FactoryBrake()
    on = self.follow(brake, 2.)
    self.assertAlmostEqual(on[0], -APPLY_JERK * DT_MDL)
    self.assertAlmostEqual(on[-1], -2.)
    self.assertGreaterEqual(min(np.diff(on)), -APPLY_JERK * DT_MDL - 1e-6)
    off = self.follow(brake, 2., confirmed=False)
    self.assertAlmostEqual(off[0], -2. + RELEASE_JERK * DT_MDL)
    self.assertIsNone(off[-1])

  def test_starts_from_the_braking_under_way(self):
    self.assertAlmostEqual(self.follow(FactoryBrake(), DT_MDL, a_target=-1.5)[0], -1.5 - APPLY_JERK * DT_MDL)

  def test_never_acceleration_and_never_beyond_the_limits(self):
    for accel in (2., .1, 0., -.5, -3., -7.):
      out = [a for a in self.follow(FactoryBrake(), 4., accel) if a is not None]
      self.assertTrue(all(-3.5 <= a < 0. for a in out))
      self.assertEqual(bool(out), accel < 0.)
    self.assertAlmostEqual(self.follow(FactoryBrake(), 4., -3.5, limit=-1.25)[-1], -1.25)

  def test_driver_and_low_speed(self):
    self.assertIsNone(self.follow(FactoryBrake(), 1., gas=True)[-1])
    self.assertIsNone(self.follow(FactoryBrake(), 1., v_ego=2.)[-1])
    brake = FactoryBrake()
    self.follow(brake, 1.)
    self.assertIsNone(self.follow(brake, DT_MDL, gas=True)[-1])


class TestPlan(unittest.TestCase):
  @staticmethod
  def plan(sm, rr, frames=30):
    cp = structs.CarParams(openpilotLongitudinalControl=True, longitudinalActuatorDelay=.3, carFingerprint=CAR.VOLKSWAGEN_TIGUAN_MK3)
    planner, rd = LongitudinalPlanner(cp, sm["carState"].vEgo), RadarD()
    for _ in range(frames):
      sm.recv_frame["carState"] += 1
      rd.update(sm, rr)
      sm["radarState"], sm["customReserved1"] = rd.radar_state, rd.selected_message().customReserved1
      planner.update(sm)
    return planner

  def test_never_more_acceleration(self):
    cases = itertools.product((2., 12., 30.), ((30., 0.), (30., 12.), (80., 25.)), (.7, 1.1), (0., 10., 30.))
    for v_ego, (distance, speed), ratio, radar_speed in cases:
      with self.subTest(v_ego=v_ego, distance=distance, speed=speed, ratio=ratio, radar_speed=radar_speed):
        sm = SM(v_ego, (distance, speed, .95), (distance, speed, .95))
        camera = self.plan(sm, radar())
        fusion = self.plan(sm, radar(distance * ratio, radar_speed, v_ego))
        self.assertLessEqual(fusion.output_a_target, camera.output_a_target + .05)
        self.assertTrue(fusion.output_should_stop or not camera.output_should_stop)

  def test_never_less_braking_than_the_camera_alone(self):
    # The camera's second lead brakes, and the radar has another vehicle or the same one without that knowledge
    sm = SM(20., (100., 20., .1), (25., 20., .95, -4.))
    camera, fusion = self.plan(sm, radar(), 14), self.plan(sm, radar(25., 20.), 14)
    self.assertLess(camera.output_a_target, -2.5)
    self.assertLessEqual(fusion.output_a_target, camera.output_a_target + .02)

    rng = np.random.default_rng(1)
    for i in range(250):
      v_ego = rng.uniform(0., 38.)
      leads = [(rng.uniform(3., 110.), rng.uniform(0., 38.), rng.choice([.1, .6, .97]), rng.uniform(-5., 2.)) for _ in range(2)]
      near = leads[rng.integers(2)]
      sm = SM(v_ego, *leads)
      camera = self.plan(sm, radar(), 14)
      fusion = self.plan(sm, radar(near[0] * rng.uniform(.8, 1.2), max(near[1] + rng.uniform(-8., 8.), 0.), v_ego), 14)
      with self.subTest(i=i, v_ego=v_ego, leads=leads):
        self.assertLessEqual(fusion.output_a_target, camera.output_a_target + .05)
        self.assertTrue(fusion.output_should_stop or not camera.output_should_stop)

  def test_factory_request_only_brakes(self):
    cases = itertools.product((2., 12., 30.), ((30., 12.), (80., 25.)), (-3., -1., 0., 2.), (.2, .9), (radar(), None))
    for v_ego, (distance, speed), accel, prob, rr in cases:
      with self.subTest(v_ego=v_ego, distance=distance, speed=speed, accel=accel, prob=prob, settled=rr is None):
        sm = SM(v_ego, (distance, speed, prob))
        rr = rr or radar(distance, speed, v_ego)
        without = self.plan(sm, with_request(rr, 3., distance))
        request = self.plan(sm, with_request(rr, accel, distance))
        self.assertLessEqual(request.output_a_target, without.output_a_target + .05)

  def test_new_vehicle_brakes_before_its_speed_is_known(self):
    sm = SM(18., (95., 15., .6))
    camera, fusion = self.plan(sm, radar(), 10), self.plan(sm, with_request(radar(), -1.4, 90., 27.), 10)
    self.assertGreater(camera.output_a_target, -.4)
    self.assertLess(fusion.output_a_target, -1.1)
    self.assertFalse(fusion.fcw or fusion.output_should_stop)

  def test_other_cars_have_no_factory_request(self):
    self.assertIsNone(LongitudinalPlanner(structs.CarParams(openpilotLongitudinalControl=True)).factory_brake)
    self.assertIsNone(LongitudinalPlanner(structs.CarParams(carFingerprint=CAR.VOLKSWAGEN_TIGUAN_MK3, radarUnavailable=True)).factory_brake)

  def test_stopped_queue_brakes_firmly_without_a_collision_warning(self):
    sm = SM(17., (80., 14., .9))
    camera, fusion = self.plan(sm, radar()), self.plan(sm, radar(70., 0., 17.))
    self.assertGreater(camera.output_a_target, -.5)
    self.assertLess(fusion.output_a_target, -1.2)
    self.assertFalse(fusion.fcw)


if __name__ == "__main__":
  unittest.main()
