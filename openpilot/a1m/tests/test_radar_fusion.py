"""The radar target in radard: when it is trusted, and that it can only ever add braking."""
import itertools
import unittest
from types import SimpleNamespace

import numpy as np

from opendbc.car import structs
from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, RadarD, SelectedState
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName

NO_LEAD = (100., 20., 0.)


class SM(dict):
  def __init__(self, v_ego, camera=NO_LEAD, second=NO_LEAD, lane_change="off", curve=0.):
    super().__init__()
    self.seen = {"modelV2": True}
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
    for lead, (distance, speed, prob) in zip(leads, (camera, second, NO_LEAD), strict=True):
      times = np.array(ModelConstants.LEAD_T_IDXS)
      lead.x = (distance + RADAR_TO_CAMERA + speed * times).tolist()
      lead.y, lead.v, lead.a = [0.] * len(times), [float(speed)] * len(times), [0.] * len(times)
      lead.t = times.tolist()
      lead.xStd = lead.yStd = lead.vStd = lead.aStd = [1.] * len(times)
      lead.prob = prob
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
    # Whatever happens, the first lead is the camera's. Collision warnings and launches keep their input
    self.assertEqual(rd.radar_state.leadOne.to_dict(), camera.radar_state.leadOne.to_dict())
    lead = rd.radar_state.leadTwo
    if applied:
      self.assertTrue(lead.present and lead.radar)
      self.assertEqual(lead.modelProb, 0.)  # only the camera may raise a collision warning
      self.assertAlmostEqual(lead.dRel, args[0], places=3)
    else:
      self.assertEqual(lead.to_dict(), camera.radar_state.leadTwo.to_dict())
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

  def test_less_urgent_target_changes_nothing(self):
    self.check(SelectedState.MATCHED, False, SM(20., (40., 10., .9), (40., 10., .9)), 42., 15.)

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
    self.assertEqual((out.schemaVersion, out.mode, out.state, out.applied, out.radarPresent, out.radarTrackId), (2, 1, SelectedState.MATCHED, True, True, 3))
    self.assertAlmostEqual(out.radarDRel, 78., places=3)
    self.assertAlmostEqual(out.radarVRel, -17., places=3)


class TestPlan(unittest.TestCase):
  @staticmethod
  def plan(sm, rr, frames=30):
    cp = structs.CarParams(openpilotLongitudinalControl=True, longitudinalActuatorDelay=.3)
    planner, rd = LongitudinalPlanner(cp, sm["carState"].vEgo), RadarD()
    for _ in range(frames):
      sm.recv_frame["carState"] += 1
      rd.update(sm, rr)
      sm["radarState"] = rd.radar_state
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

  def test_stopped_queue_brakes_firmly_without_a_collision_warning(self):
    sm = SM(17., (80., 14., .9))
    camera, fusion = self.plan(sm, radar()), self.plan(sm, radar(70., 0., 17.))
    self.assertGreater(camera.output_a_target, -.5)
    self.assertLess(fusion.output_a_target, -1.2)
    self.assertFalse(fusion.fcw)


if __name__ == "__main__":
  unittest.main()
