import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from opendbc.car import structs
from opendbc.car.volkswagen.values import NetworkLocation, VolkswagenFlags
from tools.a1m.replay.legacy_radar import BRIDGE_S, Mode, PlannerAssist, RADAR_ONLY_A_MIN, RadarAssist
from openpilot.a1m.radar_assist.evidenced import WEATHER_MS, message_fresh, update_weather
from openpilot.a1m.radar_assist.mode import Mode as StatusMode, read_mode
from openpilot.a1m.radar_assist.weather import RAIN_HOLD_S, WeatherTracker
from openpilot.cereal import messaging
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RadarD

MS = 1_000_000


def cp():
  return SimpleNamespace(
    carFingerprint="VOLKSWAGEN_TIGUAN_MK3",
    networkLocation=NetworkLocation.gateway,
    flags=int(VolkswagenFlags.MQB_EVO_GEN2),
    openpilotLongitudinalControl=True,
    longitudinalActuatorDelay=0.1,
  )


class Params:
  def __init__(self, mode):
    self.mode = mode
    self.values = {}

  def get(self, key):
    return self.mode

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def put(self, key, value, block=False):
    self.values[key] = value


def path(y_of_x=lambda x: 0.0):
  x = np.linspace(0.0, 200.0, 33)
  return SimpleNamespace(x=x, y=np.array([y_of_x(v) for v in x]))


def model(prob=0.9, d=32.0, y=-0.3, v=15.0, a=-0.2, road=None, v_ego=20.0):
  lead = (
    SimpleNamespace(
      prob=prob,
      x=[d + 1.52] * 6,
      y=[y] * 6,
      v=[v] * 6,
      a=[a] * 6,
    )
    if prob > 0.0
    else SimpleNamespace(prob=0.0, x=[], y=[], v=[], a=[])
  )
  return SimpleNamespace(
    leadsV3=[lead, SimpleNamespace(prob=0.0, x=[], y=[], v=[], a=[])],
    velocity=SimpleNamespace(x=[v_ego]),
    position=road or path(),
  )


def evidence(present=True, tid=7, d=29.0, v=-5.5, age=2.0, moving=1.0, t_ns=1_000_000_000, fog=False, wipers=False):
  msg = messaging.new_message("customReserved0")
  msg.valid = True
  out = msg.customReserved0
  out.schemaVersion = 1
  out.present = present
  out.fresh = True
  out.canValid = True
  out.trackId = tid
  out.dRel = d
  out.vRel = v
  out.trackAge = age
  out.movingFor = moving
  out.radarTimeNs = t_ns
  out.rearFog = fog
  out.wipers = wipers
  return msg.as_reader()


class SM:
  def __init__(self, model_msg, ev=None, mono=10_000_000_000):
    self.services = ["modelV2", "carState", "radarTracks"] + (["customReserved0"] if ev is not None else [])
    self.data = {"modelV2": model_msg}
    self.seen = dict.fromkeys(self.services, True)
    self.valid = dict.fromkeys(self.services, True)
    self.logMonoTime = dict.fromkeys(self.services, mono)
    if ev is not None:
      self.data["customReserved0"] = ev.customReserved0
      self.logMonoTime["customReserved0"] = mono

  def __getitem__(self, key):
    return self.data[key]

  def all_checks(self, services=None):
    return True


class RadarIntegrationSM:
  def __init__(self, model, car, ev, now):
    self.services = ["modelV2", "carState", "radarTracks", "customReserved0"]
    self.data = {"modelV2": model, "carState": car, "customReserved0": ev}
    self.seen = dict.fromkeys(self.services, True)
    self.alive = {"radarTracks": True}
    self.valid = dict.fromkeys(self.services, True)
    self.recv_frame = {"carState": 1}
    self.logMonoTime = {"modelV2": now, "carState": now, "customReserved0": now}

  def __getitem__(self, key):
    return self.data[key]

  def all_checks(self, services=None):
    return True


class FakeRadarD:
  def __init__(self, prob=0.9, v_ego=20.0):
    self.ready = True
    self.lead_prob_filters = [SimpleNamespace(x=prob), SimpleNamespace(x=0.0)]
    self.v_ego = v_ego
    self.radar_state = messaging.new_message("radarState").radarState

  def fresh_state(self, prob=0.9):
    self.lead_prob_filters[0].x = prob
    self.radar_state = messaging.new_message("radarState").radarState


class TestRadarFusion(unittest.TestCase):
  def test_matched_lead_is_conservative_and_uses_camera_lateral(self):
    rd, sm = FakeRadarD(), SM(model(), evidence())
    assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
    assist.update(rd, sm)
    lead = rd.radar_state.leadOne
    self.assertTrue(lead.present and lead.radar)
    self.assertEqual(assist.status["state"], 2)
    self.assertTrue(assist.status["applied"])
    self.assertAlmostEqual(lead.dRel, 29.0)
    self.assertAlmostEqual(lead.yRel, 0.3)
    self.assertAlmostEqual(lead.vRel, -5.5)
    self.assertAlmostEqual(lead.modelProb, 0.9)
    self.assertEqual(lead.radarTrackId, 7)

  def test_camera_remains_more_cautious_when_closer(self):
    rd = FakeRadarD()
    sm = SM(model(d=28.0), evidence(d=29.5))
    assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
    assist.update(rd, sm)
    self.assertAlmostEqual(rd.radar_state.leadOne.dRel, 28.0)
    self.assertTrue(rd.radar_state.leadOne.radar)

  def test_edge_or_shoulder_lead_is_not_radar_amplified(self):
    for y_rel in (-1.01, 1.01):
      rd = FakeRadarD()
      assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
      assist.update(rd, SM(model(y=-y_rel), evidence()))
      self.assertEqual(assist.status["state"], 1)
      self.assertFalse(assist.status["applied"])
      self.assertFalse(rd.radar_state.leadOne.present)

  def test_shadow_computes_but_does_not_change_radar_state(self):
    rd = FakeRadarD()
    rd.radar_state.leadOne.present = True
    rd.radar_state.leadOne.dRel = 77.0
    assist = RadarAssist(cp(), Params(int(Mode.SHADOW)))
    assist.update(rd, SM(model(), evidence()))
    self.assertEqual(assist.status["state"], 2)
    self.assertFalse(assist.status["applied"])
    self.assertEqual(rd.radar_state.leadOne.dRel, 77.0)

  def test_camera_gap_bridges_then_expires(self):
    assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
    rd = FakeRadarD()
    assist.update(rd, SM(model(), evidence(t_ns=1_000_000_000)))
    self.assertEqual(assist.status["state"], 2)

    for i in range(int(BRIDGE_S / 0.05)):
      rd.fresh_state(prob=0.0)
      assist.update(rd, SM(model(prob=0.0), evidence(t_ns=1_000_000_000 + (i + 1) * 50 * MS)))
      if assist.status["state"] == 3:
        self.assertTrue(rd.radar_state.leadOne.present)
        self.assertAlmostEqual(rd.radar_state.leadOne.aLeadK, -0.2)

    rd.fresh_state(prob=0.0)
    assist.update(rd, SM(model(prob=0.0), evidence(t_ns=2_000_000_000)))
    self.assertNotEqual(assist.status["state"], 3)
    self.assertFalse(rd.radar_state.leadOne.present)

  def test_radar_range_filter_does_not_invent_negative_lead_acceleration(self):
    rd = FakeRadarD()
    assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
    assist.update(rd, SM(model(a=1.0), evidence()))
    self.assertEqual(assist.status["state"], 2)
    self.assertEqual(rd.radar_state.leadOne.aLeadK, 0.0)

  def test_radar_only_requires_motion_far_or_weather_and_straight_path(self):
    assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
    rd = FakeRadarD()
    assist.update(rd, SM(model(prob=0.0), evidence(d=90.0)))
    self.assertEqual(assist.status["state"], 4)
    self.assertEqual(rd.radar_state.leadOne.modelProb, 0.0)
    self.assertTrue(rd.radar_state.leadOne.radar)

    rd = FakeRadarD()
    RadarAssist(cp(), Params(int(Mode.ASSIST))).update(rd, SM(model(prob=0.0), evidence(d=40.0, fog=False)))
    self.assertFalse(rd.radar_state.leadOne.present)

    rd = FakeRadarD()
    RadarAssist(cp(), Params(int(Mode.ASSIST))).update(rd, SM(model(prob=0.0), evidence(d=40.0, fog=True, moving=0.0)))
    self.assertFalse(rd.radar_state.leadOne.present)

    bend = path(lambda x: 0.0 if x < 30 else (x - 30) ** 2 / (2 * 150.0))
    rd = FakeRadarD()
    RadarAssist(cp(), Params(int(Mode.ASSIST))).update(rd, SM(model(prob=0.0, road=bend), evidence(d=90.0)))
    self.assertFalse(rd.radar_state.leadOne.present)

  def test_stale_evidence_is_unavailable(self):
    sm = SM(model(), evidence())
    sm.logMonoTime["customReserved0"] -= 200 * MS
    assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
    rd = FakeRadarD()
    assist.update(rd, sm)
    self.assertFalse(assist.status["radarPresent"])
    self.assertFalse(rd.radar_state.leadOne.present)

  def test_invalid_can_evidence_is_ignored(self):
    ev = evidence()
    builder = ev.as_builder()
    builder.customReserved0.canValid = False
    sm = SM(model(), builder.as_reader())
    rd = FakeRadarD()
    assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
    assist.update(rd, sm)
    self.assertFalse(assist.status["radarPresent"])
    self.assertFalse(rd.radar_state.leadOne.present)

  def test_nonfinite_evidence_is_ignored(self):
    ev = evidence()
    builder = ev.as_builder()
    builder.customReserved0.dRel = float("nan")
    sm = SM(model(), builder.as_reader())
    rd = FakeRadarD()
    assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
    assist.update(rd, sm)
    self.assertFalse(assist.status["radarPresent"])
    self.assertFalse(rd.radar_state.leadOne.present)

  def test_wiper_rain_hold_and_fresh_fog(self):
    weather = WeatherTracker()
    self.assertEqual(weather.update(10.0, False, True, True, True), (False, True))
    self.assertEqual(weather.update(10.0 + RAIN_HOLD_S - 0.1, False, True, False, False), (False, True))
    self.assertEqual(weather.update(10.0 + RAIN_HOLD_S + 0.1, True, True, False, False), (True, False))
    self.assertEqual(weather.update(100.0, False, True, False, False), (False, False))

  def test_weather_freshness_uses_parser_timestamps(self):
    now = 100.0
    parser = SimpleNamespace(
      ts_nanos={
        "Licht_hinten_01": {"LH_Nebelschluss_aktiv": int((now - 0.1) * 1e9)},
        "Gateway_72": {"Wischer_vorne_aktiv": int((now - WEATHER_MS / 1000.0 - 0.1) * 1e9)},
      },
      vl={
        "Licht_hinten_01": {"LH_Nebelschluss_aktiv": 1.0},
        "Gateway_72": {"Wischer_vorne_aktiv": 1.0},
      },
    )
    weather = WeatherTracker()
    self.assertTrue(message_fresh(parser, "Licht_hinten_01", now))
    self.assertFalse(message_fresh(parser, "Gateway_72", now))
    self.assertEqual(update_weather(parser, weather, now), (True, False))

    parser.ts_nanos["Licht_hinten_01"]["LH_Nebelschluss_aktiv"] = 0
    parser.ts_nanos["Gateway_72"]["Wischer_vorne_aktiv"] = int((now - 0.05) * 1e9)
    self.assertFalse(message_fresh(parser, "Licht_hinten_01", now))
    self.assertEqual(update_weather(parser, weather, now), (False, True))

    parser.ts_nanos.pop("Gateway_72")
    self.assertFalse(message_fresh(parser, "Gateway_72", now))

  def test_status_event_round_trip(self):
    msg = messaging.new_message("customReserved1")
    msg.valid = True
    msg.customReserved1.mode = 1
    msg.customReserved1.state = 2
    msg.customReserved1.applied = False
    reader = messaging.log_from_bytes(msg.to_bytes())
    self.assertEqual(reader.which(), "customReserved1")
    self.assertEqual(reader.customReserved1.state, 2)

  def test_radard_ignores_legacy_assist_and_only_publishes_stock_radar_state(self):
    model = messaging.new_message("modelV2").modelV2
    x = np.linspace(0.0, 200.0, 33).tolist()
    model.position.x, model.position.y = x, [0.0] * 33
    model.velocity.x = [20.0] * 33
    leads = model.init("leadsV3", 3)
    leads[0].prob = 0.9
    for field, value in (("x", [33.52]), ("y", [-0.3]), ("v", [15.0]), ("a", [-0.2]), ("xStd", [1.0]), ("yStd", [1.0]), ("vStd", [1.0]), ("aStd", [1.0])):
      setattr(leads[0], field, value * 6)
    for lead in list(leads)[1:]:
      lead.prob = 0.0

    car = messaging.new_message("carState").carState
    car.vEgo = 20.0
    ev = evidence()
    sm = RadarIntegrationSM(model.as_reader(), car.as_reader(), ev.customReserved0, 10_000_000_000)

    rd = RadarD(0.0)
    rd.assist = RadarAssist(cp(), Params(int(Mode.ASSIST)))
    rd.update(sm, structs.RadarData())
    self.assertTrue(rd.radar_state.leadOne.present)
    self.assertFalse(rd.radar_state.leadOne.radar)
    self.assertAlmostEqual(rd.radar_state.leadOne.dRel, 32.0, places=4)

    sent = {}
    pm = SimpleNamespace(send=lambda service, msg: sent.__setitem__(service, msg))
    rd.publish(pm)
    self.assertIn("radarState", sent)
    self.assertEqual(set(sent), {"radarState"})


class FakePlannerSM:
  def __init__(self, present=True, radar=True, prob=0.9, tid=7):
    lead = SimpleNamespace(present=present, radar=radar, modelProb=prob, radarTrackId=tid)
    self.data = {"radarState": SimpleNamespace(leadOne=lead)}

  def __getitem__(self, key):
    return self.data[key]


class TestPlannerAuthority(unittest.TestCase):
  def test_radar_only_caps_only_after_bridge_expires(self):
    auth = PlannerAssist(cp(), Params(int(Mode.ASSIST)))
    sm = FakePlannerSM(prob=0.9)
    self.assertFalse(auth.update(sm))
    self.assertEqual(auth.limit_mpc(-4.0), -4.0)

    sm = FakePlannerSM(prob=0.0)
    for _ in range(int(BRIDGE_S / 0.05)):
      limited = auth.update(sm)
      self.assertFalse(limited)
      self.assertEqual(auth.limit_mpc(-4.0), -4.0)

    self.assertTrue(auth.update(sm))
    self.assertEqual(auth.limit_mpc(-4.0), RADAR_ONLY_A_MIN)
    self.assertFalse(auth.fcw_allowed)

  def test_unmatched_radar_only_is_limited_and_vision_never_limited(self):
    auth = PlannerAssist(cp(), Params(int(Mode.ASSIST)))
    self.assertTrue(auth.update(FakePlannerSM(prob=0.0)))
    self.assertEqual(auth.limit_mpc(-2.0), RADAR_ONLY_A_MIN)
    self.assertFalse(auth.update(FakePlannerSM(radar=False)))
    self.assertEqual(auth.limit_mpc(-2.0), -2.0)
    self.assertTrue(auth.fcw_allowed)

  def test_mode_parsing_and_offroad_only_setting(self):
    p = Params("1")
    self.assertEqual(read_mode(p), StatusMode.SHADOW)
    p.mode = "bad"
    self.assertEqual(read_mode(p), StatusMode.OFF)
    p.mode = "0"
    self.assertFalse(self._set(p, 1))
    p.values["IsOffroad"] = True
    self.assertTrue(self._set(p, 2))
    self.assertEqual(p.values["A1mLeadStatusMode"], 2)

  @staticmethod
  def _set(params, index):
    from openpilot.a1m.radar_assist.mode import set_mode

    return set_mode(params, index)

  def test_disabled_for_other_cars_and_stock_longitudinal(self):
    other = cp()
    other.carFingerprint = "VOLKSWAGEN_ID4_MK2"
    self.assertFalse(RadarAssist(other, Params(int(Mode.ASSIST))).enabled)
    stock = cp()
    stock.openpilotLongitudinalControl = False
    self.assertFalse(PlannerAssist(stock, Params(int(Mode.ASSIST))).enabled)


class _Mpc:
  def __init__(self):
    self.v_solution = np.full(13, 20.0)
    self.a_solution = np.zeros(13)
    self.j_solution = np.zeros(12)
    self.source = LongitudinalPlanSource.lead0
    self.crash_cnt = 3
    self.solve_time = 0.001

  def set_weights(self, *args, **kwargs):
    pass

  def set_cur_state(self, *args, **kwargs):
    pass

  def update(self, *args, **kwargs):
    pass


class _Filter:
  def __init__(self):
    self.x = 0.0

  def update(self, value):
    self.x = float(value)
    return self.x


def planner_sm(radar=True, prob=0.0, e2e=-3.0):
  lead = SimpleNamespace(present=True, radar=radar, modelProb=prob, radarTrackId=7)
  return {
    "carState": SimpleNamespace(vEgo=20.0, aEgo=0.0, vCruise=100.0, standstill=False),
    "selfdriveState": SimpleNamespace(personality=0),
    "controlsState": SimpleNamespace(forceDecel=False, longControlState=LongCtrlState.pid),
    "radarState": SimpleNamespace(leadOne=lead),
    "vehicleParameters": SimpleNamespace(roll=0.0),
    "modelV2": SimpleNamespace(
      action=SimpleNamespace(desiredAcceleration=e2e, shouldStop=True),
    ),
  }


class _PlannerSM:
  def __init__(self, radar=True, prob=0.0, e2e=-3.0):
    self.data = planner_sm(radar, prob, e2e)

  def __getitem__(self, key):
    return self.data[key]


class TestPlannerIntegration(unittest.TestCase):
  def test_stock_planner_keeps_braking_stop_and_fcw_despite_legacy_assist(self):
    planner = object.__new__(LongitudinalPlanner)
    planner.CP = cp()
    planner.mpc = _Mpc()
    planner.fcw = False
    planner.dt = 0.05
    planner.accel_boost = SimpleNamespace(update=lambda sm, e2e, curve: float(e2e))
    planner.curve_speed = SimpleNamespace(update=lambda model, roll: 0.0, reset=lambda: None)
    planner.v_desired_filter = _Filter()
    planner.factory_brake = planner.bend_speed = None
    planner.a_cruise = 0.0
    planner.output_a_target = 0.0
    planner.output_should_stop = False
    planner.v_desired_trajectory = np.zeros(16)
    planner.a_desired_trajectory = np.zeros(16)
    planner.j_desired_trajectory = np.zeros(15)
    planner.assist = PlannerAssist(cp(), Params(int(Mode.ASSIST)))

    sm = _PlannerSM(radar=True, prob=0.0, e2e=1.0)
    with (
      patch("openpilot.selfdrive.controls.lib.longitudinal_planner.get_accel_from_plan", return_value=-4.0),
      patch("openpilot.selfdrive.controls.lib.longitudinal_planner.should_stop", return_value=True),
      patch("openpilot.selfdrive.controls.lib.longitudinal_planner.get_cruise_accel", return_value=1.0),
    ):
      planner.update(sm)
    self.assertEqual(planner.output_a_target, -3.5)
    self.assertTrue(planner.fcw)
    self.assertTrue(planner.output_should_stop)

    planner.assist = PlannerAssist(cp(), Params(int(Mode.ASSIST)))
    sm = _PlannerSM(radar=True, prob=0.0, e2e=-3.0)
    with (
      patch("openpilot.selfdrive.controls.lib.longitudinal_planner.get_accel_from_plan", return_value=-4.0),
      patch("openpilot.selfdrive.controls.lib.longitudinal_planner.should_stop", return_value=True),
      patch("openpilot.selfdrive.controls.lib.longitudinal_planner.get_cruise_accel", return_value=1.0),
    ):
      planner.update(sm)
    self.assertEqual(planner.output_a_target, -3.5)
    self.assertTrue(planner.fcw)


if __name__ == "__main__":
  unittest.main()
