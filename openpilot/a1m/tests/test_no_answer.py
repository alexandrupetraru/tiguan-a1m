"""A start at which the car does not answer: openpilot stays off, says why, and keeps the owner's settings."""
from opendbc.car import gen_empty_fingerprint
from opendbc.car.structs import car
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.tiguan import apply_manual_profile, stay_passive
from opendbc.car.volkswagen.values import CAR, VolkswagenFlags
from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, Events, car_not_answering
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

EventName = log.OnroadEvent.EventName


def car_params(answers):
  cp = CarInterface.get_params(CAR.VOLKSWAGEN_TIGUAN_MK3, gen_empty_fingerprint(), [], True, False, False)
  apply_manual_profile(cp, 2, True, radar=True)
  if not answers:
    stay_passive(cp)
  return messaging.log_from_bytes(cp.to_bytes(), car.CarParams)


def shown(sd, frame=0):
  """What the driver reads right after the start."""
  events = Events()
  for event in (sd.startup_event, *sd.events.static_events):
    if event is not None:
      events.add(event)
  manager = AlertManager()
  manager.add_many(frame, events.create_alerts([ET.PERMANENT], [sd.CP, None, sd.sm, True, 0, log.LongitudinalPersonality.standard]))
  manager.process_alerts(frame, set())
  return manager.current_alert


class TestNoAnswer(OpenpilotTestCase):
  def test_the_driver_is_told_why(self):
    sd = SelfdriveD(car_params(answers=False))
    self.assertTrue(sd.CP.passive)
    self.assertEqual(sd.events.static_events, [EventName.dashcamMode])
    alert = shown(sd)
    self.assertIn("Car Not Responding", alert.alert_text_1)
    self.assertIn("Restart the car", alert.alert_text_2)

  def test_the_setting_for_autospeed_survives(self):
    for answers in (False, True):
      with self.subTest(answers=answers):
        Params().put_bool("AlphaLongitudinalEnabled", True, block=True)
        SelfdriveD(car_params(answers))
        self.assertTrue(Params().get_bool("AlphaLongitudinalEnabled"))

  def test_an_answering_car_starts_as_before(self):
    sd = SelfdriveD(car_params(answers=True))
    self.assertFalse(sd.CP.passive or car_not_answering(sd.CP))
    self.assertEqual(sd.events.static_events, [])
    self.assertIn(sd.startup_event, (EventName.startup, EventName.startupMaster))

  def test_other_passive_cars_still_say_dashcam_mode(self):
    for brand, flags in (("volkswagen", 0), ("toyota", int(VolkswagenFlags.NO_ANSWER))):  # flags differ between brands
      with self.subTest(brand):
        cp = car.CarParams.new_message(brand=brand, flags=flags, passive=True, dashcamOnly=True, carFingerprint=CAR.VOLKSWAGEN_TIGUAN_MK3)
        sd = SelfdriveD(cp.as_reader())
        self.assertEqual(sd.startup_event, EventName.startupNoControl)
        self.assertEqual(shown(sd).alert_text_1.lower(), "dashcam mode")
