import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.tiguan import EXT_SIGNATURES, PROFILE_SIGNATURES, apply_manual_profile
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.selfdrived.events import ET, AudibleAlert, EventName
from openpilot.selfdrive.selfdrived.state import State, StateMachine
from tools.a1m.validation.active_replay import MODEL, ReplayState, make_control


class TestActiveReplay(unittest.TestCase):
  def setUp(self):
    fp = gen_empty_fingerprint()
    fp[0].update(PROFILE_SIGNATURES)
    fp[2].update(EXT_SIGNATURES)
    self.cp = CarInterface.get_params(MODEL, fp, [], True, False, False)
    self.assertTrue(apply_manual_profile(self.cp, 2, True))
    self.ci = CarInterface(self.cp)
    self.vm = VehicleModel(self.cp)
    self.lat = LatControlCurvature(self.cp, self.ci, DT_CTRL)
    self.long = LongControl(self.cp)
    self.cs = structs.CarState(canValid=True, vEgo=12., vEgoRaw=12.)
    self.cs.cruiseState.available = True
    self.replay = ReplayState()
    self.replay.selfdrive_enabled = self.replay.selfdrive_active = True
    self.replay.plan_accel = 0.4

  def tick(self):
    self.replay.time += int(DT_CTRL * 1e9)
    self.replay.selfdrive_time = self.replay.plan_time = self.replay.time
    return make_control(self.cp, self.ci, self.vm, self.lat, self.long, self.cs, self.replay, "recorded", True)

  def test_driver_torque_does_not_cycle_lateral_control(self):
    for pressed in (False, True, True, False):
      self.cs.steeringPressed = pressed
      self.cs.steeringTorque = 150. if pressed else 0.
      self.assertTrue(self.tick().latActive)
    self.cs.steerFaultTemporary = True
    self.assertFalse(self.tick().latActive)
    self.cs.steerFaultTemporary = False
    self.replay.selfdrive_active = False
    self.assertFalse(self.tick().latActive)

  def test_tiguan_fault_disables_both_axes_and_blocks_resume(self):
    # Drive 129: the driver took over one tick after the rack faulted.
    packer = CANPacker(self.ci.can_parsers[Bus.pt].dbc_name)
    car_events = CarEvents(self.cp)
    machine = StateMachine()
    machine.state = State.enabled
    self.cs.gearShifter = structs.CarState.GearShifter.drive
    self.cs.cruiseState.enabled = True
    cc = self.tick()
    for frame, status in enumerate((4, 2, 2, 6, 6, 6, 2)):
      previous = self.cs.as_reader()
      self.cs = previous.as_builder()
      qfk = packer.make_can_msg("QFK_01", 0, {"LatCon_HCA_Status": status})
      parsed = self.ci.update([(self.replay.time, [qfk])])
      self.cs.steerFaultTemporary = parsed.steerFaultTemporary
      self.cs.steerFaultPermanent = parsed.steerFaultPermanent
      self.cs.steeringPressed = frame in (4, 5)
      self.cs.buttonEnable = frame >= 5
      events = car_events.update(self.cs, previous, cc)
      self.replay.selfdrive_enabled, self.replay.selfdrive_active = machine.update(events)
      cc = self.tick()
      self.assertEqual((cc.enabled, cc.latActive, cc.longActive), (frame < 3,) * 3)
      if frame == 3:
        self.assertIn(EventName.steerUnavailable, events.names)
        alert, = events.create_alerts([ET.IMMEDIATE_DISABLE])
        self.assertEqual(alert.audible_alert, AudibleAlert.warningImmediateSystem)
      if self.cs.buttonEnable:
        self.assertIn(ET.NO_ENTRY, machine.current_alert_types)

  def test_long_state_precedes_current_acceleration(self):
    self.assertEqual(self.tick().actuators.longControlState, LongCtrlState.off)
    self.replay.plan_stop = True
    stopping = self.tick()
    self.assertEqual(stopping.actuators.longControlState, LongCtrlState.pid)
    self.assertLess(stopping.actuators.accel, 0.)
    self.replay.plan_stop = False
    resuming = self.tick()
    self.assertEqual(resuming.actuators.longControlState, LongCtrlState.stopping)
    self.assertGreater(resuming.actuators.accel, 0.)
    self.cs.gasPressed = True
    override = self.tick()
    self.assertFalse(override.longActive)
    self.assertEqual(override.actuators.longControlState, LongCtrlState.pid)
    self.assertEqual(override.actuators.accel, 0.)
    self.assertEqual(self.tick().actuators.longControlState, LongCtrlState.off)
