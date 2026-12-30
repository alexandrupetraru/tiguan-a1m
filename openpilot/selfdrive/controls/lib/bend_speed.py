"""Slows down for bends, as one more candidate for the planner that can only lower the acceleration.

The steering rack of the Tiguan Mk3 releases once a second and has to take over again. In one of 41 releases with
2.5 m/s^2 or more of lateral acceleration it latched a fault, against one of 28,482 below that. The path of the model
shows bends early enough to stay under it: 3 s ahead it had at least 60 % of the real curvature in 95 % of 76 bends.
"""
import numpy as np

from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.volkswagen.values import CAR
from openpilot.common.realtime import DT_MDL

PARAM = "A1mBendMode"
LATERAL_ACCEL = {1: 1.9, 2: 2.0}   # m/s^2 for Normal and Aggressive
LATERAL_ACCEL_WARNING = 2.5        # m/s^2, where the rack is no longer trusted

LOOK_AHEAD = 5.        # s at the current speed
FAR = (2., 6.)         # s, the model sees less of a bend the further away it is
FAR_MARGIN = 0.3       # so its curvature is raised by up to this fraction
IN_BEND = 0.6          # s, closer than this the speed itself is controlled
BEND_GAIN = 1.2        # 1/s
BEND_BRAKE = 2.        # m/s^2
APPROACH_GAIN = 1.6    # 1/s, no hard braking for a small excess shortly before the bend
MAX_BRAKE = 2.5        # m/s^2
START, END = 0.3, 0.05 # m/s^2 of needed braking. Below the first the car only stops accelerating
RESPONSE = 0.35        # s until the car follows
MIN_ROOM = 2.          # m
MIN_SPEED = 3.         # m/s
APPLY_JERK = 2.5       # m/s^3
RELEASE_JERK = 1.      # m/s^3, hides the flicker of the model while braking is still needed
DONE_JERK = 3.         # m/s^3 off the brakes once it is not, so that the car does not become slower than the bend needs


def bend_mode(CP, params) -> int:
  """0 off, 1 Normal, 2 Aggressive."""
  mode = params.get(PARAM) or 0
  return mode if CP.carFingerprint == CAR.VOLKSWAGEN_TIGUAN_MK3 and mode in LATERAL_ACCEL else 0


def path_curvature(model) -> tuple[np.ndarray, np.ndarray]:
  """Distance along the planned path and its absolute curvature there."""
  t, v, yaw_rate = (np.array(x, dtype=float) for x in (model.position.t, model.velocity.x, model.orientationRate.z))
  if not len(t) or not len(t) == len(v) == len(yaw_rate):
    return np.zeros(0), np.zeros(0)
  distance = np.concatenate(([0.], np.cumsum(np.diff(t) * (v[1:] + v[:-1]) / 2.)))
  return distance, np.abs(yaw_rate) / np.maximum(v, 1.)


def needed_accel(v_ego: float, distance: np.ndarray, curvature: np.ndarray, lateral_accel: float, accel: float = 0.) -> float:
  """The highest constant acceleration that keeps every point of the path at or below lateral_accel.

  accel is what the car has been asked for already. It still changes the speed until a new request takes effect.
  """
  time = distance / max(v_ego, 1.)
  ahead = time <= LOOK_AHEAD
  if not ahead.any():
    return ACCEL_MAX
  time, distance, curvature = time[ahead], distance[ahead], curvature[ahead]
  curvature = curvature * (1. + FAR_MARGIN * np.clip((time - FAR[0]) / (FAR[1] - FAR[0]), 0., 1.))
  speed = np.sqrt(lateral_accel / np.maximum(curvature, 1e-4))
  v_next = max(v_ego + accel * RESPONSE, 0.)
  approach = (speed ** 2 - v_next ** 2) / (2. * np.maximum(distance - v_ego * RESPONSE, MIN_ROOM))
  approach = np.where(v_next > speed, np.maximum(approach, -APPROACH_GAIN * (v_next - speed)), approach)
  inside = np.maximum(BEND_GAIN * (speed - v_ego), -BEND_BRAKE)
  return float(np.min(np.where(time < IN_BEND, inside, approach)))


class BendSpeed:
  def __init__(self, lateral_accel: float, dt: float = DT_MDL):
    self.lateral_accel = lateral_accel
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.braking = False
    self.accel = ACCEL_MAX

  def update(self, distance: np.ndarray, curvature: np.ndarray, v_ego: float, gas_pressed: bool, a_target: float) -> float | None:
    if v_ego < MIN_SPEED or gas_pressed:
      self.reset()
      return None

    needed = needed_accel(v_ego, distance, curvature, self.lateral_accel, a_target)
    self.braking = needed < -(END if self.braking else START)
    target = float(np.clip(needed if self.braking or needed > 0. else 0., -MAX_BRAKE, ACCEL_MAX))
    if target < self.accel:
      # Continue from what the car is doing already
      self.accel = max(target, min(self.accel, a_target) - APPLY_JERK * self.dt)
    else:
      jerk = DONE_JERK if needed >= 0. and self.accel < 0. else RELEASE_JERK
      self.accel = min(target, self.accel + jerk * self.dt)
    return self.accel
