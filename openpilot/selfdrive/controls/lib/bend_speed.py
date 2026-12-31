"""Slows down for bends, as one more candidate for the planner that can only lower the acceleration.

The steering rack of the Tiguan Mk3 releases once a second and has to take over again. In one of 41 releases with
2.5 m/s^2 or more of lateral acceleration it latched a fault, against one of 28,482 below that. The path of the model
shows bends early enough to stay under it: 3 s ahead it had at least 60 % of the real curvature in 95 % of 76 bends.

The curvature that the model gives for one place of the road flickers by a few percent from frame to frame. A long bend
is driven right at the limit, so a car that follows the flicker brakes and speeds up all the time (drive 133). It is
therefore averaged for each place of the road, and small differences of the speed are settled slowly.
"""
import numpy as np

from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.volkswagen.values import CAR
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_CURVATURE

PARAM = "A1mBendMode"
LATERAL_ACCEL = {1: 1.9, 2: 2.0}   # m/s^2 for Normal and Aggressive
LATERAL_ACCEL_WARNING = 2.5        # m/s^2, where the rack is no longer trusted

ROAD = np.arange(0., 250.) # m ahead of the car
AVERAGE = 0.5          # s, for the curvature of each place of the road
SURPRISE = 0.15, 5e-4  # fraction and 1/m, a place that is this much tighter or wider than known
BELIEVE = 0.05         # s, is believed almost at once

LOOK_AHEAD = 5.        # s at the current speed
FAR = (0.5, 6.)        # s, the model sees less of a bend the further away it is
FAR_MARGIN = 0.25      # so its curvature is raised by up to this fraction
SETTLE = 0.6           # s, for a small excess of speed
SETTLE_UP = 3.         # s, for a small reserve. Slower, or the car would have to brake again in the same bend
RESPONSE = 0.35        # s until the car follows a request
MAX_BRAKE = 2.5        # m/s^2
MIN_SPEED = 3.         # m/s
SMOOTH = 0.3           # s
APPLY_JERK = 2.5       # m/s^3
RELEASE_JERK = 3.      # m/s^3, off the brakes, so that they are not applied longer than a bend needs
SPEED_UP_JERK = 1.5    # m/s^3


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
  # Done a little before the bend. In it and right before it no room is left, but a small difference gets some time to settle.
  room = np.maximum(distance - 2. * RESPONSE * v_ego, max(v_ego, 1.) * np.where(speed < v_next, SETTLE, SETTLE_UP))
  return float(np.min((speed ** 2 - v_next ** 2) / (2. * room)))


class BendSpeed:
  def __init__(self, lateral_accel: float, dt: float = DT_MDL):
    self.lateral_accel = lateral_accel
    self.dt = dt
    self.road: np.ndarray | None = None  # curvature at ROAD
    self.reset()

  def reset(self) -> None:
    self.accel = ACCEL_MAX  # the road stays known

  def look(self, distance: np.ndarray, curvature: np.ndarray, moved: float) -> None:
    seen = np.minimum(np.interp(ROAD, distance, curvature), MAX_CURVATURE) if len(distance) else np.array([np.nan])
    if not np.isfinite(seen).all():
      self.road = None
    elif self.road is None:
      self.road = seen
    else:
      known = np.interp(ROAD + moved, ROAD, self.road)
      surprise = np.abs(seen - known) > SURPRISE[0] * known + SURPRISE[1]
      self.road = known + (seen - known) * self.dt / (np.where(surprise, BELIEVE, AVERAGE) + self.dt)

  def update(self, distance: np.ndarray, curvature: np.ndarray, v_ego: float, gas_pressed: bool, a_target: float) -> float | None:
    self.look(distance, curvature, v_ego * self.dt)
    if v_ego < MIN_SPEED or gas_pressed:
      self.reset()
      return None

    needed = needed_accel(v_ego, ROAD, self.road, self.lateral_accel, a_target) if self.road is not None else ACCEL_MAX
    target = float(np.clip(needed, -MAX_BRAKE, ACCEL_MAX))
    if target < self.accel:
      # Continue from what the car is doing already
      self.accel = min(self.accel, max(a_target, target))
    step = (target - self.accel) * self.dt / (SMOOTH + self.dt)
    up = RELEASE_JERK if self.accel < 0. else SPEED_UP_JERK
    self.accel += float(np.clip(step, -APPLY_JERK * self.dt, up * self.dt))
    return self.accel
