"""Braking that the car's own ACC asks for, as one more candidate for the planner.

The Tiguan's radar measures the speed of a vehicle directly, and its ACC keeps calculating while openpilot drives.
openpilot only receives the distance and needs about half a second for the speed of a new vehicle.

The request depends on the distance that is set in the car. Over 566 minutes it follows
  GAP_GAIN * (distance - gap) / v_ego + 0.23 * relative speed
within 0.3 m/s^2, for all five levels. That is enough to convert it to the distance that is set in openpilot.
"""
import numpy as np

from opendbc.car.interfaces import ACCEL_MIN
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW

GAP_GAIN = 0.67              # m/s^2 per second of distance
GAP_LIMITS = (-2., 0.5)      # s, no further effect beyond
MIN_SPEED = 3.               # m/s, stopping and pulling away are left to openpilot
APPLY_JERK = 3.              # m/s^3
RELEASE_JERK = 1.5           # m/s^3


def convert(accel: float, distance: float, gap: float, v_ego: float, personality) -> float:
  """The same request with openpilot's following distance. Never harder than the original."""
  own_gap = STOP_DISTANCE + get_T_FOLLOW(personality) * v_ego
  own, factory = (np.clip((distance - g) / v_ego, *GAP_LIMITS) for g in (own_gap, gap))
  return accel + GAP_GAIN * max(float(own - factory), 0.)


class FactoryBrake:
  """Follows confirmed requests with limited jerk. Returns None or braking, never acceleration."""

  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.accel = 0.

  def reset(self) -> None:
    self.accel = 0.

  def update(self, fusion, v_ego: float, gas_pressed: bool, a_target: float, personality) -> float | None:
    if v_ego < MIN_SPEED or gas_pressed:
      self.reset()
      return None

    target = 0.
    if fusion.factoryConfirmed:
      accel = convert(fusion.factoryAccel, fusion.factoryDistance, fusion.factoryGap, v_ego, personality)
      target = float(np.clip(accel, max(fusion.factoryLimit, ACCEL_MIN), 0.))

    if target < self.accel:
      # Continue from the braking that is already under way
      self.accel = max(target, min(self.accel, a_target) - APPLY_JERK * self.dt)
    else:
      self.accel = min(target, self.accel + RELEASE_JERK * self.dt)
    return self.accel if self.accel < 0. else None
