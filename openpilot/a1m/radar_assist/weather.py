"""Shared weather qualification for radar-only assistance."""

import math

RAIN_HOLD_S = 60.0


class WeatherTracker:
  def __init__(self):
    self.last_wiper_t = -math.inf
    self.rear_fog = False
    self.wipers = False

  def update(self, t: float, fog_fresh: bool, fog_active: bool, wiper_fresh: bool, wiper_active: bool) -> tuple[bool, bool]:
    self.rear_fog = bool(fog_fresh and fog_active)
    if wiper_fresh and wiper_active:
      self.last_wiper_t = t
    self.wipers = t - self.last_wiper_t <= RAIN_HOLD_S
    return self.rear_fog, self.wipers

  def reset(self) -> None:
    self.last_wiper_t = -math.inf
    self.rear_fog = False
    self.wipers = False
