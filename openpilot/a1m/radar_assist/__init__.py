"""A1M Tiguan radar assist built around the factory ACC_19 target range."""

from openpilot.a1m.radar_assist.authority import BRIDGE_S, PlannerAssist, RADAR_ONLY_A_MIN
from openpilot.a1m.radar_assist.fusion import RadarAssist
from openpilot.a1m.radar_assist.mode import (
  KEY,
  Mode,
  enabled_for,
  input_services,
  make_planner_assist,
  make_radar_assist,
  output_services,
  read_mode,
  set_mode,
  should_run,
)

__all__ = (
  "BRIDGE_S",
  "KEY",
  "RADAR_ONLY_A_MIN",
  "Mode",
  "PlannerAssist",
  "RadarAssist",
  "enabled_for",
  "input_services",
  "make_planner_assist",
  "make_radar_assist",
  "output_services",
  "read_mode",
  "set_mode",
  "should_run",
)
