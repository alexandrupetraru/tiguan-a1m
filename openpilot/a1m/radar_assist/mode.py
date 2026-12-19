"""Radar-assist mode and the small process/service gates used by upstream hooks."""

from enum import IntEnum

from openpilot.common.params import Params
from opendbc.car.volkswagen.values import VolkswagenFlags

KEY = "A1mRadarAssistMode"


class Mode(IntEnum):
  OFF = 0
  SHADOW = 1
  ASSIST = 2


def _parse_mode(raw) -> Mode:
  try:
    if isinstance(raw, (bytes, bytearray)):
      raw = raw.decode("utf-8")
    return Mode(int(raw))
  except (TypeError, ValueError):
    return Mode.OFF


def read_mode(params: Params | None = None) -> Mode:
  return _parse_mode((params or Params()).get(KEY))


def enabled_for(CP) -> bool:
  """Tiguan Mk3 gateway with openpilot longitudinal and the factory radar still enabled."""
  return (
    str(getattr(CP, "carFingerprint", "")) == "VOLKSWAGEN_TIGUAN_MK3"
    and bool(getattr(CP, "flags", 0) & VolkswagenFlags.MQB_EVO_GEN2)
    and bool(getattr(CP, "openpilotLongitudinalControl", False))
  )


def should_run(started: bool, params: Params, CP) -> bool:
  return bool(started and enabled_for(CP) and read_mode(params) != Mode.OFF)


def set_mode(params: Params, index: int) -> bool:
  if index not in tuple(int(m) for m in Mode) or not params.get_bool("IsOffroad"):
    return False
  params.put(KEY, int(index), block=True)
  return True


def input_services(CP, params: Params | None = None) -> list[str]:
  p = params or Params()
  return ["customReserved0"] if enabled_for(CP) and read_mode(p) != Mode.OFF else []


def output_services(CP, params: Params | None = None) -> list[str]:
  p = params or Params()
  return ["customReserved1"] if enabled_for(CP) and read_mode(p) != Mode.OFF else []


def make_radar_assist(CP, params: Params | None = None):
  from openpilot.a1m.radar_assist.fusion import RadarAssist

  return RadarAssist(CP, params=params)


def make_planner_assist(CP, params: Params | None = None):
  from openpilot.a1m.radar_assist.authority import PlannerAssist

  p = params or Params()
  if not enabled_for(CP) or read_mode(p) != Mode.ASSIST:
    return None
  return PlannerAssist(CP, params=p)
