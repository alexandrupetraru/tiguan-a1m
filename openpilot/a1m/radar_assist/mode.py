"""Offroad selection for passive logging and display, independent of the legacy Assist key."""

from enum import IntEnum

from openpilot.common.params import Params
from opendbc.car.volkswagen.values import NetworkLocation, VolkswagenFlags

KEY = "A1mLeadStatusMode"


class Mode(IntEnum):
  OFF = 0
  SHADOW = 1
  DISPLAY = 2
  DISPLAY_VW = 3


def _parse_mode(raw) -> Mode:
  try:
    if isinstance(raw, (bytes, bytearray)):
      raw = raw.decode("utf-8")
    return Mode(int(raw))
  except (TypeError, ValueError, OverflowError):
    return Mode.OFF


def read_mode(params: Params | None = None) -> Mode:
  try:
    return _parse_mode((params if params is not None else Params()).get(KEY))
  except (ValueError, OverflowError):
    return Mode.OFF


def enabled_for(CP) -> bool:
  """Tiguan Mk3 gateway with openpilot longitudinal and the factory radar still enabled."""
  return (
    str(getattr(CP, "carFingerprint", "")) == "VOLKSWAGEN_TIGUAN_MK3"
    and getattr(CP, "networkLocation", None) == NetworkLocation.gateway
    and bool(getattr(CP, "flags", 0) & VolkswagenFlags.MQB_EVO_GEN2)
    and bool(getattr(CP, "openpilotLongitudinalControl", False))
    and not (getattr(CP, "passive", False) or getattr(CP, "dashcamOnly", False))
  )


def should_run(started: bool, params: Params, CP) -> bool:
  return bool(started and enabled_for(CP) and read_mode(params) != Mode.OFF)


def set_mode(params: Params, index: int) -> bool:
  if index not in tuple(int(m) for m in Mode) or not params.get_bool("IsOffroad"):
    return False
  params.put(KEY, int(index), block=True)
  return True
