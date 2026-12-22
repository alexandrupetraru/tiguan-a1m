"""Historical Assist mode decoding for route replay only."""
from enum import IntEnum

from openpilot.common.params import Params
from openpilot.a1m.radar_assist.mode import enabled_for as enabled_for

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
