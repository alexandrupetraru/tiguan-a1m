"""Offroad preferences. None of these options enables vehicle controls."""
import os
from pathlib import Path

MAPBOX_TOKEN_FILE = "/data/mapbox_token"


def mapbox_token() -> str:
  token = os.environ.get("MAPBOX_TOKEN", "").strip()
  if token:
    return token
  try:
    return Path(MAPBOX_TOKEN_FILE).read_text(encoding="utf-8").strip()
  except OSError:
    return ""


def navigation_capable():
  # v1.0 navd can route directly using a configured provider. Never assume comma server entitlement.
  return bool(mapbox_token())


def set_link(params, index):
  if index not in (0, 1, 2) or not params.get_bool("IsOffroad"):
    return False
  if index:
    params.put_bool("AdbEnabled", False, block=True)
  params.put("JetlinkLink", index, block=True)
  return True


def set_radar_assist_mode(params, index):
  from openpilot.a1m.radar_assist import set_mode
  return set_mode(params, index)
