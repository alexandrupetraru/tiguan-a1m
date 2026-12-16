"""Offroad preferences. None of these options enables vehicle controls."""
import os


def navigation_capable():
  # v1.0 navd can route directly using a configured provider. Never assume comma server entitlement.
  return bool(os.environ.get("MAPBOX_TOKEN", "").strip())


def set_link(params, index):
  if index not in (0, 1, 2) or not params.get_bool("IsOffroad"):
    return False
  if index:
    params.put_bool("AdbEnabled", False, block=True)
  params.put("JetlinkLink", index, block=True)
  return True
