"""Offline gate for a redacted inventory. This tool cannot access or modify a device."""
import argparse
import json
from pathlib import Path

REQUIRED_AGNOS = "20.8"
CHECKS = ("camera_timing", "driver_monitoring", "usb_roles", "power", "thermal", "gps", "ignition",
          "can_fd", "panda_compatibility", "recovery_test")


def blockers(inventory):
  reasons = []
  if inventory.get("device") != "tizi" or inventory.get("panda") != "tres":
    reasons.append("Unverified device or panda")
  if inventory.get("agnos") != REQUIRED_AGNOS:
    reasons.append("AGNOS mismatch or unknown version. Do not start the upstream updater")
  if inventory.get("road_sensor") != "ox03c10":
    reasons.append("Unknown road sensor")
  reasons.extend(name for name in CHECKS if inventory.get(name) is not True)
  # A signed-off deployment is a separate change. Passing inventory alone cannot promote a build.
  return reasons + ["Development checkout. Live install and controls are blocked"]


if __name__ == "__main__":
  parser = argparse.ArgumentParser()
  parser.add_argument("inventory", type=Path)
  print(json.dumps(blockers(json.loads(parser.parse_args().inventory.read_text())), indent=2))
  raise SystemExit(2)
