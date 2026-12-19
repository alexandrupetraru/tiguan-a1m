"""selfdrived events and settling checks for a mid-drive Jetlink model switch."""

from __future__ import annotations

import openpilot.cereal.messaging as messaging
from openpilot.a1m import jetlink_adapter
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import Events, EventName

# A switch can delay modeld and the services computed from its output. Keep
# every other service's health check active during the one-second settling.
SWITCH_SERVICES = frozenset({
  "modelV2",
  "deviceMotion",
  "vehicleParameters",
  "lateralDelay",
  "longitudinalPlan",
  "driverAssistance",
  "lateralTorqueParameters",
})


class JetlinkEvents:
  # The gadget owner is optional: its exit costs the big model, never engagement.
  OPTIONAL_PROCESSES = frozenset({jetlink_adapter.OWNER})

  def __init__(self):
    self.swap = jetlink_adapter.swap_events(DT_CTRL)
    self.link_lost = False
    self.no_entry = False

  @property
  def settling(self) -> bool:
    """Within one second of the big model swapping in or handing back."""
    return self.swap is not None and self.swap.settling

  def comm_ok(self, sm: messaging.SubMaster) -> bool:
    """While settling, hold only the services a model switch can delay."""
    others = [s for s in sm.services if s not in SWITCH_SERVICES]
    return bool(self.settling and others and sm.all_checks(others))

  def update(self, sm: messaging.SubMaster, in_control: bool, events: Events) -> None:
    self.link_lost = self.no_entry = False
    if self.swap is None:
      return

    fresh = sm.seen["modelV2"] and sm.alive["modelV2"] and sm.valid["modelV2"]
    big = bool(sm.alive["modelV2"] and sm.valid["modelV2"] and sm["modelV2"].big)
    flags = self.swap.update(fresh, big, in_control)
    self.link_lost, self.no_entry = flags.link_lost, flags.no_entry

    if flags.offer:
      events.add(EventName.bigModelAvailable)
    if flags.link_lost:
      events.add(EventName.bigModelLinkLost)
    if flags.no_entry:
      events.add(EventName.bigModelLoading)
    if flags.chime:
      events.add(EventName.bigModelReady)
