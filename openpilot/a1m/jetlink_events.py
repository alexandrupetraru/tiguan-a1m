"""Jetlink model-switch notifications. Stock selfdrived handles service and localization faults."""

from __future__ import annotations

import openpilot.cereal.messaging as messaging
from openpilot.a1m import jetlink_adapter
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import Events, EventName


class JetlinkEvents:
  def __init__(self):
    self.swap = jetlink_adapter.swap_events(DT_CTRL)
    self.link_lost = False
    self.no_entry = False

  def update(self, sm: messaging.SubMaster, in_control: bool, events: Events) -> None:
    self.link_lost = self.no_entry = False
    if self.swap is None:
      return

    fresh = sm.seen["modelV2"] and sm.alive["modelV2"] and sm.valid["modelV2"]
    # SwapEvents interprets big=False as a handback even with fresh=False.
    # Preserve the last confirmed state until a usable model message arrives.
    if not fresh:
      return
    flags = self.swap.update(fresh, sm["modelV2"].big, in_control)
    self.link_lost, self.no_entry = flags.link_lost, flags.no_entry

    if flags.offer:
      events.add(EventName.bigModelAvailable)
    if flags.link_lost:
      events.add(EventName.bigModelLinkLost)
    if flags.no_entry:
      events.add(EventName.bigModelLoading)
    if flags.chime:
      events.add(EventName.bigModelReady)
