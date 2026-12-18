import time
from opendbc.car import structs
from openpilot.a1m import jetlink_adapter as link
from openpilot.a1m.integration.settings import navigation_capable, set_link
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import multiple_button_item, toggle_item, text_item
from openpilot.system.ui.widgets.scroller_tici import Scroller


class A1mLayout(Widget):
  def __init__(self):
    super().__init__()
    p = ui_state.params
    self.next_status = 0.
    self.status = ''
    self.vehicle = multiple_button_item(lambda: tr("Vehicle"),
                                        lambda: tr("Select manually when the car cannot be identified."),
                                        [lambda: tr("Auto"), "Tiguan Mk3"], 0, 280,
                                        callback=lambda i: self.write("A1mVehicle", i))
    self.link = multiple_button_item("Jetlink", lambda: tr("External inference in passive mode. USB and iOS turn off ADB."),
                                     [lambda: tr("Off"), "USB", "iPhone / iPad"], 0, 280, callback=lambda i: set_link(p, i))
    self.harness = multiple_button_item(lambda: tr("Tiguan harness"),
                                        lambda: tr("Gateway enables controls; Camera is receive only. Takes effect at next start."),
                                        [lambda: tr("Auto"), lambda: tr("Camera"), "Gateway"], 0, 228,
                                        callback=lambda i: self.write("A1mHarness", i))
    for item in (self.link, self.vehicle, self.harness):
      item.action_item.set_enabled(ui_state.is_offroad)
    self.charge = toggle_item(lambda: tr("Charge phone"), initial_state=p.get_bool("JetlinkChargePhone"),
                              callback=lambda value: self.write("JetlinkChargePhone", value),
                              enabled=lambda: ui_state.is_offroad() and link.charge_phone_applies())
    self.nav = toggle_item(lambda: tr("Navigation (alpha)"),
                           lambda: tr("Requires Mapbox credentials and GPS. Routing shares your location and destination with Mapbox."),
                           initial_state=p.get_bool("A1mNavigation"), callback=lambda value: self.write("A1mNavigation", value),
                           enabled=lambda: ui_state.is_offroad() and (navigation_capable() or p.get_bool("A1mNavigation")))
    self._scroller = Scroller([self.vehicle, self.harness, text_item(lambda: tr("Control mode"), lambda: self._mode_text()),
                               self.link,
                               text_item(lambda: tr("Link status"), lambda: self.status), self.charge, self.nav],
                              line_separator=True, spacing=0)

  @staticmethod
  def write(key, value):
    if ui_state.is_offroad() and ui_state.params.get_bool("IsOffroad"):
      ui_state.params.put(key, value, block=True)

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self.next_status = 0.

  def _render(self, rect):
    if time.monotonic() >= self.next_status:
      self.next_status = time.monotonic() + 1
      mode = link.link_mode()
      if mode == 'wifi':
        self.link.action_item.selected_button = -1
      else:
        self.link.action_item.set_selected_button(link.MODES.index(mode))
      self.vehicle.action_item.set_selected_button(ui_state.params.get("A1mVehicle") or 0)
      self.harness.action_item.set_selected_button(ui_state.params.get("A1mHarness") or 0)
      info = link.status() if mode != 'off' else None
      if mode == 'off':
        self.status = tr("Off")
      elif info is None or info.reason:
        self.status = tr("Unavailable")
      else:
        self.status = mode.upper() + " - " + (tr("Ready") if info.ready and info.present else tr("Waiting"))
    self._scroller.render(rect)

  def _mode_text(self):
    harness = ui_state.params.get("A1mHarness") or 0
    vehicle = ui_state.params.get("A1mVehicle") or 0
    if harness == 2:
      if vehicle != 1:
        return tr("Select Tiguan Mk3 for gateway controls")
      cp = getattr(ui_state, "CP", None)
      runtime_active = (cp is not None and not cp.passive and not cp.dashcamOnly and
                        cp.carFingerprint == "VOLKSWAGEN_TIGUAN_MK3" and
                        any(cfg.safetyModel == structs.CarParams.SafetyModel.volkswagenMqbEvo for cfg in cp.safetyConfigs) and
                        ui_state.params.get_bool("OpenpilotEnabledToggle"))
      if runtime_active:
        return tr("Gateway: controls active")
      return tr("Gateway selected (restart required)")
    if harness == 1:
      return tr("Camera: receive only")
    return tr("Passive only")
