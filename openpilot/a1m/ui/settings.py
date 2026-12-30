import time
import threading
from opendbc.car import structs
from openpilot.a1m import jetlink_adapter as link
from openpilot.a1m.integration.navigation import clear_destination, destination_text, resolve_destination, set_destination
from openpilot.a1m.integration.settings import navigation_capable, set_link, set_lead_status_mode
from openpilot.a1m.radar_assist import read_mode
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.bend_speed import PARAM as BEND_PARAM
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.confirm_dialog import alert_dialog
from openpilot.system.ui.widgets.keyboard import Keyboard
from openpilot.system.ui.widgets.list_view import button_item, multiple_button_item, toggle_item, text_item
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
    self.link = multiple_button_item("Jetlink", lambda: tr("External inference. Swaps only while disengaged. USB and iOS turn off ADB."),
                                     [lambda: tr("Off"), "USB", "iPhone / iPad"], 0, 280, callback=lambda i: set_link(p, i))
    self.harness = multiple_button_item(lambda: tr("Tiguan harness"),
                                        lambda: tr("Gateway enables controls; Camera is receive only. Takes effect at next start."),
                                        [lambda: tr("Auto"), lambda: tr("Camera"), "Gateway"], 0, 228,
                                        callback=lambda i: self.write("A1mHarness", i))
    self.lead_status = multiple_button_item(
      lambda: tr("Lead status"),
      lambda: tr("Tiguan gateway. A1M shows a lost lead silently and chimes for rapid closing. A1M + VW also requests a dash chime. No added braking."),
      [lambda: tr("Off"), lambda: tr("Log"), "A1M", "A1M + VW"], 0, 256,
      callback=lambda i: set_lead_status_mode(p, i))
    self.radar_fusion = toggle_item(
      lambda: tr("Radar fusion"),
      lambda: tr("Tiguan gateway. AutoSpeed also brakes for the vehicle that the car's radar follows. The radar can only add braking. " +
                 "AutoSpeed cannot be used while the radar is blocked or faulty. Takes effect at next start."),
      initial_state=p.get_bool("A1mRadarFusion"), callback=lambda value: self.write("A1mRadarFusion", value), enabled=ui_state.is_offroad)
    self.bend_mode = multiple_button_item(
      lambda: tr("Slow down for bends"),
      lambda: tr("Hard bends can make the car's steering fail. It happened at 2.6 m/s² of cornering. AutoSpeed slows down before bends to stay below that, " +
                 "and the dashboard warns you if a bend still needs 2.5 or more.") + "<br><br>" +
              tr("Off: no slowdown and no warning. Highest risk in hard bends.") + "<br>" +
              tr("Normal (1.9): often 8 km/h slower in hard bends. Lowest risk, with some margin left.") + "<br>" +
              tr("Aggressive (2.0): slightly faster in bends. Almost no margin, so a bend that tightens can go over the limit.") + "<br><br>" +
              tr("None of them rules out a steering failure. Keep your hands on the wheel. Takes effect at next start."),
      [lambda: tr("Off"), lambda: tr("Normal"), lambda: tr("Aggressive")], p.get(BEND_PARAM) or 0, 280,
      callback=lambda i: self.write(BEND_PARAM, i))
    for item in (self.link, self.vehicle, self.harness, self.lead_status, self.bend_mode):
      item.action_item.set_enabled(ui_state.is_offroad)
    self.charge = toggle_item(lambda: tr("Charge phone"), initial_state=p.get_bool("JetlinkChargePhone"),
                              callback=lambda value: self.write("JetlinkChargePhone", value),
                              enabled=lambda: ui_state.is_offroad() and link.charge_phone_applies())
    self.nav = toggle_item(lambda: tr("Navigation (alpha)"),
                           lambda: tr("Requires /data/mapbox_token or MAPBOX_TOKEN and GPS. Routing shares your location and destination with Mapbox."),
                           initial_state=p.get_bool("A1mNavigation"), callback=lambda value: self.write("A1mNavigation", value),
                           enabled=lambda: ui_state.is_offroad() and (navigation_capable() or p.get_bool("A1mNavigation")))
    self._destination_status = ""
    self._destination_keyboard: Keyboard | None = None
    self.destination = button_item(lambda: tr("Destination"), self._destination_button_text,
                                   self._destination_description, callback=self._edit_destination,
                                   enabled=ui_state.is_offroad)
    self.clear_destination = button_item(lambda: tr("Clear destination"), lambda: tr("CLEAR"), None,
                                         callback=self._clear_destination,
                                         enabled=lambda: ui_state.is_offroad() and ui_state.params.get("NavDestination") is not None)
    self._scroller = Scroller([self.vehicle, self.harness, self.radar_fusion, self.lead_status, self.bend_mode,
                               text_item(lambda: tr("Control mode"), lambda: self._mode_text()),
                               self.link,
                               text_item(lambda: tr("Link status"), lambda: self.status), self.charge, self.nav,
                               self.destination, self.clear_destination],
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
      self.lead_status.action_item.set_selected_button(int(read_mode(ui_state.params)))
      self.bend_mode.action_item.set_selected_button(ui_state.params.get(BEND_PARAM) or 0)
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

  def _destination_button_text(self):
    return tr("CHANGE") if ui_state.params.get("NavDestination") is not None else tr("SET")

  def _destination_description(self):
    if self._destination_status:
      return self._destination_status
    destination = ui_state.params.get("NavDestination")
    if destination is None:
      return tr("Not set. Enter an address or latitude, longitude.")
    return tr("Current: {}").format(destination_text(destination))

  def _edit_destination(self):
    if not (ui_state.is_offroad() and ui_state.params.get_bool("IsOffroad")):
      return
    if not navigation_capable():
      gui_app.push_widget(alert_dialog(tr("Set a Mapbox token in /data/mapbox_token first.")))
      return
    if self._destination_keyboard is None:
      self._destination_keyboard = Keyboard(max_text_size=160, min_text_size=2)
    keyboard = self._destination_keyboard
    keyboard.reset(min_text_size=2)
    keyboard.set_title(tr("Destination"), tr("Enter an address or latitude, longitude"))
    keyboard.set_callback(self._on_destination_confirmed)
    gui_app.push_widget(keyboard)

  def _on_destination_confirmed(self, result):
    if result != DialogResult.CONFIRM or self._destination_keyboard is None:
      return
    text = self._destination_keyboard.text.strip()
    if not text:
      return
    self._destination_status = tr("Resolving...")
    threading.Thread(target=self._resolve_destination, args=(text,), daemon=True).start()

  def _resolve_destination(self, text):
    try:
      latitude, longitude, name = resolve_destination(text)
      set_destination(Params(), latitude, longitude, name)
      self._destination_status = tr("Set: {}").format(name)
    except Exception as exc:
      self._destination_status = tr("Failed: {}").format(str(exc)[:80])

  def _clear_destination(self):
    if not (ui_state.is_offroad() and ui_state.params.get_bool("IsOffroad")):
      return
    clear_destination(ui_state.params)
    self._destination_status = tr("Destination cleared")
