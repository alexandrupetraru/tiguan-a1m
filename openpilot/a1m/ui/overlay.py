"""Use the v1.0 instruments in the 3X viewport. Leave the entire viewport to alerts."""
import raylib_nb as rl
from openpilot.cereal import log
from openpilot.a1m.integration.settings import navigation_capable
from openpilot.a1m.radar_assist.status import LeadStatus
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.ui.mici.onroad.confidence_ball import ConfidenceBall
from openpilot.selfdrive.ui.mici.onroad.driver_state import DriverStateRenderer
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.mici.onroad.long_indicator import LongIndicator
from openpilot.selfdrive.ui.mici.onroad.navigation import NavigationPanel, PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.onroad.alert_renderer import get_alert
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import TextAlignment
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.label import gui_label


class Instruments:
  def __init__(self):
    self.driver = DriverStateRenderer()
    self.driver.set_rect(rl.Rectangle(0, 0, 132, 132))
    self.driver.load_icons()
    self.wheel = HudRenderer()
    # Comma 3X steering-usage-to-limit bar; the wheel above also tracks the
    # measured steering angle from carState.
    self.torque = TorqueBar()
    self.indicator = LongIndicator()
    self.confidence = ConfidenceBall()
    self.lead_status = LeadStatus()
    self.navigation = None

  def render(self, rect):
    sm = ui_state.sm
    if not sm.alive['selfdriveState'] or sm['selfdriveState'].alertSize != log.SelfdriveState.AlertSize.none:
      self.lead_status.reset()
      return
    show_map = (ui_state.navigation_enabled and navigation_capable() and ui_state.nav_destination_set and
                latest_gps_source(sm) is not None and sm.valid['navInstruction'] and sm.alive['navInstruction'])
    if show_map:
      if self.navigation is None:
        self.navigation = NavigationPanel()
      self.navigation.render(rl.Rectangle(rect.x + rect.width - PANEL_WIDTH, rect.y, PANEL_WIDTH, rect.height))
    elif self.navigation is not None:
      self.close()
    content = rl.Rectangle(rect.x, rect.y, rect.width - (PANEL_WIDTH if show_map else 0), rect.height)
    right = content.x + content.width
    column = rl.Rectangle(right - 150, rect.y + rect.height - 310, 100, 280)
    self.driver.set_position(rect.x + 55, rect.y + rect.height - 185)
    self.driver.set_dimmed(0. if ui_state.engaged or ui_state.always_on_dm else 1.)
    self.driver.set_should_draw(True)
    self.driver.render()
    if ui_state.CP is None or ui_state.CP.passive or ui_state.CP.dashcamOnly:
      self.lead_status.reset()
      # No control icons in a receive-only session. Keep the label out of
      # the speed display, navigation and every upstream alert.
      badge = rl.Rectangle(right - 480, rect.y + 46, 430, 76)
      rl.draw_rectangle_rounded(badge, 1., 18, rl.Color(18, 40, 57, 235))
      gui_label(badge, tr("Passive only"), 38, rl.WHITE, alignment=TextAlignment.CENTER)
      return
    self.indicator.set_should_draw(True)
    self.indicator.set_has_lead(sm.alive['radarState'] and sm['radarState'].leadOne.present)
    self.indicator.render(column)
    self.wheel.render_steering_wheel(column)
    if sm.alive['controlsState']:
      self.torque.render(content)
      if not show_map and sm.alive['modelV2']:
        self.confidence.render(rect)
    self._draw_lead_status(content)

  def _draw_lead_status(self, content):
    sm = ui_state.sm
    if content.width < 1250:
      self.lead_status.reset()
      return
    if self.lead_status.visible(sm, ui_state.CP, ui_state.params, ui_state.started_time):
      if get_alert(sm) is not None:
        self.lead_status.reset()
        return
      badge = rl.Rectangle(content.x + content.width - 480, content.y + 46, 430, 76)
      rl.draw_rectangle_rounded(badge, 1., 18, rl.Color(18, 40, 57, 235))
      gui_label(badge, tr("Lead unconfirmed"), 38, rl.Color(255, 215, 120, 255), alignment=TextAlignment.CENTER)

  def close(self):
    if self.navigation is not None:
      self.navigation.close()
      self.navigation = None
