"""Desktop smoke test using synthetic states and isolated params."""
import os
from tempfile import TemporaryDirectory


def run():
  import raylib_nb as rl
  from openpilot.a1m.ui.overlay import Instruments
  from openpilot.common.hardware import PC
  from openpilot.selfdrive.ui.layouts.home import HomeLayout
  from openpilot.selfdrive.ui.layouts.settings.settings import SettingsLayout, PanelType
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app
  from opendbc.car.structs import CarParams

  if not PC:
    raise RuntimeError("Host test only")
  gui_app.init_window("3X offline test", fps=20)
  settings = SettingsLayout()
  settings._current_panel = PanelType.A1M
  home = HomeLayout()
  instruments = Instruments()
  rect = rl.Rectangle(0, 0, 2160, 1080)
  ui_state.sm.alive.update(dict.fromkeys(ui_state.sm.alive, True))
  ui_state.CP = CarParams()
  for i, _ in enumerate(gui_app.render()):
    if i < 3:
      home.render(rect)
    elif i < 6:
      settings.render(rect)
    else:
      ui_state.CP.passive = i < 9
      instruments.render(rect)
    if i == 12:
      break
  else:
    raise RuntimeError("Incomplete render")
  instruments.close()
  gui_app.close()


if __name__ == '__main__':
  with TemporaryDirectory() as root:
    os.environ["PARAMS_ROOT"] = root
    run()
