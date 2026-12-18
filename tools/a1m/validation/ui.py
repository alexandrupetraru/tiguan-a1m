"""Desktop smoke test using synthetic states and isolated params."""
import argparse
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from unittest.mock import patch


def run(output: Path | None, background: Path | None):
  import raylib_nb as rl
  from openpilot.a1m.ui.overlay import Instruments
  from openpilot.cereal import log
  from openpilot.common.hardware import PC
  from openpilot.selfdrive.ui.layouts.home import HomeLayout
  from openpilot.selfdrive.ui.layouts.settings.settings import SettingsLayout, PanelType
  from openpilot.selfdrive.ui.onroad.hud_renderer import HudRenderer
  from openpilot.selfdrive.ui.onroad.alert_renderer import AlertRenderer, get_alert
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app
  from opendbc.car.structs import CarParams, CarState

  if not PC or (gui_app.width, gui_app.height) != (2160, 1080):
    raise RuntimeError("Host test only, requires full 3X viewport")
  gui_app.init_window("3X offline test", fps=20)
  settings = SettingsLayout()
  settings._current_panel = PanelType.A1M
  home = HomeLayout()
  instruments = Instruments()
  hud, alerts = HudRenderer(), AlertRenderer()
  rect = rl.Rectangle(0, 0, 2160, 1080)
  sm = ui_state.sm
  sm.alive.update(dict.fromkeys(sm.alive, True))
  sm.updated['selfdriveState'] = True
  sm.recv_frame['carState'] = sm.recv_frame['selfdriveState'] = 1
  sm.data['carState'] = CarState(vEgo=15., vCruiseCluster=-1.).as_reader()
  ui_state.is_metric = True
  ui_state.CP = CarParams(passive=True, dashcamOnly=True)
  backdrop = gui_app.texture(str(background.resolve(strict=True))) if background else None
  if output:
    output.mkdir(parents=True, exist_ok=True)
  captures = {2: 'home', 5: 'settings', 12: 'passive', 15: 'alert', 19: 'active'}
  for i, _ in enumerate(gui_app.render()):
    if i < 3:
      home.render(rect)
    elif i < 6:
      settings.render(rect)
    else:
      ui_state.started = True
      if backdrop:
        scale = max(rect.width / backdrop.width, rect.height / backdrop.height)
        origin = rl.Vector2((rect.width - scale * backdrop.width) / 2, (rect.height - scale * backdrop.height) / 2)
        rl.draw_texture_ex(backdrop, origin, 0., scale, rl.WHITE)
      if i == 13:
        alert = log.SelfdriveState(alertSize='mid', alertStatus='userPrompt', alertText1='Offline alert test', alertText2='3X preview')
        sm.data['selfdriveState'] = alert.as_reader()
      if i == 16:
        sm.data['selfdriveState'] = log.SelfdriveState().as_reader()
        ui_state.CP = CarParams()
      hud.render(rect)
      if i < 16:
        with patch.object(instruments.indicator, 'render') as indicator, patch.object(instruments.wheel, 'render_steering_wheel') as wheel:
          instruments.render(rect)
          indicator.assert_not_called()
          wheel.assert_not_called()
      else:
        with patch.object(instruments.torque, 'render', wraps=instruments.torque.render) as torque, \
             patch.object(instruments.wheel, 'render_steering_wheel',
                          wraps=instruments.wheel.render_steering_wheel) as wheel:
          instruments.render(rect)
          torque.assert_called_once()
          wheel.assert_called_once()
      if (get_alert(sm) is not None) != (13 <= i < 16):
        raise RuntimeError("Unexpected alert state")
      alerts.render(rect)
    if output and i in captures:
      screen = rl.cpu.screen()
      height, width = screen.shape[:2]
      if width != height * 2 or width < 2160:
        raise RuntimeError(f"Incorrect preview size {screen.shape}")
      subprocess.run(['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', f'{width}x{height}',
                      '-i', 'pipe:0', '-vf', 'vflip,scale=2160:1080', '-frames:v', '1', str(output / (captures[i] + '.png'))],
                     input=screen.tobytes(), check=True)
    if i == 19:
      break
  else:
    raise RuntimeError("Incomplete render")
  instruments.close()
  gui_app.close()


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--output', type=Path, help='Save local PNG previews with ffmpeg')
  parser.add_argument('--background', type=Path, help='Optional local still, for contrast only. HUD values are synthetic.')
  args = parser.parse_args()
  with TemporaryDirectory() as root:
    os.environ.update(PARAMS_ROOT=root, BIG='1', SCALE='1')
    run(args.output, args.background)
