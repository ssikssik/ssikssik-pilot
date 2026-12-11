from types import SimpleNamespace

import pyray as rl

from openpilot.selfdrive.ui.mici.layouts.home import MiciHomeLayout
from openpilot.system.ui.lib.application import MousePos


def test_carrot_web_icon_routes_tap_without_opening_settings():
  calls = []
  layout = object.__new__(MiciHomeLayout)
  layout._carrot_web_icon = SimpleNamespace(rect=rl.Rectangle(100, 100, 48, 48))
  layout._on_carrot_web_click = lambda: calls.append("carrot_web")
  layout._on_settings_click = lambda: calls.append("settings")
  layout._did_long_press = False
  layout._carrot_web_pressed = False

  layout._handle_mouse_press(MousePos(120, 120))
  layout._handle_mouse_release(MousePos(120, 120))

  assert calls == ["carrot_web"]
  assert not layout._carrot_web_pressed
