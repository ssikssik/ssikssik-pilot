"""Exercise the real C4 mode/render methods without native display dependencies."""
import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


SOURCE = Path(__file__).parents[1] / "mici" / "onroad" / "augmented_road_view.py"


class CameraBase:
  def _render(self, rect):
    self.camera(rect)

  def _handle_mouse_event(self, event):
    pass

  def _handle_mouse_release(self, pos):
    self.tapped = True


@pytest.fixture
def screen():
  tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "AugmentedRoadView")
  cls.bases = [ast.Name(id="CameraBase", ctx=ast.Load())]
  cls.body = [node for node in cls.body if isinstance(node, ast.FunctionDef)
              and node.name in ("_road_view_mode", "_render", "set_cluster_hud_connected", "is_swiping_view", "_handle_mouse_event", "_handle_mouse_release")]
  state = SimpleNamespace(started=True, parallax_horn=False, show_lane_position=False, show_model_view=0, show_brightness_ratio=1.0, started_time=100.0, sm={})
  rl = Mock()
  rl.Rectangle.side_effect = lambda x, y, width, height: SimpleNamespace(x=x, y=y, width=width, height=height)
  namespace = {
    "CameraBase": CameraBase, "MouseEvent": object, "MousePos": object, "ui_state": state, "rl": rl, "draw_navigation": Mock(), "draw_horn": Mock(),
    "time": SimpleNamespace(monotonic=lambda: 100.0),
    "gui_app": SimpleNamespace(is_recording=lambda: False), "messaging": Mock(),
    "native_draw": SimpleNamespace(active=lambda: False),
    "native_geometry": SimpleNamespace(active=lambda: False),
    "native_text": SimpleNamespace(active=lambda: False),
  }
  exec(compile(ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[])), str(SOURCE), "exec"), namespace)
  view = namespace["AugmentedRoadView"]()
  for name in ("camera", "_refresh_plot_mode", "_switch_stream_if_needed", "_update_calibration",
               "_model_renderer", "_hud_renderer", "_alert_renderer", "_wayon_driver_renderer",
               "_bookmark_icon", "_reality_view", "_offroad_label", "_pm", "_overlay_state", "client"):
    setattr(view, name, Mock())
  view.stream_type = 0
  view._reality_view.ready = False
  view.rect = SimpleNamespace(x=0, y=0, width=540, height=960)
  view._last_rect_dims = (0, 0, 540, 960)
  view._calc_frame_matrix = Mock()
  view._fade_texture = SimpleNamespace(width=476, height=240)
  view._alert_renderer.timer_visible = False
  view._hud_renderer.drawing_top_icons.return_value = False
  view._plot_mode = 0
  view._side_shown = False
  view._hud_renderer.draw_corner_badges.return_value = 0
  view._alert_renderer.will_render.return_value = (None, False)
  # The Mochi screensaver stays off here so the road view itself is rendered.
  view._mochi_screensaver = Mock(gestures_enabled=False)
  view._mochi_screensaver.is_active.return_value = False
  view._render_diagnostics = Mock()
  view._render_diagnostics.values = {}
  view._render_diagnostics.call.side_effect = lambda label, callback, *args: callback(*args)
  view.set_cluster_hud_connected(False)
  return view, state, rl


@pytest.mark.parametrize("mode", range(4))
@pytest.mark.parametrize("ratio", (0.0, 0.5, 1.0))
@pytest.mark.parametrize("brightness", (0, 5, 50, 100))
def test_mode_applies_at_onroad_start_at_every_brightness(screen, mode, ratio, brightness):
  view, state, _ = screen
  state.show_model_view = mode
  state.show_brightness_ratio = ratio
  state.sm = {"deviceState": SimpleNamespace(screenBrightnessPercent=brightness)}
  assert view._road_view_mode() == mode


def test_live_mode_changes_do_not_need_brightness_telemetry(screen):
  view, state, _ = screen
  for mode in (3, 1, 2, 0):
    state.show_model_view = mode
    assert view._road_view_mode() == mode


@pytest.mark.parametrize("mode", range(4))
def test_offroad_keeps_the_normal_view(screen, mode):
  view, state, _ = screen
  state.started = False
  state.show_model_view = mode
  assert view._road_view_mode() == 0


@pytest.mark.parametrize("stored,expected", ((-1, 0), (4, 3)))
def test_out_of_range_values_are_bounded(screen, stored, expected):
  view, state, _ = screen
  state.show_model_view = stored
  assert view._road_view_mode() == expected


@pytest.mark.parametrize("mode,camera,model", ((0, True, True), (1, True, False), (2, False, True), (3, False, False)))
@pytest.mark.parametrize("connected,show_camera", ((False, False), (True, False), (True, True)))
def test_render_combinations_preserve_alerts_and_cluster_preference(screen, mode, camera, model, connected, show_camera):
  view, state, rl = screen
  state.show_model_view = mode
  view.set_cluster_hud_connected(connected, show_camera)
  suppressed = connected and not show_camera
  view._render(None)
  assert view.camera.call_count == int(camera and not suppressed)
  assert view._model_renderer.render.call_count == int(model and not suppressed)
  assert rl.draw_rectangle_rec.call_count == int(suppressed or not camera)
  view._hud_renderer.render.assert_called_once()
  view._alert_renderer.render.assert_called_once()
  view._wayon_driver_renderer.draw_onroad.assert_called_once_with(view.rect, False)


@pytest.mark.parametrize("height", (41, 79))
def test_corner_badges_leave_space_for_obd_readings(screen, height):
  view, _, _ = screen
  view._hud_renderer.draw_corner_badges.return_value = height
  view._render(None)
  view._hud_renderer.draw_obd_tires_side.assert_called_once_with(view.rect, height)
  view._render(None)
  view._hud_renderer.show_side_labels.assert_called_once_with()
  assert view._hud_renderer.draw_obd_tires_side.call_count == 2



@pytest.mark.parametrize("mode,timer,connected,visible", ((0, False, False, True), (1, False, False, True),
                                                         (2, False, False, False), (0, True, False, False),
                                                         (0, False, True, False)))
def test_horn_indicator_uses_compact_camera_slot_and_yields_to_timer(screen, mode, timer, connected, visible):
  view, state, _ = screen
  state.show_model_view = mode
  state.parallax_horn = True
  view._alert_renderer.timer_visible = timer
  view.set_cluster_hud_connected(connected, False)
  view._render(None)
  horn = view._render.__globals__["draw_horn"]
  if visible:
    horn.assert_called_once_with(state, view._content_rect, compact=True)
  else:
    horn.assert_not_called()


@pytest.mark.parametrize("mode", range(4))
def test_reality_view_takes_the_place_of_every_layout(screen, mode):
  view, state, _ = screen
  state.show_model_view = mode
  view._reality_view.ready = True
  view._render(None)
  view._reality_view.render.assert_called_once_with(view._content_rect)
  view.camera.assert_not_called()
  view._model_renderer.render.assert_not_called()
  view._hud_renderer.render.assert_called_once()
  view._alert_renderer.render.assert_called_once()
  view._render.__globals__["draw_navigation"].assert_called_once()


@pytest.mark.parametrize("reason", ("cluster", "clock", "robot"))
def test_reality_view_yields_to_the_other_screens(screen, reason):
  view, state, _ = screen
  view._reality_view.ready = True
  view._clock, view._robot = Mock(), Mock()
  view.set_cluster_hud_connected(reason == "cluster")
  state.clock_ui, state.robot_ui = reason == "clock", reason == "robot"
  view._render(None)
  view._reality_view.render.assert_not_called()


def test_the_layout_comes_back_without_a_picture(screen):
  view, _, _ = screen
  view._reality_view.ready = True
  view._render(None)
  view._reality_view.ready = False
  view._render(None)
  view.camera.assert_called_once()
  view._model_renderer.render.assert_called_once()


def test_a_swipe_of_the_view_is_no_tap(screen):
  view, state, _ = screen
  state.sm = {"obdData": SimpleNamespace(connected=False)}
  state.obd_ble_dongle = False
  view._bookmark_icon.interacting.return_value = False
  view._reality_view.ready, view._reality_view.swiped = True, True
  view._render(None)
  event = SimpleNamespace(left_pressed=False)
  view._handle_mouse_event(event)
  view._reality_view.touched_without_view.assert_not_called()
  view._handle_mouse_release(None)
  assert not getattr(view, "tapped", False)
  view._reality_view.ready = view._reality_view.swiped = False
  state.sm = {}
  view._render(None)
  view._handle_mouse_event(event)
  view._reality_view.touched_without_view.assert_called_once_with(event)   # it went away under the finger
  view._handle_mouse_release(None)
  assert view.tapped
  assert view.is_swiping_view() is view._reality_view.swiping


def test_a_mochi_gesture_does_not_turn_the_view(screen):
  view, _, _ = screen
  view._reality_view.ready = True
  view._render(None)
  view._mochi_screensaver.gestures_enabled = True
  view._handle_mouse_event(event := SimpleNamespace(left_pressed=True))
  view._reality_view.touched_without_view.assert_called_once_with(event)
