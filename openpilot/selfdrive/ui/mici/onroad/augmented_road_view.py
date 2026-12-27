import time
import numpy as np
import pyray as rl
from openpilot.selfdrive.ui.onroad.horn_indicator import draw_horn
from openpilot.cereal import messaging, car, log
from msgq.visionipc import VisionStreamType
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.render_diagnostics import RenderDiagnostics
from openpilot.selfdrive.ui.overlay_state import OverlayState
from openpilot.system.ui.lib import native_draw, native_geometry, native_text
from openpilot.selfdrive.ui.mici.onroad.alert_renderer import AlertRenderer
from openpilot.selfdrive.ui.mici.onroad.mochi_screensaver import MochiScreensaver
from openpilot.selfdrive.ui.mici.onroad.wayon_driver_preview import WayonDriverPreview
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.mici.onroad.navigation import draw_navigation
from openpilot.selfdrive.ui.mici.onroad.reality_view import RealityView
from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer
from openpilot.selfdrive.ui.mici.onroad.cameraview import CameraView
from openpilot.system.ui.lib.application import FontWeight, gui_app, MousePos, MouseEvent, TextAlignment, TextAlignmentVertical
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import BounceFilter, FirstOrderFilter
from openpilot.common.transformations.camera import DEVICE_CAMERAS, DeviceCameraConfig, view_frame_from_device_frame
from openpilot.common.transformations.orientation import rot_from_euler
from enum import IntEnum

import math
from openpilot.common.params import Params

OpState = log.SelfdriveState.OpenpilotState
CALIBRATED = log.LiveCalibrationData.Status.calibrated
ROAD_CAM = VisionStreamType.VISION_STREAM_ROAD
WIDE_CAM = VisionStreamType.VISION_STREAM_WIDE_ROAD
DEFAULT_DEVICE_CAMERA = DEVICE_CAMERAS["tici", "ar0231"]


class BookmarkState(IntEnum):
  HIDDEN = 0
  DRAGGING = 1
  TRIGGERED = 2

WIDE_CAM_MAX_SPEED = 5.0  # m/s (10 mph)
ROAD_CAM_MIN_SPEED = 10  # m/s (25 mph)

CAM_Y_OFFSET = 20


class BookmarkIcon(Widget):
  PEEK_THRESHOLD = 50  # If icon peeks out this much, snap it fully visible
  FULL_VISIBLE_OFFSET = 200  # How far onscreen when fully visible
  HIDDEN_OFFSET = -50  # How far offscreen when hidden

  def __init__(self, bookmark_callback):
    super().__init__()
    self._bookmark_callback = bookmark_callback
    self._icon = gui_app.texture("icons_mici/onroad/bookmark.png", 180, 180)
    self._offset_filter = BounceFilter(0.0, 0.1, 1 / gui_app.target_fps)

    # State
    self._interacting = False
    self._state = BookmarkState.HIDDEN
    self._swipe_start_x = 0.0
    self._swipe_current_x = 0.0
    self._is_swiping = False
    self._is_swiping_left: bool = False
    self._triggered_time: float = 0.0

  def is_swiping_left(self) -> bool:
    """Check if currently swiping left (for scroller to disable)."""
    return self._is_swiping_left

  def interacting(self):
    interacting, self._interacting = self._interacting, False
    return interacting

  def _update_state(self):
    if self._state == BookmarkState.DRAGGING:
      # Allow pulling past activated position with rubber band effect
      swipe_offset = self._swipe_start_x - self._swipe_current_x
      swipe_offset = min(swipe_offset, self.FULL_VISIBLE_OFFSET + 50)
      self._offset_filter.update(swipe_offset)

    elif self._state == BookmarkState.TRIGGERED:
      # Continue animating to fully visible
      self._offset_filter.update(self.FULL_VISIBLE_OFFSET)
      # Stay in TRIGGERED state for 1 second
      if rl.get_time() - self._triggered_time >= 1.5:
        self._state = BookmarkState.HIDDEN

    elif self._state == BookmarkState.HIDDEN:
      self._offset_filter.update(self.HIDDEN_OFFSET)

      if self._offset_filter.x < 1e-3:
        self._interacting = False

  def _handle_mouse_event(self, mouse_event: MouseEvent):
    return
    if not ui_state.started:
      return

    if mouse_event.left_pressed:
      # Store relative position within widget
      self._swipe_start_x = mouse_event.pos.x
      self._swipe_current_x = mouse_event.pos.x
      self._is_swiping = True
      self._is_swiping_left = False
      self._state = BookmarkState.DRAGGING

    elif mouse_event.left_down and self._is_swiping:
      self._swipe_current_x = mouse_event.pos.x
      swipe_offset = self._swipe_start_x - self._swipe_current_x
      self._is_swiping_left = swipe_offset > 0
      if self._is_swiping_left:
        self._interacting = True

    elif mouse_event.left_released:
      if self._is_swiping:
        swipe_distance = self._swipe_start_x - self._swipe_current_x

        # If peeking past threshold, transition to animating to fully visible and bookmark
        if swipe_distance > self.PEEK_THRESHOLD:
          self._state = BookmarkState.TRIGGERED
          self._triggered_time = rl.get_time()
          self._bookmark_callback()
        else:
          # Otherwise, transition back to hidden
          self._state = BookmarkState.HIDDEN

        # Reset swipe state
        self._is_swiping = False
        self._is_swiping_left = False

  def _render(self, _):
    """Render the bookmark icon."""
    if self._offset_filter.x > 0:
      icon_x = self.rect.x + self.rect.width - round(self._offset_filter.x)
      icon_y = self.rect.y + (self.rect.height - self._icon.height) / 2  # Vertically centered
      rl.draw_texture_ex(self._icon, rl.Vector2(icon_x, icon_y), 0.0, 1.0, rl.WHITE)


class AugmentedRoadView(CameraView):
  def __init__(self, bookmark_callback=None, stream_type: VisionStreamType = VisionStreamType.VISION_STREAM_ROAD):
    super().__init__("camerad", stream_type)
    self._bookmark_callback = bookmark_callback
    self._set_placeholder_color(rl.BLACK)

    self.params = Params()
    self._last_device_position = ""
    self._render_diagnostics = RenderDiagnostics('uiC4')

    self.device_camera: DeviceCameraConfig | None = None
    self.view_from_calib = view_frame_from_device_frame.copy()
    self.view_from_wide_calib = view_frame_from_device_frame.copy()

    self._last_calib_time: float = 0
    self._last_rect_dims = (0.0, 0.0, 0.0, 0.0)  # x, y, width, height of the last projected viewport
    self._last_stream_type = stream_type
    self._cached_matrix: np.ndarray | None = None
    self._cached_matrix_key: tuple | None = None
    self._content_rect = rl.Rectangle()
    self._last_click_time = 0.0
    self._suppress_camera_for_cluster = False

    # Bookmark icon with swipe gesture
    self._bookmark_icon = BookmarkIcon(bookmark_callback)

    self._model_renderer = ModelRenderer()
    self._hud_renderer = HudRenderer()
    self._overlay_state = OverlayState(include_hud=False)
    self._model_renderer._overlay_state = self._overlay_state
    self._alert_renderer = AlertRenderer()
    self._clock_face = None  # NewUi 2, created on first use
    self._robot_face = None  # NewUi 3, created on first use
    self._wayon_driver_renderer = WayonDriverPreview()
    self._mochi_screensaver = MochiScreensaver()
    self._reality_view = RealityView()
    self._reality_view.set_enabled(lambda: not self._mochi_screensaver.gestures_enabled)
    self._reality_view_shown = False
    self._side_shown = False  # last frame was settled on this screen while onroad (side column label trigger)
    self._offroad_label = UnifiedLabel("start the car to\nuse openpilot", 54, FontWeight.DISPLAY,
                                       text_color=rl.Color(255, 255, 255, int(255 * 0.9)),
                                       alignment=TextAlignment.CENTER,
                                       alignment_vertical=TextAlignmentVertical.MIDDLE)

    self._fade_texture = gui_app.texture("icons_mici/onroad/onroad_fade.png")
    self._fade_alpha_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    # debug
    self._pm = messaging.PubMaster(['uiDebug'])
    # uiDebug.plotMode용 ShowPlotMode 캐시 — 파일 읽기라 매 프레임 금지, ~2초 스로틀
    self._plot_mode = 0
    self._plot_mode_next_t = 0.0

  def _refresh_plot_mode(self, now: float) -> None:
    if now < self._plot_mode_next_t:
      return
    self._plot_mode_next_t = now + 2.0
    try:
      self._plot_mode = min(max(ui_state.params.get_int("ShowPlotMode"), 0), 255)
    except Exception:
      self._plot_mode = 0

  def is_swiping_left(self) -> bool:
    """Check if currently swiping left (for scroller to disable)."""
    return self._bookmark_icon.is_swiping_left()

  def is_swiping_view(self) -> bool:
    """a finger turns the Reality View: the pages must hold still"""
    return self._reality_view.swiping

  def set_cluster_hud_connected(self, connected: bool, show_camera: bool = False) -> None:
    self._suppress_camera_for_cluster = connected and not show_camera

  def _update_state(self):
    super()._update_state()

    # update offroad label
    if ui_state.panda_type == log.PandaState.PandaType.unknown:
      self._offroad_label.set_text("system booting")
    elif ui_state.ignition and not ui_state.started:
      self._offroad_label.set_text("openpilot can't start\ncheck alerts")
    else:
      self._offroad_label.set_text("start the car to\nuse openpilot")

  def _handle_mouse_event(self, mouse_event: MouseEvent) -> None:
    super()._handle_mouse_event(mouse_event)
    self._mochi_screensaver.handle_mouse_event(mouse_event)
    if not self._reality_view_shown or self._mochi_screensaver.gestures_enabled:
      self._reality_view.touched_without_view(mouse_event)

  def _handle_mouse_release(self, mouse_pos: MousePos):
    # Do not let a Mochi gesture fall through to the home-screen callback.
    if self._mochi_screensaver.gestures_enabled:
      return
    # Don't trigger click callback if bookmark was triggered
    if self._bookmark_icon.interacting() or self._reality_view.swiped:
      return
    # owner 12-12: with the OBD dongle connected the first tap names the side numbers for 5 s and stays here; a tap while
    # they show (or without the dongle) goes home as before
    sm = ui_state.sm
    if (ui_state.started and ui_state.obd_ble_dongle and sm.alive['obdData'] and sm['obdData'].connected and
        self._hud_renderer.show_side_labels()):
      return
    super()._handle_mouse_release(mouse_pos)

  def _render(self, _):
    # plotMode 갱신(가끔 파일 읽기)은 drawTime 창 밖에서 — total을 오염시키지 않는다
    self._refresh_plot_mode(time.monotonic())
    start_draw = time.monotonic()
    timing = self._render_diagnostics
    timing.start()
    # 구간별 계측(계측 전용) — 렌더 호출 순서는 그대로, 각 구간 전후 monotonic만 잰다.
    # alert/extras처럼 흩어진 구간은 누적(+=). scissor begin/end는 raylib 배치 flush
    # 지점이라 특정 구간에 귀속시키지 않는다 — total과 구간 합의 차이(미귀속)로 남는다.
    cam_ms = model_ms = ds_ms = hud_ms = alert_ms = extras_ms = 0.0
    if not self._suppress_camera_for_cluster:
      self._switch_stream_if_needed(ui_state.sm)
      self._update_calibration()

    # NewUi 2/3: a clock or a robot face replaces the camera, model and HUD while onroad; alerts still draw on top.
    robot_ui = ui_state.started and getattr(ui_state, "robot_ui", False)
    clock_ui = ui_state.started and getattr(ui_state, "clock_ui", False) or robot_ui
    self._content_rect = rl.Rectangle(
      self.rect.x,
      self.rect.y,
      self.rect.width,
      self.rect.height,
    )

    # Enable scissor mode to clip all rendering within content rectangle boundaries.
    # Skip the redundant scissor flush when the content rectangle covers the full screen.
    sx, sy = int(self._content_rect.x), int(self._content_rect.y)
    sw, sh = int(self._content_rect.width), int(self._content_rect.height)
    screen_w = getattr(gui_app, "width", 0)
    screen_h = getattr(gui_app, "height", 0)
    use_scissor = not (screen_w > 0 and screen_h > 0 and sx <= 0 and sy <= 0 and sx + sw >= screen_w and sy + sh >= screen_h)
    if use_scissor:
      rl.begin_scissor_mode(sx, sy, sw, sh)

    road_view_mode = self._road_view_mode()
    # Without a recent picture the chosen layout is drawn as always.
    self._reality_view_shown = not clock_ui and not self._suppress_camera_for_cluster and self._reality_view.ready
    if (not clock_ui and not self._suppress_camera_for_cluster and road_view_mode in (0, 2) and
        self._last_rect_dims != (self._content_rect.x, self._content_rect.y,
                                 self._content_rect.width, self._content_rect.height)):
      # Model-only mode also needs the new viewport, without waiting for a camera draw. The position counts too:
      # the road view is a scroller page and is first drawn while it slides in.
      self._calc_frame_matrix(self._content_rect)
    _t = time.monotonic()
    if robot_ui:
      self._robot().render(self._content_rect)
    elif clock_ui:
      self._clock().render(self._content_rect)
    elif self._reality_view_shown:
      self._reality_view.render(self._content_rect)
    elif self._suppress_camera_for_cluster or road_view_mode in (2, 3):
      rl.draw_rectangle_rec(self._content_rect, rl.BLACK)
    else:
      # Render the base camera view
      super()._render(self._content_rect)
    cam_ms = (time.monotonic() - _t) * 1000.0

    self._overlay_state.update(ui_state, self.client, self.stream_type, (self._suppress_camera_for_cluster, road_view_mode, clock_ui, self._reality_view_shown))

    if not clock_ui and not self._suppress_camera_for_cluster and not self._reality_view_shown and road_view_mode in (0, 2):
      # Draw all UI overlays
      _t = time.monotonic()
      timing.call('model', self._model_renderer.render, self._content_rect)
      model_ms = (time.monotonic() - _t) * 1000.0

    if not clock_ui and not self._suppress_camera_for_cluster:
      # Fade out bottom of overlays for looks
      _t = time.monotonic()
      rl.draw_texture_pro(self._fade_texture, rl.Rectangle(0, 0, self._fade_texture.width, self._fade_texture.height),
                          self._content_rect, rl.Vector2(0, 0), 0., rl.WHITE)
      extras_ms += (time.monotonic() - _t) * 1000.0

    _t = time.monotonic()
    alert_to_render, not_animating_out = self._alert_renderer.will_render()
    self._hud_renderer.set_status_timer_visible(self._alert_renderer.timer_visible)
    alert_ms += (time.monotonic() - _t) * 1000.0

    self._hud_renderer.set_can_draw_top_icons(alert_to_render is None)
    self._hud_renderer.set_wheel_critical_icon(alert_to_render is not None and not not_animating_out and
                                               alert_to_render.visual_alert == car.CarControl.HUDControl.VisualAlert.steerRequired)
    # TODO: have alert renderer draw offroad mici label below
    _t = time.monotonic()
    show_navigation = (not clock_ui and ui_state.started and not self._suppress_camera_for_cluster and (self._reality_view_shown or road_view_mode in (0, 1))
                       and alert_to_render is None and not self._alert_renderer.timer_visible)
    self._hud_renderer.lane_position_visible = show_navigation and ui_state.show_lane_position
    if not clock_ui:
      self._hud_renderer.render(self._content_rect)
      if show_navigation:
        draw_navigation(self._content_rect, ui_state)
        if ui_state.parallax_horn:
          draw_horn(ui_state, self._content_rect, compact=True)
    hud_ms = (time.monotonic() - _t) * 1000.0
    if ui_state.started:
      _t = time.monotonic()
      self._alert_renderer.render(self._content_rect)
      alert_ms += (time.monotonic() - _t) * 1000.0

    # Draw fake rounded border
    _t = time.monotonic()
    rl.draw_rectangle_rounded_lines_ex(self._content_rect, 0.2 * 1.02, 10, 50, rl.BLACK)
    extras_ms += (time.monotonic() - _t) * 1000.0

    # End clipping region
    if use_scissor:
      rl.end_scissor_mode()

    _t = time.monotonic()
    badge_height = self._hud_renderer.draw_corner_badges(self.rect, alert_to_render)
    hud_ms += (time.monotonic() - _t) * 1000.0

    # Custom UI extension point - add custom overlays here
    # Use self._content_rect for positioning within camera bounds
    _t = time.monotonic()
    self._wayon_driver_renderer.draw_onroad(
      self.rect, clock_ui or alert_to_render is not None or self._alert_renderer.timer_visible or
      self._hud_renderer.drawing_top_icons(),
    )
    ds_ms = (time.monotonic() - _t) * 1000.0
    _t = time.monotonic()
    # Driving screen scrolled in (hand-over after boot, or back from home): name the side numbers once. More than half
    # in view, not "exactly settled": the scroller can rest a few px off 0, which left the labels out (owner 12-12 video).
    shown = ui_state.started and abs(self.rect.x) < self.rect.width / 2
    if shown and not self._side_shown:
      self._hud_renderer.show_side_labels()
    self._side_shown = shown
    self._hud_renderer.draw_obd_tires_side(self.rect, badge_height)
    self._bookmark_icon.render(self.rect)

    if not clock_ui:
      alert_visible = alert_to_render is not None
      self._mochi_screensaver.update_gesture(alert_visible)
      if self._mochi_screensaver.is_active(alert_visible):
        self._mochi_screensaver.render(self._content_rect)
      elif not alert_visible:
        self._mochi_screensaver.render_press_progress(self._content_rect)

    # Draw darkened background and text if not onroad
    if not ui_state.started:
      rl.draw_rectangle(int(self.rect.x), int(self.rect.y), int(self.rect.width), int(self.rect.height), rl.Color(0, 0, 0, 175))
      self._offroad_label.render(self._content_rect)

    if gui_app.is_recording():
      x = int(self._content_rect.x + 16)
      y = int(self._content_rect.y + self._content_rect.height - 16)
      rl.draw_circle(x, y, 6, rl.Color(255, 0, 0, 220))
    extras_ms += (time.monotonic() - _t) * 1000.0

    # publish uiDebug
    msg = messaging.new_message('uiDebug', valid=True)
    ud = msg.uiDebug
    ud.drawTimeMillis = (time.monotonic() - start_draw) * 1000
    ud.cameraTimeMillis = cam_ms
    ud.modelTimeMillis = model_ms
    ud.driverStateTimeMillis = ds_ms
    ud.hudTimeMillis = hud_ms
    ud.alertTimeMillis = alert_ms
    ud.extrasTimeMillis = extras_ms
    ud.plotMode = self._plot_mode
    ud.recording = gui_app.is_recording()
    self._pm.send('uiDebug', msg)
    timing.values['native_draw'] = float(native_draw.active())
    timing.values['native_geometry'] = float(native_geometry.active())
    timing.values['native_text'] = float(native_text.active())
    timing.finish()

  def close(self):
    self._model_renderer._overlay.close()
    self._reality_view.close()
    if preview := getattr(self, '_wayon_driver_renderer', None):
      preview.close()
    super().close()

  def _robot(self):
    if self._robot_face is None:
      from openpilot.selfdrive.ui.mici.onroad.robot_face import RobotFace
      self._robot_face = RobotFace()
    return self._robot_face

  def _clock(self):
    if self._clock_face is None:
      from openpilot.selfdrive.ui.mici.onroad.clock_face import ClockFace
      self._clock_face = ClockFace()
    return self._clock_face

  def _road_view_mode(self):
    if not ui_state.started:
      return 0
    return max(0, min(ui_state.show_model_view, 3))

  def _switch_stream_if_needed(self, sm):
    if sm['selfdriveState'].experimentalMode and WIDE_CAM in self.available_streams:
      v_ego = sm['carState'].vEgo
      if v_ego < WIDE_CAM_MAX_SPEED:
        target = WIDE_CAM
      elif v_ego > ROAD_CAM_MIN_SPEED:
        target = ROAD_CAM
      else:
        # Hysteresis zone - keep current stream
        target = self.stream_type
    else:
      target = ROAD_CAM

    if self.stream_type != target:
      self.switch_stream(target)

  def _update_calibration(self):
    # Update device camera if not already set
    sm = ui_state.sm
    if not self.device_camera and sm.seen['roadCameraState'] and sm.seen['deviceState']:
      self.device_camera = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]

    # Check if live calibration data is available and valid
    if not (sm.updated["liveCalibration"] and sm.valid['liveCalibration']):
      return

    calib = sm['liveCalibration']
    if len(calib.rpyCalib) != 3 or calib.calStatus != CALIBRATED:
      return

    # ---------------------------------------------------------
    pitch = math.degrees(calib.rpyCalib[1])
    yaw = math.degrees(calib.rpyCalib[2])

    position = f"{abs(pitch):.1f}° {'v' if pitch > 0 else '^'} {abs(yaw):.1f}° {'<' if yaw > 0 else '>'}"

    if position != self._last_device_position:
      self.params.put("DevicePosition", position)
      self._last_device_position = position
    # ---------------------------------------------------------

    # Update view_from_calib matrix
    device_from_calib = rot_from_euler(calib.rpyCalib)
    self.view_from_calib = view_frame_from_device_frame @ device_from_calib

    # Update wide calibration if available
    if hasattr(calib, 'wideFromDeviceEuler') and len(calib.wideFromDeviceEuler) == 3:
      wide_from_device = rot_from_euler(calib.wideFromDeviceEuler)
      self.view_from_wide_calib = view_frame_from_device_frame @ wide_from_device @ device_from_calib

  def _calc_frame_matrix(self, rect: rl.Rectangle) -> np.ndarray:
    # Get camera configuration
    calib_time = ui_state.sm.recv_frame['liveCalibration']
    current_dims = (self._content_rect.x, self._content_rect.y, self._content_rect.width, self._content_rect.height)
    device_camera = self.device_camera or DEFAULT_DEVICE_CAMERA
    is_wide_camera = self.stream_type == WIDE_CAM
    calibration = self.view_from_wide_calib if is_wide_camera else self.view_from_calib
    if is_wide_camera:
      zoom = 0.7 * 1.5
    else:
      v_ego = float(ui_state.sm['carState'].vEgo)
      t = 0.0 if v_ego <= 10.0 else (1.0 if v_ego >= 30.0 else (v_ego - 10.0) / 20.0)
      zoom = 0.8 + 0.2 * t

    cache_key = (calib_time, current_dims, self.stream_type, round(zoom, 4), id(device_camera), id(calibration))
    cached_matrix = getattr(self, '_cached_matrix', None)
    if cached_matrix is not None and getattr(self, '_cached_matrix_key', None) == cache_key:
      return cached_matrix

    intrinsic = device_camera.ecam.intrinsics if is_wide_camera else device_camera.fcam.intrinsics

    # Calculate transforms for vanishing point
    inf_point = np.array([1000.0, 0.0, 0.0])
    calib_transform = intrinsic @ calibration
    kep = calib_transform @ inf_point

    # Calculate center points and dimensions
    x, y = self._content_rect.x, self._content_rect.y
    w, h = self._content_rect.width, self._content_rect.height
    cx, cy = float(intrinsic[0, 2]), float(intrinsic[1, 2])

    # Calculate max allowed offsets with margins
    margin = 5
    max_x_offset = cx * zoom - w / 2 - margin
    max_y_offset = cy * zoom - h / 2 - margin

    # Calculate and clamp offsets to prevent out-of-bounds issues
    try:
      kep2 = float(kep[2])
      if abs(kep2) > 1e-6:
        x_offset = min(max((float(kep[0]) / kep2 - cx) * zoom, -max_x_offset), max_x_offset)
        y_offset = min(max((float(kep[1]) / kep2 - cy) * zoom + CAM_Y_OFFSET, -max_y_offset), max_y_offset)
      else:
        x_offset, y_offset = 0.0, 0.0
    except (ZeroDivisionError, OverflowError):
      x_offset, y_offset = 0.0, 0.0

    # Cache the computed transformation matrix to avoid recalculations
    self._cached_matrix_key = cache_key
    self._last_calib_time = calib_time
    self._last_rect_dims = current_dims
    self._last_stream_type = self.stream_type
    self._cached_matrix = np.array([
      [zoom * 2 * cx / w, 0, -x_offset / w * 2],
      [0, zoom * 2 * cy / h, -y_offset / h * 2],
      [0, 0, 1.0]
    ])

    video_transform = np.array([
      [zoom, 0.0, (w / 2 + x - x_offset) - (cx * zoom)],
      [0.0, zoom, (h / 2 + y - y_offset) - (cy * zoom)],
      [0.0, 0.0, 1.0]
    ])
    self._model_renderer.set_transform(video_transform @ calib_transform)

    return self._cached_matrix


if __name__ == "__main__":
  gui_app.init_window("OnRoad Camera View")
  road_camera_view = AugmentedRoadView(lambda: None, stream_type=ROAD_CAM)
  print("***press space to switch camera view***")
  try:
    for _ in gui_app.render():
      ui_state.update()
      if rl.is_key_released(rl.KeyboardKey.KEY_SPACE):
        if WIDE_CAM in road_camera_view.available_streams:
          stream = ROAD_CAM if road_camera_view.stream_type == WIDE_CAM else WIDE_CAM
          road_camera_view.switch_stream(stream)
      road_camera_view.render(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
  finally:
    road_camera_view.close()
