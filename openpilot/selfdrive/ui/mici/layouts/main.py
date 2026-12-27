import time

import pyray as rl
import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.ui.b1_badge import draw as draw_b1_badge
from openpilot.selfdrive.ui.mici.onroad.alert_renderer import AlertRenderer as MiciAlertRenderer
from openpilot.selfdrive.ui.onroad.robot_face import RobotFaceView
from openpilot.selfdrive.ui.mici.layouts.home import MiciHomeLayout
from openpilot.selfdrive.ui.mici.layouts.welcome import MiciWelcomeLayout
from openpilot.selfdrive.ui.offroad_presentation import ScreenFade, SurfaceFade, TripSummary
from openpilot.selfdrive.ui.mici.layouts.settings.settings import SettingsLayout
from openpilot.selfdrive.ui.mici.layouts.offroad_alerts import MiciOffroadAlerts
from openpilot.selfdrive.ui.renderer_select import native_active
if native_active():
  from openpilot.selfdrive.ui.native_road_view import NativeRoadView as AugmentedRoadView
else:
  from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
from openpilot.selfdrive.ui.ssikssik_param_cache import TimedSnapshotCache, read_screen_record
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.selfdrive.ui.widgets.ssikssik_web_dialog import SsikssikWebDialog
from openpilot.selfdrive.ui.mici.layouts.onboarding import OnboardingWindow
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import Scroller
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.mici.onroad.debug_plot import DebugPlot
from openpilot.system.hardware import PC

ONROAD_DELAY = 2.5  # seconds


class MiciMainLayout(Scroller):
  _next_onroad_param_check: float = 0.0
  _cached_show_plot_mode: int = 0
  _cached_cluster_hud_connected: bool = False

  def __init__(self):
    super().__init__(snap_items=True, spacing=0, pad=0, scroll_indicator=False, edge_shadows=False)

    self._pm = messaging.PubMaster(['bookmarkButton'])

    self._prev_onroad = False
    self._prev_standstill = False
    self._onroad_time_delay: float | None = None
    self._setup = False
    self._trip = TripSummary()
    self._surface = SurfaceFade()
    # The surface the scroller pages are lined up for. The road view and plot are pages after the offroad ones
    # while onroad, so the driver can swipe to the home and settings and back.
    self._shown_surface = 'offroad'
    self._screen_fade = ScreenFade()
    self._screen_alpha = 0.0
    self._prev_active_alerts = 0

    # Initialize widgets
    self._home_layout = MiciWelcomeLayout(self._trip)
    self._info_layout = MiciHomeLayout()
    self._alerts_layout = MiciOffroadAlerts()
    self._settings_layout = SettingsLayout()
    self._onroad_layout = AugmentedRoadView(bookmark_callback=self._on_bookmark_clicked)
    self._debug_layout = DebugPlot()
    self._robot_face = RobotFaceView(alert_renderer_cls=MiciAlertRenderer)
    self._show_plot_mode = 0
    self._in_plot_mode = False

    # Initialize widget rects
    for widget in (self._home_layout, self._info_layout, self._settings_layout, self._alerts_layout,
                   self._onroad_layout, self._debug_layout):
      # TODO: set parent rect and use it if never passed rect from render (like in Scroller)
      widget.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))

    self._scroller.add_widgets([
      self._alerts_layout,
      self._info_layout,
      self._home_layout,
      self._onroad_layout,
      self._debug_layout,
    ])
    self._scroller.set_reset_scroll_at_show(False)
    self._setup_surfaces()

    # Set callbacks
    self._setup_callbacks()

    gui_app.add_nav_stack_tick(self._handle_transitions)
    gui_app.push_widget(self)

    # Start onboarding if terms or training not completed, make sure to push after self
    self._onboarding_window = OnboardingWindow(lambda: gui_app.pop_widgets_to(self))
    if not self._onboarding_window.completed:
      gui_app.push_widget(self._onboarding_window)

    # ssikssik_man
    self._last_ssikssik_cmd_idx = -1
    self._screen_record_param = TimedSnapshotCache(
      gui_app.is_recording(),
      lambda: read_screen_record(ui_state.params),
    )
    self._next_onroad_param_check = 0.0
    self._cached_show_plot_mode = 0
    self._cached_cluster_hud_connected = False

  def _sync_screen_record_state(self, requested: bool) -> bool:
    recording = gui_app.is_recording()
    if requested != recording:
      ui_state.params.put_bool_nonblocking("ScreenRecord", recording)
      self._screen_record_param.store_pending(recording, time.monotonic())
    return recording

  def _handle_ssikssik_record_cmd(self, sm) -> bool:
    screen_record = self._screen_record_param.refresh(time.monotonic())
    if screen_record:
      if not gui_app.is_recording():
        gui_app.start_recording()
    elif gui_app.is_recording():
      gui_app.stop_recording()
    recording = self._sync_screen_record_state(screen_record)

    try:
      cm = sm['carrotMan']
      cmd_idx = int(cm.carrotCmdIndex)
      cmd = str(cm.carrotCmd)
      arg = str(cm.carrotArg)
    except Exception as e:
      print(f"Error reading carrotMan message: {e}")
      return recording

    if cmd_idx == self._last_ssikssik_cmd_idx or self._last_ssikssik_cmd_idx == -1:
      self._last_ssikssik_cmd_idx = cmd_idx
      return recording
    print(f"SsikssikMan command received: {cmd} {arg} (index {cmd_idx})")
    self._last_ssikssik_cmd_idx = cmd_idx

    if not ui_state.started:
      if gui_app.is_recording():
        gui_app.stop_recording()
      return self._sync_screen_record_state(screen_record)


    if cmd != "RECORD":
      return recording

    arg = arg.upper()
    if arg == "START":
      if not gui_app.is_recording():
        gui_app.start_recording()
    elif arg == "STOP":
      if gui_app.is_recording():
        gui_app.stop_recording()
    elif arg == "TOGGLE":
      gui_app.toggle_recording()

    return self._sync_screen_record_state(screen_record)

  def _setup_callbacks(self):
    self._home_layout.set_callbacks(on_settings=lambda: gui_app.push_widget(self._settings_layout))
    self._info_layout.set_callbacks(
      on_settings=lambda: gui_app.push_widget(self._settings_layout),
      on_ssikssik_web=lambda: gui_app.push_widget(SsikssikWebDialog()),
    )
    # Like Wayon, road-view taps never navigate to the welcome surface.
    device.add_interactive_timeout_callback(self._on_interactive_timeout)

  def _setup_surfaces(self):
    # Pages hold still and ignore touches only during a fade. Onroad the road view (and the plot when shown) are
    # the last pages, so swiping reaches the home and settings and back like the offroad pages. A finger that turns the
    # Reality View does not move the pages.
    self._scroller.set_scrolling_enabled(lambda: self._surface.start_time is None and not self._onroad_layout.is_swiping_view())
    self._scroller.set_enabled(lambda: self.enabled and self._surface.start_time is None)
    self._onroad_layout.set_visible(lambda: self._shown_surface != 'offroad')
    self._debug_layout.set_visible(lambda: self._shown_surface == 'plot')

  def _page_offset(self, layout: Widget) -> float:
    pages = [item for item in self._scroller.items if item.is_visible]
    return -pages.index(layout) * self._rect.width

  def _align_pages(self, surface: str):
    """Line the pages up for a surface the moment it is shown (fade midpoint or an instant change)."""
    # A drag or fling begun on the previous surface must not carry onto the new one: the touch thread sends no events
    # while a finger rests, so the panel would otherwise keep its old state through the fade and act on release.
    self._scroller.scroll_panel.reset()
    if surface == 'offroad':
      self._sync_offroad_scroll()
      return
    # Reset ongoing swipe/auto-scroll state before showing the road view or plot.
    self._scroller.show_event()
    layout = self._debug_layout if surface == 'plot' else self._onroad_layout
    self._scroller.scroll_panel.set_offset(self._page_offset(layout))

  def _scroll_to(self, layout: Widget):
    if layout is self._onroad_layout and self._in_plot_mode:
      layout = self._debug_layout  # going back to the road while the plot is on means the plot page
    target_is_plot  = (layout is self._debug_layout)
    if not target_is_plot  and self._in_plot_mode:
      return
    self._in_plot_mode = target_is_plot
    surface = 'plot' if target_is_plot else 'onroad' if layout is self._onroad_layout else 'offroad'
    immediate = surface in ('onroad', 'plot') and (ui_state.engaged or not ui_state.sm['carState'].standstill)
    self._surface.change(surface, time.monotonic(), instant=immediate)
    if surface == 'offroad':
      self._scroller.scroll_to(layout.rect.x, smooth=True)
    elif self._surface.start_time is None and self._shown_surface == surface:
      # Already showing this surface but the driver swiped to another page: slide back to the road view (or plot).
      self._scroller.scroll_to(self._scroller.scroll_panel.get_offset() - self._page_offset(layout), smooth=True)

  def _sync_offroad_scroll(self, smooth: bool = False):
    layout = self._home_layout if self._trip.visible(time.monotonic()) else self._info_layout
    if self._alerts_layout.active_alerts():
      layout = self._alerts_layout
    if smooth:
      self._scroller.scroll_to(layout.rect.x, smooth=True)
      return
    # Reset ongoing swipe/filter state before selecting the home or an alert.
    self._scroller.show_event()
    self._scroller.scroll_panel.set_offset(self._page_offset(layout))

  def _sample_trip(self, now: float):
    sm = ui_state.sm
    cs = sm['carState']
    fresh = (sm.valid['carState'] and sm.alive['carState'] and
             sm.recv_frame['carState'] >= ui_state.started_frame and
             0 <= now - sm.recv_time['carState'] < 0.5 and
             0 <= now - sm.logMonoTime['carState'] / 1e9 < 0.5 and cs.canValid and not cs.canTimeout)
    self._trip.sample(now, float(cs.vEgoCluster or cs.vEgo) if fresh else None)

  def _render(self, _):
    if not self._setup:
      self._sync_offroad_scroll()
      self._prev_active_alerts = self._alerts_layout.active_alerts()
      self._prev_onroad = ui_state.started
      if ui_state.started:
        self._trip.start(time.monotonic())
        self._surface.change('onroad', time.monotonic(), instant=True)
      self._setup = True

    surface, fade_alpha = self._surface.state(time.monotonic())
    if surface != self._shown_surface:
      self._shown_surface = surface
      self._align_pages(surface)
    if (self._robot_face.is_face_mode and not gui_app.widget_in_stack(self._settings_layout)
        and not gui_app.widget_in_stack(self._onboarding_window)):
      self._robot_face.render(self._rect)
    else:
      super()._render(self._rect)
    draw_b1_badge(self._rect, top=52, right_margin=24)

    alpha = max(fade_alpha, self._screen_alpha)
    if alpha > 0:
      rl.draw_rectangle_rec(self._rect, rl.Color(0, 0, 0, int(255 * alpha)))

    self._handle_ssikssik_record_cmd(ui_state.sm)

  def update_without_render(self):
    # 네이티브가 주행 화면을 그리는 동안 _render 대신 돈다
    self._handle_transitions()
    self._handle_ssikssik_record_cmd(ui_state.sm)

  def open_settings_from_road(self, toggles: bool):
    gui_app.push_widget(self._settings_layout)

  def _handle_transitions(self):
    now = time.monotonic()
    # The timeout callback arms the wake fade before rendering is suspended.
    self._screen_alpha = self._screen_fade.alpha(
      now, awake=device.awake, offroad=not ui_state.started and not ui_state.ignition,
      sleep_at=device._interaction_time, enabled=not PC,
    )
    # Don't pop if onboarding
    if not self._setup or gui_app.widget_in_stack(self._onboarding_window):
      return

    if ui_state.started != self._prev_onroad:
      self._prev_onroad = ui_state.started
      self._next_onroad_param_check = 0.0

      # onroad: after delay, pop nav stack and scroll to onroad
      # offroad: immediately scroll to home, but don't pop nav stack (can stay in settings)
      if ui_state.started:
        self._trip.start(now)
        self._onroad_time_delay = rl.get_time()
      else:
        self._trip.finish(now)
        self._onroad_time_delay = None
        self._in_plot_mode = False
        self._show_plot_mode = 0
        self._surface.change('offroad', now)
        # While the road view is still shown, the home is lined up at the fade midpoint instead (_align_pages).
        if self._shown_surface == 'offroad':
          self._sync_offroad_scroll()

    if ui_state.started:
      self._sample_trip(now)
    else:
      active_alerts = self._alerts_layout.active_alerts()
      if active_alerts != self._prev_active_alerts:
        self._prev_active_alerts = active_alerts
        self._sync_offroad_scroll(smooth=True)

    # FIXME: these two pops can interrupt user interacting in the settings
    if self._onroad_time_delay is not None and rl.get_time() - self._onroad_time_delay >= ONROAD_DELAY:
      gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
      self._onroad_time_delay = None

    if ui_state.started:
      if now >= self._next_onroad_param_check:
        self._cached_show_plot_mode = ui_state.params.get_int("ShowPlotMode")
        self._cached_cluster_hud_connected = ui_state.params.get_bool("ClusterHudConnected")
        self._next_onroad_param_check = now + 0.5
      show_plot_mode = self._cached_show_plot_mode
      cluster_hud_connected = self._cached_cluster_hud_connected
      self._onroad_layout.set_cluster_hud_connected(
        cluster_hud_connected,
        ui_state.show_camera_with_cluster,
      )
      # 그래프는 네이티브 모드에서 구독하지 않는 메시지를 쓴다
      effective_plot_mode = 0 if cluster_hud_connected or native_active() else show_plot_mode
      if effective_plot_mode != self._show_plot_mode:
        self._show_plot_mode = effective_plot_mode
        if self._show_plot_mode > 0:
          self._scroll_to(self._debug_layout)
        else:
          self._in_plot_mode = False
          self._scroll_to(self._onroad_layout)
    else:
      self._next_onroad_param_check = 0.0

    # When car leaves standstill, pop nav stack and scroll to onroad
    CS = ui_state.sm["carState"]
    if ui_state.started and self._surface.target in ('onroad', 'plot') and (ui_state.engaged or not CS.standstill):
      self._surface.change(self._surface.target, now, instant=True)
    if ui_state.started and not CS.standstill and self._prev_standstill:
      gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
    self._prev_standstill = CS.standstill

  def _on_interactive_timeout(self):
    # Don't pop if onboarding
    if gui_app.widget_in_stack(self._onboarding_window):
      return

    if ui_state.started:
      # Don't pop if at standstill
      if not ui_state.sm["carState"].standstill:
        gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
    else:
      # Screen turns off on timeout offroad, so pop immediately without animation
      self._screen_fade.was_awake = False
      gui_app.pop_widgets_to(self, instant=True)
      self._in_plot_mode = False
      self._sync_offroad_scroll()
      self._surface.change('offroad', time.monotonic(), instant=True)

  def _on_bookmark_clicked(self):
    user_bookmark = messaging.new_message('bookmarkButton')
    user_bookmark.valid = True
    self._pm.send('bookmarkButton', user_bookmark)
