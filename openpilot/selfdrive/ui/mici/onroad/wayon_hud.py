"""Wayon C4 presentation; all vehicle and alert decisions stay in their owners."""
import pyray as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ssikssik.drive_mode_profile import VehicleDriveMode, normalize_drive_mode
from openpilot.selfdrive.ui.mici.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.mici.onroad.deceleration_badge import DecelerationBadge, selected_deceleration
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state
from openpilot.system.ui.lib.application import gui_app
try:
  from openpilot.system.ui.lib.multilang import multilang as _multilang
except ImportError:
  _multilang = None
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached


_MODE_BADGES = {
  VehicleDriveMode.eco: ("ECO", 18, rl.Color(64, 229, 193, 255)),
  VehicleDriveMode.normal: ("NORM", 15, rl.Color(255, 225, 0, 255)),
  VehicleDriveMode.sport: ("SPORT", 14, rl.Color(255, 53, 53, 255)),
  VehicleDriveMode.snow: ("SNOW", 15, rl.Color(255, 255, 255, 255)),
  VehicleDriveMode.gt: ("GT", 20, rl.Color(182, 255, 0, 255)),
  VehicleDriveMode.myDrive: ("MY", 20, rl.Color(186, 123, 255, 255)),
}
_MODE_BACKGROUND = rl.Color(4, 7, 11, 222)


def _font_id(font):
  tex = getattr(font, "texture", None)
  if tex is None:
    return id(font)
  return (getattr(tex, "id", id(font)), getattr(font, "baseSize", 0), getattr(font, "glyphCount", 0), getattr(font, "glyphPadding", 0))


class WayonHud:
  def __init__(self):
    self._torque_bar = TorqueBar()
    self._torque_bar_direct = hasattr(self._torque_bar, "_update_state") and hasattr(self._torque_bar, "_render")
    self._deceleration_badge = DecelerationBadge()
    self._blind_spots = BlindSpotIndicators()
    self._wheel = gui_app.texture("icons_mici/wheel.png", 50, 50)
    self._critical_wheel = gui_app.texture("icons_mici/wheel_critical.png", 50, 50)
    self._exclamation = gui_app.texture("icons_mici/exclamation_point.png", 9, 44)
    self._wheel_src = rl.Rectangle(0, 0, self._wheel.width, self._wheel.height)
    self._critical_wheel_src = rl.Rectangle(0, 0, self._critical_wheel.width, self._critical_wheel.height)
    self._wheel_origin = rl.Vector2(25, 25)
    self._turn_intent_ref = None
    self._turn_intent_direct = False
    self._turn_rect_key = None
    self._turn_rect = None
    self._wheel_dest_key = None
    self._wheel_dest = None
    self._wheel_color_key = None
    self._wheel_color = None
    self._speed_pos_key = None
    self._speed_positions = None
    self._speed_size_key = None
    self._speed_size = 112.0
    self._max_text_key = None
    self._max_text = None
    self._speed_alpha = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._wheel_alpha = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._wheel_y = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self.reset()

  def reset(self):
    self._deceleration_badge.reset()
    self._blind_spots.reset()
    self._speed_alpha.x = self._wheel_alpha.x = self._wheel_y.x = 0
    self._torque_bar._torque_filter.x = self._torque_bar._torque_line_alpha_filter.x = 0
    self._torque_bar.lateral_active = False
    self._started_frame = ui_state.started_frame

  def drawing_top_icons(self) -> bool:
    return self._speed_alpha.x > 1e-2

  def corner_badge_opacity(self) -> float:
    # Clock and robot views skip draw() but still show the corner badges.
    if ui_state.clock_ui or ui_state.robot_ui:
      self._blind_spots.update()
    # Reverse the same fade even if detection flickers. Clear the corner
    # before the warning reaches full opacity so its image stays legible.
    t = min(1., self._blind_spots.right_opacity / 0.7)
    return 1. - t * t * (3. - 2. * t)

  def draw(self, rect: rl.Rectangle, hud):
    started_frame = ui_state.started_frame
    if self._started_frame != started_frame:
      self.reset()
    sm = ui_state.sm
    valid = sm.valid
    alive = sm.alive
    recv_frame = sm.recv_frame
    fresh = (
      ui_state.started and
      valid["carState"] and alive["carState"] and recv_frame["carState"] >= started_frame and
      valid["selfdriveState"] and alive["selfdriveState"] and recv_frame["selfdriveState"] >= started_frame
    )
    # BSM only needs fresh carState; loss of the model/control stream must not hide it.
    self._blind_spots.update()
    bsm_visible = self._blind_spots.detected

    # ssikssik can steer with ACC disabled; preserve its active-steering indication.
    lateral_active = (
      fresh and valid['carControl'] and alive['carControl'] and
      recv_frame['carControl'] >= started_frame and sm['carControl'].latActive
    )
    self._torque_bar.lateral_active = lateral_active
    bottom_clear = fresh and not hud._status_timer_visible and not hud._show_wheel_critical
    if bottom_clear:
      if self._torque_bar_direct:
        self._torque_bar._rect = rect
        self._torque_bar._update_state()
        self._torque_bar._render(rect)
      else:
        self._torque_bar.render(rect)
    else:
      self._torque_bar._torque_filter.x = self._torque_bar._torque_line_alpha_filter.x = 0

    now = rl.get_time()
    # Warnings/timers take this space immediately, not after a fade-out.
    clear = hud._can_draw_top_icons and not hud._status_timer_visible
    if fresh and clear and not self._blind_spots.left_visible:
      show_speed = hud.is_cruise_set and hud._engaged and 0 <= now - hud._set_speed_changed_time < 2.5
      self._speed_alpha.update(show_speed)
    else:
      self._speed_alpha.x = 0
    if self.drawing_top_icons():
      self._draw_set_speed(rect, hud)

    deceleration = selected_deceleration(sm, started_frame) if fresh and clear and not hud._show_wheel_critical else None
    self._deceleration_badge.draw(rect, hud._font_semi_bold, deceleration, now)

    car_state = sm["carState"]
    if (bottom_clear and clear and not self._blind_spots.left_visible and
        getattr(car_state, "vehicleDriveModeFresh", False) and car_state.canValid):
      self._draw_drive_mode(rect, hud._font_semi_bold, car_state.vehicleDriveMode)
    critical = hud._show_wheel_critical
    if not critical and not hud._status_timer_visible:
      self._blind_spots.render(rect, compact=hud.lane_position_visible)
    # The original Wayon icons replace the ordinary wheel; critical warnings win.
    show_wheel = not bsm_visible and (lateral_active or (fresh and ui_state.status != UIStatus.DISENGAGED))
    self._wheel_alpha.update(255 if critical else 230 if show_wheel else 0)
    self._wheel_y.update(0 if critical or show_wheel else 25)
    if not fresh and not critical:
      return
    wheel, src_rect = (self._critical_wheel, self._critical_wheel_src) if critical else (self._wheel, self._wheel_src)
    cx, cy = rect.x + 46, rect.y + rect.height - 39 + self._wheel_y.x
    if bottom_clear and not bsm_visible:
      turn_key = (cx, cy)
      if turn_key != self._turn_rect_key:
        self._turn_rect_key = turn_key
        self._turn_rect = rl.Rectangle(cx - 50, cy - 50, 100, 100)
      turn_intent = hud._turn_intent
      if turn_intent is not self._turn_intent_ref:
        self._turn_intent_ref = turn_intent
        self._turn_intent_direct = hasattr(turn_intent, "_update_state") and hasattr(turn_intent, "_render")
      if self._turn_intent_direct:
        turn_intent._rect = self._turn_rect
        turn_intent._update_state()
        turn_intent._render(self._turn_rect)
      else:
        turn_intent.render(self._turn_rect)
    wheel_a = int(self._wheel_alpha.x)
    color_key = (lateral_active and not critical, wheel_a)
    if color_key != self._wheel_color_key:
      self._wheel_color_key = color_key
      self._wheel_color = rl.Color(0, 255, 0, wheel_a) if color_key[0] else rl.Color(255, 255, 255, wheel_a)
    dest_key = (cx, cy, wheel.width, wheel.height)
    if dest_key != self._wheel_dest_key:
      self._wheel_dest_key = dest_key
      self._wheel_dest = rl.Rectangle(cx, cy, wheel.width, wheel.height)
    rl.draw_texture_pro(wheel, src_rect, self._wheel_dest, self._wheel_origin,
                        -car_state.steeringAngleDeg if fresh else 0,
                        self._wheel_color)
    if critical:
      rl.draw_texture_ex(self._exclamation, rl.Vector2(cx + 30.5, cy - 22), 0, 1, rl.WHITE)

  @staticmethod
  def _draw_drive_mode(rect, font, mode):
    badge = _MODE_BADGES.get(normalize_drive_mode(mode))
    if badge is None:
      return
    text, size, color = badge
    # Centre 107 px from the left, bottom edge 5 px above the vNAVI row.
    box = rl.Rectangle(rect.x + 79, rect.y + rect.height - 37, 56, 26)
    rl.draw_rectangle_rounded(box, 0.7, 8, _MODE_BACKGROUND)
    rl.draw_rectangle_rounded_lines_ex(box, 0.7, 8, 1.9, color)
    measured = measure_text_cached(font, text, size)
    if measured.x > 52:
      size *= 52 / measured.x
      measured = measure_text_cached(font, text, size)
    pos = rl.Vector2(box.x + (box.width - measured.x) / 2, box.y + (box.height - measured.y) / 2)
    rl.draw_text_ex(font, text, pos, size, 0, color)

  def _draw_set_speed(self, rect: rl.Rectangle, hud):
    alpha = self._speed_alpha.x
    speed = hud.set_speed * (1 if ui_state.is_metric else 0.621371)
    text = str(round(speed))
    font_display = hud._font_display
    size_key = (text, _font_id(font_display))
    if size_key != self._speed_size_key:
      self._speed_size_key = size_key
      measured = measure_text_cached(font_display, text, 112)
      self._speed_size = 112 * min(1, 190 / max(1, measured.x))
    pos_key = (rect.x, rect.y)
    if pos_key != self._speed_pos_key:
      self._speed_pos_key = pos_key
      self._speed_positions = (
        rl.Vector2(rect.x + 81, rect.y + 81),
        rl.Vector2(rect.x + 17, rect.y - 4),
        rl.Vector2(rect.x + 25, rect.y + 109),
      )
    grad_center, speed_pos, max_pos = self._speed_positions
    lang = _multilang.language if _multilang is not None else None
    max_key = (lang, tr)
    if max_key != self._max_text_key:
      self._max_text_key = max_key
      self._max_text = tr("MAX")
    rl.draw_circle_gradient(grad_center, 81, rl.Color(0, 0, 0, int(127 * alpha)), rl.BLANK)
    color = rl.Color(255, 255, 255, int(230 * alpha))
    rl.draw_text_ex(font_display, text, speed_pos, self._speed_size, 0, color)
    rl.draw_text_ex(hud._font_semi_bold, self._max_text, max_pos, 36, 0, color)
