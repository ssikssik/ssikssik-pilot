import json
import math
import time
import pyray as rl
from openpilot.selfdrive.ssikssik.deceleration_source import external_navigation_connected, navigation_status_presentation
from openpilot.selfdrive.ui.mici.onroad.blind_spot_indicators import COMPACT_TOP
from openpilot.selfdrive.ui.mici.onroad.wayon_hud import WayonHud
from openpilot.selfdrive.ui.onroad.jetlink_badge import (BADGE_GAP, BADGE_INSET, BADGE_OUTLINE, BADGE_SCALE, JETLINK_COLORS,
                                                         draw_badge_box, draw_jetlink_badge)
from openpilot.selfdrive.ui.signal_status import signal_detection_paused
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.hardware.usbgpu import usbgpu_badge_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import multilang
from openpilot.selfdrive.car.parallax_auto import OFF, READY, SECTION, CROSSING, CURVE, STOPPED_LEAD
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.text_draw import draw_text_ui_style
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.cereal import log

EventName = log.OnroadEvent.EventName
# Keep tuple (not set) for cereal _DynamicEnum equality: hashes differ from int constants.
_PRE_LANE_CHANGE_LEFT = EventName.preLaneChangeLeft
_PRE_LANE_CHANGE_RIGHT = EventName.preLaneChangeRight
_LANE_CHANGE_ACTIVE_EVENTS = (
  EventName.laneChange,
  EventName.autoOvertake,
  EventName.autoOvertakeReturn,
  EventName.keepRightLane,
)

# Constants
SET_SPEED_NA = 255
VNAVI_COLOR = rl.Color(199, 125, 255, 230)
NAVI_COLOR = rl.Color(244, 172, 54, 230)
_OBD_RED = rl.Color(255, 70, 70, 255)
_OBD_UNIT_COLOR = rl.Color(170, 170, 170, 235)
_OBD_UNIT_SIDE_COLOR = rl.Color(170, 170, 170, 140)
_OBD_LABEL_BG = rl.Color(0, 0, 0, 170)
_OBD_TIRE_COLORS = {"psi": rl.WHITE, "low": _OBD_RED, "tire_temp": rl.WHITE}
_TL_RED = rl.Color(255, 70, 70, 245)
_TL_GREEN = rl.Color(0, 220, 80, 245)
_TL_BORDER = rl.Color(255, 255, 255, 220)
_TL_ARROW_GREEN = rl.Color(0, 255, 100, 240)
_TL_UTURN_YELLOW = rl.Color(255, 220, 80, 240)

# OBD side column (ObdBleDongle -> obdData). Pure helper so the rules are testable on a host.
OBD_TIRE_STALE_NS = 30 * 10**9  # tiresMonoTime older than this shows "--"
OBD_TIRE_LOW_PSI = 31.0  # below this the column shows that tire in red
OBD_TIRE_NAMES = ("FL", "FR", "RL", "RR")
OBD_SIDE_LABEL_SEC = 5.0  # what-is-this labels after entering the driving screen or tapping the column
# Colours (owner 12-12, fixed): battery rows light green; power and the BMS limit turn orange while charging (regen).
OBD_BATT_RGB, OBD_CHARGE_RGB = (200, 255, 215), (255, 160, 60)


def obd_side_layout(height: float, badge_height: int, count: int) -> tuple[float, float, int]:
  # Keep the usual 30 px rows unless the bottom badges would cover the last reading.
  pitch = min(30, (height - badge_height - 57) / count)
  return 57 + pitch / 2, pitch, min(23, int(pitch) - 2)


def obd_side_rows(tires, tires_mono_ns, now_ns, batt_temp, pack_voltage=math.nan, pack_power=math.nan,
                  limit_out=math.nan, limit_in=math.nan):
  """[(value, unit, label, kind, rgb)] top to bottom (owner 12-11: one number per item instead of the 2x2 tire grid).

  rgb: the battery group's colour (OBD_CHARGE_RGB for power and limit while charging, else OBD_BATT_RGB), None for the
  fixed tire colours.

  Owner 12-12 order: battery group (pack voltage, power kW + driving / - regen, BMS limit, battery temperature; EV
  only) then tire group (pressure, temperature; white, a low tire red). kind: "volt" | "power" | "limit" | "batt_temp"
  | "psi" | "low" | "tire_temp".
  - limit (one line, smaller font; owner 12-12): follows the power row's sign. Discharging -> available discharge
    power ("277", green), regen (power row shows a minus) -> available charge power with the same minus ("-147",
    orange like the regen power). Unit "max" and drawn translucent and smaller so it reads as a side value, not the
    current power (owner 12-12, over a box or a usage bar).
  - tire pressure: 4-tire average. An average hides one low tire (30 + 40 x 3 = 37.5), so when any read is below
    OBD_TIRE_LOW_PSI the lowest tire's psi and position show instead (kind "low", red).
  - tire temperature: 4-tire average.
  - battery temperature: BMS battTempMax; the caller passes NaN unless an EV profile is publishing, so the row only
    exists on EVs.
  NaN tires are left out of the averages. A row without a value is left out (owner 12-12: no "--"), so no fresh read
  gives no tire rows at all. tiresMonoTime and now_ns are both CLOCK_MONOTONIC.
  """
  fresh = len(tires) == 4 and tires_mono_ns > 0 and 0 <= now_ns - tires_mono_ns <= OBD_TIRE_STALE_NS
  psi_sum = 0.0
  psi_count = 0
  lowest_psi = math.inf
  lowest_name = ""
  temp_sum = 0.0
  temp_count = 0
  if fresh:
    for t, name in zip(tires, OBD_TIRE_NAMES, strict=True):
      p = t.pressurePsi
      if math.isfinite(p):
        psi_sum += p
        psi_count += 1
        if p < lowest_psi:
          lowest_psi = p
          lowest_name = name
      c = t.temperatureC
      if math.isfinite(c):
        temp_sum += c
        temp_count += 1
  rows = []
  if math.isfinite(pack_voltage) and pack_voltage > 0:
    rows.append((f"{round(pack_voltage)}", "V", "pack voltage", "volt", OBD_BATT_RGB))
  regen = math.isfinite(pack_power) and round(pack_power) < 0  # same test as the "-5" the power row shows
  flow_rgb = OBD_CHARGE_RGB if regen else OBD_BATT_RGB
  if math.isfinite(pack_power):
    rows.append((f"{round(pack_power)}", "kW", "power", "power", flow_rgb))
  limit = limit_in if regen else limit_out
  if math.isfinite(limit) and limit > 0:
    rows.append((f"{'-' if regen else ''}{round(limit)}", "max", "max charge" if regen else "max discharge", "limit",
                 flow_rgb))
  if math.isfinite(batt_temp):
    rows.append((f"{round(batt_temp)}", "°C", "battery temperature", "batt_temp", OBD_BATT_RGB))
  if psi_count > 0:
    if lowest_psi < OBD_TIRE_LOW_PSI:
      rows.append((f"{lowest_psi:.1f}", lowest_name, "tire pressure", "low", None))  # position in the unit slot: "29.8RR"
    else:
      rows.append((f"{psi_sum / psi_count:.1f}", "psi", "tire pressure", "psi", None))
  if temp_count > 0:
    rows.append((f"{round(temp_sum / temp_count)}", "°C", "tire temperature", "tire_temp", None))
  return rows


class TurnIntent(Widget):
  FADE_IN_ANGLE = 30  # degrees

  def __init__(self):
    super().__init__()
    self._pre = False
    self._turn_intent_direction: int = 0

    self._turn_intent_alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._turn_intent_rotation_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._txt_turn_intent_left: rl.Texture = gui_app.texture('icons_mici/turn_intent_left.png', 50, 20)
    self._txt_turn_intent_right: rl.Texture = gui_app.texture('icons_mici/turn_intent_left.png', 50, 20, flip_x=True)

  def _render(self, _):
    alpha = self._turn_intent_alpha_filter.x
    if alpha > 1e-2:
      turn_intent_texture = self._txt_turn_intent_right if self._turn_intent_direction == 1 else self._txt_turn_intent_left
      src_rect = rl.Rectangle(0, 0, turn_intent_texture.width, turn_intent_texture.height)
      dest_rect = rl.Rectangle(self._rect.x + self._rect.width / 2, self._rect.y + self._rect.height / 2,
                               turn_intent_texture.width, turn_intent_texture.height)

      origin = (turn_intent_texture.width / 2, self._rect.height / 2)
      color = rl.Color(255, 255, 255, int(255 * alpha))
      rl.draw_texture_pro(turn_intent_texture, src_rect, dest_rect, origin, self._turn_intent_rotation_filter.x, color)

  def _update_state(self) -> None:
    left = False
    right = False
    active = False
    for e in ui_state.sm['onroadEvents']:
      name = e.name
      if name == _PRE_LANE_CHANGE_LEFT:
        left = True
        break
      if name == _PRE_LANE_CHANGE_RIGHT:
        right = True
      elif not active and name in _LANE_CHANGE_ACTIVE_EVENTS:
        active = True

    if left or right:
      # pre lane change
      if not self._pre:
        self._turn_intent_rotation_filter.x = self.FADE_IN_ANGLE if left else -self.FADE_IN_ANGLE

      self._pre = True
      self._turn_intent_direction = -1 if left else 1
      self._turn_intent_alpha_filter.update(1)
      self._turn_intent_rotation_filter.update(0)
    elif active:
      # fade out and rotate away
      self._pre = False
      self._turn_intent_alpha_filter.update(0)

      if self._turn_intent_direction == 0:
        # unknown. missed pre frame?
        self._turn_intent_rotation_filter.update(0)
      else:
        self._turn_intent_rotation_filter.update(self._turn_intent_direction * self.FADE_IN_ANGLE)
    else:
      # didn't complete lane change, just hide
      self._pre = False
      self._turn_intent_direction = 0
      self._turn_intent_alpha_filter.update(0)
      self._turn_intent_rotation_filter.update(0)


def _navigation_status(sm) -> tuple[str, int] | None:
  # Navigation availability is independent of speed-control state. Vehicle
  # CAN candidates also change activeCarrot, so it cannot identify an
  # external navigation connection.
  ssikssik_man = sm['carrotMan']
  vehicle_navi_available = bool(getattr(ssikssik_man, "vehicleNaviAvailable", False))
  try:
    ssikssik_man_fresh = bool(sm.alive['carrotMan'] and sm.valid['carrotMan'])
  except (AttributeError, KeyError):
    ssikssik_man_fresh = False
  try:
    ssikssik_navi_connected = bool(
      sm.alive['carrotNavi']
      and sm.valid['carrotNavi']
      and getattr(sm['carrotNavi'], "connected", False)
    )
  except Exception:
    ssikssik_navi_connected = False
  remote = "" if (ssikssik_navi_connected or not ssikssik_man_fresh) else getattr(ssikssik_man, "remote", "")
  external_navi_connected = external_navigation_connected(remote, ssikssik_navi_connected)
  return navigation_status_presentation(vehicle_navi_available, external_navi_connected)


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._traffic_light_info = None
    self._traffic_light_next_read: float = 0.0
    self._traffic_light_cached = None
    self._traffic_light_cached_ts: float = 0.0
    self.is_cruise_set: bool = False
    self.set_speed: float = SET_SPEED_NA
    self._set_speed_changed_time: float = 0
    self._engaged: bool = False

    self._can_draw_top_icons = True
    self.lane_position_visible = False
    self._status_timer_visible = False
    self._show_wheel_critical = False
    self._side_labels_until = 0.0  # monotonic s until the side column names show (show_side_labels)

    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._jetson_wordmark = gui_app.texture("icons_mici/onroad/jetson_wordmark.png")
    self._vnavi_wordmark = gui_app.texture("icons_mici/onroad/vnavi_wordmark.png")
    self._navi_wordmark = gui_app.texture("icons_mici/onroad/navi_wordmark.png")
    self._font_display: rl.Font = gui_app.font(FontWeight.DISPLAY)

    self._turn_intent = TurnIntent()
    self._wayon_hud = WayonHud()
    self._debug_traffic_light = False

  def set_wheel_critical_icon(self, critical: bool):
    """Set the wheel icon to critical or normal state."""
    self._show_wheel_critical = critical

  def set_can_draw_top_icons(self, can_draw_top_icons: bool):
    """Set whether to draw the top part of the HUD."""
    self._can_draw_top_icons = can_draw_top_icons

  def drawing_top_icons(self) -> bool:
    return self._wayon_hud.drawing_top_icons()

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    # Expiry/colour changes are evaluated on every UI frame, including reuse.
    self._traffic_light_info = self._get_traffic_light_info()
    sm = ui_state.sm
    if sm.recv_frame["carState"] < ui_state.started_frame:
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      return

    car_state = sm['carState']

    v_cruise_cluster = car_state.vCruiseCluster
    set_speed = (
      sm['controlsState'].deprecated.vCruise if v_cruise_cluster == 0.0 else v_cruise_cluster
    )
    engaged = sm['selfdriveState'].enabled
    if (set_speed != self.set_speed and engaged) or (engaged and not self._engaged):
      self._set_speed_changed_time = rl.get_time()
    self._engaged = engaged
    self.set_speed = set_speed
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""
    self._wayon_hud.draw(rect, self)
    if self._can_draw_top_icons or self._status_timer_visible:
      self._draw_traffic_light_info(int(rect.x + 212), int(rect.y + 40))
    if self._can_draw_top_icons and not self._status_timer_visible:
      self._draw_parallax_status(rect)

  def _draw_parallax_status(self, rect: rl.Rectangle) -> None:
    sm = ui_state.sm
    if self._show_wheel_critical or not ui_state.started or not (
        sm.valid['carState'] and sm.alive['carState'] and sm.recv_frame['carState'] >= ui_state.started_frame):
      return
    section = getattr(sm['carState'], 'parallaxAutoState', 0)
    korean = multilang.language == 'ko'
    if section == OFF:
      text, color = ("PX 꺼짐" if korean else "PX OFF"), rl.Color(255, 165, 0, 230)
    elif section in (READY, SECTION, CROSSING, CURVE, STOPPED_LEAD):
      if (section != READY and sm.valid['carControl'] and sm.alive['carControl'] and
          sm.recv_frame['carControl'] >= ui_state.started_frame and sm['carControl'].actuators.parallaxActive):
        labels = {SECTION: ("PX 작동", "PX AUTO"), CROSSING: ("PX 통과", "PX CROSS"),
                  CURVE: ("커브 감속", "PX CURVE"), STOPPED_LEAD: ("앞차 감속", "PX LEAD")}
        text, color = labels[section][0 if korean else 1], rl.Color(0, 255, 0, 230)
      else:
        text, color = ("PX 레디" if korean else "PX READY"), rl.Color(100, 220, 255, 230)
    else:
      return
    draw_text_ui_style(text, rect.x + rect.width * 0.5, rect.y + 30, 21, color,
                       font=self._font_display, border_width=1.0, shadow_offset=4.0, align="center", y_offset=0.0)

  def set_status_timer_visible(self, visible: bool):
    self._status_timer_visible = visible

  def _draw_egpu_badge(self, right: float, bottom: float, opacity: float) -> "rl.Rectangle | None":
    jetlink_badge = getattr(ui_state, 'jetlink_badge', None)
    recovery_badge = getattr(ui_state, 'usbgpu_recovery_badge', None)
    delivery_badge = getattr(ui_state, 'usbgpu_delivery_badge', None)
    # Keep runtime state visible while the shared USB hub re-enumerates; a
    # transient missing sysfs sample must not hide loading or failure details.
    if not (jetlink_badge or delivery_badge or
            ui_state.usbgpu_present or ui_state.usbgpu_active or
            ui_state.usbgpu_loading or ui_state.usbgpu_startup_failed):
      return

    state = usbgpu_badge_state(ui_state.usbgpu_compiled, ui_state.usbgpu_loading,
                               ui_state.usbgpu_active, ui_state.usbgpu_startup_failed,
                               ui_state.usbgpu_compile_pending)
    text = "eGPU REBOOT" if state == "compile_pending" else "eGPU ERROR" if state == "error" else "eGPU"
    if delivery_badge and not (ui_state.usbgpu_active or ui_state.usbgpu_loading or ui_state.usbgpu_startup_failed):
      text, state = delivery_badge
    if recovery_badge and not ui_state.usbgpu_active:
      text, state = recovery_badge
    r, g, b, a = {
      "active": (0, 255, 0, 230),
      "loading": (255, 255, 0, 230),
      "error": (255, 0, 0, 230),
      "compile_pending": (255, 165, 0, 230),
      "not_compiled": (255, 165, 0, 230),
      "ready": (255, 255, 255, 210),
    }[state]
    color = rl.Color(r, g, b, round(a * opacity))
    return self._draw_corner_label(text, right, bottom, color, rl.Color(0, 0, 0, round(150 * opacity)), color)

  def _draw_corner_label(self, text, right, bottom, color, fill, outline):
    badge = draw_badge_box(right, bottom, fill, outline)
    # Extended eGPU statuses keep both words without widening the column.
    lines = text.split(" ", 1)
    row_height = badge.height / len(lines)
    for i, line in enumerate(lines):
      font = self._font_semi_bold if line.isascii() else self._font_display
      size = (22 if len(lines) == 1 else 13) * BADGE_SCALE
      measured = measure_text_cached(font, line, size)
      limit = badge.width - 4
      if measured.x > limit:
        size *= limit / measured.x
        measured = measure_text_cached(font, line, size)
      x = badge.x + (badge.width - measured.x) / 2
      y = badge.y + i * row_height + (row_height - measured.y) / 2
      rl.draw_text_ex(font, line, rl.Vector2(x, y), size, 0, color)
    return badge

  def draw_corner_badges(self, rect: rl.Rectangle, alert=None) -> int:
    """Draw from the bottom up and return the height to reserve on the right rail."""
    if not ui_state.started:
      return 0
    opacity = self._wayon_hud.corner_badge_opacity()
    if alert is not None or self._status_timer_visible or opacity <= 0.:
      return 0

    right, bottom = rect.x + rect.width - BADGE_INSET, rect.y + rect.height - BADGE_INSET
    bounds = None
    status = _navigation_status(ui_state.sm)
    if status is not None:
      wordmark, color = (self._navi_wordmark, NAVI_COLOR) if status[0] == "NAVI" else (self._vnavi_wordmark, VNAVI_COLOR)
      bounds = draw_jetlink_badge(wordmark, color, right, bottom, opacity)
      bottom = bounds.y - BADGE_GAP

    if ui_state.jetlink_badge and not ui_state.usbgpu_active and not ui_state.usbgpu_recovery_badge:
      color = JETLINK_COLORS.get(ui_state.jetlink_badge[1])
      if color is not None:
        bounds = draw_jetlink_badge(self._jetson_wordmark, color, right, bottom, opacity)
    else:
      model = self._draw_egpu_badge(right, bottom, opacity)
      if model is not None:
        bounds = model

    if ui_state.noo_badge is not None:
      if bounds is not None:
        bottom = bounds.y - BADGE_GAP
      if ui_state.noo_badge == "active":
        fill = outline = rl.Color(0, 200, 70, round(235 * opacity))
        color = rl.Color(0, 0, 0, round(255 * opacity))
      else:
        fill = rl.Color(0, 0, 0, round(150 * opacity))
        color = outline = (rl.Color(255, 255, 255, round(210 * opacity)) if ui_state.noo_badge == "waiting"
                           else rl.Color(255, 165, 0, round(230 * opacity)))
      bounds = self._draw_corner_label("NOO", right, bottom, color, fill, outline)
    return math.ceil(rect.y + rect.height - bounds.y + BADGE_OUTLINE) if bounds is not None else 0

  def show_side_labels(self) -> bool:
    """Start the OBD_SIDE_LABEL_SEC labels. False when they are already up, so a tap then does its normal job."""
    now = time.monotonic()
    if now < self._side_labels_until:
      return False
    self._side_labels_until = now + OBD_SIDE_LABEL_SEC
    return True

  def draw_obd_tires_side(self, rect: rl.Rectangle, badge_height: int) -> None:
    """Draw battery and tire readings along the right edge, above the corner badges."""
    if not (ui_state.started and ui_state.obd_ble_dongle):
      return
    sm = ui_state.sm
    obd = sm['obdData']
    ev = obd.profile == "ev" and sm.alive['obdData']
    rows = obd_side_rows(obd.tires, obd.tiresMonoTime, time.monotonic_ns(), obd.battTempMax if ev else math.nan,
                         obd.packVoltage if ev else math.nan, obd.packPower if ev else math.nan,
                         obd.availDischargePower if ev else math.nan, obd.availChargePower if ev else math.nan)
    if not rows:
      return
    # OBD readings are drawn last. Keep them above the compact icon throughout its fade.
    if self.lane_position_visible and self._wayon_hud.corner_badge_opacity() < 1.:
      badge_height = max(badge_height, int(rect.height) - COMPACT_TOP + 4)
    first, pitch, font_size = obd_side_layout(rect.height, badge_height, len(rows))
    first += rect.y
    font, right = self._font_display, rect.x + rect.width - 2
    side_size = round(font_size * 16 / 23)
    show_labels = time.monotonic() < self._side_labels_until
    min_left = math.inf
    for i, (value, unit, _, kind, rgb) in enumerate(rows):
      side = kind == "limit"  # the BMS limit: smaller and translucent, a side value under the power row
      size = side_size if side else font_size
      color = rl.Color(*rgb, 140 if side else 255) if rgb is not None else _OBD_TIRE_COLORS[kind]
      value_size, unit_size = measure_text_cached(font, value, size), measure_text_cached(font, unit, 8)
      top = first + pitch * i - value_size.y / 2
      baseline = top + value_size.y * 0.88  # KaiGenGothicKR ascent / (ascent + descent): units sit on the digits' baseline
      value_right = right - unit_size.x - 1
      if show_labels:
        left = value_right - value_size.x
        if left < min_left:
          min_left = left
      draw_text_ui_style(value, value_right, top, size, color, font=font, border_width=1.0, shadow_offset=2.0,
                         align="right_top", y_offset=0.0)
      draw_text_ui_style(unit, right, baseline - unit_size.y * 0.88, 8,
                         _OBD_RED if kind == "low" else (_OBD_UNIT_SIDE_COLOR if side else _OBD_UNIT_COLOR),
                         font=font, border_width=0.0, shadow_offset=1.0, align="right_top", y_offset=0.0)
    if show_labels:
      label_right = min_left - 8
      label_w = max(measure_text_cached(font, label, font_size).x for _, _, label, _, _ in rows)
      rl.draw_rectangle_rounded(rl.Rectangle(label_right - label_w - 8, first - pitch / 2, label_w + 14, pitch * len(rows)),
                                0.15, 8, _OBD_LABEL_BG)
      for i, (_, _, label, kind, rgb) in enumerate(rows):
        draw_text_ui_style(label, label_right, first + pitch * i, font_size,
                           rl.Color(*rgb, 255) if rgb is not None else _OBD_TIRE_COLORS[kind],
                           font=font, border_width=1.0, shadow_offset=2.0, align="right_center", y_offset=0.0)

  def _get_traffic_light_info(self):
    if signal_detection_paused(ui_state.sm):
      return None
    # debug demo
    if getattr(self, "_debug_traffic_light", False):
      now = time.monotonic()
      demo_list = (
        ("red", 13),
        ("green", 8),
        ("left", 7),
        ("right", 5),
        ("uturn", 4),
      )
      lamp, remain = demo_list[int(now // 2) % len(demo_list)]
      return {"lamp": lamp, "remain": remain, "ts": now}

    now = time.monotonic()
    if now >= getattr(self, "_traffic_light_next_read", 0.0):
      self._traffic_light_next_read = now + 0.25
      cached = None
      cached_ts = 0.0
      try:
        raw = ui_state.params_memory.get("TrafficLight")
        if isinstance(raw, (bytes, bytearray)):
          raw = raw.decode("utf-8", errors="ignore")
        if raw:
          d = json.loads(raw)
          lamp = str(d.get("lamp", "")).strip()
          remain = int(d.get("remain", 0))
          ts = float(d.get("ts", 0.0))
          if lamp in ("red", "green", "left", "right", "uturn") and remain > 0:
            cached = {"lamp": lamp, "remain": remain}
            cached_ts = ts
      except Exception:
        cached = None
        cached_ts = 0.0
      self._traffic_light_cached = cached
      self._traffic_light_cached_ts = cached_ts

    cached = getattr(self, "_traffic_light_cached", None)
    if cached is None:
      return None
    cached_ts = getattr(self, "_traffic_light_cached_ts", 0.0)
    # 1초마다 들어온다고 했으니, 2.5초 정도 지나면 stale로 보고 숨김
    if cached_ts > 0.0 and (now - cached_ts) > 2.5:
      return None
    return cached

  def _draw_traffic_light_lamp(self, lamp: str, cx: int, cy: int, size: int) -> None:
    if lamp == "red":
      rl.draw_circle(cx, cy, size, _TL_RED)
      rl.draw_circle_lines(cx, cy, size, _TL_BORDER)
      return

    if lamp == "green":
      rl.draw_circle(cx, cy, size, _TL_GREEN)
      rl.draw_circle_lines(cx, cy, size, _TL_BORDER)
      return

    if lamp == "left":
      txt = "<-"
      color = _TL_ARROW_GREEN
    elif lamp == "right":
      txt = "->"
      color = _TL_ARROW_GREEN
    elif lamp == "uturn":
      txt = "U"
      color = _TL_UTURN_YELLOW
    else:
      return

    font_size = int(size * 2.0)
    draw_text_ui_style(txt, cx, cy, font_size, color, font=self._font_display, border_width=1.0, shadow_offset=8.0, align="center", y_offset=0.0)

  def _draw_traffic_light_info(self, pos_x: int, pos_y: int) -> bool:
    info = self._traffic_light_info
    if not info:
      return False

    lamp = info["lamp"]
    remain = str(info["remain"])

    lamp_size = 24
    remain_font = 28
    gap = 5

    remain_size = measure_text_cached(self._font_semi_bold, remain, remain_font)

    lamp_cx = pos_x + lamp_size
    lamp_cy = int(pos_y)

    self._draw_traffic_light_lamp(lamp, lamp_cx, lamp_cy, lamp_size)

    text_x = lamp_cx + lamp_size + gap
    text_y = int(pos_y - remain_size.y / 2)

    draw_text_ui_style(remain, text_x, text_y, remain_font, rl.Color(255, 255, 255, 235),
                       font=self._font_display, border_width=1.0, shadow_offset=8.0, align="left_top", y_offset=0.0)

    return True
