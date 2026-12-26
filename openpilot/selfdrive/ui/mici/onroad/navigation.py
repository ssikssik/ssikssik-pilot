"""Read-only turn guidance over the C4 camera viewport."""
import itertools
import math
import time

import pyray as rl

from openpilot.selfdrive.ui.b1_badge import current_status as b1_status
from openpilot.selfdrive.ui.mici.onroad.blind_spot_indicators import COMPACT_WIDTH, SIDE_MARGIN
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, font_fallback, gui_app
from openpilot.system.ui.lib.multilang import multilang, tr, tr_noop
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets.label import gui_label

_DEFAULT_GUI_LABEL = gui_label
_ARROW_SYMBOLS = {"roundabout": "O", "rotary": "O", "arrive": "END", "notification": "i"}
_arrow_points_cache = (None, None)
_arrow_symbol_cache = (None, None)
_lane_text_cache = (None, None, None, None)
_lane_layout_cache = (None, None)
_instruction_cache = (None, None)

KIND_LABELS = {
  "turn": tr_noop("Turn"), "fork": tr_noop("Fork"), "merge": tr_noop("Merge"),
  "off ramp": tr_noop("Exit ramp"), "on ramp": tr_noop("Entry ramp"), "arrive": tr_noop("Destination"),
  "roundabout": tr_noop("Roundabout"), "rotary": tr_noop("Roundabout"), "notification": tr_noop("Notice"),
  "continue": tr_noop("Continue straight"),
}
ACCENT = rl.Color(155, 230, 185, 255)
PANEL_BACKGROUND = rl.Color(7, 13, 18, 205)
INSTRUCTION_ROUNDNESS = 0.40  # 18.4 px radius inside the 24.5 px C4 screen corners.


def _font_id(font):
  tex = getattr(font, "texture", None)
  if tex is None:
    return id(font)
  return (getattr(tex, "id", id(font)), getattr(font, "baseSize", 0), getattr(font, "glyphCount", 0), getattr(font, "glyphPadding", 0))


def _layout_label(rect_x, rect_y, rect_w, rect_h, base_font, text, font_size, alignment=TextAlignment.LEFT):
  font = font_fallback(base_font, text)
  text_size = measure_text_cached(font, text, font_size)
  display_text = text
  if text_size.x > rect_w:
    left, right = 0, len(text)
    while left < right:
      mid = (left + right) // 2
      if measure_text_cached(font, text[:mid] + "...", font_size).x <= rect_w:
        left = mid + 1
      else:
        right = mid
    display_text = text[:left - 1] + "..." if left > 0 else "..."
    text_size = measure_text_cached(font, display_text, font_size)
  if alignment == TextAlignment.CENTER:
    text_x = rect_x + (rect_w - text_size.x) / 2
  elif alignment == TextAlignment.RIGHT:
    text_x = rect_x + rect_w - text_size.x
  else:
    text_x = rect_x
  text_y = rect_y + (rect_h - text_size.y) / 2
  return font, display_text, font_size, rl.Vector2(text_x, text_y), text_size


def current_instruction(sm, started_frame, now):
  name = "navInstructionCarrot"
  if not (sm.valid[name] and sm.alive[name] and sm.recv_frame[name] > 0 and sm.recv_frame[name] >= started_frame
          and 0 <= now - sm.logMonoTime[name] * 1e-9 < 2):
    return None
  inst = sm[name]
  if (inst.maneuverType in ("", "invalid") or not math.isfinite(inst.maneuverDistance) or inst.maneuverDistance < 0):
    return None
  return inst


def distance_text(meters: float, metric: bool) -> str:
  if metric:
    return f"{round(meters / 10) * 10} m" if meters < 1000 else f"{meters / 1000:.1f} km"
  return f"{round(meters / 0.3048 / 50) * 50} ft" if meters < 300 else f"{meters / 1609.344:.1f} mi"


def _fit_size(font, text, width, maximum):
  return min(maximum, int(maximum * width / max(1, measure_text_cached(font, text, maximum).x)))


def _instruction_labels(x, y, font, distance, caption):
  # Keep the digits large and scale both parts together on longer distances.
  number, unit = distance.split()
  # Inset both lines 14 px and reserve the first 44 px for the arrow.
  inset, arrow_width = 14, 44
  caption_width = 224 - 2 * inset
  width, gap = caption_width - arrow_width, 6
  left = x + inset + arrow_width
  digits, units = 54, 36
  total = measure_text_cached(font, number, digits).x + measure_text_cached(font, unit, units).x
  scale = min(1., (width - gap) / max(1, total))
  digits, units = max(1, int(digits * scale)), max(1, int(units * scale))
  offset = measure_text_cached(font, number, digits).x + gap
  # Wanted Sans digits and units share a baseline 0.34 em below the line centre.
  baseline = (digits - units) * 0.34
  caption_size = max(17, _fit_size(font, caption, caption_width, 28))
  return (
    (rl.Rectangle(left, y, offset, 58), number, digits, rl.WHITE),
    (rl.Rectangle(left + offset, y + baseline, width - offset, 58), unit, units, rl.WHITE),
    (rl.Rectangle(x + inset, y + 54, caption_width, 32), caption, caption_size, ACCENT),
  )


def _draw_arrow(x, y, kind, modifier):
  global _arrow_points_cache, _arrow_symbol_cache
  # Keep the round joins inside the top row. An unsided fork must not imply a turn.
  sharp_right = kind in ("notification", "turn") and modifier == "sharp right"
  ten_oclock = kind == "notification" and modifier == "slight left"
  symbol = None if sharp_right or ten_oclock else _ARROW_SYMBOLS.get(kind)
  if symbol is not None:
    if gui_label is not _DEFAULT_GUI_LABEL:
      size = _fit_size(gui_app.font(FontWeight.SEMI_BOLD), symbol, 44, 48)
      gui_label(rl.Rectangle(x - 22, y - 24, 44, 48), symbol, size, ACCENT, FontWeight.SEMI_BOLD, alignment=TextAlignment.CENTER)
      return
    base_font = gui_app.font(FontWeight.SEMI_BOLD)
    sym_key = (x, y, kind, _font_id(base_font), multilang.language)
    cached_key, layout = _arrow_symbol_cache
    if cached_key != sym_key:
      size = _fit_size(base_font, symbol, 44, 48)
      font, display_text, size, pos, _ = _layout_label(x - 22, y - 24, 44, 48, base_font, symbol, size, alignment=TextAlignment.CENTER)
      layout = (font, display_text, size, pos)
      _arrow_symbol_cache = (sym_key, layout)
    font, display_text, size, pos = layout
    rl.draw_text_ex(font, display_text, pos, size, 0, ACCENT)
    return

  pts_key = (x, y, kind, modifier)
  cached_key, points = _arrow_points_cache
  if cached_key != pts_key:
    if modifier == "uturn":
      shape = ((9, 14), (9, -6), (5, -11), (-5, -11), (-9, -6), (-9, 6), (-14, 0), (-9, 6), (-4, 0))
    elif ten_oclock:
      shape = ((8, 14), (8, 5), (6, 1), (-11, -9), (-8, -1), (-11, -9), (-2, -10))
    elif sharp_right:
      shape = ((-9, 14), (-9, -2), (-6, -6), (-1, -6), (11, 1), (8, -7), (11, 1), (3, 3))
    elif modifier.endswith(("left", "right")):
      side = -1 if modifier.endswith("left") else 1
      shape = ((-9 * side, 14), (-9 * side, -4), (-2 * side, -9), (9 * side, -9), (3 * side, -15), (9 * side, -9), (3 * side, -3))
    elif modifier == "straight":
      shape = ((0, 14), (0, -12), (-6, -5), (0, -12), (6, -5))
    elif kind == "fork":
      shape = ((0, 14), (0, 1), (-11, -11), (0, 1), (11, -11))
    else:
      shape = ()
    points = tuple(rl.Vector2(x + px * 1.3, y + py * 1.3) for px, py in shape)
    _arrow_points_cache = (pts_key, points)
  if not points:
    return
  for a, b in itertools.pairwise(points):
    rl.draw_line_ex(a, b, 7, ACCENT)
  for point in points:
    rl.draw_poly(point, 8, 3.5, 0.0, ACCENT)


def lane_position_text(sm, started_frame, now):
  global _lane_text_cache
  valid = sm.valid
  alive = sm.alive
  recv_frame = sm.recv_frame
  log_mono = sm.logMonoTime
  cs_frame = recv_frame["carState"]
  mv_frame = recv_frame["modelV2"]
  valid_window = (
    valid["carState"] and alive["carState"] and cs_frame > 0 and cs_frame >= started_frame
    and 0 <= now - log_mono["carState"] * 1e-9 < 0.5
    and valid["modelV2"] and alive["modelV2"] and mv_frame > 0 and mv_frame >= started_frame
    and 0 <= now - log_mono["modelV2"] * 1e-9 < 0.5
  )
  can_valid = bool(sm["carState"].canValid) if valid_window else False
  model = sm["modelV2"] if valid_window and can_valid else None
  key = (mv_frame, can_valid, valid_window, multilang.language, tr)
  cached_sm, cached_model, cached_key, cached_text = _lane_text_cache
  if sm is cached_sm and model is cached_model and key == cached_key:
    return cached_text

  if not valid_window or not can_valid:
    text = tr("Lane unknown")
  else:
    pos = model.meta.lanePosition
    lane, count = pos.currentLane, pos.laneCount
    if not 1 <= lane < 15 or (count and not lane <= count < 15):
      text = tr("Lane unknown")
    elif pos.sensorEstimate:
      # The same minimum confidence and lane count as the highway fallback.
      if not 65 <= pos.confidencePercent <= 100 or count < 2:
        text = tr("Lane unknown")
      else:
        text = tr("Est. lane {lane} / {total}").format(lane=lane, total=count)
    else:
      # Camera and map may agree on the current lane but disagree on the total.
      text = tr("Lane {lane} / {total}").format(lane=lane, total=count or "?")
  _lane_text_cache = (sm, model, key, text)
  return text


def _obd_side_visible(sm, now_ns: int) -> bool:
  from openpilot.selfdrive.ui.mici.onroad.hud_renderer import obd_side_rows
  obd = sm["obdData"]
  ev = obd.profile == "ev" and sm.alive["obdData"]
  return bool(obd_side_rows(
    obd.tires, obd.tiresMonoTime, now_ns,
    obd.battTempMax if ev else math.nan,
    obd.packVoltage if ev else math.nan,
    obd.packPower if ev else math.nan,
    obd.availDischargePower if ev else math.nan,
    obd.availChargePower if ev else math.nan,
  ))


def draw_navigation(rect, ui):
  global _lane_layout_cache
  now = time.monotonic()
  inst = current_instruction(ui.sm, ui.started_frame, now)
  debug = ui.show_lane_position
  if inst is None and not debug:
    return
  lowered = b1_status()
  y = rect.y + (84 if lowered else 4)
  if lowered and not debug and ui.sm["carState"].rightBlindspot:
    return
  # The lane row ends above the three corner badges. Toggling it must not move the panel.
  if lowered:
    # Below B1, reserve the compact blind-spot warning area with or without the lane row.
    right_margin = SIDE_MARGIN + COMPACT_WIDTH + 4
  elif ui.obd_ble_dongle and _obd_side_visible(ui.sm, time.monotonic_ns()):
    right_margin = 92
  else:
    right_margin = 4
  x = rect.x + rect.width - 224 - right_margin
  if inst is not None:
    _draw_instruction(x, y, inst, ui.is_metric)
    y += 96
  if debug:
    text = lane_position_text(ui.sm, ui.started_frame, now)
    if gui_label is not _DEFAULT_GUI_LABEL:
      bounds = rl.Rectangle(x, y, 224, 34)
      rl.draw_rectangle_rounded(bounds, 0.35, 4, PANEL_BACKGROUND)
      gui_label(bounds, text, 22, rl.WHITE, FontWeight.SEMI_BOLD, alignment=TextAlignment.CENTER)
    else:
      base_font = gui_app.font(FontWeight.SEMI_BOLD)
      lane_key = (text, x, y, _font_id(base_font), multilang.language)
      cached_key, layout = _lane_layout_cache
      if cached_key != lane_key:
        font, display_text, size, pos, _ = _layout_label(x, y, 224, 34, base_font, text, 22, alignment=TextAlignment.CENTER)
        layout = (rl.Rectangle(x, y, 224, 34), font, display_text, size, pos)
        _lane_layout_cache = (lane_key, layout)
      bounds, font, display_text, size, pos = layout
      rl.draw_rectangle_rounded(bounds, 0.35, 4, PANEL_BACKGROUND)
      rl.draw_text_ex(font, display_text, pos, size, 0, rl.WHITE)


def _draw_instruction(x, y, inst, metric):
  global _instruction_cache
  kind, modifier = inst.maneuverType, inst.maneuverModifier
  primary = inst.maneuverPrimaryText
  secondary = "" if primary else getattr(inst, "maneuverSecondaryText", "")
  distance = distance_text(inst.maneuverDistance, metric)
  if gui_label is not _DEFAULT_GUI_LABEL:
    label = primary or secondary
    if not label:
      label = tr("U-turn") if modifier == "uturn" else tr(KIND_LABELS.get(kind, "Turn"))
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, 224, 92), INSTRUCTION_ROUNDNESS, 8, PANEL_BACKGROUND)
    _draw_arrow(x + 32, y + 30, kind, modifier)
    font = gui_app.font(FontWeight.SEMI_BOLD)
    for bounds, value, size, color in _instruction_labels(x, y, font, distance, label):
      gui_label(bounds, value, size, color, FontWeight.SEMI_BOLD)
    return

  base_font = gui_app.font(FontWeight.SEMI_BOLD)
  rect_tuple = (x, y, 224, 92)
  font_ids = _font_id(base_font)
  key = (kind, modifier, primary, secondary, distance, rect_tuple, font_ids, multilang.language, tr)
  cached_key, layout = _instruction_cache
  if cached_key != key:
    label = primary or secondary
    if not label:
      label = tr("U-turn") if modifier == "uturn" else tr(KIND_LABELS.get(kind, "Turn"))
    labels = []
    for rect, value, size, color in _instruction_labels(x, y, base_font, distance, label):
      font, text, size, pos, _ = _layout_label(rect.x, rect.y, rect.width, rect.height, base_font, value, size)
      labels.append((font, text, pos, size, color))
    layout = (rl.Rectangle(*rect_tuple), labels)
    _instruction_cache = (key, layout)

  panel_rect, labels = layout
  rl.draw_rectangle_rounded(panel_rect, INSTRUCTION_ROUNDNESS, 8, PANEL_BACKGROUND)
  _draw_arrow(x + 32, y + 30, kind, modifier)
  for font, text, pos, size, color in labels:
    rl.draw_text_ex(font, text, pos, size, 0, color)
