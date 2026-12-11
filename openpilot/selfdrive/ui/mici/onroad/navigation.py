"""Read-only turn guidance over the C4 camera viewport."""
import itertools
import math
import time

import pyray as rl

from openpilot.selfdrive.ui.b1_badge import current_status as b1_status
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, gui_app
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets.label import gui_label

KIND_LABELS = {
  "turn": tr_noop("Turn"), "fork": tr_noop("Fork"), "merge": tr_noop("Merge"),
  "off ramp": tr_noop("Exit ramp"), "on ramp": tr_noop("Entry ramp"), "arrive": tr_noop("Destination"),
  "roundabout": tr_noop("Roundabout"), "rotary": tr_noop("Roundabout"), "notification": tr_noop("Notice"),
  "continue": tr_noop("Continue straight"),
}
ACCENT = rl.Color(155, 230, 185, 255)
PANEL_BACKGROUND = rl.Color(7, 13, 18, 205)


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


def _draw_arrow(x, y, kind, modifier):
  # The original 1.4x arrow, with round joins. An unsided fork must not imply a turn.
  if kind in ("roundabout", "rotary", "arrive", "notification"):
    symbol = {"roundabout": "O", "rotary": "O", "arrive": "END", "notification": "i"}[kind]
    gui_label(rl.Rectangle(x - 25, y - 24, 50, 48), symbol, 22, ACCENT, FontWeight.SEMI_BOLD, alignment=TextAlignment.CENTER)
    return
  if modifier == "uturn":
    shape = [(9, 14), (9, -6), (5, -11), (-5, -11), (-9, -6), (-9, 6), (-14, 0), (-9, 6), (-4, 0)]
  elif modifier.endswith(("left", "right")):
    side = -1 if modifier.endswith("left") else 1
    shape = [(-9*side, 14), (-9*side, -4), (-2*side, -9), (9*side, -9), (3*side, -15), (9*side, -9), (3*side, -3)]
  elif modifier == "straight":
    shape = [(0, 14), (0, -12), (-6, -5), (0, -12), (6, -5)]
  elif kind == "fork":
    shape = [(0, 14), (0, 1), (-11, -11), (0, 1), (11, -11)]
  else:
    return
  points = [rl.Vector2(x + px * 1.4, y + py * 1.4) for px, py in shape]
  for a, b in itertools.pairwise(points):
    rl.draw_line_ex(a, b, 7, ACCENT)
  for point in points:
    rl.draw_circle_v(point, 3.5, ACCENT)


def draw_navigation(rect, ui):
  inst = current_instruction(ui.sm, ui.started_frame, time.monotonic())
  if inst is None:
    return
  kind, modifier = inst.maneuverType, inst.maneuverModifier
  label = inst.maneuverPrimaryText or inst.maneuverSecondaryText
  if not label:
    label = tr("U-turn") if modifier == "uturn" else tr(KIND_LABELS.get(kind, "Turn"))
  # Leave independent status and vision widgets their corner when they are visible.
  reserved = 100 if not ui.new_ui and ui.share_data else 0
  gpu = (ui.usbgpu_active or ui.usbgpu_recovery_badge or
         (not ui.jetlink_badge and (ui.usbgpu_present or ui.usbgpu_loading or ui.usbgpu_startup_failed or ui.usbgpu_delivery_badge)))
  y = rect.y + (84 if b1_status() or gpu else 8)
  if y > rect.y + 8 and ui.sm["carState"].rightBlindspot:
    return
  x = rect.x + rect.width - 224 - 8 - reserved
  rl.draw_rectangle_rounded(rl.Rectangle(x, y, 224, 92), 0.18, 8, PANEL_BACKGROUND)
  _draw_arrow(x + 30, y + 29, kind, modifier)
  distance = distance_text(inst.maneuverDistance, ui.is_metric)
  font = gui_app.font(FontWeight.SEMI_BOLD)
  size = min(42, int(42 * 160 / max(1, measure_text_cached(font, distance, 42).x)))
  gui_label(rl.Rectangle(x + 56, y, 160, 58), distance, max(1, size), rl.WHITE, FontWeight.SEMI_BOLD)
  caption_size = max(17, min(22, int(22 * 208 / max(1, measure_text_cached(font, label, 22).x))))
  gui_label(rl.Rectangle(x + 8, y + 58, 208, 32), label, caption_size, ACCENT, FontWeight.SEMI_BOLD)
