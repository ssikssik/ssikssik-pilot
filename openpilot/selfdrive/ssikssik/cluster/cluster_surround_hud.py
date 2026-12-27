from __future__ import annotations

import math
from dataclasses import replace
from functools import lru_cache
from itertools import pairwise
from typing import TYPE_CHECKING

import pyray as rl

from cluster_config import (
    AMBER, DESIGN_HEIGHT, DESIGN_WIDTH, MAX_SPEED_KPH, RED, WHITE, ClusterTheme,
    cluster_camera_view_is_road_camera,
)
from cluster_display import CLUSTER_LANGUAGE_KO, display_speed, format_navi_distance, format_radar_distance, speed_unit
from cluster_models import ClusterUiState
from cluster_scene import (
    MeshStrip, Vec3, longitudinal_render_distance_scale, model_line_lateral_at_forward,
    model_path_lateral_at_forward, render_relative_forward_m_from_scene, strip_from_centerline,
)
from cluster_stock_guidance import StockLanes, StockTurn, turn_label
from cluster_vehicle_models import ego_model_name

if TYPE_CHECKING:
    from cluster_renderer import ClusterUiRenderer


_LEFT = 60.0
_RIGHT = DESIGN_WIDTH - 64.0
SURROUND_LIGHT_MUTED_TEXT = (55, 60, 64)


class TurnEdgePulse:
    """Ease the actual flashes independently of the vehicle lamp animation."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._last: float | None = None
        self._levels = [0., 0.]

    def update(self, now: float, lights: tuple[bool, bool]) -> tuple[float, float]:
        if self._last is not None and not 0 <= now - self._last <= .4:
            self.reset()
        dt = now - self._last if self._last is not None else 0.
        self._last = now
        for i, lit in enumerate(lights):
            if lit:
                self._levels[i] = min(1., self._levels[i] + dt / .30)
            elif lights[1 - i]:
                self._levels[i] = 0.  # Don't suggest hazards when changing sides.
            else:
                self._levels[i] = max(0., self._levels[i] - dt / .34)
        left, right = self._levels
        return .5 - .5 * math.cos(math.pi * left), .5 - .5 * math.cos(math.pi * right)


@lru_cache(maxsize=2)
def _edge_gradients(right: bool) -> tuple:
    # Opacity falls inward from the panel edge. Mirror both the vertices and
    # their alpha values. Raylib's corner order is TL, BL, BR, TR.
    vertical = ((0, 180), (16, 160), (34, 111), (54, 59), (82, 29), (120, 10), (192, 0))
    reach = ((0, 1.), (90, .91), (250, .30), (370, 0.))
    depth = ((0, 166), (10, 142), (23, 79), (38, 34), (62, 11), (102, 0))
    quads = []

    def add(x0, x1, y0, y1, tl, bl, br, tr):
        if right:
            x0, x1 = DESIGN_WIDTH - x1, DESIGN_WIDTH - x0
            tl, bl, br, tr = tr, br, bl, tl
        quads.append((rl.Rectangle(x0, y0, x1 - x0, y1 - y0), tl, bl, br, tr))

    for (x0, a), (x1, b) in pairwise(vertical):
        add(x0, x1, 0, DESIGN_HEIGHT, a, a, b, b)
    for (x0, a), (x1, b) in pairwise(reach):
        for (y0, u), (y1, v) in pairwise(depth):
            add(x0, x1, y0, y1, a * u, a * v, b * v, b * u)
            add(x0, x1, DESIGN_HEIGHT - y1, DESIGN_HEIGHT - y0, a * v, a * u, b * u, b * v)
    return tuple(quads)


@lru_cache(maxsize=4)
def _edge_colors(dark: bool, warning: bool = False) -> tuple:
    rgb = (255, 49, 43) if warning else (255, 208, 57) if dark else (255, 190, 0)
    return tuple(rl.Color(*rgb, alpha) for alpha in range(256))


def _draw_turn_edge(right: bool, level: float, dark: bool, *, warning: bool = False) -> None:
    if level <= 0.:
        return
    colors = _edge_colors(dark, warning)
    for rect, tl, bl, br, tr in _edge_gradients(right):
        rl.draw_rectangle_gradient_ex(rect, colors[round(tl * level)], colors[round(bl * level)],
                                      colors[round(br * level)], colors[round(tr * level)])


def _draw_side_shading(dark: bool, enhanced: bool = False) -> None:
    # Mirror the same fade around the car even when the left guidance changes.
    rgb = (12, 20, 30) if dark else (244, 248, 251)
    if enhanced:
        from cluster_surround_surface import DARK_BACKGROUND, LIGHT_BACKGROUND
        rgb = DARK_BACKGROUND if dark else LIGHT_BACKGROUND
        # Fade the distant ends of the lines, leaving nearby traffic and HUD text clear.
        rl.draw_rectangle_gradient_v(0, 58, DESIGN_WIDTH, 62, rl.Color(*rgb, 255), rl.Color(*rgb, 0))
    edge = rl.Color(*rgb, 220)
    inner = rl.Color(*rgb, 160)
    clear = rl.Color(*rgb, 0)
    # Keep contrast under the guidance labels without a separate left overlay.
    shoulder, reach = 455, 610
    for x, width, start, end in ((0, shoulder, edge, inner), (shoulder, reach - shoulder, inner, clear)):
        rl.draw_rectangle_gradient_h(x, 0, width, DESIGN_HEIGHT, start, end)
        rl.draw_rectangle_gradient_h(DESIGN_WIDTH - x - width, 0, width, DESIGN_HEIGHT, end, start)


def _assist_icon(x: float, y: float, steering: bool, color: tuple[int, int, int]) -> None:
    ink = rl.Color(*color, 255)
    center = rl.Vector2(x, y)
    if steering:
        rl.draw_ring(center, 14, 17, 0, 360, 36, ink)
        rl.draw_line_ex(rl.Vector2(x - 15, y - 3), rl.Vector2(x + 15, y - 3), 3, ink)
        rl.draw_line_ex(center, rl.Vector2(x, y + 15), 4, ink)
        rl.draw_circle_v(center, 5, ink)
    else:
        rl.draw_ring(center, 14, 17, 145, 395, 32, ink)
        rl.draw_line_ex(rl.Vector2(x - 13, y + 9), rl.Vector2(x + 13, y + 9), 3, ink)
        rl.draw_line_ex(center, rl.Vector2(x + 8, y - 9), 3, ink)
        rl.draw_circle_v(center, 4, ink)


def _draw_assist(renderer: ClusterUiRenderer, state: ClusterUiState, accent, muted, *, idle=None) -> None:
    # Cruise set speed alone is not evidence that openpilot is controlling speed.
    fixed = idle is not None
    if not fixed and state.assist_activity is None:
        return
    steering, longitudinal = state.assist_activity or (None, None)
    korean = renderer.language == CLUSTER_LANGUAGE_KO
    if not fixed and not (steering or longitudinal):
        if state.cruise_display_state == "paused":
            renderer._draw_text("보조 대기" if korean else "Assist standby", _RIGHT, 58, 26, muted, anchor="right")
        return
    x = _RIGHT
    for active, wheel, label in ((longitudinal, False, "가감속" if korean else "Speed"),
                                 (steering, True, "조향" if korean else "Steering")):
        if fixed or active:
            # Keep both labels in place. Never latch an active indication on signal loss.
            renderer._draw_text(label, x, 58, 27, muted if fixed else accent, anchor="right")
            x -= renderer._measure_text(label, 27)[0] + 29
            if active is None:
                renderer._rounded_rect(x - 10, 56, 20, 4, 4, muted)
            else:
                _assist_icon(x, 58, wheel, accent if active else idle)
            x -= 52


def _draw_follow(renderer: ClusterUiRenderer, state: ClusterUiState, text, muted, accent, track) -> None:
    # Only L1 supplies the distance. Adjacent targets and raw radar points never substitute for it.
    korean = renderer.language == CLUSTER_LANGUAGE_KO
    lead = next((v for v in state.detected_vehicles if v.primary and v.label.upper() == "L1"
                 and math.isfinite(v.longitudinal_m) and v.longitudinal_m > 0.0), None)
    draw = renderer._draw_text
    draw("앞차 거리" if korean else "Lead distance", _RIGHT, 165, 26, muted, anchor="right")
    if lead is not None:
        distance, unit = format_radar_distance(lead.longitudinal_m, renderer.is_metric).split(maxsplit=1)
        draw(unit, _RIGHT, 256, 30, muted, anchor="right")
        x = _RIGHT - renderer._measure_text(unit, 30)[0] - 12
        draw(distance, x, 231, 100, text, anchor="right")
    else:
        renderer._rounded_rect(_RIGHT - 57, 230, 57, 6, 6, track)

    gap = state.cruise_gap
    if gap is not None and 1 <= gap <= 4 and renderer._cruise_set_visible(state):
        draw("차간 단계" if korean else "Set gap", _RIGHT - 165, 350, 26, muted, anchor="right")
        for i in range(4):
            renderer._rounded_rect(_RIGHT - 143 + 38 * i, 344, 29, 12, 7, accent if i < gap else track)


def _draw_stock_arrow(renderer: ClusterUiRenderer, turn: StockTurn, cx: float, cy: float, ink) -> None:
    """Use the same direction convention as vehicle guidance, including forks."""
    def point(x: float, y: float) -> rl.Vector2:
        return rl.Vector2(cx + x, cy + y)

    def line(a, b) -> None:
        renderer._draw_navi_round_line(point(*a), point(*b), 11, ink)

    if turn.info in (1, 2, 3, 4):
        d = -1 if turn.info in (1, 3) else 1
        if turn.info in (3, 4) or turn.display_type in (0x47, 0x0D, 0x51, 0x2C):
            line((-20 * d, 36), (-20 * d, 9))
            line((-20 * d, 9), (26 * d, -37))
            line((26 * d, -37), (-3 * d, -37))
            line((26 * d, -37), (26 * d, -8))
        else:
            line((-28 * d, 38), (-28 * d, 4))
            center = point(-5 * d, 4)
            start = 180 if d > 0 else 270
            rl.draw_ring(center, 17.5, 28.5, start, start + 90, 16, rl.Color(*ink, 255))
            line((-5 * d, -19), (35 * d, -19))
            line((35 * d, -19), (13 * d, -41))
            line((35 * d, -19), (13 * d, 3))
    elif turn.info == 8:
        rl.draw_ring(point(0, -14), 17, 27, 0, 360, 32, rl.Color(*ink, 255))
        line((-19, 2), (0, 34))
        line((19, 2), (0, 34))
    elif turn.info == 9:
        line((0, 37), (0, -37))
        line((0, -37), (-24, -13))
        line((0, -37), (24, -13))
    else:
        renderer._draw_navi_turn_icon({6: 153, 7: 14, 10: 131}[turn.info], cx, cy, 83)


def stock_route_markings(state: ClusterUiState, path: tuple[MeshStrip, ...], dark: bool) -> tuple[MeshStrip, ...]:
    """Accent a matching bend on the displayed model ribbon. Never infer a destination lane."""
    turn = state.stock_turn
    if not path or turn is None or not state.stock_route_can_follow_path:
        return ()
    side = -1 if turn.info in (1, 3) else 1
    if (state.left_signal and side > 0) or (state.right_signal and side < 0):
        return ()

    # Measure in physical metres before the surround camera's forward compression.
    # A slight offset, a departing lane change or an opposite bend is insufficient.
    near = model_path_lateral_at_forward(state, 3.)
    mid = model_path_lateral_at_forward(state, 7.)
    far = model_path_lateral_at_forward(state, 12.)
    if (near is None or mid is None or far is None or not all(map(math.isfinite, (near, mid, far)))
            or side * (mid - near) < .12 or side * (far - mid) < 1.2):
        return ()

    # Reuse the actual clipped ribbon so markers cannot extend past its lead-car cutoff.
    # Stop short of a rendered edge or visible stripe. A bend may leave the
    # camera's corridor before it reaches the navigation turn point.
    scale = longitudinal_render_distance_scale(state)
    boundaries = [(state.left_road_edge_points, state.left_road_edge_lateral_shift_m, -1),
                  (state.right_road_edge_points, state.right_road_edge_lateral_shift_m, 1)]
    boundaries.extend((lane.model_points, lane.model_lateral_shift_m, 1 if lane.offset > state.ego_lane_offset else -1)
                      for lane in state.lanes if lane.visible and lane.model_points)
    centers = []
    length = 0.
    for p, q in zip(path[0].left, path[0].right, strict=True):
        point = Vec3((p.x + q.x) * .5, (p.y + q.y) * .5, p.z + .016)
        forward = max(0., render_relative_forward_m_from_scene(point.y, scale))
        if any((x := model_line_lateral_at_forward(points, forward, shift)) is not None
               and sign * (x - point.x) < .70 for points, shift, sign in boundaries):
            break
        if centers:
            a = centers[-1]
            span = math.hypot(point.x - a.x, point.y - a.y)
            if length + span > 9.0:
                f = (9.0 - length) / span
                centers.append(Vec3(a.x + f * (point.x - a.x), a.y + f * (point.y - a.y), a.z))
                break
            length += span
        centers.append(point)
    if len(centers) < 2:
        return ()
    arrows = []
    target, length = 3.25, 0.
    for a, b in zip(centers, centers[1:]):
        dx, dy = b.x - a.x, b.y - a.y
        span = math.hypot(dx, dy)
        if span < .001:
            continue
        while target <= length + span:
            u, v = dx / span, dy / span
            x, y = a.x + u * (target - length), a.y + v * (target - length)
            tip = Vec3(x, y, a.z + .015)
            wings = (Vec3(x - u * .48 - v * .34, y - v * .48 + u * .34, tip.z), tip,
                     Vec3(x - u * .48 + v * .34, y - v * .48 - u * .34, tip.z))
            arrows.append(strip_from_centerline(wings, .16, (239, 255, 252, 250)))
            target += 2.15
        length += span
    if len(arrows) < 2:
        return ()
    body = (30, 195, 168, 211) if dark else (0, 126, 111, 231)
    strip = strip_from_centerline(tuple(centers), 1.04, body)
    return (replace(strip, left=(*strip.left[:-1], centers[-1]), right=(*strip.right[:-1], centers[-1])), *arrows)


def turn_distance_parts(distance_m: float, is_metric: bool) -> tuple[str, str]:
    """Round only the mode 8 guidance readout. Keep the actual turn position in metres."""
    if not is_metric:
        number, unit = format_navi_distance(max(1.0, distance_m), False).split()
        return number, unit
    step = 5 if distance_m < 30 else 50 if distance_m < 500 else 100
    metres = max(1, math.floor(distance_m / step + 0.5)) * step
    if distance_m >= 1000:
        return f"{metres / 1000:.1f}", "km"
    return str(metres), "m"


def _draw_stock_turn(renderer: ClusterUiRenderer, turn: StockTurn, dark: bool, text) -> None:
    korean = renderer.language == CLUSTER_LANGUAGE_KO
    ink = (89, 229, 204) if dark else (0, 89, 81)
    cx = 505
    distance, unit = turn_distance_parts(turn.distance_m, renderer.is_metric)
    if turn.fork is not None:
        muted = (130, 150, 166) if dark else (91, 109, 124)
        for angle, width, color in ((turn.fork.other_deg, 7, muted), (turn.fork.selected_deg, 12, ink)):
            dx = 0. if angle == 0 else math.copysign(29 + min(abs(angle) * 2.75, 44), angle)
            prev = rl.Vector2(cx, 169)
            for j in range(11):
                t = j / 10.
                end = rl.Vector2(cx + dx * t * t * (1.5 - .5 * t), 141 - 75 * t)
                renderer._draw_navi_round_line(prev, end, width, color)
                prev = end
            for sign in (-1, 1):
                heading = math.atan2(dx * 1.5, 75.) + sign * .77
                tip = rl.Vector2(cx + dx - 23 * math.sin(heading), 66 + 23 * math.cos(heading))
                renderer._draw_navi_round_line(prev, tip, width, color)
        renderer._draw_text(f"{distance} {unit}", cx, 220, 47, text, anchor="center")
        label = ("왼쪽 분기" if turn.info == 3 else "오른쪽 분기") if korean else ("Keep left" if turn.info == 3 else "Keep right")
        renderer._draw_text(label, cx, 270, 29, ink, anchor="center")
        return
    _draw_stock_arrow(renderer, turn, cx, 130, ink)
    size = 53 if len(distance) <= 3 else 45
    width = renderer._measure_text(distance, size)[0]
    left = cx - (width + 8 + renderer._measure_text(unit, 26)[0]) / 2
    renderer._draw_text(distance, left, 220, size, text)
    renderer._draw_text(unit, left + width + 8, 220 + (size - 26) * .37, 26, text)
    label = turn_label(turn.info, turn.display_type, korean)
    renderer._draw_text(label, cx, 273, min(27, 27 * 202 / max(1., renderer._measure_text(label, 27)[0])),
                        ink, anchor="center")


class LaneStrip:
    """One small scratch buffer per active HUD. Raylib consumes each point by value."""
    __slots__ = ("dark", "accent", "glass", "divider", "line", "base", "active", "highlight", "points",
                 "lanes", "korean", "position", "total", "hint")

    def __init__(self, dark: bool, muted):
        self.dark = dark
        self.accent = (89, 229, 204) if dark else (0, 106, 94)
        self.glass = (18, 56, 62) if dark else (217, 250, 246)
        self.divider = rl.Color(*muted, 120)
        self.line = rl.Color(*muted, 190)
        self.base = rl.Color(192, 217, 237, 35) if dark else rl.Color(45, 71, 91, 35)
        self.active = rl.Color(*self.accent, 85 if dark else 60)
        self.highlight = rl.Color(*self.accent, 255)
        self.points = tuple(rl.Vector2(0., 0.) for _ in range(4))
        self.lanes: StockLanes | None = None
        self.hint = 0
        self.korean = False
        self.position = self.total = ""

    def update_labels(self, lanes: StockLanes, korean: bool, hint: int = 0) -> None:
        if self.lanes is lanes and self.korean == korean and hint == self.hint:
            return
        self.lanes, self.korean, self.hint = lanes, korean, hint
        current = hint or lanes.current
        if not 1 <= current < 15:
            self.position = "---"
        elif hint:
            self.position = f"~{current}차로" if korean else f"Lane ~{current}"
        else:
            self.position = f"{current}차로" if korean else f"Lane {current}"
        if hint > lanes.total:
            self.total = f"{hint}차로 이상" if korean else f"of {hint}+"
        else:
            self.total = f"총 {lanes.total}차로" if korean else f"of {lanes.total}"


def _draw_stock_lanes(renderer: ClusterUiRenderer, lanes: StockLanes, dark: bool, text, muted, hint: int = 0,
                      *, labels_only=False) -> None:
    """The highlighted slot is the ego lane, never a turn instruction."""
    if not 1 <= lanes.total < 15:
        return
    if (lanes.current and not lanes.estimated) or not 1 <= hint <= min(14, lanes.total + 1):
        hint = 0
    count, current = max(lanes.total, hint), hint or lanes.current
    strip = renderer._lane_strip
    if strip is None or strip.dark != dark:
        renderer._lane_strip = strip = LaneStrip(dark, muted)
    strip.update_labels(lanes, renderer.language == CLUSTER_LANGUAGE_KO, hint)
    cx, y = 505., 345.
    size = 23
    split = cx + (renderer._measure_text(strip.position, size)[0] - renderer._measure_text(strip.total, size)[0]) / 2
    ink = strip.accent if not hint and 1 <= lanes.current <= count else muted
    renderer._draw_text(strip.position, split - 11, y - 28, size, ink, anchor="right")
    renderer._draw_text(strip.total, split + 11, y - 28, size, text)
    rl.draw_rectangle(int(split), int(y - 37), 2, 18, strip.divider)

    if labels_only:
        return

    # Reuse the right edge of one lane as the left edge of the next.
    pitch = min(59., 216. / count)
    half = count * .5
    a, b, c, d = strip.points
    a.y = d.y = y
    b.y = c.y = y + 49
    a.x, b.x = cx - half * pitch * .78, cx - half * pitch
    for index in range(1, count + 1):
        offset = (index - half) * pitch
        c.x, d.x = cx + offset, cx + offset * .78
        color = strip.active if index == current else strip.base
        rl.draw_triangle(a, b, c, color)
        rl.draw_triangle(a, c, d, color)
        if index == current:
            rl.draw_line_ex(b, c, 3., strip.highlight)
            # A roof and two windows distinguish the car from the turn arrow.
            center_x = cx + (index - .5 - half) * pitch * (.78 + .22 * .52)
            center_y = y + 49 * .52
            w = min(17., pitch * .55)
            renderer._rounded_rect(center_x - w / 2, center_y - 16, w, 32, w * .55, strip.accent)
            for dy, height in ((-10, 6), (6, 4)):
                renderer._rounded_rect(center_x - w * .37, center_y + dy, w * .74, height, 2, strip.glass)
        a, b, c, d = d, c, b, a

    for j in range(count + 1):
        offset = (j - half) * pitch
        if j == 0 or j == count:
            a.x, a.y = cx + offset * .78, y
            b.x, b.y = cx + offset, y + 49
            rl.draw_line_ex(a, b, 2., strip.line)
        else:
            for depth in (.04, .40, .76):
                a.x, a.y = cx + offset * (.78 + .22 * depth), y + 49 * depth
                b.x, b.y = cx + offset * (.78 + .22 * (depth + .20)), y + 49 * (depth + .20)
                rl.draw_line_ex(a, b, 1.7, strip.line)


def surround_lights(renderer, state, signal_lights):
    if state.rear_lamps is not None and ego_model_name(state.car_fingerprint) == "k8":
        return state.rear_lamps[:2]
    return renderer._turn_signal_lights(state) if signal_lights is None else signal_lights


def surround_lanes(state, *, enhanced=False):
    if state.gear_text in ("P", "R", "N") or (state.external_nav_active and not enhanced):
        return None
    return state.stock_lanes


def draw_surround_hud(
    renderer: ClusterUiRenderer,
    state: ClusterUiState,
    theme: ClusterTheme,
    signal_lights: tuple[bool, bool] | None = None,
) -> None:
    """Draw the surround driving readouts in the renderer's HUD coordinates."""
    korean = renderer.language == CLUSTER_LANGUAGE_KO
    dark = theme.is_dark
    text = (245, 249, 252) if dark else (20, 32, 44)
    muted = (187, 202, 216) if dark else SURROUND_LIGHT_MUTED_TEXT
    assist = (111, 220, 232) if dark else (0, 87, 102)
    track = (78, 93, 108) if dark else (142, 157, 166)
    draw = renderer._draw_text
    measure = renderer._measure_text
    show_turn = state.stock_turn is not None and not state.external_nav_active
    frame = renderer._road_frame
    enhanced = getattr(renderer, "_surround_motion", None) is not None and renderer._surround_cue_frame_time is not None
    lanes = surround_lanes(state, enhanced=enhanced)
    warning = 0
    if enhanced:
        from cluster_screen9 import draw_status, draw_warning
        from cluster_surround_drive import draw_command, warning_pulse, warning_side
        warning = warning_side(state)
    _draw_side_shading(dark, enhanced and not cluster_camera_view_is_road_camera(state.camera_view_mode))
    # Draw behind the readouts so the text, limits and blind-spot warnings stay clear.
    if renderer._surround_cue_frame_time is not None:
        lights = surround_lights(renderer, state, signal_lights)
        if frame is not None:
            renderer._surround_signals.sides = frame.sides
            age, level = frame.age, frame.level
        else:
            age, level = renderer._surround_signals.update(renderer._surround_cue_frame_time, lights)
        if warning:
            pulse = warning_pulse(renderer._surround_cue_frame_time)
            if not draw_warning(rl, renderer, warning > 0, pulse):
                _draw_turn_edge(warning > 0, pulse, dark, warning=True)
                rl.draw_rectangle(0 if warning < 0 else DESIGN_WIDTH - 6, 0, 6, DESIGN_HEIGHT,
                                  rl.Color(255, 81, 71, round(245 * pulse)))
        elif not renderer._window_open or not renderer._surround_signals.draw(renderer.width, renderer.height, dark, age, level):
            left, right = renderer._turn_edge_pulse.update(renderer._surround_cue_frame_time, lights)
            _draw_turn_edge(False, left, dark)
            _draw_turn_edge(True, right, dark)

    gear = (state.gear_text or "").strip().upper()[:2]
    if len(gear) == 1 and gear in "12345678":
        gear = "D" + gear
    if gear:
        renderer._rounded_rect(_LEFT, 36, 64, 44, 21, text)
        draw(gear, _LEFT + 32, 58, 27, (22, 31, 41) if dark else WHITE, anchor="center")
    clock = state.center_clock_text or ""
    draw(clock, _LEFT + 85, 58, 30, text)
    if state.ev_mode_valid and state.ev_mode_active:
        ev_color = (106, 227, 179) if dark else (0, 101, 75)
        draw("EV", _LEFT + 111 + measure(clock, 30)[0], 58, 28, ev_color)

    for x in (_LEFT, _RIGHT - 290):
        rl.draw_rectangle(int(x), 294, 290, 2, rl.Color(*muted, 90))

    metric = renderer.is_metric
    kph = display_speed(state.display_speed_kph if state.display_speed_kph is not None else state.speed_kph, True)
    speed_value = round(display_speed(min(MAX_SPEED_KPH, max(0.0, kph)), metric))
    speed = str(speed_value)
    speed_font = 188.0 if len(speed) <= 2 else 147.0
    limit = round(display_speed(state.speed_limit_kph or 0, metric))
    if limit > 0 and speed_value > limit:
        over_limit_color = (255, 190, 79) if dark else (119, 64, 0)
        speed_color = RED if speed_value >= limit + display_speed(10.0, metric) else over_limit_color
    else:
        speed_color = text
    draw(speed, _LEFT - 5, 195, speed_font, speed_color)
    draw(speed_unit(metric), _LEFT + measure(speed, speed_font)[0] + 7, 183 + speed_font * .36, 25, muted)

    if limit > 0:
        center = rl.Vector2(_LEFT + 35, 350)
        rl.draw_circle_v(center, 35, rl.Color(*RED, 255))
        rl.draw_circle_v(center, 29, rl.Color(*WHITE, 255))
        draw(str(limit), center.x, center.y, 34 if limit < 100 else 26, (29, 34, 40), anchor="center")
    if renderer._cruise_set_visible(state):
        paused = state.cruise_display_state == "paused"
        label = ("대기" if korean else "Hold") if paused else ("설정" if korean else "Set")
        draw(label, _LEFT + 98, 350, 27, muted)
        draw(renderer._cruise_set_speed_text(state), _LEFT + 290, 348, 54, muted if paused else assist, anchor="right")

    if show_turn:
        _draw_stock_turn(renderer, state.stock_turn, dark, text)
    hint = frame.hint if frame is not None else renderer._lane_hint.update(state, lanes, renderer._surround_cue_frame_time)
    native_hint = draw_status(rl, renderer, state, lanes, hint, dark, korean, _RIGHT, muted) if enhanced else None
    if lanes is not None and 1 <= lanes.total < 15:
        if native_hint is not None:
            hint = native_hint
        elif enhanced:
            # Do not let a moving road edge look like a marking on the lane diagram.
            from cluster_surround_surface import DARK_BACKGROUND, LIGHT_BACKGROUND
            panel = DARK_BACKGROUND if dark else LIGHT_BACKGROUND
            rl.draw_rectangle_rounded(rl.Rectangle(382, 295, 246, 115), .27, 8, rl.Color(*panel, 218))
            if lanes.estimated and not hint:
                hint = lanes.current
        _draw_stock_lanes(renderer, lanes, dark, text, muted, hint, labels_only=native_hint is not None)
    elif enhanced:
        # Keep the position visible, but never invent a road width or reuse a stale lane.
        draw("차로   ---" if korean else "Lane   ---", 505., 317., 23, muted, anchor="center")
    if native_hint is None:
        idle = (108, 125, 143) if dark else (119, 133, 147)
        _draw_assist(renderer, state, assist, muted, idle=idle if enhanced else None)
    if enhanced:
        draw_command(renderer, state, _RIGHT, dark, korean)
    _draw_follow(renderer, state, text, muted, assist, track)

    if state.blindspot_data_valid and (state.left_blindspot or state.right_blindspot):
        if state.left_blindspot and state.right_blindspot:
            label = "양쪽 사각지대" if korean else "Blind spots: both sides"
        elif state.left_blindspot:
            label = "좌측 사각지대" if korean else "Left blind spot"
        else:
            label = "우측 사각지대" if korean else "Right blind spot"
        ink = (255, 126, 114) if dark else (161, 21, 20)
        draw(label, _RIGHT, 429, 29, ink if warning else AMBER if dark else (119, 64, 0), anchor="right")

    # Keep existing slowdown and speed-camera cues in the lower left strip.
    rl.rl_push_matrix()
    rl.rl_translatef(_LEFT - 140.0, 241.0, 0.0)
    try:
        next_x = renderer._draw_clean_slowdown_badge(state, theme) or 140.0
        renderer._draw_clean_safety_chip(state, theme, next_x)
    finally:
        rl.rl_pop_matrix()
