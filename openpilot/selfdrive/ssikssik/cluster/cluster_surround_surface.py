"""Screen 9 asphalt. Use the same shifted or stationary edges as the lane renderer."""
from __future__ import annotations

from functools import lru_cache
import math

import pyray as rl

from cluster_scene import MeshStrip, clean_ui_enabled
from cluster_utils import batch_vertex_functions


DARK_BACKGROUND = (8, 12, 18)
LIGHT_BACKGROUND = (240, 244, 248)
_DEPTHS = (-16., 0., 4., 6., 9., 12., 15., 19., 23., 28., 34., 41., 49., 58., 69., 82., 94.)


def _sample_edge(strip: MeshStrip) -> list[float]:
    # Packed and Python strips both use a local origin. Walk each side once.
    points = []
    for p in strip.left:
        x = p.x + strip.x_offset_m
        if math.isfinite(x) and math.isfinite(p.y) and (not points or p.y > points[-1][0]):
            points.append((p.y, x))
    if len(points) < 2:
        return []
    i = 0
    samples = []
    for y in _DEPTHS:
        while i + 2 < len(points) and points[i + 1][0] < y:
            i += 1
        y0, x0 = points[i]
        y1, x1 = points[i + 1]
        t = max(0., min(1., (y - y0) / (y1 - y0)))
        samples.append(x0 + (x1 - x0) * t)
    return samples


def road_spans(edges: tuple[MeshStrip, ...], lane_width: float | None, shift: float):
    # road_edge_3d_layers emits either one line or shadow/body/line/crest per side.
    layers = 1 if clean_ui_enabled() else 4
    line = 0 if layers == 1 else 2
    left, right = [], []
    if len(edges) >= layers * 2:
        left = _sample_edge(edges[line])
        right = _sample_edge(edges[layers + line])
    elif len(edges) >= layers:
        side = _sample_edge(edges[line])
        if side and side[2] < 0.:
            left = side
        else:
            right = side

    # Missing shoulder: continue the visible bend with space for adjacent lanes.
    # These widths are display-only. Never infer a lane or a target from them.
    width = 3. * max(2.4, min(4.6, lane_width or 3.6))
    if not left and not right:
        left = [-width * .5] * len(_DEPTHS)
        right = [width * .5] * len(_DEPTHS)
    elif not left:
        span = max(width, right[2] + width * .5)
        left = [x - span for x in right]
    elif not right:
        span = max(width, width * .5 - left[2])
        right = [x + span for x in left]
    last = (-width * .5, width * .5)
    for i, y in enumerate(_DEPTHS):
        # Ignore a crossing or collapsed pair instead of flipping the mesh.
        if right[i] - left[i] >= 1.8:
            last = left[i], right[i]
        yield y, last[0] + shift, last[1] + shift


@lru_cache(maxsize=4)
def _inks(road, background):
    def mix(t):
        return tuple(round(a + (b - a) * t) for a, b in zip(background, road)) + (255,)

    fade = (max(0., min(1., (76. - y) / 52.)) for y in _DEPTHS)
    return tuple((mix(0.), mix(.72 * t), mix(t)) for t in fade)


def draw_asphalt(edges, lane_width, shift, theme, z):
    vertex, color = batch_vertex_functions(rl)
    inks = _inks(theme.road[:3], theme.bg[:3])
    previous = None
    rl.rl_begin(rl.RL_TRIANGLES)
    try:
        for (y, lo, hi), (outside, shoulder, road) in zip(road_spans(edges, lane_width, shift), inks):
            row = ((lo - .06, outside), (lo + .21, shoulder), (lo + .85, road),
                   (hi - .85, road), (hi - .21, shoulder), (hi + .06, outside))
            if previous:
                near_y, near = previous
                for i in range(5):
                    for (x, ink), depth in ((near[i], near_y), (near[i+1], near_y), (row[i+1], y),
                                            (near[i], near_y), (row[i+1], y), (row[i], y)):
                        color(*ink)
                        vertex(x, depth, z)
            previous = y, row
    finally:
        rl.rl_end()
