"""Screen 9 driving cues. These consume UI state only, never issue vehicle commands."""
from __future__ import annotations

from functools import lru_cache
import math

import pyray as rl

import cluster_effects
from cluster_models import ClusterUiState
from cluster_utils import batch_vertex_functions
from cluster_vehicle_models import SURROUND_OBJECT_SIZES


def warning_side(state: ClusterUiState) -> int:
    """-1 left, +1 right, 0 clear. Ignore hazards, conflicting and stale inputs."""
    if not state.blindspot_data_valid:
        return 0
    left, right = state.left_signal, state.right_signal
    if state.rear_lamps is not None:
        left |= state.rear_lamps[0]
        right |= state.rear_lamps[1]
    if left == right:
        return 0
    if left and state.left_blindspot:
        return -1
    return 1 if right and state.right_blindspot else 0


def warning_pulse(now: float) -> float:
    return .72 + .28 * math.sin(now * math.tau / 1.3)


def command_readout(state: ClusterUiState, dark: bool, korean: bool):
    """Signed bar fraction and lamp-aware colour. A dark lamp does not prove regeneration."""
    a = state.sent_accel_mps2
    if not state.assist_activity or not state.assist_activity[1] or a is None or not math.isfinite(a):
        return None
    if abs(a) <= .05:
        return ("타력" if korean else "Coast"), 0., (189, 204, 221) if dark else (67, 80, 94)
    strength = min(1., abs(a) / 2.)
    if a > 0.:
        return ("가속" if korean else "Accel"), strength, (78, 235, 182) if dark else (0, 115, 80)
    if state.rear_lamps is None:
        color = (182, 206, 238) if dark else (60, 80, 110)
    elif state.rear_lamps[2]:
        color = (255, 111, 102) if dark else (180, 30, 31)
    else:
        color = (255, 187, 82) if dark else (150, 80, 0)
    return ("감속" if korean else "Decel"), -strength, color


def draw_command(renderer, state: ClusterUiState, right: float, dark: bool, korean: bool) -> None:
    cue = command_readout(state, dark, korean)
    if cue is None:
        return
    label, fraction, color = cue
    mid, y = right - 101., 108.
    renderer._draw_text(label, right - 218., y, 25, color, anchor="right")
    track = (70, 85, 104) if dark else (177, 187, 198)
    renderer._rounded_rect(mid - 101., y - 4., 202., 8., 8., track)
    if fraction:
        extent = 11. + 90. * abs(fraction)
        renderer._rounded_rect(mid - extent if fraction < 0 else mid, y - 6., extent, 12., 12., color)
    renderer._rounded_rect(mid - 2., y - 10., 4., 20., 4., color)


@lru_cache(maxsize=1)
def _beam_quads():
    """Two feathered low-beam footprints in local metres measured from the front bumper."""
    # Each contour reaches farther and widens away from its lamp. Keep the full
    # pair under the native batch limit and reuse the exact same mesh on desktop.
    rings = ((0., 127), (.18, 122), (.32, 108), (.47, 83), (.61, 54), (.74, 27), (.86, 9), (1., 0))
    circle = tuple((math.cos(i * math.tau / 16), math.sin(i * math.tau / 16)) for i in range(16))
    faces = []
    for side in (-1, 1):
        previous, previous_ink = None, None
        for radius, opacity in rings:
            ring = []
            for x, y in circle:
                t = radius * y
                depth = 1.9 + t * (18. if t >= 0. else 2.3)
                width = .21 + 4.2 * (1. - math.exp(-depth / 16.))
                ring.append((side * (.61 + .016 * depth) + x * radius * width, depth, 0.))
            ink = (184, 221, 255, opacity)
            if previous is not None:
                for i in range(len(ring)):
                    faces.append(((previous[i], previous[i-1], ring[i-1], ring[i]), previous_ink, ink))
            previous, previous_ink = ring, ink
    return tuple(faces)


@lru_cache(maxsize=4)
def _shadow_quads(alpha):
    """Unit footprint with a soft, rounded contact patch around the tires."""
    def rounded(v):
        return math.copysign(abs(v) ** .59, v)

    rim = tuple((rounded(math.cos(i * math.tau / 16)), rounded(math.sin(i * math.tau / 16))) for i in range(16))
    faces = []
    previous, previous_ink = None, None
    for radius, opacity in ((0., 1.), (.53, .96), (.70, .68), (.84, .22), (1., 0.)):
        ring = tuple((x * radius * .78, y * radius * .63 - .052, 0.) for x, y in rim)
        ink = (2, 5, 11, round(opacity * alpha))
        if previous is not None:
            for i in range(len(ring)):
                faces.append(((previous[i], previous[i-1], ring[i-1], ring[i]), previous_ink, ink))
        previous, previous_ink = ring, ink
    return tuple(faces)


def _footprint(factory, key, v, width, length, forward=0.):
    x = v.center.x + v.forward_x * forward
    y = v.center.y + v.forward_y * forward
    z = .115  # Above the route, without writing depth over tires or lamps.
    pose = (x, y, v.right_x, v.right_y, v.forward_x, v.forward_y, width, length, z, 1.)
    if cluster_effects.draw_quads(rl, factory, key, pose):
        return
    vertex, set_color = batch_vertex_functions(rl)
    rl.rl_begin(rl.RL_TRIANGLES)
    try:
        for (a, b, c, d), near, far in factory(*key):
            for (dx, dy, _), color in ((a, near), (b, near), (c, far), (a, near), (c, far), (d, far)):
                set_color(*color)
                vertex(x + v.right_x * dx * width + v.forward_x * dy * length,
                       y + v.right_y * dx * width + v.forward_y * dy * length, z)
    finally:
        rl.rl_end()


def draw_floor_effects(vehicles, dark: bool) -> None:
    """Batch all contact shadows after the headlights and before drawing any car."""
    if not vehicles:
        return
    rl.rl_draw_render_batch_active()
    rl.rl_disable_depth_mask()
    try:
        if dark:
            ego = next((v for v in vehicles if not v.source), None)
            if ego is not None:
                _footprint(_beam_quads, (), ego, 1., 1., ego.length_m * .5)
        for v in vehicles:
            size = SURROUND_OBJECT_SIZES.get(v.object_kind) if v.source else None
            width, length = size[:2] if size else (v.width_m, v.length_m)
            alpha = 190 if dark else 116
            if v.source and v.confidence < .5:
                alpha //= 2
            _footprint(_shadow_quads, (alpha,), v, width, length)
    finally:
        rl.rl_draw_render_batch_active()
        rl.rl_enable_depth_mask()
