"""Screen 9 driving cues. These consume UI state only, never issue vehicle commands."""
from __future__ import annotations

import ctypes as ct
from functools import lru_cache
import math
from threading import local

import pyray as rl

import cluster_effects
from cluster_models import ClusterUiState
from cluster_screen9 import native_screen9
from cluster_utils import batch_vertex_functions
from cluster_vehicle_models import SURROUND_OBJECT_SIZES


@lru_cache(maxsize=1)
def _native():
    lib = native_screen9()
    if lib is None:
        return None
    boolean, scalar, buffer, pointer = ct.c_bool, ct.c_double, ct.POINTER(ct.c_double), ct.c_void_p
    bindings = (
        ("cluster9_warning_v1", [boolean] * 7, ct.c_int),
        ("cluster9_pulse_v1", [scalar], scalar),
        ("cluster9_command_v1", [boolean, scalar, ct.c_int, boolean, scalar, buffer], ct.c_int),
        ("cluster9_cue_v1", [boolean, boolean, scalar, scalar, buffer], scalar),
        ("cluster9_wash_v1", [buffer, ct.c_int, scalar, scalar, boolean, pointer, pointer], ct.c_int),
        ("cluster9_floor_templates_v1", [buffer, ct.c_size_t], ct.c_int),
        ("cluster9_floor_v1", [buffer, buffer, ct.c_size_t, boolean, pointer, pointer], ct.c_int),
    )
    for name, args, result in bindings:
        fn = getattr(lib, name, None)
        if fn is None:
            return None
        fn.argtypes, fn.restype = args, result
    return lib


@lru_cache(maxsize=1)
def _raylib_callbacks():
    # Hold the module while Rust borrows its scalar entry points, as in cluster_effects.
    try:
        import raylib
        vertex = int(raylib.ffi.cast("uintptr_t", raylib.rlVertex3f))
        color = int(raylib.ffi.cast("uintptr_t", raylib.rlColor4ub))
        if vertex and color:
            return raylib, vertex, color
    except (ImportError, OSError, AttributeError, TypeError, ValueError):
        pass
    return None


def _callbacks(renderer):
    binding = _raylib_callbacks()
    if binding and getattr(renderer, "raylib", None) is binding[0]:
        return binding[1:]
    return None


class _Scratch(local):
    def __init__(self):
        self.poses = (ct.c_double * (128 * 10))()
        self.rows = (ct.c_double * (17 * 2))()
        self.fade = (ct.c_double * 3)()
        self.command = (ct.c_double * 12)()


_scratch = _Scratch()


def warning_side(state: ClusterUiState) -> int:
    """-1 left, +1 right, 0 clear. Ignore hazards, conflicting and stale inputs."""
    lib = _native()
    if lib is not None:
        lamps = state.rear_lamps
        return lib.cluster9_warning_v1(state.blindspot_data_valid, state.left_signal, state.right_signal,
                                       lamps is not None and lamps[0], lamps is not None and lamps[1],
                                       state.left_blindspot, state.right_blindspot)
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
    lib = _native()
    if lib is not None:
        return lib.cluster9_pulse_v1(now)
    return .72 + .28 * math.sin(now * math.tau / 1.3)


def _native_command(lib, state, dark, korean, right):
    out = _scratch.command
    active = bool(state.assist_activity and state.assist_activity[1])
    accel = state.sent_accel_mps2
    lamp = -1 if state.rear_lamps is None else int(state.rear_lamps[2])
    label = lib.cluster9_command_v1(active, math.nan if accel is None else accel, lamp, dark, right, out)
    if not label:
        return None
    labels = ("타력", "가속", "감속") if korean else ("Coast", "Accel", "Decel")
    return labels[label - 1], out[0], (int(out[1]), int(out[2]), int(out[3]))


def command_readout(state: ClusterUiState, dark: bool, korean: bool):
    """Signed bar fraction and lamp-aware colour. A dark lamp does not prove regeneration."""
    lib = _native()
    if lib is not None:
        return _native_command(lib, state, dark, korean, 0.)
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
    lib = _native()
    cue = _native_command(lib, state, dark, korean, right) if lib is not None else command_readout(state, dark, korean)
    if cue is None:
        return
    label, fraction, color = cue
    if lib is not None:
        out = _scratch.command
        track = int(out[4]), int(out[5]), int(out[6])
        label_x, mid, y, start, extent = out[7:12]
    else:
        label_x, mid, y = right - 218., right - 101., 108.
        track = (70, 85, 104) if dark else (177, 187, 198)
        extent = 11. + 90. * abs(fraction)
        start = mid - extent if fraction < 0 else mid
    renderer._draw_text(label, label_x, y, 25, color, anchor="right")
    renderer._rounded_rect(mid - 101., y - 4., 202., 8., 8., track)
    if fraction:
        renderer._rounded_rect(start, y - 6., extent, 12., 12., color)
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


@lru_cache(maxsize=1)
def _templates(lib):
    rings = (ct.c_double * (21 * 16 * 2))()
    return rings if lib.cluster9_floor_templates_v1(rings, len(rings)) == 0 else None


def _native_floor(vehicles, dark):
    lib = _native()
    if lib is None or len(vehicles) > 128:
        return False
    callbacks = _callbacks(rl)
    if not callbacks:
        return False
    templates = _templates(lib)
    if templates is None:
        return False
    poses = _scratch.poses
    for i, v in enumerate(vehicles):
        size = SURROUND_OBJECT_SIZES.get(v.object_kind) if v.source else None
        width, length = size[:2] if size else (v.width_m, v.length_m)
        poses[10*i:10*i+10] = (v.center.x, v.center.y, v.right_x, v.right_y, v.forward_x, v.forward_y,
                                width, length, not v.source, v.confidence)
    rl.rl_begin(rl.RL_TRIANGLES)
    try:
        return lib.cluster9_floor_v1(templates, poses, len(vehicles), dark, *callbacks) == 0
    finally:
        rl.rl_end()


def draw_floor_effects(vehicles, dark: bool) -> None:
    """Batch all contact shadows after the headlights and before drawing any car."""
    if not vehicles:
        return
    rl.rl_draw_render_batch_active()
    rl.rl_disable_depth_mask()
    try:
        if _native_floor(vehicles, dark):
            return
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
