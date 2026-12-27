"""Optional Rust model-line geometry. All input/output memory belongs to this thread."""
from __future__ import annotations

import ctypes as ct
import math
import platform
import struct
import sys
from functools import lru_cache
from pathlib import Path
from threading import local

from cluster_models import RADAR_CROSS_TRAFFIC_MIN_LATERAL_SPEED_MPS
from cluster_surround_lines import LaneHint, RoadLines, StoppedRoadLines

_MAX_POINTS = 256
_MAX_LAYERS = 8
_MAX_PAIRS = 512
PAIR_BYTES = 24  # left and right raylib Vector3
_STRIDE = _MAX_PAIRS * PAIR_BYTES


def _bind(path):
    library = ct.CDLL(str(path))
    build = library.cluster_road_v1
    build.argtypes = [
        ct.POINTER(ct.c_double), ct.c_size_t, ct.POINTER(ct.c_double), ct.c_size_t,
        ct.POINTER(ct.c_float), ct.c_size_t, *([ct.c_double] * 7), ct.c_uint32,
    ]
    build.restype = ct.c_int
    if hasattr(library, "cluster_frame_v1") and hasattr(library, "cluster_frame_size_v1"):
        library.cluster_frame_size_v1.argtypes = []
        library.cluster_frame_size_v1.restype = ct.c_size_t
        library.cluster_frame_v1.argtypes = [
            ct.c_void_p, ct.c_uint32, ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_void_p,
            ct.c_void_p, ct.c_size_t, ct.c_void_p, ct.c_size_t,
        ]
        library.cluster_frame_v1.restype = ct.c_int
    if hasattr(library, "cluster_path_v1"):
        library.cluster_path_v1.argtypes = [
            ct.POINTER(ct.c_double), ct.c_size_t, ct.POINTER(ct.c_float), ct.c_size_t,
            ct.c_double, ct.c_double, ct.c_double,
        ]
        library.cluster_path_v1.restype = ct.c_int
    return library


@lru_cache(maxsize=1)
def _binding():
    if sys.platform != "linux" or platform.machine() not in ("aarch64", "arm64"):
        return None
    try:
        return _bind(Path(__file__).with_name("native") / "libcluster_road_aarch64.so")
    except (OSError, AttributeError, TypeError, ValueError) as exc:
        print(f"[cluster] Rust road geometry unavailable ({exc}), using Python", file=sys.stderr)
        return None


class _Scratch(local):
    def __init__(self):
        self.points = (ct.c_double * (2 * _MAX_POINTS))()
        self.specs = (ct.c_double * (2 * _MAX_LAYERS))()
        self.output = (ct.c_float * (6 * _MAX_PAIRS * _MAX_LAYERS))()
        self.raw = memoryview(self.output).cast("B")


@lru_cache(maxsize=1)
def _scratch():
    return _Scratch()


def model_strips(model, specs, start, end, scale, ego, rear, dash, gap, extend):
    """Return immutable interleaved vertex bytes per layer, or None for reference geometry."""
    build = getattr(_binding(), "cluster_road_v1", None)
    if build is None or not 2 <= len(model) <= _MAX_POINTS or not 1 <= len(specs) <= _MAX_LAYERS:
        return None
    scratch = _scratch()
    points, styles = scratch.points, scratch.specs
    for i, point in enumerate(model):
        points[2 * i] = point.lateral_m
        points[2 * i + 1] = point.forward_m
    for i, (width_px, height) in enumerate(specs):
        styles[2 * i] = max(0.08, width_px * 0.022) * 0.5
        styles[2 * i + 1] = height
    pairs = build(points, len(model), styles, len(specs), scratch.output, _MAX_PAIRS,
                  start, end, scale, ego, rear, dash, gap, int(extend))
    if not 0 <= pairs <= _MAX_PAIRS:
        return None
    # Copy only the used prefix. Cached scenes must outlive the next scratch write.
    raw = scratch.raw
    return tuple(bytes(raw[i * _STRIDE:i * _STRIDE + pairs * PAIR_BYTES]) for i in range(len(specs)))


def tapered_path(center, width, taper, frame=None):
    """Pack one flat path for direct 3D drawing. Keep the reference for varying height."""
    build = getattr(_binding(), "cluster_path_v1", None)
    if build is None or not 2 <= len(center) <= _MAX_POINTS:
        return None
    scratch = _scratch()
    points = scratch.points
    height = center[0].z
    for i, point in enumerate(center):
        if point.z != height:
            return None
        points[2 * i] = point.x
        points[2 * i + 1] = point.y
    if frame is None:
        count = build(points, len(center), scratch.output, _MAX_PAIRS, width, taper, height)
    else:
        count = frame.advance(points, len(center), scratch.output, width, taper, height)
    if count != len(center):
        return None
    return bytes(scratch.raw[:count * PAIR_BYTES])


_INPUT = struct.Struct("=21d")
_POINT = struct.Struct("=4d")
_MAX_TRACKS = 512
_SIDES = ((False, False), (True, False), (False, True), (True, True))


class SurroundFrame:
    """One renderer-owned filter state. Share the path call but never cache a timer with a scene."""

    @classmethod
    def create(cls):
        lib = _binding()
        if not (hasattr(lib, "cluster_frame_size_v1") and hasattr(lib, "cluster_frame_v1")):
            return None
        size = lib.cluster_frame_size_v1()
        return cls(lib, size) if 0 < size <= 4096 else None

    def __init__(self, lib, size):
        self._step = lib.cluster_frame_v1
        self._state = (ct.c_double * ((size + 7) // 8))()
        self._input = (ct.c_double * 24)()
        self._output = (ct.c_double * 5)()
        self._points = (ct.c_double * (4 * _MAX_TRACKS))()
        self.reset()

    def reset(self):
        self._reset = True
        self._context = self._layout = self._saved_layout = None
        self._layout_id = self._saved_id = self._serial = 0
        self._tracks = self.held = self.reusable = None
        self._last = -math.inf
        self._count = self.hint = 0
        self.done = False

    def _radar(self, tracks):
        # Radar updates and panel refreshes run at different rates. Reuse only
        # the exact immutable tuple and never promote a stale or invalid point.
        if tracks is self._tracks:
            return self._count
        n = 0
        for p in tracks:
            if (p.source != "cornerRadar" or p.valid != 1 or p.promotion_held
                    or p.motion_consistent is False or p.object_kind not in ("", "car", "truck")
                    or p.absolute_speed_kph is None):
                continue
            if n == _MAX_TRACKS:
                return -1
            _POINT.pack_into(self._points, n * _POINT.size, p.longitudinal_m, p.lateral_m,
                             p.absolute_speed_kph, p.lateral_speed_mps or 0.)
            n += 1
        self._tracks, self._count = tracks, n
        return n

    def begin(self, state, lanes, now, lights, dark, camera):
        self.done = False
        changing = state.lane_change_phase == "changing"
        left, right = state.left_road_edge_distance_m, state.right_road_edge_distance_m
        offset = state.camera_lane_center_offset_m
        angle = state.steering_angle_deg or 0.
        center = bool(lanes and LaneHint._left_centerline(state))
        self._n = 0
        stopped = 0 <= state.speed_kph <= StoppedRoadLines.STOP_KPH
        if (lanes and (not lanes.current or lanes.estimated) and not stopped and not changing
                and not center
                and left is not None and abs(angle) <= 10.):
            self._n = self._radar(state.radar_points)
            if self._n < 0:
                self.reset()
                return False
        context = (state.car_fingerprint, state.camera_view_mode, state.surround_view_active, dark)
        self._stopped = stopped and not changing and not camera
        self.reusable = None
        if self._stopped:
            self._visible = (
                tuple((i, line.style, line.color) for i, line in enumerate(state.lanes) if line.visible),
                state.left_road_edge_offset is not None, state.right_road_edge_offset is not None,
            )
            if (self.held is not None and context == self._context and 0 <= now - self._last <= .4
                    and self._visible == self._saved_layout[0]):
                self.reusable = self.held
        self._last = now
        _INPUT.pack_into(
            self._input, 0, now, state.speed_kph, state.lane_width_m,
            left if left is not None else math.nan, right if right is not None else math.nan,
            state.extra_left_lane_visible, state.extra_right_lane_visible, center,
            int(state.right_signal) - int(state.left_signal), offset if offset is not None else math.nan,
            changing, (state.lane_change == "right") - (state.lane_change == "left"), angle,
            lanes.total if lanes else -1, lanes.current if lanes else 0, lanes.estimated if lanes else False,
            int(lights[0]) + 2 * int(lights[1]), context != self._context, 0., camera,
            RADAR_CROSS_TRAFFIC_MIN_LATERAL_SPEED_MPS,
        )
        self._context = context
        return True

    def layout(self, markings, edges):
        if not self._stopped:
            return
        # Only the current and frozen layouts need identities. A reappearance
        # of the frozen layout cancels an unconfirmed change.
        key = (self._visible, bool(markings), bool(edges))
        if key != self._layout:
            self._serial += 1
            self._layout_id = self._saved_id if key == self._saved_layout else self._serial
            self._layout = key
        self._input[18] = self._layout_id

    def advance(self, points=None, count=0, output=None, width=0., taper=0., height=0.):
        if count:
            self._input[21], self._input[22], self._input[23] = width, taper, height
        result = self._step(self._state, self._reset, self._input, self._points, self._n, self._output,
                            points, count, output, _MAX_PAIRS)
        self.done = True
        self._reset = result < -1
        return result

    def finish(self, scene):
        if not self.done:
            # Cached scene, no drawable path or navigation using double precision.
            self.layout(scene.lane_markings, scene.road_edges)
            self.advance()
        if self._reset:
            self.reset()
            return None
        out = self._output
        self.hint = int(out[0])
        self.sides, self.age, self.level = _SIDES[int(out[2])], out[3], out[4]
        if out[1] == 2.:
            self.held = RoadLines(scene.scene_shift_x_m, scene.road_edges, scene.lane_markings)
            self._saved_layout, self._saved_id = self._layout, self._layout_id
        elif out[1] == 0.:
            self.held = None
        return self
