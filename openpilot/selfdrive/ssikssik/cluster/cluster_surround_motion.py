"""Screen 9 only. Stabilize visible road users after scene construction.

Uses time-based smoothing and track handover as in WIP-FR's Layout2Smoother.
No coasting after loss: a box exists only while the source scene contains it.
"""
from __future__ import annotations

import ctypes as ct
from dataclasses import dataclass, replace
from functools import lru_cache
import math
import struct

from cluster_config import EGO_FORWARD_M
from cluster_scene import ClusterScene, VehicleBox, longitudinal_render_distance_scale, render_scene_forward_m
from cluster_vehicle_models import SURROUND_OBJECT_SIZES

_KIND_HOLD = 0.60
_GAP = 0.30
_MOTOR_VEHICLES = ("car", "truck")
_KEYED_RADARS = ("cornerRadar", "liveTracks")


@dataclass(slots=True)
class _Track:
    box: VehicleBox
    candidate: str = ""
    since: float = 0.0
    borrowed: bool = False


def _key(box):
    return box.source, box.model_key if box.model_key >= 0 else box.label


def _close(last, box, dt, *, handover):
    # Gate on measured range, not the projected centre, which changes with model length.
    speed = last.relative_speed_mps
    prediction = last.longitudinal_m + (speed or 0.0) * dt
    dx = abs(box.center.x - last.center.x)
    dr = abs(box.longitudinal_m - prediction)
    if handover:
        if box.object_kind and last.object_kind and box.object_kind != last.object_kind:
            return False
        if speed is None or box.relative_speed_mps is None or abs(speed - box.relative_speed_mps) > 3.0:
            return False
        return dx < 0.65 and dr < 1.5 and box.longitudinal_m * last.longitudinal_m > 0
    return dx < 1.4 and dr < max(3.0, 0.10 * abs(box.longitudinal_m))


def _shape(track, box, now):
    kind, old = box.object_kind, track.box.object_kind
    if not kind:
        # Missing class is not a positive observation of a sedan.
        track.candidate = ""
        # Anonymous zone slots can be filled by the next vehicle.
        return old if box.source in _KEYED_RADARS or box.model_key >= 0 else ""
    track.borrowed = False
    if old in _MOTOR_VEHICLES and kind in _MOTOR_VEHICLES and kind != old:
        if kind != track.candidate:
            track.candidate, track.since = kind, now
        if now - track.since < _KIND_HOLD - 1e-6:
            return old
    track.candidate = ""
    return kind


def _length(box, kind):
    spec = SURROUND_OBJECT_SIZES.get(kind)
    return spec[1] if spec else box.length_m


def _move(track, box, state, now, dt):
    last = track.box
    kind = _shape(track, box, now)
    x, y = box.center.x, box.center.y
    # Preserve the contact point when the scene used the fallback sedan's dimensions.
    if kind != box.object_kind:
        delta = (_length(box, kind) - _length(box, box.object_kind)) * 0.5
        if box.source == "cornerRadar" and state.surround_view_active:
            x += delta * box.forward_x
            y += delta * box.forward_y
        elif box.longitudinal_m > 0 and (box.primary or box.cut_in):
            y += delta

    # Filter the residual after measured relative travel. Never delay lead metrics.
    travel = (box.relative_speed_mps or 0.0) * dt
    predicted_y = last.center.y + (render_scene_forward_m(last.longitudinal_m + travel, state)
                                   - render_scene_forward_m(last.longitudinal_m, state))
    y += max(-0.35, min(0.35, predicted_y - y)) * math.exp(-dt / 0.16)
    x += max(-0.18, min(0.18, last.center.x - x)) * math.exp(-dt / 0.28)
    heading = math.atan2(box.forward_x, box.forward_y)
    old = math.atan2(last.forward_x, last.forward_y)
    change = math.remainder(old - heading, math.tau)
    if abs(change) < math.pi / 3:
        heading += change * math.exp(-dt / 0.35)
    fx, fy = math.sin(heading), math.cos(heading)
    return replace(box, object_kind=kind, center=replace(box.center, x=x, y=y),
                   forward_x=fx, forward_y=fy, right_x=fy, right_y=-fx)


# Mirrors native/screen9_motion.rs. Each renderer owns two reusable, aligned
# row buffers. One FFI call per frame, no retained Python pointers in Rust.
_MAX_ROWS = 128
_ROW = struct.Struct("=4d2i5d4i")
_POSE = struct.Struct("=4d2i")
_KEYED, _LEAD, _MOVED = 1, 2, 4
_RADAR = {"cornerRadar": 1, "liveTracks": 2}
_KINDS = ("", "car", "truck", *(k for k in SURROUND_OBJECT_SIZES if k not in _MOTOR_VEHICLES))
_SPECS = {k: (i, SURROUND_OBJECT_SIZES.get(k, (0., 0.))[1]) for i, k in enumerate(_KINDS)}


@lru_cache(maxsize=1)
def _motion_fn():
    from cluster_screen9 import native_screen9
    function = getattr(native_screen9(), "cluster9_motion_v1", None)
    if function is not None:
        function.argtypes = [ct.c_void_p, ct.c_size_t, ct.c_void_p, ct.c_size_t,
                             ct.c_double, ct.c_double, ct.c_double, ct.c_double, ct.c_int]
        function.restype = ct.c_int
    return function


class _NativeMotion:
    def __init__(self, function):
        self.function = function
        storage = ct.c_double * (_MAX_ROWS * _ROW.size // 8)
        self.previous = storage()
        self.current = storage()
        self.indices = {}
        self.boxes = []

    def as_tracks(self):
        """Keep the previous state if a future sensor type needs the reference path."""
        tracks = {}
        for key, i in self.indices.items():
            row = _ROW.unpack_from(self.previous, i * _ROW.size)
            tracks[key] = _Track(self.boxes[i], _KINDS[row[13]], row[10], bool(row[14]))
        return tracks

    def update(self, boxes, state, now, dt):
        if not boxes:
            self.indices.clear()
            self.boxes = []
            return {}
        if len(boxes) > _MAX_ROWS:
            return None

        indices = {}
        for i, v in enumerate(boxes):
            key = _key(v)
            spec = _SPECS.get(v.object_kind)
            if key in indices or spec is None:
                return None
            indices[key] = i
            kind, nominal = spec
            flags = (_KEYED if v.model_key >= 0 else 0) | (_LEAD if v.primary or v.cut_in else 0)
            _ROW.pack_into(self.current, i * _ROW.size, v.center.x, v.center.y, v.forward_x, v.forward_y,
                           kind, flags, v.longitudinal_m, math.nan if v.relative_speed_mps is None else v.relative_speed_mps,
                           v.length_m, nominal, 0., self.indices.get(key, -1), _RADAR.get(v.source, 0), 0, 0)
        if not self.function(self.previous, len(self.indices), self.current, len(indices), now, dt,
                             EGO_FORWARD_M, longitudinal_render_distance_scale(state), state.surround_view_active):
            return None

        output = {}
        for i, v in enumerate(boxes):
            x, y, fx, fy, kind, flags = _POSE.unpack_from(self.current, i * _ROW.size)
            if flags & _MOVED:
                boxes[i] = output[id(v)] = replace(v, object_kind=_KINDS[kind], center=replace(v.center, x=x, y=y),
                                                   forward_x=fx, forward_y=fy, right_x=fy, right_y=-fx)
        self.previous, self.current = self.current, self.previous
        self.indices, self.boxes = indices, boxes
        return output


class SurroundMotion:
    def __init__(self):
        self.previous = {}
        self.time = None
        function = _motion_fn()
        self._native = _NativeMotion(function) if function is not None else None
        self._retry_native = False

    def update(self, scene: ClusterScene, state, now: float) -> ClusterScene:
        dt = now - self.time if self.time is not None else 0.0
        self.time = now
        boxes = [v for v in scene.vehicles if v.source and v.longitudinal_m is not None
                 and (v.label or v.model_key >= 0) and math.isfinite(v.longitudinal_m)]
        output = None
        # A duplicate sensor ID in one scene need not disable the fast path
        # for the entire drive. Resume only when all old tracks have expired.
        if self._retry_native and (not self.previous or not 0.0 < dt <= _GAP):
            self._native = _NativeMotion(_motion_fn())
            self._retry_native = False
            self.previous = {}
        if self._native is not None:
            output = self._native.update(boxes, state, now, dt)
            if output is None:
                self.previous = self._native.as_tracks()
                self._native = None
                self._retry_native = True
        if output is None:
            output = self._reference(boxes, state, now, dt)
        return replace(scene, vehicles=tuple(output.get(id(v), v) for v in scene.vehicles)) if output else scene

    def _reference(self, boxes, state, now, dt):
        previous = self.previous if 0.0 < dt <= _GAP else {}
        self.previous = {}
        if not boxes:
            return {}

        # Reserve every still-visible ID before looking for one-to-one replacements.
        active = {_key(v) for v in boxes}
        missing = [t for k, t in previous.items() if k not in active and k[0] in _KEYED_RADARS and not t.borrowed]
        transfers = {}
        if missing:
            candidates = {}
            claims = {}
            for v in boxes:
                k = _key(v)
                if k not in previous and v.source in _KEYED_RADARS:
                    candidates[k] = [t for t in missing if t.box.source == v.source
                                     and _close(t.box, v, dt, handover=True)]
                    for track in candidates[k]:
                        claims[id(track)] = claims.get(id(track), 0) + 1
            for k, matches in candidates.items():
                if len(matches) == 1 and claims[id(matches[0])] == 1:
                    transfers[k] = matches[0]

        output = {}
        for box in boxes:
            key = _key(box)
            track = previous.get(key)
            if track is None and key in transfers:
                track = transfers[key]
                track.borrowed = True
            if track is None or not _close(track.box, box, dt, handover=False):
                track = _Track(box)
            else:
                track.box = _move(track, box, state, now, dt)
                output[id(box)] = track.box
            self.previous[key] = track
        return output
