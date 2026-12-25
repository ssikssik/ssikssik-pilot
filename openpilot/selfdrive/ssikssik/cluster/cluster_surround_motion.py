"""Screen 9 only. Stabilize visible road users after scene construction.

Uses time-based smoothing and track handover as in WIP-FR's Layout2Smoother.
No coasting after loss: a box exists only while the source scene contains it.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math

from cluster_scene import ClusterScene, VehicleBox, render_scene_forward_m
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


class SurroundMotion:
    def __init__(self):
        self.previous = {}
        self.time = None

    def update(self, scene: ClusterScene, state, now: float) -> ClusterScene:
        dt = now - self.time if self.time is not None else 0.0
        self.time = now
        previous = self.previous if 0.0 < dt <= _GAP else {}
        self.previous = {}
        boxes = [v for v in scene.vehicles if v.source and v.longitudinal_m is not None
                 and (v.label or v.model_key >= 0) and math.isfinite(v.longitudinal_m)]
        if not boxes:
            return scene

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
        return replace(scene, vehicles=tuple(output.get(id(v), v) for v in scene.vehicles)) if output else scene
