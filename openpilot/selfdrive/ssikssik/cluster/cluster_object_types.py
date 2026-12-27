"""Associate stock display icons with HUD targets and stabilize vehicle meshes."""
from dataclasses import dataclass, replace
import math

ZONE_LABELS = ("FF", "FF_ALT", "LF", "RF", "LR", "RR")
KINDS = frozenset(("car", "truck", "person", "bicycle", "motorcycle", "cone"))
ICON_MAX_AGE_S = .1
SHAPE_MAX_GAP_S = .30  # Two independent observations even at 5 FPS.
VULNERABLE_KINDS = frozenset(("person", "bicycle", "motorcycle"))
# Platforms with verified CCNC zone positions, class codes and camera-bus mapping.
CCNC_ICON_PLATFORMS = frozenset({"KIA_K8_HEV_PE"})


@dataclass(frozen=True, slots=True)
class DisplayIcon:
    zone: int
    kind: str
    distance: float
    lateral: float

    def matches(self, target) -> bool:
        x, y = target.longitudinal_m, target.lateral_m
        if self.distance <= .2 or abs(x) <= .2 or not (math.isfinite(x) and math.isfinite(y)):
            return False
        if (x < 0) != (self.zone >= 4):
            return False
        if self.zone >= 2:
            if self.lateral < .4 or (y < 0) != (self.zone in (2, 4)):
                return False
        elif abs(y) > 1.9:
            return False
        # In 50e/012 the truck's corner reflection is about 2 m behind the
        # right-front display anchor. Allow that only for an adjacent truck,
        # while requiring agreement laterally and a unique track as before.
        side_truck = self.kind == "truck" and self.zone in (2, 3)
        return (abs(abs(x) - self.distance) <= (2.65 if side_truck else 1.5) and
                abs(abs(y) - self.lateral) <= (.85 if side_truck else 1.))


def classify_targets(detections, points, icons, icon_t, now, radar_t, radar_id_since):
    if not icons or not 0 <= now - icon_t <= ICON_MAX_AGE_S + 1e-6:
        return detections, points

    point_hits = [[] for _ in icons]
    detection_hits = [[] for _ in icons]
    for i, icon in enumerate(icons):
        for j, point in enumerate(points):
            if (point.valid == 1 and point.measured_at is not None and
                0 <= now - point.measured_at <= .15 and icon.matches(point)):
                point_hits[i].append(j)
        for j, vehicle in enumerate(detections):
            if not icon.matches(vehicle):
                continue
            if vehicle.source in ("carState", "CAN 0x162", "CAN 0x1ea"):
                if vehicle.label != ZONE_LABELS[icon.zone]:
                    continue
            elif vehicle.source == "radarState" and vehicle.radar_track_id in radar_id_since:
                if not 0 <= now - radar_t <= .15:
                    continue
            else:
                continue
            detection_hits[i].append(j)

    def unique_hits(matches):
        occurrences = {}
        for row in matches:
            for j in row:
                occurrences[j] = occurrences.get(j, 0) + 1
        return occurrences

    point_counts = unique_hits(point_hits)
    detection_counts = unique_hits(detection_hits)
    updated_points, updated_detections = list(points), list(detections)
    for i, icon in enumerate(icons):
        # The same physical return may already appear once in each channel
        # (corner point, fused radar lead, stock summary). Multiple different
        # tracks in either channel make the association ambiguous.
        ps, ds = point_hits[i], detection_hits[i]
        fused = {detections[j].radar_track_id for j in ds if detections[j].source == "radarState"}
        if (icon.kind not in KINDS or len(ps) > 1 or len(fused) > 1 or
            any(point_counts[j] != 1 for j in ps) or any(detection_counts[j] != 1 for j in ds)):
            continue
        if ps:
            point = points[ps[0]]
            if point.identity_since is not None and icon_t < point.identity_since:
                continue
            updated_points[ps[0]] = replace(point, object_kind=icon.kind)
        for j in ds:
            if detections[j].source == "radarState" and radar_id_since[detections[j].radar_track_id] > icon_t:
                continue
            updated_detections[j] = replace(detections[j], object_kind=icon.kind)
    return tuple(updated_detections), tuple(updated_points)


@dataclass(slots=True)
class _VehicleShape:
    x: float
    y: float
    measured_at: float
    candidate: str = ""
    evidence_at: float = -math.inf
    candidate_since: float = -math.inf
    samples: int = 0
    confirmed: str = ""
    confirmed_at: float = -math.inf
    radar_owner: tuple | None = None
    front_seen_at: float = -math.inf
    lead_seen_at: float = -math.inf

    def observe(self, kind, icon_t, now, *, direct_zone=False):
        # One camera packet can be drawn more than once at 30 FPS.
        if kind and icon_t > self.evidence_at and 0 <= now - icon_t <= ICON_MAX_AGE_S + 1e-6:
            if kind != self.candidate or icon_t - self.evidence_at > SHAPE_MAX_GAP_S:
                self.candidate, self.candidate_since, self.samples = kind, icon_t, 0
            self.evidence_at = icon_t
            self.samples += 1
            # A directly reported rider or pedestrian in a new zone should
            # never flash as a sedan while waiting for the next packet.
            first_user = direct_zone and not self.confirmed and kind in VULNERABLE_KINDS
            fast = not self.confirmed or (kind in VULNERABLE_KINDS and self.confirmed not in VULNERABLE_KINDS)
            if (kind == self.confirmed or first_user or (fast and self.samples >= 2)
                    or (self.samples >= 3 and icon_t - self.candidate_since >= .2 - 1e-6)):
                if kind != self.confirmed:
                    self.front_seen_at = self.lead_seen_at = -math.inf
                self.confirmed, self.confirmed_at = kind, icon_t
        # Small objects can be close to another return. Do not keep their
        # shape indefinitely when only an unclassified position remains.
        if (self.confirmed and self.confirmed not in ("car", "truck")
                and now - self.confirmed_at > SHAPE_MAX_GAP_S):
            self.confirmed = ""

    def match_lead(self, vehicle, now):
        # Same numeric track ID, but the fused lead can be offset from
        # the corner return. Use the continuity bound only after matching.
        if not (self.confirmed and self.x * vehicle.longitudinal_m > 0
                and abs(self.y - vehicle.lateral_m) <= .85):
            return vehicle
        limit = 1.5
        if self.confirmed == "truck":
            limit = 3. if now - self.lead_seen_at <= .15 else 2.65
        if abs(self.x - vehicle.longitudinal_m) <= limit:
            self.lead_seen_at = now
            if not vehicle.object_kind:
                return replace(vehicle, object_kind=self.confirmed)
        return vehicle

    def pass_door(self, vehicle, now):
        # Require agreement between the front zone and the same continuous
        # corner track before bridging the brief change to a rear zone.
        if not (self.confirmed == "truck" and abs(self.y - vehicle.lateral_m) <= 1.35
                and abs(self.x - vehicle.longitudinal_m) <= 1.5):
            return vehicle
        if vehicle.label.endswith("F") and vehicle.object_kind == self.confirmed:
            self.front_seen_at = now
        elif (vehicle.label.endswith("R") and not vehicle.object_kind and self.x == 0.
              and 0 < now - self.front_seen_at <= SHAPE_MAX_GAP_S):
            return replace(vehicle, object_kind=self.confirmed)
        return vehicle


class VehicleShapeMemory:
    """Stabilize display types without retaining or extrapolating positions."""

    MAX_GAP_S = SHAPE_MAX_GAP_S

    def __init__(self):
        self.tracks = {}
        self.last_frame = -math.inf

    def clear(self):
        self.tracks.clear()
        self.last_frame = -math.inf

    def update(self, detections, points, icon_t, now, radar_t, radar_ids, zone_times):
        previous = self.tracks if 0 <= now - self.last_frame <= self.MAX_GAP_S else {}
        self.tracks = {}
        self.last_frame = now

        def resolve(target, key, measured_at, *, zone=False, owner=None):
            kind = target.object_kind
            if measured_at is None or not 0 <= now - measured_at <= self.MAX_GAP_S:
                return replace(target, object_kind="") if kind else target
            x, y = target.longitudinal_m, target.lateral_m
            if not (math.isfinite(x) and math.isfinite(y)):
                return target
            track = previous.get(key)
            if track is not None:
                dt = measured_at - track.measured_at
                # Zones have a position but no vehicle ID. Require adjacent samples
                # to stay close; never carry an RF/RR shape across a new occupant's jump.
                max_x, max_y = (.65 + 12 * dt, .35 + 3 * dt) if zone else (3., 1.)
                owner_changed = owner is not None and track.radar_owner is not None and owner != track.radar_owner
                if owner_changed or not (0 <= dt <= self.MAX_GAP_S and abs(x - track.x) <= max_x and abs(y - track.y) <= max_y):
                    track = None
            if track is None:
                if not kind:
                    return target
                track = _VehicleShape(x, y, measured_at)
            track.x, track.y, track.measured_at = x, y, measured_at
            if owner is not None:
                track.radar_owner = owner
            track.observe(kind if kind in KINDS else "", icon_t, now, direct_zone=zone)
            self.tracks[key] = track
            return target if kind == track.confirmed else replace(target, object_kind=track.confirmed)

        radar = []
        by_id = {}
        alongside = {}
        for point in points:
            if point.valid == 1 and point.identity_since is not None:
                key = ("point", point.source, point.label, point.identity_since, point.radar_track_id)
                point = resolve(point, key, point.measured_at)
                tid = point.radar_track_id
                if tid is not None and tid >= 0 and point.measured_at is not None and 0 <= now - point.measured_at <= .15:
                    shape = self.tracks.get(key)
                    by_id[tid] = shape if tid not in by_id else None
                    # Corner tracks saturate at zero as a vehicle passes the door.
                    if point.source == "cornerRadar" and abs(point.longitudinal_m) <= 1.5:
                        side = "L" if point.lateral_m < 0 else "R"
                        alongside[side] = shape if side not in alongside else None
            radar.append(point)

        vehicles = []
        for vehicle in detections:
            raw_kind = vehicle.object_kind
            if vehicle.source == "radarState":
                track_id = vehicle.radar_track_id
                if track_id in radar_ids:
                    vehicle = resolve(vehicle, ("lead", track_id, radar_ids[track_id]), radar_t)
                # A fused lead can briefly lose its measured flag during a cut-in.
                # Only borrow from a current, unique return with the same numeric
                # ID and compatible location. Never seed a new track with it.
                shape = by_id.get(track_id)
                if shape and (not raw_kind or raw_kind == shape.confirmed) and 0 <= now - radar_t <= .15:
                    vehicle = shape.match_lead(vehicle, now)
            elif vehicle.source in zone_times and vehicle.label in ZONE_LABELS:
                key = (vehicle.source, vehicle.label)
                if key in previous or vehicle.object_kind:
                    owners = [(p.source, p.label, p.identity_since, p.radar_track_id) for p in points
                              if p.valid == 1 and p.identity_since is not None and p.measured_at is not None
                              and 0 <= now - p.measured_at <= .15 and p.longitudinal_m * vehicle.longitudinal_m > 0
                              and abs(p.longitudinal_m - vehicle.longitudinal_m) <= 1.5
                              and abs(p.lateral_m - vehicle.lateral_m) <= 1.]
                    if len(owners) <= 1:
                        vehicle = resolve(vehicle, key, zone_times[vehicle.source], zone=True,
                                          owner=owners[0] if owners else None)
                if vehicle.label in ("LF", "RF", "LR", "RR") and abs(vehicle.longitudinal_m) <= 1.5:
                    shape = alongside.get(vehicle.label[0])
                    if shape and (not raw_kind or raw_kind == shape.confirmed) and 0 <= now - zone_times[vehicle.source] <= .15:
                        # Block a second return at the door, not the next car farther up the lane.
                        if vehicle.label.endswith("F") or not any(
                                v.label == vehicle.label[0] + "F" and abs(v.longitudinal_m) <= 1.5 for v in detections):
                            vehicle = shape.pass_door(vehicle, now)
            vehicles.append(vehicle)
        return tuple(vehicles), tuple(radar)
