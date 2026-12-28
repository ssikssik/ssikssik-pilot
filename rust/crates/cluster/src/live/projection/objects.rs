//! Associate stock display icons with HUD targets and stabilize vehicle meshes
//! (`cluster_object_types.py`). Only the verified CCNC platform has these icons.
use super::{stock::FrameClock, Data, Projection};
use crate::models::{DetectedVehicle, ObjectKind, RadarPoint};
use std::collections::{HashMap, HashSet};

const ZONE_LABELS: [&str; 6] = ["FF", "FF_ALT", "LF", "RF", "LR", "RR"];
const ICON_MAX_AGE_S: f64 = 0.1;
/// Two independent observations even at 5 FPS.
const SHAPE_MAX_GAP_S: f64 = 0.30;
const CCNC_ICON_PLATFORM: &str = "KIA_K8_HEV_PE";

pub(super) fn has_icons(fingerprint: &str) -> bool {
    fingerprint == CCNC_ICON_PLATFORM
}

#[derive(Clone, Copy, Debug)]
struct DisplayIcon {
    zone: usize,
    kind: Option<ObjectKind>,
    distance: f64,
    lateral: f64,
}
impl DisplayIcon {
    fn matches(self, x: f64, y: f64) -> bool {
        if self.distance <= 0.2 || x.abs() <= 0.2 || !x.is_finite() || !y.is_finite() {
            return false;
        }
        if (x < 0.0) != (self.zone >= 4) {
            return false;
        }
        if self.zone >= 2 {
            if self.lateral < 0.4 || (y < 0.0) != matches!(self.zone, 2 | 4) {
                return false;
            }
        } else if y.abs() > 1.9 {
            return false;
        }
        // A truck's corner reflection can sit about 2 m behind its display anchor.
        // Allow that only for an adjacent truck, still requiring lateral agreement.
        let (far, wide) = if self.kind == Some(ObjectKind::Truck) && matches!(self.zone, 2 | 3) {
            (2.65, 0.85)
        } else {
            (1.5, 1.0)
        };
        (x.abs() - self.distance).abs() <= far && (y.abs() - self.lateral).abs() <= wide
    }
}

fn recent(now: f64, stamp: f64, limit: f64) -> bool {
    (0.0..=limit).contains(&(now - stamp))
}
fn icon_recent(now: f64, stamp: f64) -> bool {
    recent(now, stamp, ICON_MAX_AGE_S + 1e-6)
}

struct Radar<'a> {
    time: f64,
    since: &'a HashMap<i64, f64>,
}

fn classify(
    detections: &mut [DetectedVehicle],
    points: &mut [RadarPoint],
    icons: &[DisplayIcon],
    icon_time: f64,
    now: f64,
    radar: &Radar<'_>,
) {
    if icons.is_empty() || !icon_recent(now, icon_time) {
        return;
    }
    let point_hits: Vec<Vec<usize>> = icons
        .iter()
        .map(|icon| {
            (0..points.len())
                .filter(|index| {
                    let point = &points[*index];
                    point.valid == Some(1)
                        && point
                            .identity
                            .measured_at
                            .is_some_and(|stamp| recent(now, stamp, 0.15))
                        && icon.matches(point.longitudinal_m, point.lateral_m)
                })
                .collect()
        })
        .collect();
    let detection_hits: Vec<Vec<usize>> = icons
        .iter()
        .map(|icon| {
            (0..detections.len())
                .filter(|index| {
                    let vehicle = &detections[*index];
                    icon.matches(vehicle.longitudinal_m, vehicle.lateral_m)
                        && match vehicle.source.as_str() {
                            "carState" | "CAN 0x162" | "CAN 0x1ea" => {
                                vehicle.label == ZONE_LABELS[icon.zone]
                            }
                            "radarState" => {
                                vehicle
                                    .radar_track_id
                                    .is_some_and(|id| radar.since.contains_key(&id))
                                    && recent(now, radar.time, 0.15)
                            }
                            _ => false,
                        }
                })
                .collect()
        })
        .collect();
    let unique = |hits: &[Vec<usize>], index: usize| {
        hits.iter().flatten().filter(|hit| **hit == index).count() == 1
    };
    for (index, icon) in icons.iter().enumerate() {
        // The same physical return may already appear once in each channel. Multiple
        // different tracks in either channel make the association ambiguous.
        let (near, seen) = (&point_hits[index], &detection_hits[index]);
        let fused: HashSet<_> = seen
            .iter()
            .filter(|hit| detections[**hit].source == "radarState")
            .map(|hit| detections[*hit].radar_track_id)
            .collect();
        if icon.kind.is_none()
            || near.len() > 1
            || fused.len() > 1
            || near.iter().any(|hit| !unique(&point_hits, *hit))
            || seen.iter().any(|hit| !unique(&detection_hits, *hit))
        {
            continue;
        }
        if let Some(hit) = near.first() {
            if points[*hit]
                .identity
                .since
                .is_some_and(|since| icon_time < since)
            {
                continue;
            }
            points[*hit].object_kind = icon.kind;
        }
        for hit in seen {
            let vehicle = &mut detections[*hit];
            if vehicle.source == "radarState"
                && vehicle
                    .radar_track_id
                    .and_then(|id| radar.since.get(&id))
                    .is_some_and(|since| *since > icon_time)
            {
                continue;
            }
            vehicle.object_kind = icon.kind;
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
struct Owner {
    source: String,
    label: String,
    since: u64,
    track: Option<i64>,
}
impl Owner {
    fn of(point: &RadarPoint) -> Option<Self> {
        Some(Self {
            source: point.source.clone(),
            label: point.label.clone(),
            since: point.identity.since?.to_bits(),
            track: point.identity.track_id,
        })
    }
}
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
enum Key {
    Point(Owner),
    Lead(i64, u64),
    Zone(String, String),
}

#[derive(Clone, Debug)]
struct Shape {
    x: f64,
    y: f64,
    measured: f64,
    candidate: Option<ObjectKind>,
    evidence: f64,
    candidate_since: f64,
    samples: u32,
    confirmed: Option<ObjectKind>,
    confirmed_at: f64,
    owner: Option<Owner>,
    front_seen: f64,
    lead_seen: f64,
}
impl Shape {
    fn new(x: f64, y: f64, measured: f64) -> Self {
        Self {
            x,
            y,
            measured,
            candidate: None,
            evidence: f64::NEG_INFINITY,
            candidate_since: f64::NEG_INFINITY,
            samples: 0,
            confirmed: None,
            confirmed_at: f64::NEG_INFINITY,
            owner: None,
            front_seen: f64::NEG_INFINITY,
            lead_seen: f64::NEG_INFINITY,
        }
    }
    fn observe(&mut self, kind: Option<ObjectKind>, icon_time: f64, now: f64, zone: bool) {
        // One camera packet can be drawn more than once at 30 FPS.
        if let Some(kind) =
            kind.filter(|_| icon_time > self.evidence && icon_recent(now, icon_time))
        {
            if self.candidate != Some(kind) || icon_time - self.evidence > SHAPE_MAX_GAP_S {
                self.candidate = Some(kind);
                self.candidate_since = icon_time;
                self.samples = 0;
            }
            self.evidence = icon_time;
            self.samples += 1;
            // A directly reported rider or pedestrian in a new zone should
            // never flash as a sedan while waiting for the next packet.
            let first_user = zone && self.confirmed.is_none() && kind.vulnerable();
            let fast = self
                .confirmed
                .is_none_or(|confirmed| kind.vulnerable() && !confirmed.vulnerable());
            if self.confirmed == Some(kind)
                || first_user
                || (fast && self.samples >= 2)
                || (self.samples >= 3 && icon_time - self.candidate_since >= 0.2 - 1e-6)
            {
                if self.confirmed != Some(kind) {
                    self.front_seen = f64::NEG_INFINITY;
                    self.lead_seen = f64::NEG_INFINITY;
                }
                self.confirmed = Some(kind);
                self.confirmed_at = icon_time;
            }
        }
        // Small objects can be close to another return. Do not keep their
        // shape indefinitely when only an unclassified position remains.
        if self
            .confirmed
            .is_some_and(|kind| !matches!(kind, ObjectKind::Car | ObjectKind::Truck))
            && now - self.confirmed_at > SHAPE_MAX_GAP_S
        {
            self.confirmed = None;
        }
    }
    /// Same numeric track, but the fused lead can be offset from the corner return.
    /// Use the continuity bound only after matching.
    fn match_lead(&mut self, vehicle: &mut DetectedVehicle, now: f64) {
        if self.confirmed.is_none()
            || self.x * vehicle.longitudinal_m <= 0.0
            || (self.y - vehicle.lateral_m).abs() > 0.85
        {
            return;
        }
        let limit = if self.confirmed != Some(ObjectKind::Truck) {
            1.5
        } else if now - self.lead_seen <= 0.15 {
            3.0
        } else {
            2.65
        };
        if (self.x - vehicle.longitudinal_m).abs() <= limit {
            self.lead_seen = now;
            vehicle.object_kind = vehicle.object_kind.or(self.confirmed);
        }
    }
    /// Require agreement between the front zone and the same continuous corner
    /// track before bridging the brief change to a rear zone.
    fn pass_door(&mut self, vehicle: &mut DetectedVehicle, now: f64) {
        if self.confirmed != Some(ObjectKind::Truck)
            || (self.y - vehicle.lateral_m).abs() > 1.35
            || (self.x - vehicle.longitudinal_m).abs() > 1.5
        {
            return;
        }
        if vehicle.label.ends_with('F') && vehicle.object_kind == self.confirmed {
            self.front_seen = now;
        } else if vehicle.label.ends_with('R')
            && vehicle.object_kind.is_none()
            && self.x == 0.0
            && now - self.front_seen > 0.0
            && now - self.front_seen <= SHAPE_MAX_GAP_S
        {
            vehicle.object_kind = self.confirmed;
        }
    }
}

struct Sample {
    kind: Option<ObjectKind>,
    x: f64,
    y: f64,
    measured: Option<f64>,
    zone: bool,
    owner: Option<Owner>,
}

/// Stabilize display types without retaining or extrapolating positions.
pub(super) struct ShapeMemory {
    tracks: HashMap<Key, Shape>,
    last: f64,
}
impl Default for ShapeMemory {
    fn default() -> Self {
        Self {
            tracks: HashMap::new(),
            last: f64::NEG_INFINITY,
        }
    }
}
struct Shaping<'a> {
    icon_time: f64,
    now: f64,
    radar: &'a Radar<'a>,
    zones: [(&'static str, f64); 3],
}
impl ShapeMemory {
    fn clear(&mut self) {
        self.tracks.clear();
        self.last = f64::NEG_INFINITY;
    }
    fn resolve(
        &mut self,
        previous: &HashMap<Key, Shape>,
        key: &Key,
        sample: Sample,
        icon_time: f64,
        now: f64,
    ) -> Option<ObjectKind> {
        let measured = sample
            .measured
            .filter(|stamp| recent(now, *stamp, SHAPE_MAX_GAP_S))?;
        let (x, y) = (sample.x, sample.y);
        if !x.is_finite() || !y.is_finite() {
            return sample.kind;
        }
        let track = previous.get(key).filter(|track| {
            let elapsed = measured - track.measured;
            // Zones have a position but no vehicle ID. Require adjacent samples to
            // stay close; never carry a shape across a new occupant's jump.
            let (far, wide) = if sample.zone {
                (0.65 + 12.0 * elapsed, 0.35 + 3.0 * elapsed)
            } else {
                (3.0, 1.0)
            };
            let changed =
                sample.owner.is_some() && track.owner.is_some() && sample.owner != track.owner;
            !changed
                && (0.0..=SHAPE_MAX_GAP_S).contains(&elapsed)
                && (x - track.x).abs() <= far
                && (y - track.y).abs() <= wide
        });
        let mut track = match track {
            Some(track) => track.clone(),
            None if sample.kind.is_none() => return None,
            None => Shape::new(x, y, measured),
        };
        track.x = x;
        track.y = y;
        track.measured = measured;
        if sample.owner.is_some() {
            track.owner = sample.owner;
        }
        track.observe(sample.kind, icon_time, now, sample.zone);
        let confirmed = track.confirmed;
        self.tracks.insert(key.clone(), track);
        confirmed
    }
    fn update(
        &mut self,
        detections: &mut [DetectedVehicle],
        points: &mut [RadarPoint],
        shaping: &Shaping<'_>,
    ) {
        let now = shaping.now;
        let mut previous = std::mem::take(&mut self.tracks);
        if !recent(now, self.last, SHAPE_MAX_GAP_S) {
            previous.clear();
        }
        self.last = now;
        let mut by_id: HashMap<i64, Option<Key>> = HashMap::new();
        let mut alongside: HashMap<char, Option<Key>> = HashMap::new();
        for point in points.iter_mut() {
            let Some(owner) = Owner::of(point).filter(|_| point.valid == Some(1)) else {
                continue;
            };
            let key = Key::Point(owner);
            let sample = Sample {
                kind: point.object_kind,
                x: point.longitudinal_m,
                y: point.lateral_m,
                measured: point.identity.measured_at,
                zone: false,
                owner: None,
            };
            point.object_kind = self.resolve(&previous, &key, sample, shaping.icon_time, now);
            let current = point
                .identity
                .measured_at
                .is_some_and(|stamp| recent(now, stamp, 0.15));
            if let Some(id) = point.identity.track_id.filter(|id| *id >= 0 && current) {
                let shape = self.tracks.contains_key(&key).then_some(key);
                claim(&mut by_id, id, shape.clone());
                // Corner tracks saturate at zero as a vehicle passes the door.
                if point.source == "cornerRadar" && point.longitudinal_m.abs() <= 1.5 {
                    let side = if point.lateral_m < 0.0 { 'L' } else { 'R' };
                    claim(&mut alongside, side, shape);
                }
            }
        }
        let front_doors: Vec<String> = detections
            .iter()
            .filter(|vehicle| vehicle.longitudinal_m.abs() <= 1.5)
            .map(|vehicle| vehicle.label.clone())
            .collect();
        for vehicle in detections {
            let raw = vehicle.object_kind;
            if vehicle.source == "radarState" {
                self.lead(vehicle, raw, &previous, &by_id, shaping);
            } else if let Some((_, zone_time)) = shaping
                .zones
                .iter()
                .find(|(source, _)| vehicle.source == *source)
                .filter(|_| ZONE_LABELS.contains(&vehicle.label.as_str()))
            {
                self.zone(vehicle, points, &previous, *zone_time, shaping);
                if !matches!(vehicle.label.as_str(), "LF" | "RF" | "LR" | "RR")
                    || vehicle.longitudinal_m.abs() > 1.5
                    || !recent(now, *zone_time, 0.15)
                {
                    continue;
                }
                let side = vehicle.label.chars().next().unwrap_or(' ');
                let Some(shape) = alongside
                    .get(&side)
                    .and_then(Option::as_ref)
                    .and_then(|key| self.tracks.get_mut(key))
                    .filter(|shape| raw.is_none() || raw == shape.confirmed)
                else {
                    continue;
                };
                // Block a second return at the door, not the next car farther up the lane.
                if vehicle.label.ends_with('F') || !front_doors.contains(&format!("{side}F")) {
                    shape.pass_door(vehicle, now);
                }
            }
        }
    }
    fn lead(
        &mut self,
        vehicle: &mut DetectedVehicle,
        raw: Option<ObjectKind>,
        previous: &HashMap<Key, Shape>,
        by_id: &HashMap<i64, Option<Key>>,
        shaping: &Shaping<'_>,
    ) {
        let Some(id) = vehicle.radar_track_id else {
            return;
        };
        if let Some(since) = shaping.radar.since.get(&id) {
            let sample = Sample {
                kind: vehicle.object_kind,
                x: vehicle.longitudinal_m,
                y: vehicle.lateral_m,
                measured: Some(shaping.radar.time),
                zone: false,
                owner: None,
            };
            vehicle.object_kind = self.resolve(
                previous,
                &Key::Lead(id, since.to_bits()),
                sample,
                shaping.icon_time,
                shaping.now,
            );
        }
        // A fused lead can briefly lose its measured flag during a cut-in. Only
        // borrow from a current, unique return with the same numeric ID and
        // compatible location. Never seed a new track with it.
        if let Some(shape) = by_id
            .get(&id)
            .and_then(Option::as_ref)
            .and_then(|key| self.tracks.get_mut(key))
            .filter(|shape| raw.is_none() || raw == shape.confirmed)
            .filter(|_| recent(shaping.now, shaping.radar.time, 0.15))
        {
            shape.match_lead(vehicle, shaping.now);
        }
    }
    fn zone(
        &mut self,
        vehicle: &mut DetectedVehicle,
        points: &[RadarPoint],
        previous: &HashMap<Key, Shape>,
        zone_time: f64,
        shaping: &Shaping<'_>,
    ) {
        let key = Key::Zone(vehicle.source.clone(), vehicle.label.clone());
        if !previous.contains_key(&key) && vehicle.object_kind.is_none() {
            return;
        }
        let mut owners: Vec<Owner> = points
            .iter()
            .filter(|point| {
                point.valid == Some(1)
                    && point
                        .identity
                        .measured_at
                        .is_some_and(|stamp| recent(shaping.now, stamp, 0.15))
                    && point.longitudinal_m * vehicle.longitudinal_m > 0.0
                    && (point.longitudinal_m - vehicle.longitudinal_m).abs() <= 1.5
                    && (point.lateral_m - vehicle.lateral_m).abs() <= 1.0
            })
            .filter_map(Owner::of)
            .collect();
        if owners.len() > 1 {
            return;
        }
        let sample = Sample {
            kind: vehicle.object_kind,
            x: vehicle.longitudinal_m,
            y: vehicle.lateral_m,
            measured: Some(zone_time),
            zone: true,
            owner: owners.pop(),
        };
        vehicle.object_kind = self.resolve(previous, &key, sample, shaping.icon_time, shaping.now);
    }
}
fn claim<K: std::hash::Hash + Eq>(claims: &mut HashMap<K, Option<Key>>, id: K, shape: Option<Key>) {
    claims
        .entry(id)
        .and_modify(|existing| *existing = None)
        .or_insert(shape);
}

/// The typed icon list carried by `carState`.
pub(super) struct Icons {
    stamp: u64,
    time: f64,
    visible: Vec<DisplayIcon>,
    shapes: ShapeMemory,
}
impl Default for Icons {
    fn default() -> Self {
        Self {
            stamp: 0,
            time: -999.0,
            visible: Vec::new(),
            shapes: ShapeMemory::default(),
        }
    }
}
impl Icons {
    fn read(&mut self, car: Data<'_>, clock: FrameClock) {
        let stamp = car.field("stockDisplayIconMonoTime").uint().unwrap_or(0);
        if stamp <= self.stamp {
            return;
        }
        self.stamp = stamp;
        let mut time = num_traits::ToPrimitive::to_f64(&stamp).unwrap_or(0.0) / 1e9;
        // The CAN producer can use CLOCK_BOOTTIME whereas the HUD uses CLOCK_MONOTONIC.
        // Use the known host offset only when it agrees better with the packet age.
        if let Some(age) = car
            .field("stockDisplayIconAgeMs")
            .float()
            .filter(|_| clock.can_offset > 0.1)
        {
            let expected = clock.event - age / 1000.0;
            if (time - clock.can_offset - expected).abs() < (time - expected).abs() {
                time -= clock.can_offset;
            }
        }
        self.time = time;
        self.visible = car
            .field("stockDisplayIcons")
            .items()
            .into_iter()
            .filter_map(|icon| {
                Some(DisplayIcon {
                    zone: icon
                        .field("zone")
                        .uint()
                        .and_then(|zone| usize::try_from(zone).ok())
                        .filter(|zone| *zone < ZONE_LABELS.len())?,
                    kind: ObjectKind::parse(&icon.field("kind").text().unwrap_or_default()),
                    distance: icon.number("forwardDm", 0.0) / 10.0,
                    lateral: icon.number("lateralDm", 0.0) / 10.0,
                })
            })
            .collect();
    }
}

impl Projection {
    pub(super) fn object_frame(&mut self, car: Data<'_>, clock: FrameClock) {
        if !has_icons(&self.state.car_fingerprint) || !clock.valid || !car.flag("canValid", true) {
            self.icons.shapes.clear();
            return;
        }
        self.icons.read(car, clock);
        // An older packet repeated by card carries an age above the limit.
        let current = car.field("stockDisplayIconMonoTime").uint() == Some(self.icons.stamp)
            && self.icons.stamp > 0
            && car
                .field("stockDisplayIconAgeMs")
                .int()
                .is_some_and(|age| (0..=100).contains(&age));
        let icons: &[DisplayIcon] = if current { &self.icons.visible } else { &[] };
        let radar = Radar {
            time: self.radar.detection_time(),
            since: self.radar.lead_since(),
        };
        classify(
            &mut self.state.detected_vehicles,
            &mut self.state.radar_points,
            icons,
            self.icons.time,
            clock.display,
            &radar,
        );
        self.icons.shapes.update(
            &mut self.state.detected_vehicles,
            &mut self.state.radar_points,
            &Shaping {
                icon_time: self.icons.time,
                now: clock.display,
                radar: &radar,
                zones: [
                    ("carState", clock.event),
                    ("CAN 0x162", self.radar.can_time[0]),
                    ("CAN 0x1ea", self.radar.can_time[1]),
                ],
            },
        );
    }
}
