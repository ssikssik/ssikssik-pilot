//! Steadies visible road users after the surround scene is built.
//! Nothing coasts after it is lost: a box exists only while the scene contains it.
use crate::{
    models::{ClusterUiState, ObjectKind},
    scene::{
        longitudinal_render_distance_scale, math::clamp, render_scene_forward_m_for_scale,
        vehicle_box_with_road_heading, ClusterScene, Vec3, VehicleBox,
    },
};
use std::{
    collections::HashMap,
    f64::consts::{PI, TAU},
};

const KIND_HOLD_S: f64 = 0.60;
const GAP_S: f64 = 0.30;

#[derive(Clone, PartialEq, Eq, Hash)]
enum Name {
    Track(i64),
    Label(String),
}
type Key = (String, Name);

#[derive(Clone)]
struct Track {
    vehicle: VehicleBox,
    range_m: f64,
    /// Car or truck shape waiting to replace the shown one, and since when.
    candidate: Option<(ObjectKind, f64)>,
    borrowed: bool,
}

struct Frame {
    now: f64,
    elapsed: f64,
    scale: f64,
    surround_view: bool,
}

fn range(vehicle: &VehicleBox) -> Option<f64> {
    vehicle
        .longitudinal_m
        .filter(|range| range.is_finite() && !vehicle.source.is_empty())
}
fn key(vehicle: &VehicleBox) -> Option<Key> {
    let name = match vehicle.model_key {
        Some(id) => Name::Track(id),
        None if vehicle.label.is_empty() => return None,
        None => Name::Label(vehicle.label.clone()),
    };
    Some((vehicle.source.clone(), name))
}
#[derive(Clone, Copy)]
struct Pose {
    time: f64,
    center: Vec3,
    heading: f64,
}

/// Smooth the lane-aligned yaw in both layouts while the same nearby box is visible.
#[derive(Default)]
pub struct SurroundHeading {
    previous: HashMap<Key, Pose>,
}

impl SurroundHeading {
    pub fn update(&mut self, vehicles: &mut [VehicleBox], now: f64) {
        let mut poses = HashMap::with_capacity(vehicles.len());
        for vehicle in vehicles.iter_mut().filter(|vehicle| vehicle.road_aligned) {
            let Some(key) = key(vehicle) else { continue };
            let mut heading = vehicle.forward_x.atan2(vehicle.forward_y);
            if let Some(last) = self.previous.get(&key) {
                let dt = now - last.time;
                if (0. ..0.6).contains(&dt)
                    && (vehicle.center.x - last.center.x).abs() < 2.75
                    && (vehicle.center.y - last.center.y).abs() < 5.5
                {
                    heading = last.heading + (heading - last.heading) * -(-dt / 0.16).exp_m1();
                    *vehicle = vehicle_box_with_road_heading(vehicle.clone(), heading);
                }
            }
            poses.insert(
                key,
                Pose {
                    time: now,
                    center: vehicle.center,
                    heading,
                },
            );
        }
        self.previous = poses;
    }
}

fn keyed_radar(vehicle: &VehicleBox) -> bool {
    matches!(vehicle.source.as_str(), "cornerRadar" | "liveTracks")
}
fn is_motor_vehicle(kind: ObjectKind) -> bool {
    matches!(kind, ObjectKind::Car | ObjectKind::Truck)
}
fn nominal_length(vehicle: &VehicleBox, kind: Option<ObjectKind>) -> f64 {
    kind.and_then(ObjectKind::surround_size)
        .map_or(vehicle.length_m, |size| size.1)
}

impl Track {
    /// Gate on measured range, not the projected centre, which changes with model length.
    fn close(&self, vehicle: &VehicleBox, range_m: f64, elapsed: f64) -> bool {
        let (lateral, error) = self.errors(vehicle, range_m, elapsed);
        lateral < 1.4 && error < (0.10 * range_m.abs()).max(3.0)
    }
    fn errors(&self, vehicle: &VehicleBox, range_m: f64, elapsed: f64) -> (f64, f64) {
        let speed = self.vehicle.relative_speed_mps.unwrap_or(0.0);
        (
            (vehicle.center.x - self.vehicle.center.x).abs(),
            (range_m - (self.range_m + speed * elapsed)).abs(),
        )
    }
    /// The same car after the radar gave it a new number.
    fn hands_over(&self, vehicle: &VehicleBox, range_m: f64, elapsed: f64) -> bool {
        let (Some(old), Some(new)) = (self.vehicle.relative_speed_mps, vehicle.relative_speed_mps)
        else {
            return false;
        };
        let (lateral, error) = self.errors(vehicle, range_m, elapsed);
        self.vehicle.source == vehicle.source
            && (vehicle.object_kind.is_none()
                || self.vehicle.object_kind.is_none()
                || vehicle.object_kind == self.vehicle.object_kind)
            && (old - new).abs() <= 3.0
            && lateral < 0.65
            && error < 1.5
            && range_m * self.range_m > 0.0
    }
    /// Hold a car/truck change, and keep the class through a missing report.
    fn shape(&mut self, vehicle: &VehicleBox, now: f64) -> Option<ObjectKind> {
        let shown = self.vehicle.object_kind;
        let Some(kind) = vehicle.object_kind else {
            // A missing class is not a positive observation of a sedan.
            self.candidate = None;
            // Anonymous zone slots can be filled by the next vehicle.
            return shown.filter(|_| keyed_radar(vehicle) || vehicle.model_key.is_some());
        };
        self.borrowed = false;
        if let Some(old) =
            shown.filter(|old| *old != kind && is_motor_vehicle(*old) && is_motor_vehicle(kind))
        {
            let since = self
                .candidate
                .filter(|candidate| candidate.0 == kind)
                .map_or(now, |candidate| candidate.1);
            self.candidate = Some((kind, since));
            if now - since < KIND_HOLD_S - 1e-6 {
                return Some(old);
            }
        }
        self.candidate = None;
        Some(kind)
    }
    fn follow(&mut self, vehicle: &VehicleBox, range_m: f64, frame: &Frame) {
        let kind = self.shape(vehicle, frame.now);
        let last = &self.vehicle;
        let mut next = vehicle.clone();
        // Preserve the contact point when the scene used the fallback sedan's length.
        let delta =
            (nominal_length(vehicle, kind) - nominal_length(vehicle, vehicle.object_kind)) * 0.5;
        if vehicle.source == "cornerRadar" && frame.surround_view {
            next.center.x += delta * vehicle.forward_x;
            next.center.y += delta * vehicle.forward_y;
        } else if range_m > 0.0 && (vehicle.primary || vehicle.cut_in) {
            next.center.y += delta;
        }
        // Filter the residual after measured relative travel. Never delay lead metrics.
        let travel = vehicle.relative_speed_mps.unwrap_or(0.0) * frame.elapsed;
        let project = |range| render_scene_forward_m_for_scale(range, frame.scale);
        let predicted = last.center.y + project(self.range_m + travel) - project(self.range_m);
        let keep = |time: f64| (-frame.elapsed / time).exp();
        next.center.y += clamp(predicted - next.center.y, -0.35, 0.35) * keep(0.16);
        next.center.x += clamp(last.center.x - next.center.x, -0.18, 0.18) * keep(0.28);
        let mut heading = vehicle.forward_x.atan2(vehicle.forward_y);
        let turn = last.forward_x.atan2(last.forward_y) - heading;
        let turn = turn - TAU * (turn / TAU).round();
        if turn.abs() < PI / 3.0 {
            heading += turn * keep(0.35);
        }
        let (forward_x, forward_y) = heading.sin_cos();
        next.object_kind = kind;
        next.forward_x = forward_x;
        next.forward_y = forward_y;
        next.right_x = forward_y;
        next.right_y = -forward_x;
        self.vehicle = next;
        self.range_m = range_m;
    }
}

#[derive(Default)]
pub struct SurroundMotion {
    tracks: HashMap<Key, Track>,
    time: Option<f64>,
}
impl SurroundMotion {
    /// Replaces the poses in `scene`; labels and measurements stay as reported.
    pub fn update(&mut self, scene: &mut ClusterScene, state: &ClusterUiState, now: f64) {
        let elapsed = self.time.map_or(0.0, |time| now - time);
        self.time = Some(now);
        let mut previous = std::mem::take(&mut self.tracks);
        if !(elapsed > 0.0 && elapsed <= GAP_S) {
            previous.clear();
        }
        let frame = Frame {
            now,
            elapsed,
            scale: longitudinal_render_distance_scale(state),
            surround_view: state.surround_view_active,
        };
        let boxes: Vec<(usize, Key, f64)> = scene
            .vehicles
            .iter()
            .enumerate()
            .filter_map(|(index, vehicle)| Some((index, key(vehicle)?, range(vehicle)?)))
            .collect();
        for (key, source) in handovers(&boxes, &scene.vehicles, &previous, elapsed) {
            if let Some(mut track) = previous.remove(&source) {
                track.borrowed = true;
                previous.insert(key, track);
            }
        }
        for (index, key, range_m) in boxes {
            let vehicle = &mut scene.vehicles[index];
            let track = previous
                .get(&key)
                .filter(|track| track.close(vehicle, range_m, elapsed))
                .cloned();
            let track = if let Some(mut track) = track {
                track.follow(vehicle, range_m, &frame);
                *vehicle = track.vehicle.clone();
                track
            } else {
                Track {
                    vehicle: vehicle.clone(),
                    range_m,
                    candidate: None,
                    borrowed: false,
                }
            };
            self.tracks.insert(key, track);
        }
    }
}

/// One-to-one replacements of radar numbers. Every number still visible is
/// reserved first, so a car never takes over the history of a visible one.
fn handovers(
    boxes: &[(usize, Key, f64)],
    vehicles: &[VehicleBox],
    previous: &HashMap<Key, Track>,
    elapsed: f64,
) -> Vec<(Key, Key)> {
    let missing: Vec<(&Key, &Track)> = previous
        .iter()
        .filter(|(key, track)| {
            keyed_radar(&track.vehicle)
                && !track.borrowed
                && !boxes.iter().any(|(_, visible, _)| visible == *key)
        })
        .collect();
    let mut claims = vec![0_u32; missing.len()];
    let mut transfers = Vec::new();
    for (index, key, range_m) in boxes {
        let vehicle = &vehicles[*index];
        if previous.contains_key(key) || !keyed_radar(vehicle) {
            continue;
        }
        let matches: Vec<usize> = (0..missing.len())
            .filter(|&old| missing[old].1.hands_over(vehicle, *range_m, elapsed))
            .collect();
        for &old in &matches {
            claims[old] += 1;
        }
        if let [only] = matches[..] {
            transfers.push((key.clone(), only));
        }
    }
    transfers
        .into_iter()
        .filter(|(_, old)| claims[*old] == 1)
        .map(|(key, old)| (key, missing[old].0.clone()))
        .collect()
}
