//! Cue shown when the stopped car ahead drives away.
use super::mesh::{ground_glow, opacity, Mesh, Pool};
use crate::{
    models::{ClusterUiState, LeadStartSample},
    scene::{math::smoothstep, VehicleBox},
};

const MAX_SAMPLE_AGE_S: f64 = 0.30;
const MAX_EGO_SPEED_KPH: f64 = 0.6;
const STOP_SPEED_MPS: f64 = 0.25;
const STOP_DISTANCE_TOLERANCE_M: f64 = 0.35;
const STOP_TIME_S: f64 = 0.65;
const DEPARTURE_SPEED_MPS: f64 = 0.55;
const DEPARTURE_TIME_S: f64 = 0.15;
const DEPARTURE_GAP_INCREASE_M: f64 = 0.45;
const DEPARTURE_PROGRESS_M: f64 = 0.15;
const DEPARTURE_STEP_M: f64 = 0.025;
const CUE_DURATION_S: f64 = 2.6;

struct Departure {
    from: LeadStartSample,
    peak_m: f64,
    steps: u32,
}

#[derive(Default)]
pub struct LeadStartCue {
    previous: Option<LeadStartSample>,
    stopped_from: Option<LeadStartSample>,
    stopped_samples: u32,
    armed_distance_m: Option<f64>,
    departing: Option<Departure>,
    cue_start_s: Option<f64>,
}

fn usable_sample(state: &ClusterUiState, now: f64, enabled: bool) -> Option<LeadStartSample> {
    let sample = state.lead_start_sample?;
    (enabled
        && state.onroad
        && matches!(
            state.gear_text.as_deref(),
            Some("D" | "1" | "2" | "3" | "4" | "5" | "6" | "7" | "8")
        )
        && state.speed_kph.abs() <= MAX_EGO_SPEED_KPH
        && now.is_finite()
        && (0.0..=MAX_SAMPLE_AGE_S).contains(&(now - sample.time_s))
        && (1.0..=45.0).contains(&sample.distance_m)
        && sample.relative_speed_mps.is_finite()
        && sample.track_id >= 0
        && state.detected_vehicles.iter().any(|lead| {
            lead.primary
                && lead.label == "L1"
                && lead.source == "radarState"
                && lead.radar_track_id == Some(sample.track_id)
        }))
    .then_some(sample)
}

impl LeadStartCue {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Seconds since the lead moved away, while the cue is visible.
    pub fn update(&mut self, state: &ClusterUiState, now: f64, enabled: bool) -> Option<f64> {
        let Some(sample) = usable_sample(state, now, enabled) else {
            self.reset();
            return None;
        };
        if let Some(previous) = self.previous {
            let elapsed = sample.time_s - previous.time_s;
            if sample.track_id != previous.track_id || elapsed > MAX_SAMPLE_AGE_S {
                self.reset();
            } else if elapsed <= 0.0 {
                if sample != previous {
                    self.reset();
                }
                return self.cue_age(now);
            } else {
                let expected =
                    (sample.relative_speed_mps + previous.relative_speed_mps) * elapsed * 0.5;
                // Ignore abrupt reassociations even if the radar reuses a track ID.
                if (sample.distance_m - previous.distance_m - expected).abs() > 0.45 {
                    self.reset();
                }
            }
        }
        self.previous = Some(sample);
        if sample.relative_speed_mps.abs() <= STOP_SPEED_MPS {
            self.observe_stop(sample);
        } else {
            self.stopped_from = None;
            self.stopped_samples = 0;
            self.observe_movement(sample, now);
        }
        self.cue_age(now)
    }

    fn observe_stop(&mut self, sample: LeadStartSample) {
        self.departing = None;
        match self.stopped_from {
            Some(start)
                if (sample.distance_m - start.distance_m).abs() <= STOP_DISTANCE_TOLERANCE_M =>
            {
                self.stopped_samples += 1;
                if self.stopped_samples >= 3 && sample.time_s - start.time_s >= STOP_TIME_S {
                    self.armed_distance_m = Some(sample.distance_m);
                }
            }
            start => {
                if start.is_some() {
                    self.armed_distance_m = None;
                }
                self.stopped_from = Some(sample);
                self.stopped_samples = 1;
            }
        }
    }

    fn observe_movement(&mut self, sample: LeadStartSample, now: f64) {
        let Some(armed_distance) = self.armed_distance_m else {
            return;
        };
        if sample.relative_speed_mps < -STOP_SPEED_MPS {
            self.armed_distance_m = None;
        }
        if sample.relative_speed_mps < DEPARTURE_SPEED_MPS {
            self.departing = None;
            return;
        }
        let Some(departure) = self
            .departing
            .as_mut()
            .filter(|departure| sample.distance_m >= departure.from.distance_m - 0.1)
        else {
            self.departing = Some(Departure {
                from: sample,
                peak_m: sample.distance_m,
                steps: 0,
            });
            return;
        };
        if sample.distance_m > departure.peak_m + DEPARTURE_STEP_M {
            departure.peak_m = sample.distance_m;
            departure.steps += 1;
        }
        // Two distance advances corroborate the motion despite quantized radar range.
        if departure.steps >= 2
            && sample.time_s - departure.from.time_s >= DEPARTURE_TIME_S
            && sample.distance_m - armed_distance >= DEPARTURE_GAP_INCREASE_M
            && sample.distance_m - departure.from.distance_m >= DEPARTURE_PROGRESS_M
        {
            self.cue_start_s = Some(now);
            self.armed_distance_m = None;
            self.departing = None;
        }
    }

    fn cue_age(&mut self, now: f64) -> Option<f64> {
        let age = now - self.cue_start_s?;
        if (0.0..CUE_DURATION_S).contains(&age) {
            return Some(age);
        }
        self.cue_start_s = None;
        None
    }
}

#[must_use]
pub fn cue_opacity(age: f64) -> f64 {
    smoothstep(age / 0.25) * smoothstep((CUE_DURATION_S - age) / 0.55)
}

/// Green pool behind the departing car.
#[must_use]
pub fn start_glow(vehicle: &VehicleBox, road_z: f64, age: f64) -> Option<Mesh> {
    let intensity = cue_opacity(age) * (1.0 - 0.6 * smoothstep((age - 0.65) / 1.75));
    if intensity <= 0.0 {
        return None;
    }
    let spread = smoothstep(age / 1.5);
    Some(ground_glow(
        vehicle,
        &Pool {
            z: road_z + 0.018,
            center: (0.0, -vehicle.length_m * 0.44),
            radii: (1.42 + 0.22 * spread, 1.06 + 0.3 * spread),
            rgb: [49, 205, 176],
            alpha: opacity(218.0 * intensity),
        },
    ))
}
