//! Source: curve_speed.py, geometry envelope and fresh-frame release policy.
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

pub const NO_LIMIT_KPH: f64 = 250.;
pub const RESPONSE_TIME: f64 = 1.0;
pub const RESPONSE_TIME_MIN: f64 = 0.5;
pub const RESPONSE_TIME_MAX: f64 = 3.0;

const fn default_response_time() -> f64 {
    RESPONSE_TIME
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub struct ModelPath {
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub z: Vec<f64>,
    pub velocity: Vec<f64>,
    pub yaw_rate: Vec<f64>,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct CurveInput {
    pub v_ego: f64,
    pub sensitivity: f64,
    pub lower_limit_kph: f64,
    pub speed_ratio: f64,
    pub a_ego: f64,
    #[serde(default = "default_response_time")]
    pub response_time: f64,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct CurveSpeed {
    pub approach_kph: f64,
    pub curve_kph: f64,
    pub distance: f64,
    pub direction: f64,
}

impl Default for CurveSpeed {
    fn default() -> Self {
        Self {
            approach_kph: NO_LIMIT_KPH,
            curve_kph: NO_LIMIT_KPH,
            distance: 0.,
            direction: 1.,
        }
    }
}

/// The model draws distant tight curves too gently (measured/predicted median
/// 1.15 at 20 m, 1.29 at 30 m, 1.24 at 40 m for radii under about 55 m). Only the
/// part beyond the curve being driven now is corrected; gentler curves match, and
/// near geometry is always used as is.
fn distant_curve(curvature: f64, distance: f64, current: f64) -> f64 {
    let tight = ((curvature.abs() - 0.013) / 0.005).clamp(0., 1.);
    let far = ((distance - 12.) / 18.).clamp(0., 1.);
    let current = if current * curvature > 0. {
        current.abs()
    } else {
        0.
    };
    curvature + (0.25 * tight * far * (curvature.abs() - current).max(0.)).copysign(curvature)
}

pub fn curve_speed(model: &ModelPath, input: CurveInput) -> Option<CurveSpeed> {
    let CurveInput {
        v_ego,
        sensitivity,
        lower_limit_kph,
        speed_ratio,
        a_ego,
        response_time,
    } = input;
    if [
        v_ego,
        sensitivity,
        lower_limit_kph,
        speed_ratio,
        a_ego,
        response_time,
    ]
    .iter()
    .any(|v| !v.is_finite())
        || sensitivity <= 0.
        || v_ego < 0.
        || [
            &model.x,
            &model.y,
            &model.z,
            &model.velocity,
            &model.yaw_rate,
        ]
        .iter()
        .any(|v| v.len() != 33)
    {
        return None;
    }
    let ratio = if speed_ratio > 0.5 && speed_ratio <= 1.2 {
        speed_ratio
    } else {
        1.
    };
    let end = (0_u32..33)
        .take_while(|i| f64::from(*i).powi(2) / 1024. * 10. <= 6.)
        .count();
    if [&model.x, &model.y, &model.z]
        .iter()
        .any(|v| v[..end].iter().any(|x| !x.is_finite()))
    {
        return None;
    }
    let mut distance = vec![0.; end];
    for i in 1..end {
        let sum = (model.x[i] - model.x[i - 1]).powi(2)
            + (model.y[i] - model.y[i - 1]).powi(2)
            + (model.z[i] - model.z[i - 1]).powi(2);
        distance[i] = distance[i - 1] + sum.sqrt();
    }
    let valid: Vec<_> = (0..end)
        .map(|i| {
            model.velocity[i].is_finite()
                && model.yaw_rate[i].is_finite()
                && model.velocity[i] >= 3.
        })
        .collect();
    let curvature: Vec<_> = (0..end)
        .map(|i| {
            if valid[i] {
                model.yaw_rate[i] / model.velocity[i]
            } else {
                0.
            }
        })
        .collect();
    let max_distance = 180_f64.min(30_f64.max(v_ego * 6.));
    // Include time to unwind acceleration and build gentle braking, plus
    // controller/actuator base response from AutoCurveSpeedResponse.
    let base_response = response_time.clamp(RESPONSE_TIME_MIN, RESPONSE_TIME_MAX);
    let response_time = base_response + (a_ego.max(0.) + 1.) / 1.6;
    let response_distance = v_ego * response_time;
    let floor = lower_limit_kph.max(5.) * ratio / 3.6;
    let lateral_budget = 1.9 / sensitivity.clamp(0.5, 3.);
    let median = |start: usize| {
        let mut nodes = [curvature[start], curvature[start + 1], curvature[start + 2]];
        nodes.sort_by(f64::total_cmp);
        nodes[1]
    };
    // Curvature being driven now; missing first samples are not a straight road.
    let current = (0..end - 2)
        .take_while(|i| distance[*i] <= 12.)
        .find(|i| valid[*i..*i + 3].iter().all(|v| *v) && distance[*i + 2] - distance[*i] >= 0.05)
        .map(median);
    let mut best = CurveSpeed::default();
    let mut found = false;
    for i in 0..end {
        let start = i.saturating_sub(1).min(end - 3);
        if distance[i] > max_distance
            || valid[start..start + 3].iter().any(|v| !v)
            || distance[start + 2] - distance[start] < 0.05
        {
            continue;
        }
        found = true;
        let curve = median(start);
        let curve = current.map_or(curve, |now| distant_curve(curve, distance[i], now));
        if curve.abs() < 1e-6 {
            continue;
        }
        let curve_ms = floor.max((lateral_budget / curve.abs()).sqrt());
        let approach = (curve_ms.powi(2) + 2. * (distance[i] - response_distance).max(0.)).sqrt();
        let approach_kph = NO_LIMIT_KPH.min(approach * 3.6 / ratio);
        if approach_kph < best.approach_kph {
            best = CurveSpeed {
                approach_kph,
                curve_kph: NO_LIMIT_KPH.min(curve_ms * 3.6 / ratio),
                distance: distance[i],
                direction: 1_f64.copysign(curve),
            };
        }
    }
    found.then_some(best)
}

#[derive(Clone, Debug, Serialize)]
pub struct VisionCurveSpeed {
    pub speed: f64,
    pub direction: f64,
    pub last_time: Option<f64>,
    pub release_since: Option<f64>,
    pub geometry: VecDeque<(f64, f64)>,
    pub last_model_time: Option<f64>,
    #[serde(skip)]
    last_model_nanos: Option<u64>,
}

impl Default for VisionCurveSpeed {
    fn default() -> Self {
        Self {
            speed: NO_LIMIT_KPH,
            direction: 1.,
            last_time: None,
            release_since: None,
            geometry: VecDeque::new(),
            last_model_time: None,
            last_model_nanos: None,
        }
    }
}

impl VisionCurveSpeed {
    pub fn update(&mut self, result: Option<CurveSpeed>, now: f64, model_time: Option<f64>) -> f64 {
        let stamp = model_time.unwrap_or(now);
        let fresh = !self
            .last_model_time
            .is_some_and(|previous| stamp <= previous);
        if fresh && now.is_finite() && result.is_some_and(|r| r.approach_kph.is_finite()) {
            self.last_model_time = Some(stamp);
        }
        self.update_frame(result, now, fresh)
    }
    pub fn update_nanos(
        &mut self,
        result: Option<CurveSpeed>,
        now: f64,
        model_time: Option<u64>,
    ) -> f64 {
        let Some(stamp) = model_time else {
            return self.update_frame(result, now, true);
        };
        let fresh = self
            .last_model_nanos
            .is_none_or(|previous| stamp > previous);
        if fresh && now.is_finite() && result.is_some_and(|r| r.approach_kph.is_finite()) {
            self.last_model_nanos = Some(stamp);
        }
        self.update_frame(result, now, fresh)
    }
    /// Tighten immediately; release against a short history of fresh geometry.
    fn update_frame(&mut self, result: Option<CurveSpeed>, now: f64, fresh: bool) -> f64 {
        if !now.is_finite() {
            return self.speed * self.direction;
        }
        let dt = self
            .last_time
            .map_or(0., |previous| (now - previous).clamp(0., 0.2));
        self.last_time = Some(now);
        let result = result.filter(|r| r.approach_kph.is_finite());
        if let Some(result) = result {
            if !fresh {
                if result.approach_kph < self.speed {
                    self.speed = result.approach_kph;
                    self.direction = result.direction;
                    self.geometry.clear();
                }
                return self.speed * self.direction;
            }
            if self
                .geometry
                .back()
                .is_some_and(|(last, _)| now < *last || now - last > 0.20)
            {
                self.geometry.clear();
            }
            self.geometry.push_back((now, result.approach_kph));
            while self
                .geometry
                .front()
                .is_some_and(|(first, _)| now - first > 0.25 + 1e-9)
            {
                self.geometry.pop_front();
            }
            let confirmed = self.geometry.len() >= 3
                && self
                    .geometry
                    .front()
                    .is_some_and(|(first, _)| now - first >= 0.20 - 1e-9);
            if result.approach_kph <= self.speed {
                self.speed = result.approach_kph;
                self.direction = result.direction;
            } else if confirmed {
                self.speed = self
                    .geometry
                    .iter()
                    .map(|(_, v)| *v)
                    .fold(f64::INFINITY, f64::min);
            }
            self.release_since = None;
        } else {
            self.geometry.clear();
            let since = *self.release_since.get_or_insert(now);
            if now - since >= 0.35 {
                self.speed = NO_LIMIT_KPH.min(self.speed + 7.2 * dt);
            }
        }
        self.speed * self.direction
    }
}

#[cfg(test)]
mod tests {
    use super::{
        curve_speed, CurveInput, CurveSpeed, ModelPath, VisionCurveSpeed, NO_LIMIT_KPH,
        RESPONSE_TIME,
    };

    fn curve(kph: f64) -> Option<CurveSpeed> {
        Some(CurveSpeed {
            approach_kph: kph,
            curve_kph: kph,
            distance: 50.,
            direction: 1.,
        })
    }

    fn test_model(speed: f64, curvature: f64, start_dist: f64) -> ModelPath {
        let mut x = Vec::with_capacity(33);
        let mut yaw_rate = Vec::with_capacity(33);
        for i in 0_u32..33 {
            let t = f64::from(i).powi(2) / 1024. * 10.;
            let dist = speed * t;
            x.push(dist);
            yaw_rate.push(if dist >= start_dist {
                curvature * speed
            } else {
                0.
            });
        }
        ModelPath {
            x,
            y: vec![0.; 33],
            z: vec![0.; 33],
            velocity: vec![speed; 33],
            yaw_rate,
        }
    }

    fn curve_input(v_ego: f64, a_ego: f64, response_time: f64) -> CurveInput {
        CurveInput {
            v_ego,
            sensitivity: 1.0,
            lower_limit_kph: 30.0,
            speed_ratio: 1.0,
            a_ego,
            response_time,
        }
    }

    #[test]
    fn longer_response_lowers_far_ceiling_but_not_curve_target() {
        let m = test_model(20., 0.025, 60.);
        let base = curve_speed(&m, curve_input(15., 0., RESPONSE_TIME)).unwrap();
        let longer = curve_speed(&m, curve_input(15., 0., 2.0)).unwrap();
        assert!(longer.approach_kph < base.approach_kph);
        assert!((longer.curve_kph - base.curve_kph).abs() < 1e-9);

        // Inside the curve there is no braking distance left: both equal the curve target.
        let here = test_model(20., 0.025, 0.);
        let here_base = curve_speed(&here, curve_input(15., 0., RESPONSE_TIME)).unwrap();
        let here_longer = curve_speed(&here, curve_input(15., 0., 2.0)).unwrap();
        assert!((here_longer.approach_kph - here_base.approach_kph).abs() < 1e-9);
    }

    #[test]
    fn distant_tight_curves_are_corrected_and_others_are_not() {
        for (curvature, distance, current, gain) in [
            (0.025, 12., 0., 1.),
            (0.025, 21., 0., 1.125),
            (-0.025, 30., 0., 1.25),
            (0.025, 90., -0.02, 1.25),
            (0.025, 90., 0.0125, 1.125),
            (0.025, 90., 0.025, 1.),
            (0.025, 90., 0.04, 1.),
            (0.013, 90., 0., 1.),
            (0.0155, 90., 0., 1.125),
        ] {
            let actual = super::distant_curve(curvature, distance, current) / curvature;
            assert!(
                (actual - gain).abs() < 1e-9,
                "{curvature} {distance} {current} {actual}"
            );
        }
        let target = |start, curvature| {
            curve_speed(
                &test_model(20., curvature, start),
                curve_input(15., 0., RESPONSE_TIME),
            )
            .unwrap()
            .curve_kph
        };
        assert!((target(60., 0.018) - target(0., 0.018) / 1.25_f64.sqrt()).abs() < 1e-9);
        let mut gap = test_model(20., 0.018, 0.);
        gap.velocity[..2].fill(f64::NAN);
        let mut scattered = test_model(20., 0.018, 0.);
        for i in [2, 5, 8] {
            scattered.velocity[i] = f64::NAN;
        }
        for path in [gap, scattered] {
            let limited = curve_speed(&path, curve_input(15., 0., RESPONSE_TIME)).unwrap();
            assert!((limited.curve_kph - target(0., 0.018)).abs() < 1e-9);
        }
        assert!((target(60., 0.010) - target(0., 0.010)).abs() < 1e-9);
    }

    #[test]
    fn response_time_is_clamped_and_validated() {
        let m = test_model(20., 0.025, 60.);
        let hi = curve_speed(&m, curve_input(15., 0., 99.)).unwrap();
        let max = curve_speed(&m, curve_input(15., 0., 3.0)).unwrap();
        assert!((hi.approach_kph - max.approach_kph).abs() < 1e-9);

        let lo = curve_speed(&m, curve_input(15., 0., 0.)).unwrap();
        let min = curve_speed(&m, curve_input(15., 0., 0.5)).unwrap();
        assert!((lo.approach_kph - min.approach_kph).abs() < 1e-9);

        assert!(curve_speed(&m, curve_input(15., 0., f64::NAN)).is_none());
        assert!(curve_speed(&m, curve_input(15., 0., f64::INFINITY)).is_none());
    }

    #[test]
    fn a_ego_margin_extends_response_time_and_clamps_negative_accel_to_zero() {
        let m = test_model(20., 0.025, 60.);
        // base_response + (a_ego.max(0.0) + 1.0) / 1.6:
        // (1.0, a_ego=1.6) => 1.0 + 2.6/1.6 = 2.625 s
        // (2.0, a_ego=0.0) => 2.0 + 1.0/1.6 = 2.625 s
        // (2.0, a_ego=-2.0) => 2.0 + 1.0/1.6 = 2.625 s
        let accel = curve_speed(&m, curve_input(15., 1.6, 1.0)).unwrap();
        let zero = curve_speed(&m, curve_input(15., 0.0, 2.0)).unwrap();
        let decel = curve_speed(&m, curve_input(15., -2.0, 2.0)).unwrap();
        assert!((accel.approach_kph - zero.approach_kph).abs() < 1e-9);
        assert!((decel.approach_kph - zero.approach_kph).abs() < 1e-9);

        let base = curve_speed(&m, curve_input(15., 0.0, 1.0)).unwrap();
        assert!(accel.approach_kph < base.approach_kph);
    }

    #[test]
    fn vision_curve_speed_tightens_immediately_and_releases_after_confirmation() {
        let mut vision = VisionCurveSpeed::default();
        assert_eq!(vision.speed, NO_LIMIT_KPH);
        // Tightens immediately with no fall-rate descent ramp (matching origin/main).
        assert_eq!(vision.update_nanos(curve(60.), 0.0, Some(1)), 60.);
        assert_eq!(vision.speed, 60.);

        // Stale model frame can still tighten immediately, never release.
        assert_eq!(vision.update_nanos(curve(90.), 0.05, Some(1)), 60.);
        assert_eq!(vision.update_nanos(curve(50.), 0.10, Some(1)), 50.);

        // Fresh rising frames hold until >= 3 frames span >= 0.20 s, then release to window min.
        assert_eq!(vision.update_nanos(curve(80.), 0.20, Some(2)), 50.);
        assert_eq!(vision.update_nanos(curve(90.), 0.30, Some(3)), 50.);
        assert_eq!(vision.update_nanos(curve(100.), 0.40, Some(4)), 80.);

        // Missing geometry holds for 0.35 s, then releases at 7.2 km/h per second.
        assert_eq!(vision.update_nanos(None, 0.50, None), 80.);
        assert_eq!(vision.update_nanos(None, 0.70, None), 80.);
        let released = vision.update_nanos(None, 0.85, None);
        assert!(
            (released - (80. + 7.2 * 0.15)).abs() < 1e-9,
            "got {released}"
        );
    }
}
