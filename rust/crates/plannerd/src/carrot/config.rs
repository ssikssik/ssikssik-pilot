use super::{CarrotPlanner, DrivingMode, GapParameters};
use crate::{parameters::Parameters, Error};
use openpilot_control_policy::math::interp;

pub const LANE_CHANGE_ACCEL_SCALE: f64 = 1.5;
pub const LANE_CHANGE_ACCEL_MAX: f64 = 1.2;
pub const LANE_CHANGE_ACCEL_RISE_S: f64 = 0.5;
pub const LANE_CHANGE_ACCEL_FALL_S: f64 = 1.5;
pub const COMFORT_BRAKE_DEFAULT: f64 = 2.4;
pub const COMFORT_BRAKE_MIN: f64 = 1.0;
pub const COMFORT_BRAKE_MAX: f64 = 5.0;
/// Defaults for `CruiseMaxVals0..6` in m/s², before driving-mode adjustments.
pub const CRUISE_MAX_ACCEL_VALUES: [f64; 7] = [1.60, 1.60, 1.20, 1.00, 0.80, 0.70, 0.60];
const CRUISE_MAX_ACCEL_KEYS: [&str; 7] = [
    "CruiseMaxVals0",
    "CruiseMaxVals1",
    "CruiseMaxVals2",
    "CruiseMaxVals3",
    "CruiseMaxVals4",
    "CruiseMaxVals5",
    "CruiseMaxVals6",
];

/// Missing, corrupt or out-of-range settings fall back to their own default.
pub fn read_cruise_max_accel(parameters: &mut impl Parameters) -> Result<[f64; 7], Error> {
    let mut values = CRUISE_MAX_ACCEL_VALUES;
    for (value, key) in values.iter_mut().zip(CRUISE_MAX_ACCEL_KEYS) {
        if let Some(raw) = parameters.optional_float(key)? {
            if (1. ..=250.).contains(&raw) {
                *value = raw / 100.;
            }
        }
    }
    Ok(values)
}

pub fn read_comfort_brake(parameters: &mut impl Parameters) -> Result<f64, Error> {
    match parameters.optional_float("ComfortBrake")? {
        Some(raw) if raw.is_finite() => Ok((raw * 0.1).clamp(COMFORT_BRAKE_MIN, COMFORT_BRAKE_MAX)),
        _ => Ok(COMFORT_BRAKE_DEFAULT),
    }
}

pub fn ramp_lane_change_accel_scale(scale: f64, boost: bool, dt: f64) -> f64 {
    if boost {
        (scale + (LANE_CHANGE_ACCEL_SCALE - 1.0) * dt / LANE_CHANGE_ACCEL_RISE_S)
            .min(LANE_CHANGE_ACCEL_SCALE)
    } else {
        (scale - (LANE_CHANGE_ACCEL_SCALE - 1.0) * dt / LANE_CHANGE_ACCEL_FALL_S).max(1.0)
    }
}

pub fn lane_change_accel_limit(accel: f64, scale: f64) -> f64 {
    if scale <= 1.0 || accel <= 0.0 {
        return accel;
    }
    accel.max((accel * scale).min(LANE_CHANGE_ACCEL_MAX))
}

#[derive(Debug)]
pub struct Config {
    pub automatic_mode: i32,
    pub traffic_light_mode: i32,
    pub gaps: GapParameters,
    pub cruise_max_accel: [f64; 7],
    pub response_base: i32,
    pub lane_change_ratio: f64,
    pub lane_change_fast_accel: bool,
    pub lane_change_ignore_lead: bool,
    pub comfort_brake: f64,
    pub stop_distance: f64,
    pub eco_over_speed: i32,
    pub navigation_decel: f64,
    pub change_cost_starting: f64,
    pub traffic_stop_adjust: f64,
    pub stop_go_assist: i32,
    pub stop_go_stop_strength: i32,
    pub stop_go_start_strength: i32,
    pub paddle_signal_priority: bool,
    pub vehicle_navi_junction_assist: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            automatic_mode: 0,
            traffic_light_mode: 2,
            gaps: GapParameters::default(),
            cruise_max_accel: CRUISE_MAX_ACCEL_VALUES,
            response_base: 0,
            lane_change_ratio: 1.,
            lane_change_fast_accel: false,
            lane_change_ignore_lead: true,
            comfort_brake: COMFORT_BRAKE_DEFAULT,
            stop_distance: 6.,
            eco_over_speed: 2,
            navigation_decel: 1.5,
            change_cost_starting: 10.,
            traffic_stop_adjust: 2.5,
            stop_go_assist: 0,
            stop_go_stop_strength: 5,
            stop_go_start_strength: 5,
            paddle_signal_priority: true,
            vehicle_navi_junction_assist: false,
        }
    }
}

impl CarrotPlanner {
    pub(crate) fn parameters_update(
        &mut self,
        parameters: &mut impl Parameters,
    ) -> Result<(), Error> {
        self.frame += 1;
        self.params_count += 1;
        if self.params_count.is_multiple_of(10) {
            let selected = DrivingMode::from_setting(parameters.integer("MyDrivingMode")?);
            if selected != self.driving_mode_last {
                self.disable_auto = true;
            }
            self.driving_mode_last = selected;
            self.config.automatic_mode = parameters.integer("MyDrivingModeAuto")?;
            self.driving_mode = if self.config.automatic_mode > 0 && !self.disable_auto {
                self.detector.mode(self.config.automatic_mode)
            } else {
                selected
            };
        }
        match self.params_count {
            10 => {
                if let Some(mode) = parameters.optional_integer("TrafficLightDetectMode")? {
                    self.config.traffic_light_mode = mode;
                }
            }
            20 => {
                self.config.response_base = parameters.integer("LeadAccelResponse")?.clamp(0, 5);
                if let Some(raw) = parameters.optional_float("DynamicTFollowLC")? {
                    let ratio = raw / 100.;
                    self.config.lane_change_ratio = if ratio.is_finite() { ratio } else { 1. };
                }
                self.config.lane_change_fast_accel = parameters.boolean("LaneChangeFastAccel")?;
                self.config.lane_change_ignore_lead =
                    parameters.boolean_or_default("LaneChangeIgnoreLead", true)?;
                self.config.gaps.speed_factor = parameters.integer("SpeedTFFactor")?.clamp(10, 30);
                let boost = parameters.float("TFollowDecelBoost")?;
                if boost.is_finite() && boost >= 0. {
                    self.config.gaps.decel_boost = boost / 100.;
                }
            }
            30 => self.config.cruise_max_accel = read_cruise_max_accel(parameters)?,
            40 => {
                self.config.comfort_brake = read_comfort_brake(parameters)?;
                let stop = parameters.float("StopDistanceSsikssik")? / 100.;
                if stop.is_finite() && stop > 0. {
                    self.config.stop_distance = stop;
                }
                self.config.eco_over_speed = parameters.integer("CruiseEcoControl")?;
                if let Some(raw) = parameters.optional_integer("AutoNaviSpeedDecelRate")? {
                    if raw > 0 {
                        self.config.navigation_decel = f64::from(raw) * 0.01;
                    }
                }
                let cost = parameters.float("AChangeCostStarting")?;
                if cost.is_finite() && cost >= 0. {
                    self.config.change_cost_starting = cost;
                }
                let adjust = parameters.float("TrafficStopDistanceAdjust")? / 100.;
                if adjust.is_finite() {
                    self.config.traffic_stop_adjust = adjust;
                }
                self.config.stop_go_assist = parameters.integer("StopGoLongAssist")?;
                if let Some(raw) = parameters.optional_integer("StopGoStopStrength")? {
                    self.config.stop_go_stop_strength = raw.clamp(0, 10);
                }
                if let Some(raw) = parameters.optional_integer("StopGoStartStrength")? {
                    self.config.stop_go_start_strength = raw.clamp(0, 10);
                }
                self.config.paddle_signal_priority =
                    parameters.integer_or_default("PaddleSignalPriority", 1)? > 0;
                self.config.vehicle_navi_junction_assist =
                    parameters.integer("VehicleNaviJunctionAssist").unwrap_or(0) > 0;
            }
            100.. => self.params_count = 0,
            _ => {}
        }
        Ok(())
    }

    pub fn acceleration(&self, speed: f64) -> Result<f64, Error> {
        let factor = if self.driving_mode == DrivingMode::High {
            1.2
        } else {
            self.safe_factor
        };
        let mut accel = interp(
            speed,
            &[
                0.,
                10. * (1. / 3.6),
                40. * (1. / 3.6),
                60. * (1. / 3.6),
                80. * (1. / 3.6),
                110. * (1. / 3.6),
                140. * (1. / 3.6),
            ],
            &self.config.cruise_max_accel,
        )? * factor;
        accel = lane_change_accel_limit(accel, self.lane_change_accel_scale);
        if self.vehicle_navi_junction_accel_limited {
            accel = accel.min(0.8);
        }
        Ok(accel)
    }
}

#[cfg(test)]
mod junction_assist_tests {
    use super::CarrotPlanner;
    use crate::{parameters::Parameters, Error};

    struct ZeroParams;
    impl Parameters for ZeroParams {
        fn integer(&mut self, _key: &'static str) -> Result<i32, Error> {
            Ok(0)
        }
        fn float(&mut self, _key: &'static str) -> Result<f64, Error> {
            Ok(0.0)
        }
    }

    #[test]
    fn single_step_uses_first_gap_before_rounding() {
        use crate::following::gap_seconds;
        for (preset, step, expected) in [
            (0, 10, [1.10, 1.21, 1.32, 1.43]),
            (1, 15, [1.32, 1.52, 1.72, 1.91]),
            (-2, 50, [0.55, 0.83, 1.10, 1.38]),
            (-1, 10, [0.77, 0.85, 0.92, 1.00]),
            (-2, 10, [0.55, 0.61, 0.66, 0.72]),
            (0, 51, [1.10, 1.20, 1.40, 1.60]),
            (-2, 0, [0.55, 0.60, 0.70, 0.80]),
            (-1, 0, [0.77, 0.84, 0.98, 1.12]),
            (1, 0, [1.32, 1.44, 1.68, 1.92]),
            (99, 10, [1.10, 1.20, 1.40, 1.60]),
        ] {
            assert_eq!(gap_seconds(preset, step), expected);
        }
    }

    #[test]
    fn decel_boost_refreshes_without_changing_gap_snapshot() -> Result<(), Error> {
        use crate::{following::FollowingInput, types::Personality};
        struct Settings(f64);
        impl Parameters for Settings {
            fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
                Ok(match key {
                    "TFollowPreset" => -2,
                    "TFollowStep" => 10,
                    _ => 0,
                })
            }

            fn float(&mut self, key: &'static str) -> Result<f64, Error> {
                Ok(match key {
                    "TFollowDecelBoost" => self.0,
                    _ => 0.,
                })
            }
        }
        let mut planner = CarrotPlanner::new(&mut Settings(0.))?;
        assert_eq!(planner.config.gaps.decel_boost, 0.);
        assert_eq!(planner.config.gaps.gaps, [0.55, 0.61, 0.66, 0.72]);
        for _ in 0..150 {
            planner.parameters_update(&mut ZeroParams)?;
        }
        assert_eq!(planner.config.gaps.gaps, [0.55, 0.61, 0.66, 0.72]);
        let braking = FollowingInput {
            personality: Personality::Standard,
            speed: 20.,
            acceleration: -1.,
            mode_factor: 1.,
        };
        for percent in [0., 10., 19., 20., 50., 100.] {
            planner.params_count = 19;
            planner.parameters_update(&mut Settings(percent))?;
            assert_eq!(planner.config.gaps.decel_boost, percent / 100.);
            for _ in 0..100 {
                planner.following.update(braking, &planner.config.gaps)?;
            }
            let expected = 0.61 + 0.25 * percent / 100.;
            assert!((planner.following.value - expected).abs() < 1e-12);
        }
        // A live change to zero gradually releases the margin even while braking.
        planner.params_count = 19;
        planner.parameters_update(&mut ZeroParams)?;
        assert_eq!(planner.config.gaps.decel_boost, 0.);
        let before = planner.following.value;
        let after = planner.following.update(braking, &planner.config.gaps)?;
        assert!((after - (before - 0.005)).abs() < 1e-12);
        for _ in 0..100 {
            planner.following.update(braking, &planner.config.gaps)?;
        }
        assert_eq!(planner.following.value, 0.61);
        Ok(())
    }

    #[test]
    fn junction_assist_caps_max_acceleration_at_0_8() {
        let mut planner = CarrotPlanner::new(&mut ZeroParams).unwrap();
        let uncapped = planner.acceleration(12.0).unwrap();
        assert!(uncapped > 0.8);
        planner.vehicle_navi_junction_accel_limited = true;
        let capped = planner.acceleration(12.0).unwrap();
        assert!((capped - 0.8).abs() < 1e-9);
    }

    #[test]
    fn lane_change_accel_limit_raises_low_ceilings_preserves_high_and_yields_to_junction_cap() {
        use super::{lane_change_accel_limit, ramp_lane_change_accel_scale};

        for (user, expected) in [(0.7, 1.05), (0.8, 1.2), (1.0, 1.2), (1.6, 1.6), (0.0, 0.0)] {
            assert_eq!(lane_change_accel_limit(user, 1.0), user);
            assert!((lane_change_accel_limit(user, 1.5) - expected).abs() < 1e-12);
        }

        // Scale ramps in over ~0.5 s and out over ~1.5 s without steps.
        let mut scale = 1.0;
        let mut rising = Vec::new();
        for _ in 0..20 {
            scale = ramp_lane_change_accel_scale(scale, true, 0.05);
            rising.push(scale);
        }
        assert!(rising[0] < 1.1 && (*rising.last().unwrap() - 1.5).abs() < 1e-12);
        let rise_steps = rising.iter().filter(|&&s| s < 1.5 - 1e-12).count();
        assert!((8..=10).contains(&rise_steps));

        let mut falling = Vec::new();
        for _ in 0..40 {
            scale = ramp_lane_change_accel_scale(scale, false, 0.05);
            falling.push(scale);
        }
        assert!(falling.windows(2).all(|w| w[1] <= w[0]));
        assert!(falling[0] > 1.45 && *falling.last().unwrap() == 1.0);
        let fall_steps = falling.iter().filter(|&&s| s > 1.0 + 1e-12).count();
        assert!((28..=30).contains(&fall_steps));

        // Highway base accel (80 kph -> 0.8) lifts to 1.2 under scale 1.5,
        // but junction assist cap (0.8) still wins afterwards.
        let mut planner = CarrotPlanner::new(&mut ZeroParams).unwrap();
        let speed = 80.0 / 3.6;
        assert!((planner.acceleration(speed).unwrap() - 0.8).abs() < 1e-9);
        planner.lane_change_accel_scale = 1.5;
        assert!((planner.acceleration(speed).unwrap() - 1.2).abs() < 1e-9);
        planner.vehicle_navi_junction_accel_limited = true;
        assert!((planner.acceleration(speed).unwrap() - 0.8).abs() < 1e-9);
    }

    #[test]
    fn lane_change_params_read_at_frame_20_with_ignore_lead_default_true() {
        struct BoolParams {
            fast: bool,
            ignore: Option<bool>,
        }
        impl Parameters for BoolParams {
            fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
                Ok(0)
            }
            fn float(&mut self, _: &'static str) -> Result<f64, Error> {
                Ok(0.)
            }
            fn boolean(&mut self, key: &'static str) -> Result<bool, Error> {
                Ok(match key {
                    "LaneChangeFastAccel" => self.fast,
                    _ => false,
                })
            }
            fn boolean_or_default(&mut self, key: &'static str, default: bool) -> Result<bool, Error> {
                Ok(match key {
                    "LaneChangeIgnoreLead" => self.ignore.unwrap_or(default),
                    _ => default,
                })
            }
        }

        let mut params = BoolParams {
            fast: true,
            ignore: None,
        };
        let mut planner = CarrotPlanner::new(&mut params).unwrap();
        assert!(!planner.config.lane_change_fast_accel);
        assert!(planner.config.lane_change_ignore_lead);
        planner.params_count = 19;
        planner.parameters_update(&mut params).unwrap();
        assert!(planner.config.lane_change_fast_accel);
        assert!(planner.config.lane_change_ignore_lead);

        params.fast = false;
        params.ignore = Some(false);
        planner.params_count = 19;
        planner.parameters_update(&mut params).unwrap();
        assert!(!planner.config.lane_change_fast_accel);
        assert!(!planner.config.lane_change_ignore_lead);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Settings {
        corrupt: bool,
    }

    impl Parameters for Settings {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            Ok(0)
        }

        fn float(&mut self, key: &'static str) -> Result<f64, Error> {
            if self.corrupt {
                return Ok(match key {
                    "StopDistanceSsikssik" => 0.,
                    "TrafficStopDistanceAdjust" => f64::NAN,
                    "TFollowDecelBoost" | "AChangeCostStarting" => f64::INFINITY,
                    "DynamicTFollowLC" => f64::NAN,
                    "CruiseMaxVals0" => 0.,
                    "CruiseMaxVals1" => 251.,
                    "CruiseMaxVals4" => f64::NAN,
                    _ => 50.,
                });
            }
            Ok(match key {
                "StopDistanceSsikssik" => 550.,
                "TrafficStopDistanceAdjust" => -150.,
                "AChangeCostStarting" => 10.,
                "TFollowDecelBoost" => 75.,
                "DynamicTFollowLC" => 90.,
                _ => 125.,
            })
        }
    }

    #[test]
    fn corrupt_values_keep_complete_curves_and_signed_stop_adjustment() -> Result<(), Error> {
        let mut params = Settings { corrupt: false };
        let mut planner = CarrotPlanner::new(&mut params)?;
        for corrupt in [false, true, false] {
            params.corrupt = corrupt;
            for frame in [19, 29, 39] {
                planner.params_count = frame;
                planner.parameters_update(&mut params)?;
            }
            // ssikssik-pilot snapshots TFollowPreset at startup.
            assert_eq!(planner.config.gaps.gaps, [1.10, 1.20, 1.40, 1.60]);
            assert_eq!(planner.config.gaps.decel_boost, 0.75);
            let ratio = if corrupt { 1. } else { 0.9 };
            assert_eq!(planner.config.lane_change_ratio, ratio);
            // Bad entries fall back alone; valid neighbours keep the stored value.
            let expected = if corrupt {
                [1.60, 1.60, 0.50, 0.50, 0.80, 0.50, 0.50]
            } else {
                [1.25; 7]
            };
            assert_eq!(planner.config.cruise_max_accel, expected);
            assert!((planner.acceleration(80. / 3.6)? - expected[4]).abs() < 1e-12);
            assert_eq!(planner.config.stop_distance, 5.5);
            assert_eq!(planner.config.change_cost_starting, 10.);
            assert_eq!(planner.config.traffic_stop_adjust, -1.5);
        }
        Ok(())
    }

    #[test]
    fn missing_or_zero_legacy_keys_preserve_cruise_accel_and_lead_response() -> Result<(), Error> {
        struct MissingLegacy;
        impl Parameters for MissingLegacy {
            fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
                assert!(
                    !key.starts_with("LeadAccelResponseTF"),
                    "retired key {key} must not be read"
                );
                Ok(match key {
                    "MyDrivingMode" => 3,
                    "LeadAccelResponse" => 3,
                    _ => 0,
                })
            }
            fn float(&mut self, _: &'static str) -> Result<f64, Error> {
                Ok(0.)
            }
            fn optional_integer(&mut self, key: &'static str) -> Result<Option<i32>, Error> {
                assert!(
                    !key.starts_with("LeadAccelResponseTF"),
                    "retired key {key} must not be read"
                );
                Ok(match key {
                    "LeadAccelResponse" => Some(3),
                    _ => None,
                })
            }
            fn optional_float(&mut self, _: &'static str) -> Result<Option<f64>, Error> {
                Ok(None)
            }
        }

        let mut params = MissingLegacy;
        let mut planner = CarrotPlanner::new(&mut params)?;
        for frame in [9, 19, 29, 39] {
            planner.params_count = frame;
            planner.parameters_update(&mut params)?;
        }
        for (kph, expected) in [
            (0., 1.60),
            (10., 1.60),
            (40., 1.20),
            (60., 1.00),
            (80., 0.80),
            (110., 0.70),
            (140., 0.60),
        ] {
            assert!(
                (planner.acceleration(kph / 3.6)? - expected).abs() < 1e-12,
                "default accel mismatch at {kph} kph"
            );
        }
        assert_eq!(planner.config.response_base, 3);
        assert_eq!(planner.config.lane_change_ratio, 1.);
        assert_eq!(planner.config.navigation_decel, 1.5);
        assert_eq!(planner.config.traffic_light_mode, 2);
        assert_eq!(planner.config.stop_go_stop_strength, 5);
        assert_eq!(planner.config.stop_go_start_strength, 5);
        assert_eq!(planner.config.comfort_brake, COMFORT_BRAKE_DEFAULT);
        assert!(planner.config.paddle_signal_priority);
        Ok(())
    }

    #[test]
    fn comfort_brake_and_paddle_priority_read_defaults_clamp_and_refresh_at_frame_40()
    -> Result<(), Error> {
        struct OptionParams {
            comfort_brake: Option<f64>,
            paddle_priority: Option<i32>,
        }
        impl Parameters for OptionParams {
            fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
                Ok(0)
            }
            fn float(&mut self, _: &'static str) -> Result<f64, Error> {
                Ok(0.)
            }
            fn optional_integer(&mut self, key: &'static str) -> Result<Option<i32>, Error> {
                Ok(match key {
                    "PaddleSignalPriority" => self.paddle_priority,
                    _ => None,
                })
            }
            fn optional_float(&mut self, key: &'static str) -> Result<Option<f64>, Error> {
                Ok(match key {
                    "ComfortBrake" => self.comfort_brake,
                    _ => None,
                })
            }
        }

        let mut params = OptionParams {
            comfort_brake: None,
            paddle_priority: None,
        };
        let mut planner = CarrotPlanner::new(&mut params)?;
        assert_eq!(planner.config.comfort_brake, 2.4);
        assert!(planner.config.paddle_signal_priority);

        for (raw, expected) in [
            (Some(18.), 1.8),
            (Some(5.), 1.0),
            (Some(0.), 1.0),
            (Some(80.), 5.0),
            (Some(f64::NAN), 2.4),
            (Some(f64::INFINITY), 2.4),
            (None, 2.4),
        ] {
            params.comfort_brake = raw;
            planner.params_count = 39;
            planner.parameters_update(&mut params)?;
            assert!((planner.config.comfort_brake - expected).abs() < 1e-12);
        }

        params.paddle_priority = Some(0);
        planner.params_count = 39;
        planner.parameters_update(&mut params)?;
        assert!(!planner.config.paddle_signal_priority);

        params.paddle_priority = None;
        planner.params_count = 39;
        planner.parameters_update(&mut params)?;
        assert!(planner.config.paddle_signal_priority);
        Ok(())
    }
}
