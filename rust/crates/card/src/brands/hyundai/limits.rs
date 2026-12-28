use super::{flags as f, Error};
use openpilot_control_policy::math::{clip, interp};

#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct TorqueLimits {
    pub max: f64,
    pub delta_up: f64,
    pub delta_down: f64,
    pub allowance: f64,
    pub multiplier: f64,
    pub threshold: f64,
}

impl TorqueLimits {
    pub fn new(candidate: &str, flags: u32) -> Self {
        if flags & f::CANFD != 0 {
            return Self {
                max: 270.,
                delta_up: 2.,
                delta_down: 3.,
                allowance: 250.,
                multiplier: 2.,
                threshold: 250.,
            };
        }
        let small = matches!(
            candidate,
            "GENESIS_G80"
                | "HYUNDAI_ELANTRA"
                | "HYUNDAI_ELANTRA_GT_I30"
                | "HYUNDAI_IONIQ"
                | "HYUNDAI_IONIQ_EV_LTD"
                | "HYUNDAI_SANTA_FE_PHEV_2022"
                | "HYUNDAI_SONATA_LF"
                | "KIA_FORTE"
                | "KIA_NIRO_PHEV"
                | "KIA_OPTIMA_H"
                | "KIA_OPTIMA_H_G4_FL"
                | "KIA_SORENTO"
        );
        let (max, delta_up, delta_down) = if small {
            (255., 3., 7.)
        } else if flags & f::ALT_LIMITS != 0 {
            (384., 2., 3.)
        } else {
            (409., 3., 7.)
        };
        let mut limits = Self {
            max,
            delta_up,
            delta_down,
            allowance: 50.,
            multiplier: 2.,
            threshold: 150.,
        };
        limits.apply_classic_limits(flags);
        limits
    }

    // Keep CustomSteer and lane-change settings within classic Panda safety
    // bounds (512/10/10; ALT_LIMITS_2 170/2/3). CAN-FD has its own policy.
    pub fn apply_classic_limits(&mut self, flags: u32) {
        if flags & f::CANFD != 0 {
            return;
        }
        let (max, up, down) = if flags & f::ALT_LIMITS_2 != 0 {
            (170., 2., 3.)
        } else {
            (512., 10., 10.)
        };
        self.max = self.max.min(max);
        self.delta_up = self.delta_up.min(up);
        self.delta_down = self.delta_down.min(down);
    }

    pub fn driver_limit(&self, command: f64, previous: f64, driver: f64) -> f64 {
        let driver_max = self.max + (self.allowance + driver) * self.multiplier;
        let driver_min = -self.max + (-self.allowance + driver) * self.multiplier;
        let command = clip(
            command,
            (-self.max).max(driver_min).min(0.),
            self.max.min(driver_max).max(0.),
        );
        let command = if previous > 0. {
            clip(
                command,
                (previous - self.delta_down).max(-self.delta_up),
                previous + self.delta_up,
            )
        } else {
            clip(
                command,
                previous - self.delta_up,
                (previous + self.delta_down).min(self.delta_up),
            )
        };
        command.round_ties_even()
    }
}

pub fn fault_avoidance(condition: bool, request: bool, count: &mut i32, max_frames: i32) -> bool {
    *count = if request && condition { *count + 1 } else { 0 };
    let result = request && *count <= max_frames;
    if *count >= max_frames + 2 {
        *count = 0;
    }
    result
}

pub fn acceleration_command(request: f64) -> f64 {
    request.clamp(-4., 2.5)
}

pub fn controller_acceleration(request: f64, _flags: u32) -> f64 {
    acceleration_command(request)
}

/// The actual values published by the controller in CarOutput, before any
/// transport-specific encoding. Keep the replay on the same f32 conversion.
pub fn actuator_values(angle: f64, acceleration: f64) -> Result<[f32; 2], Error> {
    use super::state_fields::float32;
    Ok([float32(angle)?, float32(acceleration)?])
}

pub fn jerk_limits(accel: f64, jerk: f64, error: f64) -> Result<[f64; 2], Error> {
    let up = clip(jerk * 2., 1., 5.);
    let mpc = clip(-jerk * 4., 1., 5.);
    let ratio = if jerk <= 0.1 {
        clip((error - 0.25) / 0.5, 0., 1.)
    } else {
        0.
    };
    let feedforward = interp(
        (-accel).max(0.),
        &[0., 0.8, 1.2, 1.5, 2., 2.5, 3.2],
        &[1.2, 1.2, 1.2, 1.7, 3., 3.3, 3.7],
    )?;
    Ok([up, clip(mpc.max(1. + ratio * (feedforward - 1.)), 1., 5.)])
}

#[derive(Clone, Copy, serde::Deserialize)]
pub struct AngleInput {
    #[serde(default)]
    pub ev4: bool,
    pub desired: f64,
    pub previous: f64,
    pub speed: f64,
    pub measured: f64,
    pub active: bool,
    pub wheelbase: f64,
    pub ratio: f64,
    pub max_angle: f64,
    pub y_std: Option<f64>,
}

/// EV4 deg/tick for sharp low-speed turns, back to the shared limits by 25 kph.
/// The wheel has followed 140 deg/s hands-off.
const EV4_LOW_SPEED_ANGLE_RATE: [[f64; 4]; 2] =
    [[0., 10. / 3.6, 20. / 3.6, 25. / 3.6], [0.8, 1.3, 1.3, 0.]];

pub fn angle_limit(i: AngleInput) -> Result<f64, Error> {
    let known_y_std = i.y_std.filter(|v| v.is_finite() && *v >= 0.);
    let y_std = known_y_std.unwrap_or(0.1);
    let mut sw_rate = interp(y_std, &[0.1, 0.2, 0.4], &[2., 1.5, 0.8])?;
    let speed = i.speed.max(1.);
    let limit = if i.ev4 {
        i.max_angle.min(175.)
    } else {
        i.max_angle
    };
    let target_sw = clip(i.desired, -limit, limit);
    let low_speed_rate = if i.ev4 && known_y_std.is_some() {
        let [speeds, rates] = &EV4_LOW_SPEED_ANGLE_RATE;
        interp(i.speed, speeds, rates)?
    } else {
        0.
    };
    if i.speed < 40. / 3.6 {
        let cap = interp(i.speed, &[0., 15. / 3.6, 40. / 3.6], &[0.8, 1.1, 0.8])?;
        sw_rate = sw_rate.min(cap.max(low_speed_rate));
    }
    let target_rw = target_sw / i.ratio;
    let last_rw = i.previous / i.ratio;
    let rw_max = ((8.5 * i.wheelbase) / (speed * speed)).atan().to_degrees();
    let mut rw_step = ((4. * i.wheelbase) / (speed * speed * 1.2) * 0.01).to_degrees();
    if (target_sw - i.previous).abs() > 20. {
        sw_rate = sw_rate.min(low_speed_rate.max(1.));
    }
    if i.previous.abs() >= 85. && i.previous * (target_sw - i.previous) < 0. {
        sw_rate = sw_rate.max(if i.ev4 { 2.4 } else { 2.2 });
    }
    rw_step = rw_step.min(sw_rate / i.ratio);
    let command = clip(
        clip(target_rw, last_rw - rw_step, last_rw + rw_step),
        -rw_max,
        rw_max,
    );
    Ok(clip(
        (if i.active {
            command
        } else {
            i.measured / i.ratio
        }) * i.ratio,
        -limit,
        limit,
    ))
}

#[cfg(test)]
mod ev4_tests {
    use super::*;
    use crate::brands::hyundai::{
        authority::{AngleAuthority, AuthorityInput},
        steering_handover::ModelFreshness,
    };

    #[test]
    fn ev4_bound_includes_disable_and_extreme_driver_angles() {
        for speed in [0., 5., 15., 33.] {
            for sign in [-1., 1.] {
                let mut i = AngleInput {
                    ev4: true,
                    desired: sign * 360.,
                    previous: 0.,
                    speed,
                    measured: -sign * 190.,
                    active: true,
                    wheelbase: 2.82,
                    ratio: 14.,
                    max_angle: 360.,
                    y_std: Some(0.1),
                };
                for _ in 0..500 {
                    i.previous = angle_limit(i).unwrap();
                    assert!(i.previous.abs() <= 175.);
                }
                if speed == 0. {
                    assert_eq!(i.previous, sign * 175.);
                }
                i.active = false;
                assert_eq!(angle_limit(i).unwrap(), -sign * 175.);
            }
        }
    }

    #[test]
    fn ev4_turns_faster_only_at_low_speed() {
        for sign in [-1., 1.] {
            let input = |kph: f64, target: f64, y_std: Option<f64>, ev4: bool| {
                let i = AngleInput {
                    ev4,
                    desired: sign * target,
                    previous: 0.,
                    speed: kph / 3.6,
                    measured: 0.,
                    active: true,
                    wheelbase: 2.82,
                    ratio: 14.5,
                    max_angle: 175.,
                    y_std,
                };
                sign * angle_limit(i).unwrap()
            };
            let step = |kph, target, y_std, ev4| input(kph, target, Some(y_std), ev4);
            for y_std in [None, Some(f64::NAN), Some(-0.1)] {
                assert!((input(14., 170., y_std, true) - 1.).abs() < 1e-9);
            }
            for (kph, target, y_std, expected) in [
                (0., 170., 0.1, 0.8),
                (10., 170., 0.1, 1.3),
                (14., 170., 0.1, 1.3),
                (20., 170., 0.1, 1.3),
                (22.5, 170., 0.1, 1.),
                (14., 15., 0.1, 1.3),
                (14., 0.5, 0.1, 0.5),
                (14., 170., 0.4, 0.8), // an uncertain model still slows it
            ] {
                assert!((step(kph, target, y_std, true) - expected).abs() < 1e-9);
            }
            for kph in [0., 25., 30., 40., 60., 110.] {
                assert_eq!(step(kph, 170., 0.1, true), step(kph, 170., 0.1, false));
            }
            assert!((step(14., 170., 0.1, false) - 1.).abs() < 1e-9);
        }
    }

    #[test]
    fn driver_intervention_reduces_authority_and_disengaging_clears_it() {
        for sign in [-1., 1.] {
            let mut a = AngleAuthority::default();
            let mut input = AuthorityInput {
                active: true,
                pressed: false,
                torque: 0.,
                threshold: 250.,
                y_std: Some(0.1),
                request: 0.,
            };
            for _ in 0..100 {
                a.update(input).unwrap();
            }
            assert_eq!(a.max_torque, 250.);
            input.pressed = true;
            input.torque = sign * 500.;
            for _ in 0..40 {
                let before = a.max_torque;
                assert!(a.update(input).unwrap() <= before);
            }
            assert_eq!(a.max_torque, 25.);
            input.active = false;
            assert_eq!(a.update(input).unwrap(), 0.);
            assert!(!a.override_latched);
        }
    }

    #[test]
    fn repeated_camera_frame_cannot_renew_handover_readiness() {
        let mut clock = ModelFreshness::default();
        assert!(clock.update(Some(7), Some(0.1), 100));
        assert!(!clock.update(Some(7), Some(0.1), 150_000_101));
        assert!(!clock.update(None, Some(0.1), 160_000_000));
        assert!(!clock.update(Some(8), Some(f64::NAN), 170_000_000));
        assert!(clock.update(Some(9), Some(0.1), 200_000_000));
    }
}

#[cfg(test)]
mod classic_tests {
    use super::*;

    #[test]
    fn profiles_and_custom_limits() {
        for (flags, expected_default, expected_cap) in [
            (0, [409., 3., 7.], [512., 10., 10.]),
            (f::ALT_LIMITS, [384., 2., 3.], [512., 10., 10.]),
            (f::ALT_LIMITS_2, [170., 2., 3.], [170., 2., 3.]),
            (f::ALT_LIMITS | f::ALT_LIMITS_2, [170., 2., 3.], [170., 2., 3.]),
        ] {
            let mut t = TorqueLimits::new("HYUNDAI_SONATA", flags);
            assert_eq!([t.max, t.delta_up, t.delta_down], expected_default);
            for (values, expected) in [
                (expected_default, expected_default),
                ([512., 10., 10.], expected_cap),
                ([600., 20., 20.], expected_cap),
                ([160., 1., 2.], [160., 1., 2.]),
            ] {
                [t.max, t.delta_up, t.delta_down] = values;
                t.apply_classic_limits(flags);
                assert_eq!([t.max, t.delta_up, t.delta_down], expected);
            }
            assert_eq!(controller_acceleration(-5., flags), -4.);
            assert_eq!(controller_acceleration(3., flags), 2.5);
        }
        assert_eq!(TorqueLimits::new("KIA_FORTE", f::ALT_LIMITS).max, 255.);
        for flags in [f::CANFD, f::PEDAL_INTERCEPTOR] {
            assert_eq!(controller_acceleration(-5., flags), -4.);
            assert_eq!(controller_acceleration(3., flags), 2.5);
        }
        let mut fd = TorqueLimits::new("KIA_EV4", f::CANFD);
        fd.apply_classic_limits(f::CANFD | f::ALT_LIMITS_2);
        assert_eq!([fd.max, fd.delta_up, fd.delta_down], [270., 2., 3.]);
    }
}
