//! Final signal constraints, applied after coasting and before publication.
use super::PrepareAccel;
use openpilot_control_policy::math::{maximum, minimum};
use serde::{Deserialize, Serialize};
#[derive(Debug, Deserialize)]
pub struct Input {
    pub now: f64,
    pub dt: f64,
    pub prepare_active: bool,
    #[serde(default)]
    pub ease_only: bool,
    #[serde(default)]
    pub ease_entry: bool,
    #[serde(default)]
    pub recovering: bool,
    pub control_active: bool,
    pub hold: bool,
    pub reset: bool,
    pub gas: bool,
    pub brake: bool,
    pub acc: bool,
    pub lead_one: bool,
    pub lead_two: bool,
    #[serde(default)]
    pub lead_one_distance: f64,
    #[serde(default)]
    pub lead_two_distance: f64,
    #[serde(default)]
    pub soft_hold_active: i32,
    pub ego_speed: f64,
    pub ego_accel: f64,
}
#[derive(Debug, Deserialize, Serialize)]
pub struct Output {
    pub should_stop: bool,
    pub speed: f64,
    pub accel: f64,
    pub jerk: f64,
    pub a_desired: f64,
    pub coasting: f64,
}
#[derive(Debug, Default)]
pub struct Constraints {
    time: Option<f64>,
    previous: Option<f64>,
    accel: PrepareAccel,
    pub(crate) easing: bool,
}
impl Constraints {
    pub fn apply(&mut self, input: &Input, output: &mut Output) {
        self.apply_with_course(input, output, |target, _, _, _| target);
    }

    /// Apply preparation, optional closed-course model speed cap, and stopped
    /// start-guard constraints. Returns whether the closed-course cap reduced
    /// the target acceleration (`model_course_active`).
    pub fn apply_with_course(
        &mut self,
        input: &Input,
        output: &mut Output,
        course: impl FnOnce(f64, f64, f64, bool) -> f64,
    ) -> bool {
        let elapsed = self.time.map_or_else(
            || input.now - (input.now - input.dt),
            |last| input.now - last,
        );
        self.time = Some(input.now);
        let prepare_active = (input.prepare_active || input.ease_only)
            && input.control_active
            && !input.reset
            && !input.gas
            && !input.brake
            && 5. / 3.6 < input.ego_speed
            && input.ego_speed < 82. / 3.6
            && input.soft_hold_active == 0
            && 0. < elapsed
            && elapsed <= 0.2
            && !output.should_stop
            && input.acc
            && !super::prepare_lead_blocked(&crate::radar::Radar {
                lead_one: crate::lead::Lead {
                    status: input.lead_one,
                    d_rel: input.lead_one_distance,
                    ..Default::default()
                },
                lead_two: crate::lead::Lead {
                    status: input.lead_two,
                    d_rel: input.lead_two_distance,
                    ..Default::default()
                },
                ..Default::default()
            });
        let previous = self.previous.unwrap_or(input.ego_accel);
        let uncapped = output.accel;
        // Finish easing positive propulsion before the gentler negative ramp.
        let easing = input.ease_only || ((self.easing || input.ease_entry) && previous > 0.);
        self.easing = prepare_active
            && easing
            && !input.recovering
            && previous.is_finite()
            && output.accel.is_finite();
        output.accel = self
            .accel
            .apply(output.accel, previous, elapsed, prepare_active && !easing);
        if prepare_active && easing && previous.is_finite() && output.accel.is_finite() {
            let rate = if input.recovering { 1. } else { -1.5 };
            output.accel = output.accel.min((previous + rate * elapsed).max(0.));
        }
        output.accel = course(output.accel, previous, elapsed, prepare_active);
        let model_course_active = !prepare_active && output.accel < uncapped;
        let active = prepare_active || model_course_active;
        self.previous = Some(output.accel);
        if active {
            output.coasting = 0.;
            output.speed = minimum(
                output.speed,
                maximum(0., input.ego_speed + output.accel * input.dt),
            );
            output.a_desired = minimum(output.a_desired, output.accel);
            if output.accel < uncapped {
                output.jerk = minimum(output.jerk, (output.accel - previous) / elapsed);
            }
        }
        if input.hold {
            output.should_stop = true;
            output.speed = 0.;
            output.accel = minimum(output.accel, 0.);
        }
        model_course_active
    }
    pub fn snapshot(&self) -> serde_json::Value {
        serde_json::json!({"time":self.time,"previous":self.previous,"cap":self.accel.cap})
    }
}
pub fn action(
    hold: bool,
    prepare: bool,
    control_active: bool,
    model_course_active: bool,
    green: bool,
) -> u8 {
    if hold {
        1
    } else if (prepare && control_active) || model_course_active {
        2
    } else if green {
        3
    } else {
        0
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> (Input, Output) {
        let input = Input {
            now: 10.,
            dt: 0.05,
            prepare_active: true,
            ease_only: false,
            ease_entry: false,
            recovering: false,
            control_active: true,
            hold: false,
            reset: false,
            gas: false,
            brake: false,
            acc: true,
            lead_one: false,
            lead_two: false,
            lead_one_distance: 0.,
            lead_two_distance: 0.,
            soft_hold_active: 0,
            ego_speed: 10.,
            ego_accel: 0.,
        };
        let output = Output {
            should_stop: false,
            speed: 11.,
            accel: 0.,
            jerk: 0.,
            a_desired: 0.,
            coasting: 10.,
        };
        (input, output)
    }

    #[test]
    fn confirmed_pair_finishes_positive_ramp_even_without_an_easing_frame() {
        let (mut input, mut output) = sample();
        let mut constraints = Constraints::default();
        input.ego_accel = 0.4;
        for (i, expected) in [0.325, 0.25, 0.175, 0.1, 0.025, 0., -0.0125]
            .into_iter()
            .enumerate()
        {
            input.now += 0.05;
            input.ease_entry = i == 0;
            output.accel = 0.4;
            constraints.apply(&input, &mut output);
            assert!((output.accel - expected).abs() < 1e-9);
        }
    }

    #[test]
    fn early_night_confirmation_only_limits_positive_acceleration() {
        let (mut input, mut output) = sample();
        input.prepare_active = false;
        input.ease_only = true;
        input.ego_accel = 0.1;
        let mut constraints = Constraints::default();
        for (recovering, target, expected) in [
            (false, 0.4, 0.025),
            (false, 0.4, 0.),
            (true, 0.4, 0.05),
            (true, -1., -1.),
        ] {
            input.now += 0.05;
            input.recovering = recovering;
            output.accel = target;
            constraints.apply(&input, &mut output);
            assert!((output.accel - expected).abs() < 1e-9);
            assert!(!output.should_stop);
        }
        for gas in [false, true] {
            input.now += 0.05;
            input.gas = gas;
            input.control_active = gas;
            output.accel = 0.4;
            constraints.apply(&input, &mut output);
            assert_eq!(output.accel, 0.4);
        }
    }

    #[test]
    fn stopped_veto_keeps_stronger_braking_and_preparation_clears_coasting() {
        let mut constraints = Constraints::default();
        let (mut input, mut output) = sample();
        constraints.apply(&input, &mut output);
        assert!(output.accel < 0.);
        assert_eq!(output.coasting, 0.);
        assert!(!output.should_stop);
        input.now += 0.05;
        input.hold = true;
        output.accel = -2.;
        constraints.apply(&input, &mut output);
        assert_eq!(output.accel, -2.);
        assert_eq!(output.speed, 0.);
        assert!(output.should_stop);
        assert_eq!(action(true, true, true, true, true), 1);
        assert_eq!(action(false, true, true, false, true), 2);
        assert_eq!(action(false, false, false, true, true), 2);
        assert_eq!(action(false, false, false, false, true), 3);
        assert_eq!(action(false, false, false, false, false), 0);
    }

    #[test]
    fn course_cap_updates_downstream_speed_jerk_and_coasting_only_when_reducing() {
        let mut constraints = Constraints::default();
        let input = Input {
            now: 10.,
            dt: 0.05,
            prepare_active: false,
            ease_only: false,
            ease_entry: false,
            recovering: false,
            control_active: false,
            hold: false,
            reset: false,
            gas: false,
            brake: false,
            acc: true,
            lead_one: false,
            lead_two: false,
            lead_one_distance: 0.,
            lead_two_distance: 0.,
            soft_hold_active: 0,
            ego_speed: 20.,
            ego_accel: 0.,
        };
        let mut output = Output {
            should_stop: false,
            speed: 20.,
            accel: 0.,
            jerk: 0.,
            a_desired: 0.,
            coasting: 5.,
        };
        let active = constraints.apply_with_course(&input, &mut output, |target, _, _, prepare| {
            assert!(!prepare);
            target - 0.0125
        });
        assert!(active);
        assert!((output.accel - (-0.0125)).abs() < 1e-12);
        assert_eq!(output.coasting, 0.);
        assert!(output.speed < 20.);
        assert!(output.jerk < 0.);
        assert_eq!(output.a_desired, output.accel);
    }
}
