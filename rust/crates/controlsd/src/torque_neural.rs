use crate::{
    config::{Config, Torque},
    inputs::Inputs,
    interface::ControlInterface,
    parameters::Parameters,
    Error,
};
use openpilot_control_policy::{
    drive::{CONTROL_N, TIMES},
    math::{interp, maximum},
};
use std::collections::VecDeque;

const GV80_CENTER_NNFF_MODEL_ID: &str = "2026-12-08_GV80_PURE_V4_ALL88_ROLL_+1.81DEG_TQ_-0.0180";

pub struct Neural {
    pub jerk_time: f64,
    live_steer_actuator_delay: f64,
    steer_actuator_delay_param: f64,
    use_nnff: bool,
    use_nnff_lite: bool,
    pub center_nnff: bool,
    pub accel_friction: f64,
    pub future_times: [f64; 4],
    pub rolls: VecDeque<f64>,
    pub accelerations: VecDeque<f64>,
}
pub struct Acceleration {
    pub desired: f64,
    pub actual: f64,
    pub deadzone: f64,
    pub actual_jerk: f64,
    pub setpoint: f64,
    pub measurement: f64,
}
fn should_center_nnff(fingerprint: &str, use_nnff: bool, flux_model_id: Option<&str>) -> bool {
    use_nnff && fingerprint == "GENESIS_GV80" && flux_model_id == Some(GV80_CENTER_NNFF_MODEL_ID)
}
impl Neural {
    pub fn new(
        config: &Config,
        interface: &ControlInterface,
        params: &mut impl Parameters,
    ) -> Result<Self, Error> {
        Self::with_flags(
            config,
            interface.use_nnff,
            interface.use_nnff_lite,
            interface.flux_model_id.as_deref(),
            params,
        )
    }
    pub(crate) fn with_flags(
        config: &Config,
        use_nnff: bool,
        use_nnff_lite: bool,
        flux_model_id: Option<&str>,
        params: &mut impl Parameters,
    ) -> Result<Self, Error> {
        let active_nnff = use_nnff || use_nnff_lite;
        let steer_actuator_delay_param = if active_nnff {
            params.float("SteerActuatorDelay")? * 0.01
        } else {
            0.
        };
        let offset = config.steer_delay + 0.2;
        let mut out = Self {
            jerk_time: 0.,
            live_steer_actuator_delay: config.steer_delay,
            steer_actuator_delay_param,
            use_nnff,
            use_nnff_lite,
            center_nnff: should_center_nnff(&config.fingerprint, use_nnff, flux_model_id),
            accel_friction: 0.7,
            future_times: [0.3 + offset, 0.6 + offset, 1. + offset, 1.5 + offset],
            rolls: VecDeque::new(),
            accelerations: VecDeque::new(),
        };
        if active_nnff {
            out.update_desired_lat_jerk_time();
        }
        Ok(out)
    }
    fn update_desired_lat_jerk_time(&mut self) {
        // Match latcontrol_torque.py: SteerActuatorDelay > 0 overrides liveDelay;
        // 0 (auto) uses live_steer_actuator_delay (initialized from CP.steerActuatorDelay).
        let delay = if self.steer_actuator_delay_param.is_finite()
            && self.steer_actuator_delay_param > 0.
        {
            self.steer_actuator_delay_param
        } else {
            self.live_steer_actuator_delay
        };
        self.jerk_time = delay + 0.3;
    }
    pub fn update_live_delay(&mut self, lateral_delay: f64) {
        if !(self.use_nnff || self.use_nnff_lite) {
            return;
        }
        if lateral_delay.is_finite() && lateral_delay > 0. {
            self.live_steer_actuator_delay = lateral_delay;
            self.update_desired_lat_jerk_time();
        }
    }
    pub fn refresh_delay(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        if self.use_nnff || self.use_nnff_lite {
            self.steer_actuator_delay_param = params.float("SteerActuatorDelay")? * 0.01;
            self.update_desired_lat_jerk_time();
        }
        Ok(())
    }
    pub fn response(
        &mut self,
        interface: &ControlInterface,
        tuning: &Torque,
        input: &Inputs,
        accel: Acceleration,
    ) -> Result<[f64; 2], Error> {
        let cs = &input.car;
        let model = &input.model;
        let good = model.orientation_x.len() >= CONTROL_N;
        let mut lookahead_jerk = 0.;
        let mut jerk_setpoint = 0.;
        let mut jerk_measurement = 0.;
        if good && (interface.use_nnff || interface.use_nnff_lite) {
            if model.acceleration_y.len() != TIMES.len() {
                return Err(Error::Contract("model acceleration dimensions"));
            }
            let lookahead = interp(cs.speed, &[9., 30.], &[1.4, 2.])?;
            let upper = TIMES
                .iter()
                .position(|time| *time > lookahead)
                .unwrap_or(16);
            let jerk = model
                .acceleration_y
                .windows(2)
                .zip(TIMES.windows(2))
                .map(|(a, t)| (a[1] - a[0]) / (t[1] - t[0]))
                .collect::<Vec<_>>();
            let desired = (interp(self.jerk_time, &TIMES, &model.acceleration_y)? - accel.desired)
                / self.jerk_time;
            lookahead_jerk = lookahead_value(&jerk[5..upper], desired);
            let mut actual_jerk = accel.actual_jerk;
            if tuning.steering_angle || lookahead_jerk == 0. {
                lookahead_jerk = 0.;
                actual_jerk = 0.;
                self.accel_friction = 1.;
            }
            jerk_setpoint = 0.4 * lookahead_jerk;
            jerk_measurement = 0.4 * actual_jerk;
        }
        if interface.use_nnff && good {
            self.flux_response(
                interface,
                tuning,
                input,
                &accel,
                [lookahead_jerk, jerk_setpoint, jerk_measurement],
            )
        } else {
            let roll = input.live.roll * 9.81;
            let setpoint = interface.torque(
                [accel.setpoint, roll, cs.speed, cs.accel],
                tuning,
                jerk_setpoint,
                accel.deadzone,
                interface.use_nnff_lite,
                false,
            )?;
            let measurement = interface.torque(
                [accel.measurement, roll, cs.speed, cs.accel],
                tuning,
                jerk_measurement,
                accel.deadzone,
                interface.use_nnff_lite,
                false,
            )?;
            let error = accel.setpoint - accel.measurement;
            let friction = if interface.use_nnff_lite {
                self.accel_friction * error + 0.4 * lookahead_jerk
            } else {
                error
            };
            let ff = interface.torque(
                [accel.desired - roll, roll, cs.speed, cs.accel],
                tuning,
                friction,
                accel.deadzone,
                true,
                true,
            )?;
            Ok([f64::from((setpoint - measurement) as f32), ff])
        }
    }
    fn flux_response(
        &mut self,
        interface: &ControlInterface,
        tuning: &Torque,
        input: &Inputs,
        accel: &Acceleration,
        jerk: [f64; 3],
    ) -> Result<[f64; 2], Error> {
        let friction_override = interface
            .flux
            .as_ref()
            .is_some_and(|model| model.friction_override);
        let cs = &input.car;
        self.flux_response_with(
            input,
            accel,
            jerk,
            |values| interface.neural(values),
            |friction| {
                if friction_override {
                    Ok(Some(interface.torque(
                        [0., 0., cs.speed, cs.accel],
                        tuning,
                        friction,
                        accel.deadzone,
                        true,
                        false,
                    )?))
                } else {
                    Ok(None)
                }
            },
        )
    }
    fn flux_response_with(
        &mut self,
        input: &Inputs,
        accel: &Acceleration,
        jerk: [f64; 3],
        mut eval_neural: impl FnMut(&[f64]) -> Result<f64, Error>,
        friction_override: impl FnOnce(f64) -> Result<Option<f64>, Error>,
    ) -> Result<[f64; 2], Error> {
        let cs = &input.car;
        let model = &input.model;
        let roll = input.live.roll;
        // controlsd fills CarControl pose fields only after lateral control, so
        // the source controller receives an empty orientation and pitch stays zero.
        for (deque, value) in [
            (&mut self.rolls, roll),
            (&mut self.accelerations, accel.desired),
        ] {
            if deque.len() == 30 {
                deque.pop_front();
            }
            deque.push_back(value);
        }
        let mut rolls: Vec<f64> = [0, 10, 20]
            .into_iter()
            .map(|i| self.rolls[i.min(self.rolls.len() - 1)])
            .collect();
        let mut accelerations: Vec<f64> = [0, 10, 20]
            .into_iter()
            .map(|i| self.accelerations[i.min(self.accelerations.len() - 1)])
            .collect();
        for time in self.future_times {
            let time = time + 0.5 * cs.accel * (time / maximum(cs.speed, 1.));
            rolls.push(
                (interp(time, &TIMES, &model.orientation_x)? + roll)
                    * interp(time, &TIMES, &model.orientation_y)?.cos(),
            );
            accelerations.push(interp(time, &TIMES, &model.acceleration_y)?);
        }
        let mut setpoint = vec![cs.speed, accel.setpoint, jerk[1], roll];
        setpoint.extend([accel.setpoint; 7]);
        setpoint.extend(&rolls);
        let mut measurement = vec![cs.speed, accel.measurement, jerk[2], roll];
        measurement.extend([accel.measurement; 7]);
        measurement.extend(&rolls);
        // GV80 v4 has a speed-dependent offset even at zero roll and acceleration.
        // It cancels in setpoint minus measurement. Center only the two absolute predictions.
        let neutral = if self.center_nnff {
            eval_neural(&[cs.speed, 0.])?
        } else {
            0.
        };
        let mut error =
            f64::from((eval_neural(&setpoint)? - eval_neural(&measurement)?) as f32);
        let blend = interp(accel.desired.abs(), &[1., 2.], &[0., 1.])?;
        if blend > 0. {
            let torque = eval_neural(&[
                cs.speed,
                accel.setpoint - accel.measurement,
                jerk[1] - jerk[2],
                0.,
            ])? - neutral;
            if sign(error) == sign(torque) && error.abs() < torque.abs() {
                error = f64::from((error * (1. - blend) + torque * blend) as f32);
            }
        }
        let friction = self.accel_friction * (accel.setpoint - accel.measurement) + 0.4 * jerk[0];
        let mut feedforward = vec![cs.speed, accel.desired, friction, roll];
        feedforward.extend(accelerations);
        feedforward.extend(rolls);
        let ff = eval_neural(&feedforward)? - neutral;
        if let Some(extra) = friction_override(friction)? {
            error = f64::from((error + extra) as f32);
        }
        Ok([error, ff])
    }
}
fn sign(value: f64) -> i8 {
    if value > 0. {
        1
    } else if value < 0. {
        -1
    } else {
        0
    }
}
fn lookahead_value(future: &[f64], current: f64) -> f64 {
    if future.is_empty() {
        return current;
    }
    if future.iter().any(|value| sign(*value) != sign(current)) {
        return 0.;
    }
    let mut value = future[0];
    for &next in future.iter().skip(1).chain(std::iter::once(&current)) {
        if next.abs() < value.abs() {
            value = next;
        }
    }
    value
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::car_capnp::car_params;

    struct DelayParams(f64);
    impl Parameters for DelayParams {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            unreachable!()
        }
        fn float(&mut self, key: &'static str) -> Result<f64, Error> {
            assert_eq!(key, "SteerActuatorDelay");
            Ok(self.0)
        }
        fn boolean(&mut self, _: &'static str) -> Result<bool, Error> {
            unreachable!()
        }
        fn string(&mut self, _: &'static str) -> Result<Option<String>, Error> {
            unreachable!()
        }
        fn put_integer(&mut self, _: &'static str, _: i32) -> Result<(), Error> {
            unreachable!()
        }
        fn put_boolean(&mut self, _: &'static str, _: bool) -> Result<(), Error> {
            unreachable!()
        }
    }

    fn make_config(fingerprint: &str, steer_delay: f32) -> Config {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_car_fingerprint(fingerprint);
        cp.set_steer_actuator_delay(steer_delay);
        Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap()
    }

    #[test]
    fn nnff_updates_jerk_time_from_live_delay_and_periodic_param_refresh() -> Result<(), Error> {
        let config = make_config("KIA_EV4", 0.2);
        let mut params = DelayParams(0.);
        let mut neural = Neural::with_flags(&config, true, false, None, &mut params)?;
        assert!((neural.jerk_time - (f64::from(0.2_f32) + 0.3)).abs() < 1e-12);

        // Live delay updates jerk_time when SteerActuatorDelay == 0 (auto).
        neural.update_live_delay(0.35);
        assert!((neural.jerk_time - 0.65).abs() < 1e-12);
        // Non-finite or non-positive live delays are ignored.
        for bad in [0., -0.1, f64::NAN, f64::INFINITY] {
            neural.update_live_delay(bad);
            assert!((neural.jerk_time - 0.65).abs() < 1e-12);
        }

        // Manual SteerActuatorDelay > 0 overrides liveDelay on refresh.
        params.0 = 25.;
        neural.refresh_delay(&mut params)?;
        assert!((neural.jerk_time - 0.55).abs() < 1e-12);
        // Live delay updates are stored even while overridden, and apply once reset to auto.
        neural.update_live_delay(0.42);
        assert!((neural.jerk_time - 0.55).abs() < 1e-12);
        params.0 = 0.;
        neural.refresh_delay(&mut params)?;
        assert!((neural.jerk_time - 0.72).abs() < 1e-12);

        // Neither NNFF nor NNFF-lite: live delay & refresh leave jerk_time at 0.
        let mut off = Neural::with_flags(&config, false, false, None, &mut params)?;
        assert_eq!(off.jerk_time, 0.);
        off.update_live_delay(0.35);
        off.refresh_delay(&mut params)?;
        assert_eq!(off.jerk_time, 0.);
        Ok(())
    }

    #[test]
    fn gv80_v4_center_nnff_subtracts_neutral_offset_from_error_blend_and_ff() -> Result<(), Error>
    {
        assert!(should_center_nnff(
            "GENESIS_GV80",
            true,
            Some(GV80_CENTER_NNFF_MODEL_ID)
        ));
        assert!(!should_center_nnff(
            "GENESIS_GV80",
            false,
            Some(GV80_CENTER_NNFF_MODEL_ID)
        ));
        assert!(!should_center_nnff(
            "GENESIS_GV80",
            true,
            Some("other-model-id")
        ));
        assert!(!should_center_nnff(
            "KIA_EV4",
            true,
            Some(GV80_CENTER_NNFF_MODEL_ID)
        ));

        let gv80 = make_config("GENESIS_GV80", 0.2);
        let mut params = DelayParams(0.);
        let mut centered = Neural::with_flags(
            &gv80,
            true,
            false,
            Some(GV80_CENTER_NNFF_MODEL_ID),
            &mut params,
        )?;
        let mut plain = Neural::with_flags(&gv80, true, false, Some("other"), &mut params)?;
        assert!(centered.center_nnff);
        assert!(!plain.center_nnff);

        let mut input = Inputs::default();
        input.car.speed = 20.;
        input.model.orientation_x = vec![0.; TIMES.len()];
        input.model.orientation_y = vec![0.; TIMES.len()];
        input.model.acceleration_y = vec![0.; TIMES.len()];

        // Synthetic model with speed-dependent neutral bias (-0.02 - 0.002 * speed):
        // at zero accel/roll, neutral(20) = -0.06.
        let synthetic = |x: &[f64]| -> Result<f64, Error> {
            let speed = x[0];
            let accel = x[1];
            let bias = -0.02 - 0.002 * speed;
            // Short 4-input error call has stronger slope so blend > 0 picks it up.
            let slope = if x.len() == 4 { 0.8 } else { 0.5 };
            Ok(bias + slope * accel)
        };

        // 1. At zero desired accel, centered feedforward cancels the speed-dependent bias.
        let zero_accel = Acceleration {
            desired: 0.,
            actual: 0.,
            deadzone: 0.,
            actual_jerk: 0.,
            setpoint: 0.,
            measurement: 0.,
        };
        let [err_c, ff_c] =
            centered.flux_response_with(&input, &zero_accel, [0.; 3], synthetic, |_| Ok(None))?;
        let [err_p, ff_p] =
            plain.flux_response_with(&input, &zero_accel, [0.; 3], synthetic, |_| Ok(None))?;
        assert_eq!(err_c, 0.);
        assert_eq!(err_p, 0.);
        assert!(ff_c.abs() < 1e-12);
        assert!((ff_p - (-0.06)).abs() < 1e-12);

        // 2. At high desired accel (blend == 1.0), error blend also subtracts neutral.
        let high_accel = Acceleration {
            desired: 2.0,
            actual: 1.5,
            deadzone: 0.,
            actual_jerk: 0.,
            setpoint: 2.0,
            measurement: 1.5,
        };
        let mut saw_neutral_call = false;
        let [err_c, ff_c] = centered.flux_response_with(
            &input,
            &high_accel,
            [0.; 3],
            |x| {
                if x.len() == 2 {
                    saw_neutral_call = true;
                    assert_eq!(x, &[20., 0.]);
                }
                synthetic(x)
            },
            |_| Ok(None),
        )?;
        assert!(saw_neutral_call);
        // setpoint - measurement = 0.5; centered error blend = 0.8 * 0.5 = 0.4
        // (vs uncentered 0.4 - 0.06 = 0.34).
        assert!((err_c - 0.4).abs() < 1e-6);
        // centered ff = 0.5 * 2.0 = 1.0 (bias subtracted).
        assert!((ff_c - 1.0).abs() < 1e-12);

        let mut plain_saw_neutral = false;
        let [err_p, ff_p] = plain.flux_response_with(
            &input,
            &high_accel,
            [0.; 3],
            |x| {
                if x.len() == 2 {
                    plain_saw_neutral = true;
                }
                synthetic(x)
            },
            |_| Ok(None),
        )?;
        assert!(!plain_saw_neutral);
        assert!((err_p - 0.34).abs() < 1e-6);
        assert!((ff_p - 0.94).abs() < 1e-12);
        Ok(())
    }
}
