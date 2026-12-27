use crate::{
    config::{Config, Torque, Tuning},
    inputs::{CarState, Inputs, LiveParameters},
    interface::ControlInterface,
    parameters::Parameters,
    torque_neural::Neural,
    Error,
};
use openpilot_control_policy::{
    math::clip,
    pid::{Gain, Pid, Step},
    vehicle::VehicleModel,
};

#[derive(Clone, Copy)]
pub struct Request<'a> {
    pub config: &'a Config,
    pub vm: &'a VehicleModel,
    pub input: &'a Inputs,
    pub live: &'a LiveParameters,
    pub active: bool,
    pub curvature: f64,
    pub limited: bool,
    pub curvature_limited: bool,
}

#[derive(Default)]
pub struct Log {
    pub active: bool,
    pub angle: f64,
    pub rate: f64,
    pub desired: f64,
    pub error: f64,
    pub p: f64,
    pub i: f64,
    pub d: f64,
    pub f: f64,
    pub output: f64,
    pub actual_accel: f64,
    pub desired_accel: f64,
    pub saturated: bool,
}
use std::collections::VecDeque;

const SAT_RELEASE_HYSTERESIS: f64 = 0.2;
const STEER_ANGLE_SATURATION_THRESHOLD: f64 = 3.;
// Matched to EV4 EPS phase lag (~0.14-0.15 s at 100 Hz).
const STEER_ANGLE_LAG_WINDOW_FRAMES: usize = 15;

pub struct Lateral {
    pub saturation: f64,
    pub limit: f64,
    pub saturated: bool,
    angle_des_history: VecDeque<f64>,
    pub pid: Option<Pid>,
    pub torque: Option<Torque>,
    pub defaults: Option<Torque>,
    pub live_offset: f32,
    pub custom: i32,
    pub frame: u64,
    pub neural: Option<Neural>,
    meb: bool,
}

// The physical response path divides by the acceleration factor. Apply
// the three coefficients together, preserving the last usable calibration.
fn set_scale(torque: &mut Torque, factor: f32, offset: f32, friction: f32) -> bool {
    if !factor.is_finite() || factor <= 0. || !offset.is_finite() || !friction.is_finite() {
        return false;
    }
    torque.factor = factor;
    torque.offset = offset;
    torque.friction = friction;
    true
}

fn set_constant(gain: &mut Gain, value: f64) {
    gain.x.clear();
    gain.x.push(0.);
    gain.y.clear();
    gain.y.push(value);
}

impl Lateral {
    pub fn new(
        config: &Config,
        interface: &ControlInterface,
        params: &mut impl Parameters,
    ) -> Result<Self, Error> {
        let mut out = Self {
            saturation: 0.,
            limit: config.saturation_time,
            saturated: false,
            angle_des_history: VecDeque::with_capacity(STEER_ANGLE_LAG_WINDOW_FRAMES),
            pid: None,
            torque: None,
            defaults: None,
            live_offset: 0.,
            custom: 0,
            frame: 0,
            neural: None,
            meb: config.meb(),
        };
        if !config.angle {
            match &config.tuning {
                Tuning::Pid(gains) => out.pid = Some(Pid::new(gains.clone(), [-1., 1.])),
                Tuning::Torque(torque) => {
                    out.pid = Some(Pid::new(torque.gains.clone(), [-1., 1.]));
                    out.torque = Some(torque.clone());
                    out.defaults = Some(torque.clone());
                    out.live_offset = torque.offset;
                    out.custom = params.integer("LateralTorqueCustom")?;
                    out.neural = Some(Neural::new(config, interface, params)?);
                }
                Tuning::Other => return Err(Error::Contract("unsupported lateral tuning")),
            }
        }
        Ok(out)
    }
    pub fn reset(&mut self) {
        self.saturation = 0.;
        self.saturated = false;
        self.angle_des_history.clear();
        if self.torque.is_none() {
            if let Some(pid) = &mut self.pid {
                pid.reset();
            }
        }
    }
    fn angle_control_saturated(&mut self, active: bool, car: &CarState, desired: f64) -> bool {
        if !active || car.steering_pressed {
            self.angle_des_history.clear();
            return false;
        }
        let err = desired - car.steer_angle;
        let saturated = if self.angle_des_history.len() == STEER_ANGLE_LAG_WINDOW_FRAMES {
            let lag_err = self.angle_des_history[0] - car.steer_angle;
            err.abs() > STEER_ANGLE_SATURATION_THRESHOLD
                && lag_err.abs() > STEER_ANGLE_SATURATION_THRESHOLD
                && err * lag_err > 0.
        } else {
            false
        };
        if self.angle_des_history.len() == STEER_ANGLE_LAG_WINDOW_FRAMES {
            self.angle_des_history.pop_front();
        }
        self.angle_des_history.push_back(desired);
        saturated
    }
    pub(crate) fn saturation(
        &mut self,
        saturated: bool,
        car: &CarState,
        limited: bool,
        curvature_limited: bool,
        minimum: f64,
    ) -> bool {
        if (saturated || curvature_limited)
            && car.speed > minimum
            && !limited
            && !car.steering_pressed
        {
            self.saturation += 0.01;
        } else {
            self.saturation -= 0.01;
        }
        self.saturation = clip(self.saturation, 0., self.limit);
        let release = (self.limit - SAT_RELEASE_HYSTERESIS.min(0.5 * self.limit)).max(0.);
        if car.steering_pressed || car.speed <= minimum {
            self.saturated = false;
        } else if self.saturation > self.limit - 1e-3 {
            self.saturated = true;
        } else if self.saturation <= release + 1e-3 {
            self.saturated = false;
        }
        self.saturated
    }
    pub fn live(&mut self, input: &Inputs) {
        if input.torque_checks && input.torque.use_params {
            if let Some(torque) = &mut self.torque {
                let live = &input.torque;
                // Manual gains still follow the live offset. Otherwise take the calibration whole or not at all.
                let accepted = if self.custom > 0 {
                    live.offset.is_finite()
                } else {
                    set_scale(torque, live.factor, live.offset, live.friction)
                };
                if accepted {
                    self.live_offset = live.offset;
                    torque.offset = live.offset;
                }
            }
        }
        if input.delay_estimated {
            if let Some(neural) = &mut self.neural {
                let delay = if !self.meb
                    && input.delay_from_controls_target
                    && input.delay.is_finite()
                {
                    (input.delay - crate::controller::LANELESS_SMOOTH_S).max(0.)
                } else {
                    input.delay
                };
                neural.update_live_delay(delay);
            }
        }
    }
    pub(crate) fn refresh(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        self.frame += 1;
        if !self.frame.is_multiple_of(10) {
            return Ok(());
        }
        if let Some(neural) = &mut self.neural {
            neural.refresh_delay(params)?;
        }
        let custom = params.integer("LateralTorqueCustom")?;
        let torque = self
            .torque
            .as_mut()
            .ok_or(Error::Contract("torque tuning"))?;
        let defaults = self
            .defaults
            .as_ref()
            .ok_or(Error::Contract("torque defaults"))?;
        if custom > 0 {
            let factor = (params.float("LateralTorqueAccelFactor")? * 0.001) as f32;
            let friction = (params.float("LateralTorqueFriction")? * 0.001) as f32;
            let p = params.float("LateralTorqueKpV")? * 0.01;
            let i = params.float("LateralTorqueKiV")? * 0.01;
            let f = params.float("LateralTorqueKf")? * 0.01;
            let d = params.float("LateralTorqueKd")? * 0.01;
            let pid = self.pid.as_mut().ok_or(Error::Contract("torque PID"))?;
            if ![p, i, f, d].into_iter().all(f64::is_finite) {
                return Ok(());
            }
            if !set_scale(torque, factor, self.live_offset, friction) {
                return Ok(());
            }
            set_constant(&mut pid.gains.p, p);
            set_constant(&mut pid.gains.i, i);
            set_constant(&mut pid.gains.d, d);
            pid.gains.f = f;
        } else if self.custom > 0 {
            // Turned off (1 -> 0): back to the car's values, gains included.
            // carrot checked `> 1`, which the 0..1 setting never reaches, so
            // the custom values stayed until restart.
            torque.factor = defaults.factor;
            torque.friction = defaults.friction;
            torque.offset = self.live_offset;
            if let Some(pid) = self.pid.as_mut() {
                pid.gains = defaults.gains.clone();
            }
        }
        self.custom = custom;
        Ok(())
    }
    pub fn update(
        &mut self,
        interface: &ControlInterface,
        params: &mut impl Parameters,
        request: Request<'_>,
    ) -> Result<(f64, f64, Log), Error> {
        let Request {
            config,
            vm,
            input,
            live,
            active,
            curvature,
            limited,
            curvature_limited,
        } = request;
        let cs = &input.car;
        if config.angle {
            if !active {
                self.saturated = false;
                self.angle_des_history.clear();
            }
            let angle = if active {
                vm.steer(-curvature, cs.speed, live.roll)?.to_degrees() + live.offset
            } else {
                cs.steer_angle
            };
            let angle_saturated = self.angle_control_saturated(active, cs, angle);
            let log = Log {
                active,
                angle: cs.steer_angle,
                desired: if cs.steering_pressed {
                    cs.steer_angle
                } else {
                    angle
                },
                saturated: self.saturation(angle_saturated, cs, limited, curvature_limited, 5.),
                ..Log::default()
            };
            return Ok((0., angle, log));
        }
        if self.torque.is_some() {
            return self.torque_update(interface, params, request);
        }
        let no_offset = vm.steer(-curvature, cs.speed, live.roll)?.to_degrees();
        let angle = no_offset + live.offset;
        let mut log = Log {
            angle: cs.steer_angle,
            rate: cs.steer_rate,
            desired: angle,
            error: angle - cs.steer_angle,
            ..Log::default()
        };
        let pid = self.pid.as_mut().ok_or(Error::Contract("lateral PID"))?;
        let output = if active {
            let mut step = Step::new(
                log.error,
                cs.speed,
                interface.identity.steer_feedforward(no_offset, cs.speed),
            );
            step.driver_override = cs.steering_pressed;
            let output = pid.update(step)?;
            log.active = true;
            log.p = pid.p;
            log.i = pid.i;
            log.f = pid.f;
            log.output = output;
            log.saturated = self.saturation(
                1. - output.abs() < 1e-3,
                cs,
                limited,
                curvature_limited,
                10.,
            );
            output
        } else {
            pid.reset();
            0.
        };
        Ok((output, angle, log))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_control_policy::pid::Gains;

    struct Settings {
        custom: i32,
        factor: f64,
        feedforward: f64,
    }

    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            assert_eq!(key, "LateralTorqueCustom");
            Ok(self.custom)
        }

        fn float(&mut self, key: &'static str) -> Result<f64, Error> {
            Ok(match key {
                "LateralTorqueAccelFactor" => self.factor,
                "LateralTorqueFriction" => 250.,
                "LateralTorqueKpV" => 125.,
                "LateralTorqueKiV" => 50.,
                "LateralTorqueKf" => self.feedforward,
                "LateralTorqueKd" => 25.,
                _ => unreachable!(),
            })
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

    fn controller() -> Lateral {
        let defaults = Torque {
            gains: Gains::constants(1., 0., 1.),
            factor: 2.,
            offset: 0.125,
            friction: 0.5,
            steering_angle: true,
            deadzone: 0.,
        };
        Lateral {
            saturation: 0.,
            limit: 1.,
            saturated: false,
            angle_des_history: VecDeque::with_capacity(STEER_ANGLE_LAG_WINDOW_FRAMES),
            pid: Some(Pid::new(defaults.gains.clone(), [-1., 1.])),
            torque: Some(defaults.clone()),
            live_offset: defaults.offset,
            defaults: Some(defaults),
            custom: 0,
            frame: 9,
            neural: None,
            meb: false,
        }
    }

    #[test]
    fn custom_torque_is_atomic_and_reuses_the_gain_buffers() -> Result<(), Error> {
        let mut lateral = controller();
        let mut settings = Settings {
            custom: 1,
            factor: 3000.,
            feedforward: 75.,
        };
        let gains = &lateral.pid.as_ref().unwrap().gains;
        let buffers = (gains.p.x.as_ptr(), gains.i.y.as_ptr(), gains.d.y.as_ptr());
        lateral.refresh(&mut settings)?;
        assert_eq!(lateral.custom, 1);
        for (factor, feedforward) in [(0., 100.), (f64::NAN, 100.), (5000., f64::INFINITY)] {
            settings.factor = factor;
            settings.feedforward = feedforward;
            lateral.frame += 9;
            lateral.refresh(&mut settings)?;
            let torque = lateral.torque.as_ref().unwrap();
            assert_eq!((torque.factor, torque.friction), (3., 0.25));
            let gains = &lateral.pid.as_ref().unwrap().gains;
            let next = (gains.p.x.as_ptr(), gains.i.y.as_ptr(), gains.d.y.as_ptr());
            assert_eq!(buffers, next);
            assert_eq!(gains.p.y, [1.25]);
            assert_eq!(gains.i.y, [0.5]);
            assert_eq!(gains.d.y, [0.25]);
            assert_eq!(gains.f, 0.75);
        }
        settings.custom = 0;
        lateral.frame += 9;
        lateral.refresh(&mut settings)?;
        assert_eq!(lateral.custom, 0);
        assert_eq!(lateral.torque.as_ref().unwrap().factor, 2.);
        assert_eq!(lateral.pid.as_ref().unwrap().gains.d.y, [0.]);
        Ok(())
    }

    #[test]
    fn invalid_live_torque_keeps_the_last_complete_calibration() {
        let mut lateral = controller();
        let mut input = Inputs::default();
        input.torque_checks = true;
        input.torque.use_params = true;
        input.torque.factor = 3.;
        input.torque.offset = 0.25;
        input.torque.friction = 0.75;
        lateral.live(&input);
        for (factor, offset, friction) in [
            (0., 1., 1.),
            (-1., 1., 1.),
            (f32::INFINITY, 1., 1.),
            (1., f32::NAN, 1.),
            (1., 1., f32::NAN),
        ] {
            input.torque.factor = factor;
            input.torque.offset = offset;
            input.torque.friction = friction;
            lateral.live(&input);
            let torque = lateral.torque.as_ref().unwrap();
            let kept = (torque.factor, torque.offset, torque.friction);
            assert_eq!(kept, (3., 0.25, 0.75));
        }
    }

    #[test]
    fn live_delay_and_periodic_refresh_update_nnff_jerk_time() -> Result<(), Error> {
        use openpilot_cereal::car_capnp::car_params;
        struct DelayAndTorqueParams {
            delay_cs: f64,
        }
        impl Parameters for DelayAndTorqueParams {
            fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
                assert_eq!(key, "LateralTorqueCustom");
                Ok(0)
            }
            fn float(&mut self, key: &'static str) -> Result<f64, Error> {
                assert_eq!(key, "SteerActuatorDelay");
                Ok(self.delay_cs)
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
        let mut msg = capnp::message::Builder::new_default();
        msg.init_root::<car_params::Builder<'_>>()
            .set_steer_actuator_delay(0.2);
        let config = Config::decode(&capnp::serialize::write_message_to_words(&msg))?;
        let mut params = DelayAndTorqueParams { delay_cs: 0. };
        let mut lateral = controller();
        lateral.neural = Some(Neural::with_flags(&config, true, false, None, &mut params)?);
        let expected_init = f64::from(0.2_f32) + 0.3;
        assert!((lateral.neural.as_ref().unwrap().jerk_time - expected_init).abs() < 1e-12);

        let mut input = Inputs::default();
        input.delay = 0.35;
        input.delay_estimated = false;
        lateral.live(&input);
        assert!((lateral.neural.as_ref().unwrap().jerk_time - expected_init).abs() < 1e-12);

        input.delay_estimated = true;
        lateral.live(&input);
        assert!((lateral.neural.as_ref().unwrap().jerk_time - 0.65).abs() < 1e-12);

        // Legacy pre-smoothing logs (`fromControlsTarget = true`) include LANELESS_SMOOTH_S
        // on non-MEB cars and subtract it to match actuator delay units.
        input.delay_from_controls_target = true;
        input.delay = 0.40;
        lateral.live(&input);
        assert!((lateral.neural.as_ref().unwrap().jerk_time - 0.60).abs() < 1e-12);

        // Subtracted delay <= 0 is ignored and preserves the last valid actuator delay.
        input.delay = 0.05;
        lateral.live(&input);
        assert!((lateral.neural.as_ref().unwrap().jerk_time - 0.60).abs() < 1e-12);

        // MEB vehicles do not apply laneless smoothing, so raw lateralDelay is retained.
        lateral.meb = true;
        input.delay = 0.40;
        lateral.live(&input);
        assert!((lateral.neural.as_ref().unwrap().jerk_time - 0.70).abs() < 1e-12);
        lateral.meb = false;
        input.delay_from_controls_target = false;
        input.delay = 0.35;
        lateral.live(&input);
        assert!((lateral.neural.as_ref().unwrap().jerk_time - 0.65).abs() < 1e-12);

        // Refresh on every 10th frame (frame starts at 9 -> 10).
        params.delay_cs = 28.;
        lateral.refresh(&mut params)?;
        assert!((lateral.neural.as_ref().unwrap().jerk_time - 0.58).abs() < 1e-12);

        // Non-multiple-of-10 frames do not re-read SteerActuatorDelay.
        params.delay_cs = 0.;
        lateral.refresh(&mut params)?;
        assert!((lateral.neural.as_ref().unwrap().jerk_time - 0.58).abs() < 1e-12);
        lateral.frame = 19;
        lateral.refresh(&mut params)?;
        assert!((lateral.neural.as_ref().unwrap().jerk_time - 0.65).abs() < 1e-12);
        Ok(())
    }

    #[test]
    fn saturation_hysteresis_suppresses_flicker_and_recovers_cleanly() {
        let mut lateral = controller();
        lateral.limit = 0.4;
        let mut cs = CarState {
            speed: 15.,
            steering_pressed: false,
            ..CarState::default()
        };

        // Genuine sustained saturation activates right at steerLimitTimer (40 frames = 0.40s).
        for i in 0..40 {
            let sat = lateral.saturation(true, &cs, false, false, 5.);
            assert_eq!(sat, i == 39);
        }

        // 1-4 frame dips (10-40ms) hovering at the boundary must not flicker OFF.
        for cycle in 0..8 {
            for _ in 0..(1 + (cycle % 4)) {
                assert!(lateral.saturation(false, &cs, false, false, 5.));
            }
            for _ in 0..4 {
                assert!(lateral.saturation(true, &cs, false, false, 5.));
            }
        }

        // Sustained recovery clears cleanly after 0.20s (20 frames).
        for i in 0..20 {
            let sat = lateral.saturation(false, &cs, false, false, 5.);
            assert_eq!(sat, i < 19);
        }

        // Brief re-saturation spike (4 frames) after release must not flicker ON.
        for _ in 0..4 {
            assert!(!lateral.saturation(true, &cs, false, false, 5.));
        }

        // Re-saturate and verify immediate release on driver override, low speed, or reset.
        for _ in 0..40 {
            lateral.saturation(true, &cs, false, false, 5.);
        }
        assert!(lateral.saturated);
        cs.steering_pressed = true;
        assert!(!lateral.saturation(true, &cs, false, false, 5.));

        cs.steering_pressed = false;
        for _ in 0..40 {
            lateral.saturation(true, &cs, false, false, 5.);
        }
        assert!(lateral.saturated);
        cs.speed = 4.5;
        assert!(!lateral.saturation(true, &cs, false, false, 5.));

        cs.speed = 15.;
        for _ in 0..40 {
            lateral.saturation(true, &cs, false, false, 5.);
        }
        assert!(lateral.saturated);
        lateral.reset();
        assert!(!lateral.saturated);
        assert_eq!(lateral.saturation, 0.);
        assert!(lateral.angle_des_history.is_empty());
    }

    #[test]
    fn angle_saturation_ignores_phase_lag_and_fast_reversal_but_catches_stall() {
        let mut lateral = controller();
        lateral.limit = 0.4;
        let mut cs = CarState {
            speed: 26.2 / 3.6,
            steering_pressed: false,
            ..CarState::default()
        };

        // Smooth EV4 corner: desired ramps at 35 deg/s, actual tracks with 0.14 s phase lag
        // (instantaneous error is 4.9 deg > 3.0 deg, lag error stays ~0.35 deg).
        for i in 0i32..150 {
            let des = 25. + 0.35 * f64::from(i);
            cs.steer_angle = 25. + 0.35 * f64::from(i.saturating_sub(14));
            let cond = lateral.angle_control_saturated(true, &cs, des);
            assert!(!lateral.saturation(cond, &cs, false, false, 5.));
        }

        // Fast reversal across actual angle must not trigger during the 0.15 s crossover.
        for i in 0..12 {
            cs.steer_angle = 24. - f64::from(i);
            let cond = lateral.angle_control_saturated(true, &cs, -5.);
            assert!(!lateral.saturation(cond, &cs, false, false, 5.));
        }

        // Reset and verify sustained stall after normal ramp (mirrors 00000490 seg12 753.9..754.4).
        lateral.reset();
        let mut sat = false;
        for i in 0i32..110 {
            let des = 45. + 0.55 * f64::from(i);
            cs.steer_angle = (45. + 0.55 * f64::from(i.saturating_sub(14))).min(64.7);
            let cond = lateral.angle_control_saturated(true, &cs, des);
            sat = lateral.saturation(cond, &cs, false, false, 5.);
        }
        assert!(sat);

        // Override clears the history buffer immediately.
        cs.steering_pressed = true;
        assert!(!lateral.angle_control_saturated(true, &cs, 90.));
        assert!(lateral.angle_des_history.is_empty());
    }
}
