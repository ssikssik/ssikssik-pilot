use crate::{config::Config, inputs::Inputs, parameters::Parameters, Error};
use openpilot_control_policy::{
    math::{clip, maximum, minimum},
    pid::{Gains, Pid, Step},
};

use openpilot_messaging::lead_entry::MAX_ENTRY_BRAKE;

mod brake_recovery;
mod ev4_transition;
mod turn_decel;

const LANE_HOLD_FRAMES: u8 = 150;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Off,
    Pid,
    Stopping,
    Starting,
}
/// Requests from outside the plan for one update.
#[derive(Clone, Copy, Default)]
pub struct Handover {
    pub parallax: Option<crate::carrot_cruise::ParallaxAction>,
    /// Closing-lead preview at the pedal-to-cruise handover (m/s^2).
    pub entry: Option<f64>,
}

pub struct Longitudinal {
    pub state: State,
    pub pid: Pid,
    pub last: f64,
    pub correction: f64,
    pub parallax_trim: f64,
    pub stopping_accel: f64,
    pub reads: u8,
    pub smooth_lead: bool,
    /// Seconds left since the accelerator was last pressed, from 1.0.
    pub recent_gas_time: f64,
    propulsion: Propulsion,
    response: ev4_transition::Response,
    brake_recovery: brake_recovery::BrakeRecovery,
    turn_decel: turn_decel::TurnDecel,
}
/// carrot `is_ray_pedal_control`: the Ray EV Comma Pedal keeps adjustable
/// speed PID gains instead of Hyundai's fixed longitudinal tuning.
pub fn ray_pedal_control(config: &Config) -> bool {
    const REQUIRED: u32 = (1 << 31) | (1 << 29); // CC_ONLY_CAR | PEDAL_INTERCEPTOR
    config.brand == "hyundai"
        && config.openpilot_long
        && config.fingerprint == "KIA_RAY_EV"
        && config.flags & REQUIRED == REQUIRED
}

fn apply_tuning(gains: &mut Gains, kp: f64, ki: f64, kf: f64) {
    // strtof accepts NaN and infinity. Keep the previous tuning as a set.
    if [kp, ki, kf].into_iter().all(f64::is_finite) {
        gains.p.y.clear();
        gains.p.y.push(kp);
        gains.i.y.clear();
        gains.i.y.push(ki);
        gains.f = kf;
    }
}

impl Longitudinal {
    fn refresh_tuning(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
    ) -> Result<(), Error> {
        if (config.brand == "hyundai" && !ray_pedal_control(config)) || config.brand == "toyota" {
            return Ok(());
        }
        if config.long_gains.p.x.len() == 1 && config.long_gains.i.x.len() == 1 {
            let kp = params.float("LongTuningKpV")? * 0.01;
            let ki = params.float("LongTuningKiV")? * 0.001;
            let kf = params.float("LongTuningKf")? * 0.01;
            apply_tuning(&mut self.pid.gains, kp, ki, kf);
        }
        Ok(())
    }

    pub fn new(config: &Config, params: &mut impl Parameters) -> Result<Self, Error> {
        let ray = ray_pedal_control(config);
        let gains = if config.brand == "hyundai" && !ray {
            Gains::constants(1., 0., 1.)
        } else if config.brand == "toyota" {
            // Toyota's CarController closes the acceleration loop at the PCM send rate;
            // pass the planner target through without double acceleration PID feedback.
            Gains::constants(0., 0., 1.)
        } else {
            config.long_gains.clone()
        };
        let mut out = Self {
            state: State::Off,
            pid: Pid::new(gains, [-1e308, 1e308]),
            last: 0.,
            correction: 0.,
            parallax_trim: 0.,
            stopping_accel: 0.,
            reads: 0,
            smooth_lead: false,
            recent_gas_time: 0.,
            propulsion: Propulsion::default(),
            response: ev4_transition::Response::default(),
            turn_decel: turn_decel::TurnDecel::default(),
            brake_recovery: brake_recovery::BrakeRecovery::default(),
        };
        out.refresh_stop(params)?;
        if ray {
            out.refresh_tuning(config, params)?;
        }
        Ok(out)
    }
    fn refresh_stop(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        let value = params.float("StoppingAccel")?;
        self.stopping_accel =
            clip(if value.is_finite() { value } else { -50. }, -100., -50.) * 0.01;
        Ok(())
    }
    pub fn reset(&mut self) {
        self.pid.reset();
        self.response.reset();
        self.turn_decel = turn_decel::TurnDecel::default();
        self.brake_recovery = brake_recovery::BrakeRecovery::default();
        self.correction = 0.;
        self.parallax_trim = 0.;
    }
    fn transition(&mut self, config: &Config, active: bool, input: &Inputs, stop: bool) {
        let cs = &input.car;
        let starting = !stop && !cs.cruise_standstill && !cs.brake;
        self.state = if !active {
            State::Off
        } else {
            match self.state {
                State::Off if !starting => State::Stopping,
                State::Off | State::Stopping if starting => {
                    if config.starting_state {
                        State::Starting
                    } else {
                        State::Pid
                    }
                }
                State::Starting | State::Pid if stop => {
                    if cs.accel > self.stopping_accel
                        || (input.radar.lead.status && input.radar.lead.distance < 4.)
                        || self.state == State::Starting
                    {
                        State::Stopping
                    } else {
                        self.state
                    }
                }
                State::Starting | State::Pid if cs.speed > config.starting_speed => State::Pid,
                other => other,
            }
        };
        if active && cs.soft_hold {
            self.state = State::Stopping;
        }
    }
    pub fn update(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
        active: bool,
        input: &Inputs,
        limits: [f64; 2],
    ) -> Result<[f64; 3], Error> {
        self.update_with_handover(config, params, active, input, limits, Handover::default())
    }
    #[cfg(test)]
    fn update_with_parallax(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
        active: bool,
        input: &Inputs,
        limits: [f64; 2],
        parallax: Option<crate::carrot_cruise::ParallaxAction>,
    ) -> Result<[f64; 3], Error> {
        let handover = Handover {
            parallax,
            entry: None,
        };
        self.update_with_handover(config, params, active, input, limits, handover)
    }
    pub fn update_with_handover(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
        active: bool,
        input: &Inputs,
        limits: [f64; 2],
        Handover { parallax, entry }: Handover,
    ) -> Result<[f64; 3], Error> {
        // On re-entry the reset plan can still contain the driver's positive
        // aEgo. Never add propulsion toward a close, slowing lead during that
        // handover.
        self.recent_gas_time = if input.car.gas {
            1.
        } else {
            maximum(0., self.recent_gas_time - 0.01)
        };
        self.reads += 1;
        if self.reads >= 100 {
            self.reads = 0;
            self.refresh_stop(params)?;
        } else if self.reads == 10 {
            self.refresh_tuning(config, params)?;
        }
        self.pid.low = limits[0];
        self.pid.high = limits[1];
        // Match controlsd.py: retain the engagement decision, but reset the
        // speed loop while SCC ignores acceleration under a held paddle.
        let active = active && !input.car.paddle_pause;
        let plan = &input.longitudinal;
        let (a_target, v_target, should_stop) = crate::carrot_cruise::longitudinal_targets(
            parallax,
            input.car.speed,
            plan.acceleration,
            plan.speed,
            plan.stop,
        );
        let profile = openpilot_drive_profiles::drive_profile(&config.fingerprint);
        let guard = config.openpilot_long && profile.propulsion_guard;
        let (mut cap, held) = self.propulsion.limit_for(guard, active, input, self.last);
        let previous = self.state;
        self.transition(config, active, input, should_stop);
        // A preview may replace stale propulsion, never soften an MPC braking request.
        let entry = entry.filter(|accel| {
            active
                && self.state == State::Pid
                && !should_stop
                && !input.car.gas
                && !input.car.brake
                && parallax.is_none()
                && (0. ..=0.12).contains(&input.plan_age)
                && (-MAX_ENTRY_BRAKE..=0.).contains(accel)
        });
        let response_ready = self.response.update(
            input,
            active && guard,
            self.propulsion.arm == 0 && cap.is_infinite(),
        );
        if should_stop {
            self.response.reset();
        }
        if profile.turn_brake_guard {
            let available =
                response_ready && self.state == State::Pid && parallax.is_none() && !should_stop;
            cap = cap.min(self.turn_decel.limit(input, available, self.last));
        }
        let mut recovery = 0.;
        // A warning can overlap a pass even after the planner discarded
        // its history. Keep the PID inputs and all stronger braking intact.
        if guard && profile.accel_transitions && profile.lane_change_rise_mps3 > 0. {
            recovery = self.brake_recovery.update(
                input,
                self.last,
                active && self.state == State::Pid && !should_stop && parallax.is_none(),
                response_ready,
            );
            let cs = &input.car;
            self.propulsion.fcw_cap = if active && plan.fcw {
                Some(0.)
            } else if active && !cs.gas && !cs.brake && !cs.standstill && !should_stop {
                self.propulsion
                    .fcw_cap
                    .map(|value| value + profile.lane_change_rise_mps3 * 0.01)
                    .filter(|value| *value < limits[1])
            } else {
                None
            };
            if let Some(limit) = self.propulsion.fcw_cap {
                cap = cap.min(limit);
            }
        }
        self.smooth_lead = false;
        if active
            && parallax.is_none()
            && matches!(previous, State::Pid | State::Stopping)
            && matches!(self.state, State::Pid | State::Stopping)
        {
            if let Some([target, jerk]) = smooth_target(input) {
                self.reset();
                self.smooth_lead = true;
                let jerk = if held && cap.is_finite() {
                    jerk.min(0.)
                } else {
                    jerk
                };
                let output = entry.map_or(target, |accel| minimum(target, accel));
                return Ok([limit_accel(output, limits, &mut self.last), target, jerk]);
            }
        }
        let mut output = match self.state {
            State::Off => {
                self.reset();
                0.
            }
            State::Stopping => {
                let mut output = if input.car.soft_hold {
                    config.stop_accel
                } else if previous == State::Off && input.car.standstill {
                    // Re-engaging directly while stationary (e.g. buttonEnable after softHold
                    // cleared) starts at holding deceleration instead of ramping down from 0.0.
                    minimum(self.last, self.stopping_accel)
                } else {
                    self.last
                };
                if output > self.stopping_accel {
                    output = minimum(output, 0.) - config.stop_rate * 0.01;
                }
                self.reset();
                output
            }
            State::Starting => {
                self.reset();
                config.start_accel
            }
            State::Pid => {
                let relief = if parallax.is_some_and(|a| !a.decel_only())
                    || should_stop
                    || !a_target.is_finite()
                    || !v_target.is_finite()
                {
                    0.
                } else {
                    eligible_relief(config.openpilot_long, input, limits[1])
                };
                if relief == 0. {
                    self.correction = 0.;
                }
                let error = if config.brand == "toyota" {
                    a_target - input.car.accel
                } else {
                    let error = v_target - input.car.speed;
                    if response_ready {
                        self.response.error(input, error)
                    } else {
                        error
                    }
                };
                let mut step = Step::new(error, input.car.speed, a_target);
                let previous = self.pid.i;
                let mut output = self.pid.update(step)?;
                if recovery > 0. {
                    cap = cap.min(brake_recovery::limit(
                        recovery,
                        a_target,
                        v_target - input.car.speed,
                        output,
                    ));
                }
                if output > cap {
                    self.pid.i = previous.min(0.);
                }
                if relief > 0. && output < 0. {
                    self.pid.i = previous;
                    step.freeze = true;
                    output = self.pid.update(step)?;
                    self.correction =
                        minimum(-output * minimum(1., relief), self.correction + 0.5 * 0.01);
                    output = minimum(0., output + self.correction);
                } else {
                    self.correction = 0.;
                }
                output
            }
        };
        let lead = &input.radar.lead;
        if config.brand == "hyundai"
            && !ray_pedal_control(config)
            && self.recent_gas_time > 0.
            && self.state == State::Pid
            && output > 0.
            && !input.car.gas
            && input.car.speed > 0.3
            && input.car.speed < 3.
            && lead.status
            && lead.radar
            && lead.distance > 0.
            && lead.distance < 8.
            && lead.relative_speed < -0.2
        {
            output = 0.;
        }
        if let Some(accel) = entry {
            output = minimum(output, accel);
        }
        self.parallax_trim = if active
            && self.state == State::Pid
            && !should_stop
            && (0. ..=0.2).contains(&input.plan_age)
        {
            parallax.map_or(0., |a| a.brake_trim(self.parallax_trim, output))
        } else {
            0.
        };
        let accel = limit_accel(output - self.parallax_trim, limits, &mut self.last);
        let complete = accel.is_finite() && a_target.is_finite() && plan.jerk.is_finite();
        if cap.is_finite() && (complete || self.propulsion.fcw_cap.is_some()) {
            // Keep malformed fields visible to sanitize::apply without letting
            // one bad field (e.g. jerk) bypass a collision warning on the others.
            let jerk = if plan.jerk.is_finite() && (held || accel.max(a_target) > cap) {
                plan.jerk.min(0.)
            } else {
                plan.jerk
            };
            let limited = |v: f64| if v.is_finite() { v.min(cap) } else { v };
            let accel = limited(accel);
            if accel.is_finite() {
                self.last = accel;
            }
            return Ok([accel, limited(a_target), jerk]);
        }
        Ok([accel, a_target, plan.jerk])
    }
}

// Propulsion caps only limit positive requests. Gas-release and queue guards
// require the propulsion guard profile; the lane-change curve cap applies to all vehicles. All counters
// use DT_CTRL.
#[derive(Default)]
struct Propulsion {
    fcw_cap: Option<f64>,
    arm: u8,
    clear: u8,
    blocked: bool,
    queue: u8,
    curve: u8,
}
impl Propulsion {
    #[cfg(test)]
    fn limit(&mut self, active: bool, s: &Inputs, last: f64) -> (f64, bool) {
        self.limit_for(true, active, s, last)
    }

    fn limit_for(&mut self, guard: bool, active: bool, s: &Inputs, last: f64) -> (f64, bool) {
        let (mut cap, held) = if guard {
            self.propulsion_guards(active, s, last)
        } else {
            (f64::INFINITY, false)
        };
        cap = cap.min(self.curve_cap(active, s));
        (cap, held)
    }

    fn propulsion_guards(&mut self, active: bool, s: &Inputs, last: f64) -> (f64, bool) {
        let cs = &s.car;
        let l = &s.radar.lead;
        let v = cs.speed;
        let d = l.distance;
        let rel = l.relative_speed;
        let measured =
            s.radar_current && l.status && l.path.abs() <= 1.2 && d.is_finite() && rel.is_finite();
        let armed = self.arm != 0;
        self.arm = self.arm.saturating_sub(1);
        if cs.brake || cs.gas {
            self.arm = if cs.gas && !cs.brake { 50 } else { 0 };
        }
        if cs.brake || cs.gas || !active || v < 8.3 {
            self.clear = 0;
            self.blocked = false;
        } else if armed || self.blocked {
            let headway = if self.blocked { 0.65 } else { 0.50 };
            let close = d <= (v * headway).max(6.) && (d <= 6. || rel < 1.);
            let closing = l.radar && rel <= -2. && d <= 3. * v && d + rel * 4.5 <= v;
            if measured && (l.radar || l.probability >= 0.9) && d > 0. && (close || closing) {
                self.blocked = true;
                self.clear = 0;
            } else if self.blocked {
                self.clear += 1;
                self.blocked = self.clear < 25;
            }
        }
        if active
            && !cs.brake
            && !cs.gas
            && measured
            && v >= 12.
            && (40.0..=150.).contains(&d)
            && rel >= -v - 3.
            && rel <= -0.45 * v
            && d <= -14. * rel
            && (l.radar || l.probability >= if self.queue > 0 { 0.50 } else { 0.60 })
        {
            self.queue = (self.queue + 1).min(25);
        } else {
            self.queue = 0;
        }
        let cap = if self.blocked {
            0.
        } else if self.queue == 25 {
            (last - 0.01).max(0.)
        } else {
            f64::INFINITY
        };
        (cap, self.blocked)
    }

    fn curve_cap(&mut self, active: bool, s: &Inputs) -> f64 {
        let cs = &s.car;
        if !active {
            self.curve = 0;
        } else if s.model.lane_change && s.model_checks {
            self.curve = LANE_HOLD_FRAMES;
        }
        if active && self.curve > 0 {
            if !s.model.lane_change || !s.model_checks {
                self.curve -= 1;
            }
            let curve = ev4_transition::curve_kph(s);
            if curve.is_finite() {
                let ratio = if cs.cluster_ratio > 0.5 && cs.cluster_ratio < 1. {
                    cs.cluster_ratio
                } else {
                    1.
                };
                return (curve * (1. / 3.6) * ratio - cs.speed).max(0.);
            }
        }
        f64::INFINITY
    }
}

fn smooth_target(input: &Inputs) -> Option<[f64; 2]> {
    let car = &input.car;
    let [target, jerk] = input.longitudinal.smooth_lead?;
    (input.stop_object_inputs
        && (0.0..=0.15).contains(&input.plan_age)
        && !input.longitudinal.fcw
        && !car.soft_hold
        && !car.brake
        && !car.gas
        && !car.standstill
        && car.can_valid
        && !car.can_timeout
        && !car.paddle_pause
        && (-2.0..=0.).contains(&target)
        && jerk.is_finite())
    .then_some([target, jerk])
}
fn limit_accel(output: f64, limits: [f64; 2], last: &mut f64) -> f64 {
    let accel = clip(output, limits[0], limits[1]);
    // Keep the offending value for sanitize::apply, but seed Stopping
    // with the zero that the sanitizer actually sends on a bad frame.
    let valid = (accel as f32).is_finite();
    *last = if valid { accel } else { 0. };
    accel
}

fn eligible_relief(openpilot_long: bool, input: &Inputs, upper: f64) -> f64 {
    let p = &input.longitudinal;
    let cs = &input.car;
    let radar = &input.radar;
    if p.coast_target > 0.
        && p.coast_percent > 0
        && openpilot_long
        && input.stop_object_inputs
        && input.model_checks
        && cs.can_valid
        && !cs.can_timeout
        && !input.vehicle_fault
        && (0. ..=0.2).contains(&input.plan_age)
        && !p.has_lead
        && p.cruise_source
        && !p.fcw
        && !p.stop
        && !cs.brake
        && !cs.gas
        && !cs.carrot_cruise
        && (p.cruise_target - cs.cruise).abs() < 0.001
        && !cs.cruise_standstill
        && !radar.lead.status
        && !radar.lead_two
        && !radar.cut_in
        && cs.accel.is_finite()
        && p.acceleration.is_finite()
        && p.speed.is_finite()
        && upper >= 0.
    {
        relief(cs.speed, p.coast_target, f64::from(p.coast_percent))
    } else {
        0.
    }
}
pub fn relief(speed: f64, target: f64, percent: f64) -> f64 {
    if !(speed.is_finite()
        && target.is_finite()
        && percent.is_finite()
        && target > 10. / 3.6
        && percent > 0.
        && percent <= 10.)
    {
        return 0.;
    }
    let progress = (speed - target) / (target * percent / 100.);
    fn smooth(x: f64) -> f64 {
        let x = clip(x, 0., 1.);
        x * x * (3. - 2. * x)
    }
    smooth(progress / 0.1) * (1. - smooth((progress - 0.6) / 0.4))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(feature = "native")]
    #[test]
    fn paddle_pause_resets_pid_and_stopping_history_until_release() {
        use openpilot_cereal::car_capnp::car_params;
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_car_fingerprint("KIA_EV4");
        let config = Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let mut input = Inputs::default();
        let tmp = tempfile::tempdir().unwrap();
        let mut params = openpilot_params::Params::open(tmp.path(), "d").unwrap();
        let mut control = Longitudinal::new(&config, &mut params).unwrap();
        input.car.speed = 10.;
        input.longitudinal.speed = 11.;
        input.longitudinal.acceleration = 0.5;
        let mut step = |control: &mut Longitudinal, paused, enabled| {
            input.car.paddle_pause = paused;
            control
                .update(&config, &mut params, enabled, &input, [-3., 2.])
                .unwrap()[0]
        };
        assert!(step(&mut control, false, true) > 0.);
        control.pid.i = 0.2;
        control.correction = 0.1;
        for _ in 0..30 {
            assert_eq!(step(&mut control, true, true), 0.);
            assert_eq!(control.state, State::Off);
            assert_eq!(
                (control.last, control.pid.i, control.correction),
                (0., 0., 0.)
            );
        }
        assert_eq!(step(&mut control, false, false), 0.);
        assert!(step(&mut control, false, true) > 0.);
    }

    #[test]
    fn stopping_history_tracks_the_sanitized_command() {
        let limits = [-2., 1.];
        let mut last = 0.;
        assert_eq!(limit_accel(2., limits, &mut last), 1.);
        assert_eq!(last, 1.);
        assert!(limit_accel(f64::NAN, limits, &mut last).is_nan());
        assert_eq!(last, 0.);
        assert_eq!(limit_accel(-3., limits, &mut last), -2.);
        assert_eq!(last, -2.);
    }

    #[test]
    fn tuning_reuses_buffers_and_keeps_the_previous_set_on_a_bad_value() {
        let mut gains = Gains::constants(1., 0., 1.);
        let buffers = (gains.p.y.as_ptr(), gains.i.y.as_ptr());
        apply_tuning(&mut gains, 2., 0.1, 0.9);
        assert_eq!(buffers, (gains.p.y.as_ptr(), gains.i.y.as_ptr()));
        for [p, i, f] in [
            [f64::NAN, 1., 0.],
            [3., f64::INFINITY, 0.],
            [3., 1., f64::NEG_INFINITY],
        ] {
            apply_tuning(&mut gains, p, i, f);
            assert_eq!(gains.p.y, [2.]);
            assert_eq!(gains.i.y, [0.1]);
            assert_eq!(gains.f, 0.9);
        }
    }

    #[test]
    fn coasting_needs_current_clear_radar_and_a_matching_plan() {
        let mut input = Inputs::default();
        input.stop_object_inputs = true;
        input.model_checks = true;
        input.car.can_valid = true;
        input.car.speed = 21.;
        input.car.cruise = 72.;
        input.longitudinal.cruise_target = 72.;
        input.longitudinal.cruise_source = true;
        input.longitudinal.coast_target = 20.;
        input.longitudinal.coast_percent = 10;
        assert!(eligible_relief(true, &input, 1.) > 0.);
        input.stop_object_inputs = false;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.stop_object_inputs = true;
        input.longitudinal.has_lead = true;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.longitudinal.has_lead = false;
        input.car.can_timeout = true;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.car.can_timeout = false;
        input.model_checks = false;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.model_checks = true;
        assert!(eligible_relief(true, &input, 1.) > 0.);
    }

    struct StubParams {
        kp: f64,
        ki: f64,
        kf: f64,
    }

    impl Parameters for StubParams {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            Ok(0)
        }
        fn float(&mut self, key: &'static str) -> Result<f64, Error> {
            Ok(match key {
                "StoppingAccel" => -50.,
                "LongTuningKpV" => self.kp,
                "LongTuningKiV" => self.ki,
                "LongTuningKf" => self.kf,
                _ => 0.,
            })
        }
        fn boolean(&mut self, _: &'static str) -> Result<bool, Error> {
            Ok(false)
        }
        fn string(&mut self, _: &'static str) -> Result<Option<String>, Error> {
            Ok(None)
        }
        fn put_integer(&mut self, _: &'static str, _: i32) -> Result<(), Error> {
            Ok(())
        }
        fn put_boolean(&mut self, _: &'static str, _: bool) -> Result<(), Error> {
            Ok(())
        }
    }

    fn make_config(brand: &str, fingerprint: &str, openpilot_long: bool) -> Config {
        use openpilot_cereal::car_capnp::car_params;
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand(brand);
        cp.set_car_fingerprint(fingerprint);
        cp.set_openpilot_longitudinal_control(openpilot_long);
        let mut long = cp.init_longitudinal_tuning();
        long.reborrow().init_kp_b_p(1).set(0, 0.);
        long.reborrow().init_kp_v(1).set(0, 2.5);
        long.reborrow().init_ki_b_p(1).set(0, 0.);
        long.reborrow().init_ki_v(1).set(0, 0.5);
        long.set_kf(0.5);
        Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap()
    }

    #[test]
    fn communication_recovery_only_damps_excess_propulsion() {
        for (name, expected) in [("KIA_EV4", 1.275), ("GENESIS_GV80", 1.8)] {
            let config = make_config("hyundai", name, true);
            let mut params = StubParams {
                kp: 0.,
                ki: 0.,
                kf: 0.,
            };
            let mut control = Longitudinal::new(&config, &mut params).unwrap();
            let mut s = Inputs::default();
            s.transition.motion_valid = true;
            s.selfdrive.current = true;
            s.selfdrive.enabled = true;
            s.selfdrive.active = true;
            s.selfdrive.alert_type = "commIssue/softDisable".into();
            s.car.can_valid = true;
            s.car.drive = true;
            s.car.speed = 18.;
            s.car.accel = -0.7;
            s.longitudinal.cruise_source = true;
            s.longitudinal.cruise_target = 90.;
            let mut tick = |t: u64, force, target, speed, fcw| {
                s.now = t as f64 / 1000.;
                s.times.car = t * 1_000_000;
                s.times.selfdrive = s.times.car;
                s.selfdrive.soft_disabling = force;
                s.radar_current = !force;
                s.transition.current = !force;
                s.longitudinal.acceleration = target;
                s.longitudinal.speed = speed;
                s.longitudinal.fcw = fcw;
                control
                    .update(&config, &mut params, true, &s, [-3., 2.])
                    .unwrap()
            };
            for t in (1000..1350).step_by(10) {
                assert_eq!(tick(t, true, -0.7, 18., false)[0], -0.7);
            }
            let out = tick(1350, false, 0.8, 19., false);
            assert!((out[0] - expected).abs() < 1e-7);
            assert_eq!(out[1], 0.8);
            assert_eq!(tick(1360, false, -1., 17.5, false)[0], -1.5);
            assert_eq!(
                tick(1370, false, 0.8, 19., true)[0],
                if name == "KIA_EV4" { 0. } else { 1.8 }
            );
        }
    }

    #[test]
    fn collision_warning_caps_positive_output_without_rewriting_pid_error_or_braking() {
        for (car, guarded) in [("KIA_EV4", true), ("GENESIS_GV80", false)] {
            let config = make_config("hyundai", car, true);
            let mut params = StubParams {
                kp: 0.,
                ki: 0.,
                kf: 0.,
            };
            let mut control = Longitudinal::new(&config, &mut params).unwrap();
            let mut input = turn_decel::approach();
            input.transition.current = false;
            input.model.lane_change = true;
            input.longitudinal.fcw = true;
            input.longitudinal.acceleration = 0.95;
            input.longitudinal.speed = input.car.speed + 0.05;
            let mut tick = |s: &Inputs, active| {
                control
                    .update(&config, &mut params, active, s, [-3., 2.])
                    .unwrap()
            };
            let initial = tick(&input, true);
            if !guarded {
                assert!((initial[0] - 1.).abs() < 1e-6);
                assert_eq!(initial[1], 0.95);
                continue;
            }
            assert_eq!(initial, [0.; 3]);
            for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                input.longitudinal.jerk = invalid;
                let [accel, target, jerk] = tick(&input, true);
                assert_eq!([accel, target], [0., 0.]);
                assert!(!jerk.is_finite());
            }
            input.longitudinal.jerk = 0.35;
            input.longitudinal.speed = input.car.speed - 1.2;
            let braking = tick(&input, true);
            assert!((braking[0] + 0.25).abs() < 1e-6);
            assert_eq!(&braking[1..], &[0., 0.]);
            input.longitudinal.speed = input.car.speed;
            input.longitudinal.acceleration = -2.5;
            assert_eq!(tick(&input, true)[0], -2.5);
            input.longitudinal.fcw = false;
            input.longitudinal.acceleration = 0.95;
            for n in 1..=50 {
                let released = tick(&input, true);
                assert!((released[0] - f64::from(n) * 0.009).abs() < 1e-6);
                assert_eq!(released[1], released[0]);
                assert_eq!(released[2], 0.);
            }
            input.longitudinal.fcw = true;
            assert_eq!(tick(&input, true), [0.; 3]);
            input.longitudinal.fcw = false;
            tick(&input, false);
            assert_eq!(tick(&input, true)[0], 0.95);
        }
    }

    #[test]
    fn a_recent_turn_stop_limits_propulsion_only_for_registered_vehicles() {
        for (fingerprint, guarded) in [("KIA_EV4", true), ("GENESIS_GV80", false)] {
            let config = make_config("hyundai", fingerprint, true);
            let mut params = StubParams {
                kp: 0.,
                ki: 0.,
                kf: 0.,
            };
            let mut control = Longitudinal::new(&config, &mut params).unwrap();
            let mut input = turn_decel::approach();
            let mut step = |s: &mut Inputs, n: usize| {
                let mut result = [0.; 3];
                for _ in 0..n {
                    s.now += 0.01;
                    s.times.car = (s.now * 1e9).round() as u64;
                    s.times.nav = s.times.car;
                    result = control
                        .update(&config, &mut params, true, s, [-3., 2.])
                        .unwrap();
                }
                result
            };
            assert_eq!(step(&mut input, 25)[0], -0.5);
            input.longitudinal.x_state = 2;
            input.longitudinal.traffic_state = 2;
            input.longitudinal.acceleration = -0.122;
            input.longitudinal.speed = 5.413;
            let [a, target, jerk] = step(&mut input, 78);
            assert!((a - if guarded { 0. } else { 0.135 }).abs() < 1e-6);
            assert_eq!(target, -0.122);
            assert_eq!(jerk, if guarded { 0. } else { 0.35 });
            input.longitudinal.acceleration = 0.08;
            let a = step(&mut input, 44)[0];
            assert!((a - if guarded { 0. } else { 0.337 }).abs() < 1e-6);
            input.longitudinal.acceleration = -2.5;
            input.longitudinal.speed = input.car.speed;
            assert_eq!(step(&mut input, 1)[0], -2.5);
            input.longitudinal.signal_observation_color = 2;
            input.longitudinal.acceleration = 0.5;
            assert_eq!(step(&mut input, 1)[0], 0.5);
        }
    }

    #[test]
    fn toyota_initializes_feedforward_only_gains_and_ignores_tuning_refresh() {
        let config = make_config("toyota", "TOYOTA_RAV4_TSS2", true);
        let mut params = StubParams {
            kp: 150.,
            ki: 300.,
            kf: 80.,
        };
        let mut control = Longitudinal::new(&config, &mut params).unwrap();
        assert_eq!(control.pid.gains.p.y, [0.]);
        assert_eq!(control.pid.gains.i.y, [0.]);
        assert_eq!(control.pid.gains.f, 1.);

        let mut input = Inputs::default();
        input.car.speed = 15.;
        input.car.accel = -0.4;
        input.longitudinal.acceleration = 0.6;
        input.longitudinal.speed = 16.;
        // Run past reads == 10 so refresh_tuning executes.
        for _ in 0..12 {
            let [accel, target, _] = control
                .update(&config, &mut params, true, &input, [-3., 2.])
                .unwrap();
            assert!((accel - 0.6).abs() < 1e-12);
            assert_eq!(target, 0.6);
        }
        assert_eq!(control.pid.gains.p.y, [0.]);
        assert_eq!(control.pid.gains.i.y, [0.]);
        assert_eq!(control.pid.gains.f, 1.);
    }

    #[test]
    fn lane_change_curve_propulsion_cap_applies_to_non_ev4_without_ev4_guards() {
        let mut params = StubParams {
            kp: 100.,
            ki: 0.,
            kf: 100.,
        };
        let non_ev4 = make_config("hyundai", "KIA_K8_HEV_1ST_GEN", true);
        let ev4 = make_config("hyundai", "KIA_EV4", true);

        // 1. Lane-change curve cap applies to non-EV4 vehicles too.
        let mut k8 = Longitudinal::new(&non_ev4, &mut params).unwrap();
        let mut s = Inputs::default();
        s.car.speed = 20.;
        s.longitudinal.speed = 22.;
        s.longitudinal.acceleration = 1.0;
        s.longitudinal.jerk = 0.5;
        s.model_checks = true;
        s.model.lane_change = true;
        s.carrot_fresh = true;
        s.carrot.desired_source = "vturn".into();
        s.carrot.desired = 72.; // 20.0 m/s -> cap == 0.0
        let [accel, target, jerk] = k8.update(&non_ev4, &mut params, true, &s, [-3., 2.]).unwrap();
        assert_eq!(accel, 0.);
        assert_eq!(target, 0.);
        assert_eq!(jerk, 0.);
        // Post-lane-change hold stays active for 150 ticks on non-EV4.
        s.model.lane_change = false;
        let [accel, target, jerk] = k8.update(&non_ev4, &mut params, true, &s, [-3., 2.]).unwrap();
        assert_eq!((accel, target, jerk), (0., 0., 0.));

        // 2. EV4-only gas-release lead guard stays strictly on EV4.
        let mut k8_guard = Longitudinal::new(&non_ev4, &mut params).unwrap();
        let mut ev4_guard = Longitudinal::new(&ev4, &mut params).unwrap();
        let mut g = Inputs::default();
        g.car.speed = 15.;
        g.longitudinal.speed = 16.;
        g.longitudinal.acceleration = 0.8;
        g.radar_current = true;
        g.radar.lead.status = true;
        g.radar.lead.radar = true;
        g.radar.lead.distance = 5.;
        g.car.gas = true;
        let _ = k8_guard.update(&non_ev4, &mut params, true, &g, [-3., 2.]).unwrap();
        let _ = ev4_guard.update(&ev4, &mut params, true, &g, [-3., 2.]).unwrap();
        g.car.gas = false;
        let k8_out = k8_guard.update(&non_ev4, &mut params, true, &g, [-3., 2.]).unwrap();
        let ev4_out = ev4_guard.update(&ev4, &mut params, true, &g, [-3., 2.]).unwrap();
        assert!(k8_out[0] > 0.);
        assert_eq!(ev4_out[0], 0.);
    }

    fn entry_step(
        control: &mut Longitudinal,
        config: &Config,
        input: &Inputs,
        entry: Option<f64>,
    ) -> f64 {
        let mut params = StubParams {
            kp: 100.,
            ki: 0.,
            kf: 100.,
        };
        let handover = Handover {
            parallax: None,
            entry,
        };
        control
            .update_with_handover(config, &mut params, true, input, [-3.5, 2.], handover)
            .unwrap()[0]
    }

    fn entry_setup() -> (Config, Longitudinal, Inputs) {
        let config = make_config("hyundai", "KIA_K8_HEV_1ST_GEN", true);
        let mut params = StubParams {
            kp: 100.,
            ki: 0.,
            kf: 100.,
        };
        let control = Longitudinal::new(&config, &mut params).unwrap();
        let mut input = Inputs::default();
        input.car.speed = 2.;
        input.longitudinal.speed = 2.5;
        input.longitudinal.acceleration = 0.5;
        input.radar.lead.status = true;
        input.radar.lead.radar = true;
        input.radar.lead.distance = 6.;
        input.plan_age = 0.;
        (config, control, input)
    }

    #[test]
    fn pedal_reentry_holds_propulsion_toward_a_closing_near_lead_for_one_second() {
        for (closing, held) in [(-0.5, true), (-0.1, false)] {
            let (config, mut control, mut input) = entry_setup();
            input.radar.lead.relative_speed = closing;
            input.car.gas = true;
            entry_step(&mut control, &config, &input, None);
            input.car.gas = false;
            for tick in 0..99 {
                let output = entry_step(&mut control, &config, &input, None);
                assert_eq!(output == 0., held, "tick {tick}: {output}");
            }
            // The one-second window ends even with the same lead.
            for _ in 0..2 {
                entry_step(&mut control, &config, &input, None);
            }
            assert!(entry_step(&mut control, &config, &input, None) > 0.);
        }
    }

    #[test]
    fn lead_preview_replaces_propulsion_but_never_softens_braking() {
        let (config, mut control, mut input) = entry_setup();
        assert!(entry_step(&mut control, &config, &input, None) > 0.);
        assert_eq!(entry_step(&mut control, &config, &input, Some(-0.3)), -0.3);
        input.plan_age = 0.13;
        assert!(entry_step(&mut control, &config, &input, Some(-0.3)) > 0.);
        input.plan_age = 0.;
        // Out-of-range or non-finite requests are ignored.
        for entry in [0.1, -MAX_ENTRY_BRAKE - 0.01, f64::NAN] {
            assert!(entry_step(&mut control, &config, &input, Some(entry)) > 0.);
        }
        input.car.gas = true;
        assert!(entry_step(&mut control, &config, &input, Some(-0.3)) > 0.);
        input.car.gas = false;
        input.radar.lead.status = false;
        input.longitudinal.acceleration = -2.;
        input.longitudinal.speed = 1.;
        let plan = entry_step(&mut control, &config, &input, None);
        assert!(plan < -0.3);
        let with_entry = entry_step(&mut control, &config, &input, Some(-0.3));
        assert!((with_entry - plan).abs() < 0.01, "{with_entry} {plan}");
    }
}

#[cfg(test)]
mod ev4_tests {
    use super::*;
    #[test]
    fn guard_arms_only_after_pedal_and_releases_with_hysteresis() {
        let mut s = Inputs::default();
        let mut g = Propulsion::default();
        s.car.speed = 15.;
        s.radar_current = true;
        s.radar.lead.status = true;
        s.radar.lead.radar = true;
        s.radar.lead.distance = 5.;
        assert!(!g.limit(true, &s, 1.).1);
        s.car.gas = true;
        assert!(!g.limit(true, &s, 1.).1);
        s.car.gas = false;
        assert_eq!(g.limit(true, &s, 1.), (0., true));
        s.radar_current = false;
        for _ in 0..24 {
            assert_eq!(g.limit(true, &s, 1.), (0., true));
        }
        assert_eq!(g.limit(true, &s, 1.), (f64::INFINITY, false));
    }
    #[test]
    fn queue_requires_confirmed_fast_closure() {
        let mut s = Inputs::default();
        let mut g = Propulsion::default();
        s.car.speed = 20.;
        s.radar_current = true;
        s.radar.lead.status = true;
        s.radar.lead.radar = true;
        s.radar.lead.distance = 90.;
        s.radar.lead.relative_speed = -10.;
        for _ in 0..24 {
            assert!(g.limit(true, &s, 1.).0.is_infinite());
        }
        assert_eq!(g.limit(true, &s, 1.).0, 0.99);
        assert_eq!(g.limit(true, &s, -0.5).0, 0.);
        s.radar_current = false;
        assert!(g.limit(true, &s, 1.).0.is_infinite());
    }
    #[test]
    fn cap_expires_and_does_not_accept_other_sources() {
        let mut s = Inputs::default();
        let mut g = Propulsion::default();
        s.car.speed = 20.;
        s.carrot_fresh = true;
        s.carrot.desired = 72.;
        s.model_checks = true;
        s.model.lane_change = true;
        assert!(g.limit(true, &s, 1.).0.is_infinite());
        s.model.lane_change = false;
        s.carrot.desired_source = "route".into();
        for _ in 0..150 {
            assert_eq!(g.limit(true, &s, 1.).0, 0.);
        }
        assert!(g.limit(true, &s, 1.).0.is_infinite());
    }
    // Identical car/plan input at a vturn speed update. The preceding 49
    // km/h sample and new 50 km/h sample give distinct caps for one tick.
    #[test]
    fn ev4_vturn_change_uses_the_selected_navigation_receipt() {
        let mut s = Inputs::default();
        s.car.speed = 12.416522026062012;
        s.car.cluster_ratio = 0.9489535689353943;
        s.model_checks = true;
        s.model.lane_change = true;
        s.carrot_fresh = true;
        s.carrot.desired_source = "vturn".into();
        let mut g = Propulsion::default();
        s.carrot.desired = 49.;
        let earlier = g.limit(true, &s, 1.).0;
        s.carrot.desired = 50.;
        let latest = g.limit(true, &s, 1.).0;
        assert_eq!(earlier as f32, 0.49979043);
        assert_eq!(latest as f32, 0.76338863);
        assert!((latest - earlier - s.car.cluster_ratio / 3.6).abs() < 1e-12);
    }

    #[test]
    fn lead_stop_requires_valid_recent_input_and_rejects_override() {
        let mut s = Inputs::default();
        s.car.can_valid = true;
        s.stop_object_inputs = true;
        s.longitudinal.smooth_lead = Some([-0.6, 0.4]);
        s.plan_age = 0.15;
        assert!(smooth_target(&s).is_some());
        s.plan_age = 0.16;
        assert!(smooth_target(&s).is_none());
        s.plan_age = 0.;
        s.car.gas = true;
        assert!(smooth_target(&s).is_none());
        s.car.gas = false;
        s.longitudinal.fcw = true;
        assert!(smooth_target(&s).is_none());
    }

    #[cfg(feature = "native")]
    #[test]
    fn smooth_lead_stop_honors_plan_for_k8_and_ev4_without_param_reread() {
        use openpilot_cereal::car_capnp::car_params;
        for fingerprint in ["KIA_K8_HEV_1ST_GEN", "KIA_EV4"] {
            let mut message = capnp::message::Builder::new_default();
            let mut cp = message.init_root::<car_params::Builder<'_>>();
            cp.set_brand("hyundai");
            cp.set_car_fingerprint(fingerprint);
            cp.set_openpilot_longitudinal_control(true);
            let config =
                Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
            let tmp = tempfile::tempdir().unwrap();
            let mut params = openpilot_params::Params::open(tmp.path(), "d").unwrap();
            let mut control = Longitudinal::new(&config, &mut params).unwrap();

            let mut s = Inputs::default();
            s.car.can_valid = true;
            s.car.speed = 5.;
            s.stop_object_inputs = true;
            s.plan_age = 0.05;
            s.longitudinal.speed = 5.;
            s.longitudinal.acceleration = -1.2;
            s.longitudinal.jerk = -0.5;
            s.longitudinal.smooth_lead = Some([-0.6, 0.4]);

            // First active tick transitions Off -> Pid (previous == Off), so smooth_lead is off.
            let _ = control
                .update(&config, &mut params, true, &s, [-3.5, 2.])
                .unwrap();
            assert_eq!(control.state, State::Pid);
            assert!(!control.smooth_lead);

            // Second active tick (Pid -> Pid) activates smooth_lead directly from plan.
            let out = control
                .update(&config, &mut params, true, &s, [-3.5, 2.])
                .unwrap();
            assert!(control.smooth_lead, "{fingerprint}");
            assert_eq!(out, [-0.6, -0.6, 0.4]);

            // Disengagement clears smooth_lead.
            let _ = control
                .update(&config, &mut params, false, &s, [-3.5, 2.])
                .unwrap();
            assert!(!control.smooth_lead);
        }
    }

    struct RejectParams;
    impl Parameters for RejectParams {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            panic!("unexpected integer read")
        }
        fn float(&mut self, key: &'static str) -> Result<f64, Error> {
            assert_eq!(key, "StoppingAccel");
            Ok(-50.)
        }
        fn boolean(&mut self, _: &'static str) -> Result<bool, Error> {
            panic!("unexpected boolean read")
        }
        fn string(&mut self, _: &'static str) -> Result<Option<String>, Error> {
            panic!("unexpected string read")
        }
        fn put_integer(&mut self, _: &'static str, _: i32) -> Result<(), Error> {
            panic!("unexpected put_integer")
        }
        fn put_boolean(&mut self, _: &'static str, _: bool) -> Result<(), Error> {
            panic!("unexpected put_boolean")
        }
    }

    #[test]
    fn parallax_trims_only_pid_output_and_preserves_coasting() {
        use openpilot_cereal::car_capnp::car_params;
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_openpilot_longitudinal_control(true);
        let config = Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let mut params = RejectParams;
        for section in [4, 5] {
            let mut baseline = Longitudinal::new(&config, &mut params).unwrap();
            let mut assisted = Longitudinal::new(&config, &mut params).unwrap();
            let mut input = Inputs::default();
            input.car.can_valid = true;
            input.car.speed = 21.;
            input.car.cruise = 72.;
            input.longitudinal.cruise_target = 72.;
            input.longitudinal.cruise_source = true;
            input.longitudinal.coast_target = 20.;
            input.longitudinal.coast_percent = 10;
            input.stop_object_inputs = true;
            input.model_checks = true;
            input.plan_age = 0.01;
            input.longitudinal.speed = 21.;
            input.longitudinal.acceleration = -0.5;
            input.longitudinal.jerk = -0.1;
            let action = crate::carrot_cruise::ParallaxAction {
                mode: 3,
                section,
                acceleration: -2.,
                ..Default::default()
            };
            let limits = [-3.5, 2.];
            for tick in 1..=100 {
                let stock = baseline
                    .update(&config, &mut params, true, &input, limits)
                    .unwrap();
                let result = assisted
                    .update_with_parallax(&config, &mut params, true, &input, limits, Some(action))
                    .unwrap();
                let trim = (0.005 * f64::from(tick)).min(0.35);
                assert!((stock[0] - trim - result[0]).abs() < 1e-10);
                assert_eq!(stock[1..], result[1..]);
                assert_eq!(baseline.pid.i, assisted.pid.i);
                assert_eq!(baseline.correction, assisted.correction);
                assert!(assisted.correction > 0.);
            }
            input.longitudinal.coast_percent = 0;
            for (a, age, stop, candidate) in [
                (-0.5, 0.01, false, None),
                (-2.5, 0.01, false, Some(action)),
                (-0.5, 0.21, false, Some(action)),
                (-0.5, 0.01, true, Some(action)),
            ] {
                input.plan_age = age;
                input.longitudinal.stop = stop;
                input.longitudinal.acceleration = a;
                let stock = baseline
                    .update(&config, &mut params, true, &input, limits)
                    .unwrap();
                let result = assisted
                    .update_with_parallax(&config, &mut params, true, &input, limits, candidate)
                    .unwrap();
                assert_eq!(stock, result);
                assert_eq!(assisted.parallax_trim, 0.);
            }
        }
    }

    #[test]
    fn parallax_respects_planner_and_pid_bounds_and_disables_smooth_lead() {
        use openpilot_cereal::car_capnp::car_params;
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_car_fingerprint("KIA_EV4");
        cp.set_openpilot_longitudinal_control(true);
        let config = Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let mut params = RejectParams;
        for (px_accel, expected) in [(-0.7, -0.7), (1.5, 0.2)] {
            let mut control = Longitudinal::new(&config, &mut params).unwrap();
            let mut s = Inputs::default();
            s.car.can_valid = true;
            s.car.speed = 14.;
            s.longitudinal.speed = 14.;
            s.longitudinal.acceleration = 0.2;
            s.longitudinal.stop = false;
            let action = crate::carrot_cruise::ParallaxAction {
                section: 0,
                mode: 1,
                acceleration: px_accel,
                curvature: 0.,
                should_stop: false,
            };
            let [output, target, _] = control
                .update_with_parallax(&config, &mut params, true, &s, [-1., 1.], Some(action))
                .unwrap();
            assert_eq!(target, expected);
            assert!((-1.0..=1.0).contains(&output));
            let [_, fallback_target, _] = control
                .update(&config, &mut params, true, &s, [-1., 1.])
                .unwrap();
            assert_eq!(fallback_target, 0.2);
        }

        // Parallax also disables smooth_lead_stop and honors parallaxShouldStop.
        let mut control = Longitudinal::new(&config, &mut params).unwrap();
        let mut s = Inputs::default();
        s.car.can_valid = true;
        s.car.speed = 5.;
        s.stop_object_inputs = true;
        s.plan_age = 0.05;
        s.longitudinal.speed = 5.;
        s.longitudinal.acceleration = -0.3;
        s.longitudinal.jerk = -0.5;
        s.longitudinal.smooth_lead = Some([-0.6, 0.4]);
        let _ = control
            .update(&config, &mut params, true, &s, [-3.5, 2.])
            .unwrap();
        assert_eq!(control.state, State::Pid);

        let action = crate::carrot_cruise::ParallaxAction {
            section: 0,
            mode: 1,
            acceleration: -1.0,
            curvature: 0.,
            should_stop: false,
        };
        let [_, target, _] = control
            .update_with_parallax(&config, &mut params, true, &s, [-3.5, 2.], Some(action))
            .unwrap();
        assert!(!control.smooth_lead);
        assert_eq!(target, -1.0);

        let stop_action = crate::carrot_cruise::ParallaxAction {
            section: 0,
            mode: 1,
            acceleration: -1.0,
            curvature: 0.,
            should_stop: true,
        };
        let _ = control
            .update_with_parallax(
                &config,
                &mut params,
                true,
                &s,
                [-3.5, 2.],
                Some(stop_action),
            )
            .unwrap();
        assert_eq!(control.state, State::Stopping);
    }

    #[cfg(feature = "native")]
    #[test]
    fn reengaging_at_standstill_seeds_holding_deceleration() {
        use openpilot_cereal::car_capnp::car_params;
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_car_fingerprint("KIA_EV4");
        cp.set_openpilot_longitudinal_control(true);
        cp.set_stop_accel(-2.0);
        cp.set_stopping_decel_rate(0.8);
        cp.set_v_ego_starting(0.5);
        let config = Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let tmp = tempfile::tempdir().unwrap();
        let mut params = openpilot_params::Params::open(tmp.path(), "d").unwrap();
        params.put("StoppingAccel", b"-50").unwrap();

        // Standstill off -> stopping without softHold starts at stopping_accel (-0.5).
        let mut control = Longitudinal::new(&config, &mut params).unwrap();
        let mut s = Inputs::default();
        s.car.standstill = true;
        s.longitudinal.stop = true;
        let [output, _, _] = control
            .update(&config, &mut params, true, &s, [-3.5, 2.])
            .unwrap();
        assert_eq!(control.state, State::Stopping);
        assert!((output - -0.5).abs() < 1e-9);

        // Moving off -> stopping keeps the existing ramp from 0.0.
        let mut moving = Longitudinal::new(&config, &mut params).unwrap();
        s.car.standstill = false;
        s.car.speed = 0.1;
        let [output_moving, _, _] = moving
            .update(&config, &mut params, true, &s, [-3.5, 2.])
            .unwrap();
        assert_eq!(moving.state, State::Stopping);
        assert!((output_moving - -0.008).abs() < 1e-9);

        // Active softHold still takes priority with stop_accel (-2.0).
        let mut soft = Longitudinal::new(&config, &mut params).unwrap();
        s.car.standstill = true;
        s.car.speed = 0.;
        s.car.soft_hold = true;
        let [output_soft, _, _] = soft
            .update(&config, &mut params, true, &s, [-3.5, 2.])
            .unwrap();
        assert_eq!(soft.state, State::Stopping);
        assert!((output_soft - -2.0).abs() < 1e-9);
    }
}
