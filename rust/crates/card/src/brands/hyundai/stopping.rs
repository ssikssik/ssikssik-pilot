//! Pinned Hyundai CAN-FD zero-aReq stopping sequence, without release/retry.
//!
//! Normally zero aReq at StopReq. EV4 final taper can carry braking across
//! entry, reinforce confirmed two-wheel reverse motion, and unwind only the
//! residual EV4 handoff braking at `SCC_STOP_JERK_UPPER` on departure.
use super::canfd_signals::{Ev4StopMotion, EV4_STOP_MAX_AGE_NS};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;

pub const DT: f64 = 0.02;
pub const ENTRY_SPEED: f64 = 0.1;
pub const STOP_SPEED: f64 = 0.05;
pub const MOVING_SPEED: f64 = 0.10;
pub const STOP_CONFIRM_TIME: f64 = 0.2;
pub const APPROACH_ACCEL: f64 = -0.5;
pub const STOP_LOWER_BAND: f64 = 0.20;
pub const FINAL_TAPER_SPEED: f64 = 0.8;
pub const FINAL_TAPER_ACCEL: f64 = -0.15;
pub const FINAL_TAPER_MAX_RATE: f64 = 1.0;
pub const FINAL_TAPER_MAX_TIME: f64 = 3.0;
pub const FINAL_TAPER_TRACKING_TAU: f64 = 0.5;
pub const FINAL_TAPER_TRACKING_MIN: f64 = 0.3;
pub const FINAL_TAPER_TRACKING_MAX: f64 = 1.2;
pub const FINAL_TAPER_URGENT_ACCEL: f64 = -1.0;
pub const EV4_STOP_RELEASE_RATE: f64 = 0.5;
pub const EV4_BRAKE_HANDOVER_SPEED: f64 = 0.3;
const EV4_REBUILD_TIME: f64 = 1.0;
const CREEP_WINDOW_NS: u64 = 400_000_000;
// About two wheel-speed counts per observation window.
const CREEP_DECEL: f64 = 0.05;
// After StopReq require less than one wheel-speed count over 400 ms.
const CREEP_STOP_DECEL: f64 = 0.02;
const CREEP_BUILD_RATE: f64 = 0.10;
const CREEP_BRAKE_MAX: f64 = 0.20;
pub const SCC_ACCEL_RESOLUTION: f64 = 0.01;
pub const SCC_STOP_JERK_UPPER: f64 = 2.0;

#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum StopPhase {
    #[default]
    Idle,
    Approach,
    Request,
    Held,
}

impl StopPhase {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Approach => "approach",
            Self::Request => "request",
            Self::Held => "held",
        }
    }
}

#[derive(Clone, Copy, Deserialize, Serialize)]
pub struct StopInput {
    pub active: bool,
    pub requested: bool,
    pub speed: f64,
    pub held: bool,
    pub accel: f64,
    pub previous_value: f64,
    pub jerk_u: f64,
    pub jerk_l: f64,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct StopCommand {
    pub stop_req: u8,
    pub raw: f64,
    pub value: f64,
    pub lower: f64,
    #[serde(default)]
    pub jerk_upper: Option<f64>,
}

#[derive(Debug, Default)]
pub struct CreepBrake {
    last: u64,
    start: u64,
    speed: f64,
    entered: bool,
    weak: bool,
    extra: f64,
}

impl CreepBrake {
    fn observe(&mut self, stamp: u64, speed: f64, a_ego: f64, accel: f64) -> f64 {
        // Repeated wheel samples never earn authority. Both the speed trend
        // and measured acceleration must indicate insufficient braking.
        let dt = (((stamp - self.last) as f64) * 1e-9).min(2. * DT);
        self.last = stamp;
        if speed <= STOP_SPEED || a_ego <= -2. * CREEP_DECEL {
            self.weak = false;
            self.start = stamp;
            self.speed = speed;
            // Only unwind the previous correction near rest.
            let rate = if speed <= STOP_SPEED { 0.05 } else { 0.20 };
            self.extra = (self.extra - rate * dt).max(0.);
        } else if !self.entered && speed <= ENTRY_SPEED {
            // Even on the expiry tick, keep earned braking and restart the
            // observation instead of carrying evidence across entry.
            self.weak = false;
            self.start = stamp;
            self.speed = speed;
        } else {
            let elapsed = stamp - self.start;
            if elapsed >= CREEP_WINDOW_NS {
                let threshold = if self.entered {
                    CREEP_STOP_DECEL
                } else {
                    CREEP_DECEL
                };
                self.weak = (self.speed - speed).abs() < threshold * (elapsed as f64) * 1e-9;
                self.start = stamp;
                self.speed = speed;
            } else if (self.speed - speed).abs() >= CREEP_DECEL * (CREEP_WINDOW_NS as f64) * 1e-9 {
                // The acceleration estimate can lag a change in wheel speed.
                self.weak = false;
            }
            if self.weak && a_ego.abs() < CREEP_DECEL {
                self.extra = (self.extra + CREEP_BUILD_RATE * dt).min(CREEP_BRAKE_MAX);
            }
        }
        self.entered |= speed <= ENTRY_SPEED;
        self.extra = self.extra.min(FINAL_TAPER_ACCEL - accel);
        self.extra
    }
}

#[derive(Debug, Deserialize, Serialize)]
#[serde(default)]
pub struct CanfdStopping {
    #[serde(skip)]
    pub smooth_lead: bool,
    #[serde(skip)]
    pub final_taper: bool,
    #[serde(skip)]
    pub taper_value: Option<f64>,
    #[serde(skip)]
    pub taper_tracking: f64,
    #[serde(skip)]
    pub taper_min_rate: f64,
    #[serde(skip)]
    pub ev4_motion: Option<Ev4StopMotion>,
    pub last_scc_stop_req: u8,
    pub last_scc_jerk_upper: f64,
    pub phase: StopPhase,
    pub reason: Cow<'static, str>,
    pub stopped_time: f64,
    #[serde(skip)]
    pub warnings: Vec<String>,
    #[serde(skip)]
    pub stop_object_active: bool,
    #[serde(skip)]
    pub unheld_brake: bool,
    #[serde(skip)]
    pub unheld_motion: bool,
    #[serde(skip)]
    pub scc_held_seen: bool,
    #[serde(skip)]
    pub ev4_rolling_entry: bool,
    #[serde(skip)]
    pub reverse_stamp: Option<u64>,
    #[serde(skip)]
    pub reverse_confirmed: bool,
    #[serde(skip)]
    pub ev4_extra_brake: f64,
    #[serde(skip)]
    pub creep_brake: Option<CreepBrake>,
}

impl Default for CanfdStopping {
    fn default() -> Self {
        Self {
            smooth_lead: false,
            final_taper: false,
            taper_value: None,
            taper_tracking: 1.0,
            taper_min_rate: 0.0,
            ev4_motion: None,
            last_scc_stop_req: 0,
            last_scc_jerk_upper: 1.,
            phase: StopPhase::Idle,
            reason: Cow::Borrowed("inactive"),
            stopped_time: 0.,
            warnings: Vec::new(),
            stop_object_active: false,
            unheld_brake: false,
            unheld_motion: false,
            scc_held_seen: false,
            ev4_rolling_entry: false,
            reverse_stamp: None,
            reverse_confirmed: false,
            ev4_extra_brake: 0.,
            creep_brake: None,
        }
    }
}

impl CanfdStopping {
    pub fn limit_scc_jerk_upper(&mut self, stop_req: u8, mut jerk_upper: f64) -> f64 {
        if stop_req == 1 && self.last_scc_stop_req != 1 {
            jerk_upper = if self.last_scc_jerk_upper < jerk_upper {
                self.last_scc_jerk_upper
            } else {
                jerk_upper
            };
        }
        self.last_scc_stop_req = stop_req;
        self.last_scc_jerk_upper = jerk_upper;
        jerk_upper
    }

    pub fn reset(&mut self) {
        self.stop_object_active = false;
        self.phase = StopPhase::Idle;
        self.reason = Cow::Borrowed("inactive");
        self.stopped_time = 0.;
        self.unheld_motion = false;
        self.scc_held_seen = false;
        self.ev4_rolling_entry = false;
        self.creep_brake = None;
        self.taper_value = None;
        self.reverse_stamp = None;
        self.reverse_confirmed = false;
        self.ev4_extra_brake = 0.;
    }

    pub fn enter(&mut self, phase: StopPhase, reason: impl Into<Cow<'static, str>>) {
        self.phase = phase;
        self.reason = reason.into();
    }

    fn creep_correction(&mut self, stamp: u64, i: StopInput, a_ego: Option<f64>) -> f64 {
        let Some(a) = a_ego else {
            self.creep_brake = None;
            return 0.;
        };
        if stamp == 0
            || !(i.speed > 0. && i.speed < FINAL_TAPER_SPEED)
            || self.ev4_rolling_entry
            || self.unheld_motion
            || i.accel > FINAL_TAPER_ACCEL
            || i.previous_value > FINAL_TAPER_ACCEL + SCC_ACCEL_RESOLUTION / 2.
        {
            self.creep_brake = None;
            return 0.;
        }
        if let Some(brake) = self
            .creep_brake
            .as_mut()
            .filter(|b| stamp >= b.last && stamp - b.last <= EV4_STOP_MAX_AGE_NS)
        {
            return brake.observe(stamp, i.speed, a, i.accel);
        }
        // An isolated creep indication inside the stop zone cannot arm braking.
        self.creep_brake = (self.phase == StopPhase::Approach
            && i.speed <= EV4_BRAKE_HANDOVER_SPEED)
            .then_some(CreepBrake {
                last: stamp,
                start: stamp,
                speed: i.speed,
                ..Default::default()
            });
        0.
    }

    fn ev4_handoff(&mut self, motion: Ev4StopMotion, i: StopInput, correction: f64) -> StopCommand {
        let StopInput {
            speed,
            accel,
            previous_value,
            jerk_u,
            jerk_l,
            ..
        } = i;
        // Two separate, consecutive wheel samples must agree. A near-zero
        // unsigned speed alone can also describe rolling backwards on a grade.
        if !motion.reversing {
            self.reverse_stamp = None;
            self.reverse_confirmed = false;
        } else if Some(motion.wheel_stamp) != self.reverse_stamp {
            self.reverse_confirmed = self.reverse_stamp.is_some_and(|prev| {
                motion.wheel_stamp > prev && motion.wheel_stamp - prev <= EV4_STOP_MAX_AGE_NS
            });
            self.reverse_stamp = Some(motion.wheel_stamp);
        }
        let target = if motion.stationary
            && (self.stopped_time >= STOP_CONFIRM_TIME
                || (speed <= STOP_SPEED && previous_value >= 0.))
        {
            0.
        } else {
            // The direction indication can outlast motion. Do not leave the stronger
            // request in effect as wheel speed falls to the noise floor.
            let fraction = if self.reverse_confirmed {
                ((speed - STOP_SPEED) / (MOVING_SPEED - STOP_SPEED))
                    .min(1.)
                    .max(0.)
            } else {
                0.
            };
            let limit =
                FINAL_TAPER_ACCEL + fraction * (APPROACH_ACCEL - FINAL_TAPER_ACCEL) - correction;
            accel.max(limit).min(0.)
        };
        // Start from what was actually sent, even when the driver has just
        // handed braking back to ACC. Never add propulsion or toggle StopReq.
        let value = target
            .min(previous_value + jerk_u.min(EV4_STOP_RELEASE_RATE) * DT)
            .max(previous_value - jerk_l * DT)
            .min(0.);
        StopCommand {
            stop_req: 1,
            raw: value,
            value,
            lower: STOP_LOWER_BAND,
            jerk_upper: None,
        }
    }

    pub fn update(&mut self, i: StopInput) -> Option<StopCommand> {
        self.update_full(i, None, self.smooth_lead, None, false)
    }

    pub fn update_motion(
        &mut self,
        i: StopInput,
        a_ego: f64,
        soft_hold: bool,
    ) -> Option<StopCommand> {
        self.update_full(
            i,
            a_ego.is_finite().then_some(a_ego),
            self.smooth_lead && !soft_hold,
            None,
            false,
        )
    }

    pub fn update_full(
        &mut self,
        i: StopInput,
        a_ego: Option<f64>,
        smooth_lead_stop: bool,
        ev4_motion: Option<Ev4StopMotion>,
        allow_ev4_release: bool,
    ) -> Option<StopCommand> {
        self.update_with_feedback(
            i,
            a_ego,
            smooth_lead_stop,
            ev4_motion,
            allow_ev4_release,
            false,
        )
    }

    pub(super) fn update_with_feedback(
        &mut self,
        i: StopInput,
        a_ego: Option<f64>,
        smooth_lead_stop: bool,
        mut ev4_motion: Option<Ev4StopMotion>,
        allow_ev4_release: bool,
        allow_feedback: bool,
    ) -> Option<StopCommand> {
        // The packet builder already blocks invalid sensors. A direct call
        // must not contaminate the retained response or restart history.
        if a_ego.is_some_and(|a| !a.is_finite()) {
            self.reset();
            return None;
        }
        // Caller validates sensor values and applies pedal/CAN/hold interlocks.
        // A single reverse wheel, mixed directions or absent data cannot authorize
        // faster release. Require a consistent observation across the transition.
        let can_release = allow_ev4_release
            && self.final_taper
            && !smooth_lead_stop
            && !i.held
            && ev4_motion.is_some_and(|motion| {
                i.speed <= EV4_BRAKE_HANDOVER_SPEED
                    && (motion.forward || (motion.stationary && i.speed <= STOP_SPEED))
            });
        let mut extra_brake = if can_release {
            self.ev4_extra_brake
        } else {
            0.
        };
        self.ev4_extra_brake = 0.;
        if !i.active || !i.requested {
            self.reset();
            // Keep the stop rate only to unwind braking added by the EV4 handoff.
            // Never cross zero with it or alter the planner's target. A cancelled
            // departure or a change of direction discards the remaining allowance.
            if i.active
                && extra_brake > 0.
                && i.accel >= SCC_ACCEL_RESOLUTION
                && i.jerk_u > 0.
                && i.jerk_u < SCC_STOP_JERK_UPPER
            {
                let normal = i.previous_value + i.jerk_u * DT;
                let release = extra_brake
                    .min((SCC_STOP_JERK_UPPER - i.jerk_u) * DT)
                    .min(-normal);
                // A rounding residue must not prolong the higher packet limit.
                if release >= SCC_ACCEL_RESOLUTION / 2. {
                    self.ev4_extra_brake = extra_brake - release;
                    return Some(StopCommand {
                        stop_req: 0,
                        raw: i.accel,
                        value: normal + release,
                        lower: STOP_LOWER_BAND,
                        jerk_upper: Some(SCC_STOP_JERK_UPPER),
                    });
                }
            }
            return None;
        }

        if self.phase == StopPhase::Idle {
            // Only a fresh stop with little or no braking can rebuild.
            // Keep this episode across a brief return above the taper speed.
            self.ev4_rolling_entry =
                i.speed < FINAL_TAPER_SPEED && i.previous_value > FINAL_TAPER_ACCEL;
            self.enter(
                if i.speed > ENTRY_SPEED {
                    StopPhase::Approach
                } else {
                    StopPhase::Request
                },
                "stop_requested",
            );
        }
        if self.phase == StopPhase::Approach && i.speed <= ENTRY_SPEED {
            self.enter(StopPhase::Request, "entry_speed");
        }

        self.stopped_time = if i.speed <= STOP_SPEED {
            self.stopped_time + DT
        } else {
            0.
        };
        let stopped =
            (i.held && i.speed <= MOVING_SPEED) || self.stopped_time >= STOP_CONFIRM_TIME;
        if i.held {
            self.unheld_motion = false;
            self.scc_held_seen = true;
        }
        if stopped {
            if self.phase != StopPhase::Held {
                self.enter(StopPhase::Held, "stop_observed");
            }
        } else if self.phase == StopPhase::Held {
            self.enter(StopPhase::Request, "motion_after_hold");
            self.unheld_motion = self.unheld_motion || !self.scc_held_seen;
        }

        if !self.final_taper
            || smooth_lead_stop
            || i.accel < FINAL_TAPER_URGENT_ACCEL
            || self.scc_held_seen
        {
            ev4_motion = None;
        }
        self.ev4_rolling_entry &= i.speed > EV4_BRAKE_HANDOVER_SPEED
            && ev4_motion.is_some_and(|m| m.forward && !m.reversing && !m.stationary);
        if ev4_motion.is_none() {
            self.reverse_stamp = None;
            self.reverse_confirmed = false;
        }
        let stamp = ev4_motion
            .filter(|m| allow_feedback && m.forward && !m.reversing && !m.stationary)
            .map_or(0, |m| m.wheel_stamp);
        let correction = self.creep_correction(stamp, i, a_ego);
        if self.unheld_brake
            && matches!(self.phase, StopPhase::Request | StopPhase::Held)
            && self.unheld_motion
        {
            let value = (i.previous_value - i.jerk_l * DT)
                .max(APPROACH_ACCEL)
                .min(0.);
            return Some(StopCommand {
                stop_req: 1,
                raw: APPROACH_ACCEL,
                value,
                lower: STOP_LOWER_BAND,
                jerk_upper: None,
            });
        }
        if matches!(self.phase, StopPhase::Request | StopPhase::Held) {
            if let Some(motion) = ev4_motion {
                let cmd = self.ev4_handoff(motion, i, correction);
                if can_release && cmd.value >= FINAL_TAPER_ACCEL && cmd.value < 0. {
                    self.ev4_extra_brake = -cmd.value;
                }
                return Some(cmd);
            }
            return Some(StopCommand {
                stop_req: 1,
                raw: 0.,
                value: 0.,
                lower: STOP_LOWER_BAND,
                jerk_upper: None,
            });
        }

        // Preserve Python min/max operand order as well as approach braking.
        let ceiling = if smooth_lead_stop {
            0.
        } else {
            APPROACH_ACCEL
        };
        let raw = if ceiling < i.accel { ceiling } else { i.accel };
        if self.final_taper
            && !smooth_lead_stop
            && i.accel >= FINAL_TAPER_URGENT_ACCEL
            && i.speed < FINAL_TAPER_SPEED
        {
            let mut taper_value = match self.taper_value {
                Some(value) => value,
                None => {
                    extra_brake = 0.;
                    let start = i.previous_value.min(0.);
                    self.taper_tracking = 1.0;
                    self.taper_min_rate =
                        ((FINAL_TAPER_ACCEL - start) / FINAL_TAPER_MAX_TIME).max(0.);
                    start
                }
            };
            if self.ev4_rolling_entry {
                // Limit by the ordinary approach, requested deceleration and
                // the remaining speed over one second at the measured response.
                let target = i
                    .accel
                    .max(APPROACH_ACCEL)
                    .max(-i.speed / (EV4_REBUILD_TIME * self.taper_tracking))
                    .min(0.);
                taper_value = (taper_value - i.jerk_l.min(FINAL_TAPER_MAX_RATE) * DT)
                    .max(target.min(taper_value + i.jerk_u.min(FINAL_TAPER_MAX_RATE) * DT));
            } else if ev4_motion.is_some()
                && i.speed <= EV4_BRAKE_HANDOVER_SPEED
                && taper_value >= FINAL_TAPER_ACCEL
            {
                let before = taper_value;
                let rebuilt = i
                    .accel
                    .max(FINAL_TAPER_ACCEL)
                    .max(taper_value - i.jerk_l * DT);
                taper_value = taper_value.min(rebuilt);
                if can_release {
                    self.ev4_extra_brake = extra_brake + (before - taper_value);
                }
            }
            if let Some(a_ego) = a_ego {
                if taper_value < -0.05 {
                    let share = (a_ego / taper_value)
                        .max(FINAL_TAPER_TRACKING_MIN)
                        .min(FINAL_TAPER_TRACKING_MAX);
                    self.taper_tracking +=
                        (share - self.taper_tracking) * (DT / FINAL_TAPER_TRACKING_TAU).min(1.0);
                }
            }
            if !self.ev4_rolling_entry && taper_value < FINAL_TAPER_ACCEL {
                let remaining_dv = (i.speed - ENTRY_SPEED).max(0.);
                let mean_decel =
                    (-(taper_value + FINAL_TAPER_ACCEL) / 2.0 * self.taper_tracking).max(0.03);
                let time_left = remaining_dv / mean_decel;
                let rate = if time_left > DT {
                    (FINAL_TAPER_ACCEL - taper_value) / time_left
                } else {
                    FINAL_TAPER_MAX_RATE
                };
                let rate = rate.max(self.taper_min_rate).min(FINAL_TAPER_MAX_RATE);
                taper_value = (taper_value + rate * DT).min(FINAL_TAPER_ACCEL);
            }
            if correction > 0. {
                // Preserve stronger braking and the active jerk limit.
                let floor = (FINAL_TAPER_ACCEL - correction)
                    .max(i.previous_value - i.jerk_l.min(2. * CREEP_BUILD_RATE) * DT);
                taper_value = taper_value.min(floor);
            }
            self.taper_value = Some(taper_value);
            return Some(StopCommand {
                stop_req: 0,
                raw: taper_value,
                value: taper_value,
                lower: STOP_LOWER_BAND,
                jerk_upper: None,
            });
        }
        self.taper_value = None;
        let upper = i.previous_value + i.jerk_u * DT;
        let limited = if upper < raw { upper } else { raw };
        let lower = i.previous_value - i.jerk_l * DT;
        let limited = if limited > lower { limited } else { lower };
        let value = if limited < 0. { limited } else { 0. };
        Some(StopCommand {
            stop_req: 0,
            raw,
            value,
            lower: STOP_LOWER_BAND,
            jerk_upper: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn step(c: &mut CanfdStopping, speed: f64, held: bool, prev: f64) -> StopCommand {
        c.update(StopInput {
            active: true,
            requested: true,
            speed,
            held,
            accel: -0.5,
            previous_value: prev,
            jerk_u: 1.0,
            jerk_l: 3.0,
        })
        .unwrap()
    }

    #[test]
    fn unheld_brake_brakes_roll_after_unconfirmed_stop() {
        let mut c = CanfdStopping {
            unheld_brake: true,
            ..CanfdStopping::default()
        };
        for _ in 0..11 {
            let cmd = step(&mut c, 0.0, false, 0.0);
            assert_eq!(cmd.stop_req, 1);
            assert_eq!(cmd.raw, 0.0);
        }
        assert_eq!(c.phase, StopPhase::Held);
        let cmd = step(&mut c, 0.2, false, 0.0);
        assert_eq!(cmd.stop_req, 1);
        assert_eq!(cmd.raw, APPROACH_ACCEL);
        assert!(cmd.value < 0.0);
        // Once SCC confirms hold, zero aReq resumes.
        let cmd = step(&mut c, 0.0, true, cmd.value);
        assert_eq!(cmd.stop_req, 1);
        assert_eq!(cmd.raw, 0.0);
    }

    #[test]
    fn without_unheld_brake_keeps_zero_areq() {
        let mut c = CanfdStopping::default();
        for _ in 0..11 {
            step(&mut c, 0.0, false, 0.0);
        }
        let cmd = step(&mut c, 0.2, false, 0.0);
        assert_eq!(cmd.stop_req, 1);
        assert_eq!(cmd.raw, 0.0);
        assert_eq!(cmd.value, 0.0);
    }
}

#[cfg(test)]
mod ev4_tests {
    use super::*;

    fn approach() -> StopInput {
        StopInput {
            active: true,
            requested: true,
            speed: 0.6,
            held: false,
            accel: -0.7,
            previous_value: -0.7,
            jerk_u: 1.,
            jerk_l: 1.,
        }
    }

    fn motion(frame: u64, reversing: bool, stationary: bool, forward: bool) -> Ev4StopMotion {
        Ev4StopMotion {
            wheel_stamp: 1_000_000_000 + frame * 20_000_000,
            reversing,
            stationary,
            forward,
        }
    }

    fn creep_tick(
        ctrl: &mut CanfdStopping,
        s: StopInput,
        frame: u64,
        acceleration: f64,
    ) -> Option<StopCommand> {
        ctrl.update_with_feedback(
            s,
            Some(acceleration),
            false,
            Some(motion(frame, false, false, true)),
            true,
            true,
        )
    }

    #[test]
    fn creep_feedback_obeys_demand_and_grants_no_extra_restart() {
        for demand in [-0.18, -0.5] {
            let mut ctrl = CanfdStopping {
                final_taper: true,
                ..Default::default()
            };
            let mut s = StopInput {
                speed: 0.2,
                previous_value: -0.15,
                accel: demand,
                ..approach()
            };
            for n in 0..150 {
                let c = creep_tick(&mut ctrl, s, n, 0.).unwrap();
                assert_eq!(c.stop_req, 0);
                assert_eq!(c.raw, c.value);
                assert!(c.value >= demand.max(-0.35).max(s.previous_value - 0.002001));
                assert!(c.value <= s.previous_value + 1e-9);
                s.previous_value = c.value;
            }
            assert!((s.previous_value - demand.max(-0.35)).abs() < 1e-9);
            s.speed = 0.1;
            let entry = creep_tick(&mut ctrl, s, 150, 0.).unwrap();
            assert_eq!(entry.stop_req, 1);
            assert_eq!(entry.value, s.previous_value);
            s.requested = false;
            s.accel = 0.2;
            s.jerk_u = 1.;
            assert!(creep_tick(&mut ctrl, s, 151, 0.).is_none());
            assert_eq!(ctrl.phase, StopPhase::Idle);
            assert!(ctrl.creep_brake.is_none());
            assert_eq!(ctrl.ev4_extra_brake, 0.);
        }
    }

    #[test]
    fn creep_feedback_bad_measurement_clears_direct_control_history() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut ctrl = CanfdStopping {
                final_taper: true,
                ..Default::default()
            };
            let mut s = StopInput {
                speed: 0.2,
                previous_value: -0.15,
                accel: -0.5,
                ..approach()
            };
            for n in 0..45 {
                s.previous_value = creep_tick(&mut ctrl, s, n, 0.).unwrap().value;
            }
            assert!(s.previous_value < -0.18);
            assert!(creep_tick(&mut ctrl, s, 45, bad).is_none());
            assert_eq!(ctrl.phase, StopPhase::Idle);
            assert!(ctrl.creep_brake.is_none());
        }
    }

    #[test]
    fn creep_feedback_cannot_outlast_speed_progress_or_entry_when_acceleration_lags() {
        for (start, end) in [(0.2, 0.17), (0.105, 0.095)] {
            let mut ctrl = CanfdStopping {
                final_taper: true,
                ..Default::default()
            };
            let mut s = StopInput {
                speed: start,
                previous_value: -0.15,
                accel: -0.5,
                ..approach()
            };
            for n in 0..25 {
                s.previous_value = creep_tick(&mut ctrl, s, n, 0.).unwrap().value;
            }
            assert!(s.previous_value < -0.15);
            s.speed = end;
            for n in 25..40 {
                let c = creep_tick(&mut ctrl, s, n, 0.).unwrap();
                assert_eq!(c.stop_req, u8::from(end <= 0.1));
                assert!(c.value >= s.previous_value);
                s.previous_value = c.value;
            }
        }
    }

    #[test]
    fn creep_feedback_requires_a_full_window_at_first_stop_request() {
        for entry in [20, 39, 40, 41] {
            let mut ctrl = CanfdStopping {
                final_taper: true,
                ..Default::default()
            };
            let mut s = StopInput {
                speed: 0.105,
                previous_value: -0.15,
                accel: -0.5,
                ..approach()
            };
            for n in 0..entry {
                s.previous_value = creep_tick(&mut ctrl, s, n, 0.).unwrap().value;
            }
            s.speed = 0.099;
            for n in entry..entry + 20 {
                let c = creep_tick(&mut ctrl, s, n, 0.).unwrap();
                assert_eq!((c.stop_req, c.value), (1, s.previous_value));
            }
            let c = creep_tick(&mut ctrl, s, entry + 20, 0.).unwrap();
            assert!((c.value - (s.previous_value - 0.002)).abs() < 1e-9);
        }
    }

    #[test]
    fn creep_feedback_after_entry_keeps_the_stricter_trend_through_wheel_jitter() {
        let mut ctrl = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        let mut s = StopInput {
            speed: 0.105,
            previous_value: -0.15,
            accel: -0.5,
            ..approach()
        };
        for n in 0..20 {
            creep_tick(&mut ctrl, s, n, 0.).unwrap();
        }
        for n in 20..60 {
            s.speed = if n == 20 { 0.099 } else { 0.11 };
            let c = creep_tick(&mut ctrl, s, n, 0.).unwrap();
            assert_eq!((c.stop_req, c.value), (1, -0.15));
        }
        let c = creep_tick(&mut ctrl, s, 60, 0.).unwrap();
        assert!((c.value + 0.152).abs() < 1e-9);
    }

    #[test]
    fn creep_feedback_needs_continuous_motion_and_little_speed_progress() {
        let mut s = StopInput {
            speed: 0.2,
            previous_value: -0.15,
            accel: -0.5,
            ..approach()
        };
        for (frame, a) in [(12, 0.), (26, 0.), (20, -0.3)] {
            let mut ctrl = CanfdStopping {
                final_taper: true,
                ..Default::default()
            };
            for n in 0..20 {
                assert_eq!(creep_tick(&mut ctrl, s, n, 0.).unwrap().value, -0.15);
            }
            assert_eq!(creep_tick(&mut ctrl, s, frame, a).unwrap().value, -0.15);
            for i in 1..20 {
                assert_eq!(
                    creep_tick(&mut ctrl, s, frame + i, 0.).unwrap().value,
                    -0.15
                );
            }
        }
        let mut ctrl = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        for i in 0u32..230 {
            s.speed = match i {
                0..=69 => 0.26 - 0.002 * f64::from(i),
                70..=94 => 0.095 - 0.0006 * f64::from(i - 70),
                _ => 0.03,
            };
            assert_eq!(
                creep_tick(&mut ctrl, s, u64::from(i), 0.).unwrap().value,
                -0.15
            );
        }
    }

    #[test]
    fn rolling_brake_rebuild_needs_forward_motion_and_preserves_departure_rate() {
        for speed in [0.3001, 0.37, 0.495, 0.799] {
            let mut ctrl = CanfdStopping {
                final_taper: true,
                ..Default::default()
            };
            let mut step = StopInput {
                speed,
                previous_value: 0.,
                ..approach()
            };
            for n in 0..36_u32 {
                step.accel = -(0.008 + 0.016 * f64::from(n)).min(0.504);
                let obs = Some(motion(u64::from(n), false, false, true));
                let cmd = ctrl
                    .update_full(step, Some(-0.1), false, obs, true)
                    .unwrap();
                assert_eq!(cmd.stop_req, 0);
                assert_eq!(cmd.raw, cmd.value);
                assert!(cmd.value >= step.accel.max(APPROACH_ACCEL) - 1e-9);
                assert!(cmd.value <= step.accel.max(FINAL_TAPER_ACCEL) + 1e-9);
                assert!((cmd.value - step.previous_value).abs() <= DT + 1e-9);
                assert_eq!(ctrl.ev4_extra_brake, 0.);
                step.previous_value = cmd.value;
            }
            assert!(step.previous_value < FINAL_TAPER_ACCEL);
            step.requested = false;
            step.accel = 0.3;
            step.speed = 0.18;
            let obs = Some(motion(36, false, false, true));
            assert!(ctrl.update_full(step, None, false, obs, true).is_none());
        }
        for obs in [
            None,
            Some(motion(1, true, false, false)),
            Some(motion(1, false, false, false)),
            Some(motion(1, false, true, false)),
        ] {
            let mut ctrl = CanfdStopping {
                final_taper: true,
                ..Default::default()
            };
            let step = StopInput {
                previous_value: 0.,
                ..approach()
            };
            assert_eq!(
                ctrl.update_full(step, None, false, obs, true)
                    .unwrap()
                    .value,
                0.
            );
        }
    }

    #[test]
    fn rolling_brake_crosses_taper_boundary_but_cannot_rearm_after_creep_or_lost_motion() {
        let mut c = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        let mut s = StopInput {
            previous_value: 0.,
            ..approach()
        };
        for n in 0..33 {
            s.speed = match n {
                10..=13 => 0.81,
                29 => 0.30,
                30 => 0.31,
                31 => 0.29,
                32 => 0.10,
                _ => 0.79,
            };
            let obs = Some(motion(n, false, false, true));
            let cmd = c.update_full(s, None, false, obs, true).unwrap();
            assert_eq!(cmd.stop_req, u8::from(n == 32));
            let delta = cmd.value - s.previous_value;
            assert!(delta.abs() <= DT + 1e-9);
            if n < 29 {
                assert!(delta <= 0.);
            } else {
                assert!(delta >= 0.);
            }
            if n == 28 {
                assert_eq!(cmd.value, APPROACH_ACCEL);
            }
            s.previous_value = cmd.value;
        }
        for lost in [
            None,
            Some(motion(15, true, false, false)),
            Some(motion(15, false, false, false)),
        ] {
            let mut c = CanfdStopping {
                final_taper: true,
                ..Default::default()
            };
            s.previous_value = 0.;
            s.speed = 0.5;
            for n in 0..20 {
                let obs = if n == 15 {
                    lost
                } else {
                    Some(motion(n, false, false, true))
                };
                let cmd = c.update_full(s, None, false, obs, true).unwrap();
                if n >= 15 {
                    assert!(cmd.value >= s.previous_value);
                }
                s.previous_value = cmd.value;
            }
        }
    }

    #[test]
    fn rolling_entry_obeys_weak_request_and_does_not_tighten_normal_taper() {
        let mut c = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        let mut s = StopInput {
            previous_value: 0.,
            speed: 0.54,
            jerk_l: 0.25,
            jerk_u: 0.3,
            ..approach()
        };
        for n in 0..100 {
            s.accel = if n < 60 { -0.24 } else { -0.05 };
            let obs = Some(motion(n, false, false, true));
            let cmd = c.update_full(s, None, false, obs, true).unwrap();
            assert!((-0.005001..=0.006001).contains(&(cmd.value - s.previous_value)));
            if n == 59 || n == 99 {
                assert!((cmd.value - s.accel).abs() < 1e-9);
            }
            s.previous_value = cmd.value;
        }
        let mut normal = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        let mut ev4 = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        let mut s = StopInput {
            previous_value: -0.4,
            speed: 0.45,
            accel: -0.5,
            ..approach()
        };
        for n in 0..180 {
            let expected = normal.update_full(s, None, false, None, true).unwrap();
            let obs = Some(motion(n, false, false, true));
            let cmd = ev4.update_full(s, None, false, obs, true).unwrap();
            assert_eq!(
                (cmd.raw, cmd.value, cmd.stop_req),
                (expected.raw, expected.value, expected.stop_req)
            );
            s.previous_value = cmd.value;
        }
        assert_eq!(s.previous_value, FINAL_TAPER_ACCEL);
    }

    #[test]
    fn all_canfd_approach_holds_until_entry_speed_and_resets_taper() {
        let mut c = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        // ENTRY_SPEED is 0.1 for all CAN-FD cars, so 0.6 m/s stays in Approach.
        assert_eq!(
            CanfdStopping::default()
                .update(approach())
                .unwrap()
                .stop_req,
            0
        );
        let cmd = c.update_motion(approach(), -0.4, false).unwrap();
        assert_eq!(cmd.stop_req, 0);
        assert!(cmd.raw > -0.7 && cmd.raw <= -0.68);
        let cmd = c
            .update(StopInput {
                speed: 0.1,
                ..approach()
            })
            .unwrap();
        assert_eq!((cmd.stop_req, cmd.value), (1, 0.));
        assert!(c
            .update(StopInput {
                active: false,
                ..approach()
            })
            .is_none());
        assert!(c.taper_value.is_none());
        let urgent = c
            .update(StopInput {
                accel: -1.1,
                ..approach()
            })
            .unwrap();
        assert_eq!(urgent.raw, -1.1);
        assert!(c.taper_value.is_none());
    }

    #[test]
    fn soft_hold_never_consumes_smooth_lead_flag() {
        let mut c = CanfdStopping {
            smooth_lead: true,
            ..Default::default()
        };
        let i = || StopInput {
            accel: -0.2,
            ..approach()
        };
        assert_eq!(c.update_motion(i(), -0.3, false).unwrap().raw, -0.2);
        assert_eq!(c.update_motion(i(), -0.3, true).unwrap().raw, -0.5);
    }

    #[test]
    fn ev4_taper_carries_braking_across_stop_request_and_eases_at_rest() {
        let mut c = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        let mut value = -0.15;
        for i in 0..65_u64 {
            let stopped = i >= 20;
            let cmd = c
                .update_full(
                    StopInput {
                        active: true,
                        requested: true,
                        speed: if stopped { 0.02 } else { 0.09 },
                        held: false,
                        accel: -0.5,
                        previous_value: value,
                        jerk_u: 1.0,
                        jerk_l: 1.0,
                    },
                    Some(0.),
                    false,
                    Some(motion(i, false, stopped, false)),
                    true,
                )
                .unwrap();
            assert_eq!(cmd.stop_req, 1);
            assert_eq!(cmd.raw, cmd.value);
            assert!(value <= cmd.value + 1e-9 && cmd.value <= value + 0.010001);
            if i < 29 {
                assert!((cmd.value - (-0.15)).abs() < 1e-9);
            }
            value = cmd.value;
        }
        assert_eq!(value, 0.);
        assert_eq!(c.phase, StopPhase::Held);
    }

    #[test]
    fn ev4_reverse_needs_distinct_samples_and_scales_with_speed() {
        let mut c = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        let mut cmd = None;
        for i in [0_u64, 0, 0, 8] {
            let out = c
                .update_full(
                    StopInput {
                        active: true,
                        requested: true,
                        speed: 0.10,
                        held: false,
                        accel: -0.5,
                        previous_value: -0.15,
                        jerk_u: 1.0,
                        jerk_l: 1.0,
                    },
                    Some(0.),
                    false,
                    Some(motion(i, true, false, false)),
                    true,
                )
                .unwrap();
            assert_eq!(out.stop_req, 1);
            assert!((out.value - (-0.15)).abs() < 1e-9);
            cmd = Some(out);
        }
        let mut prev = cmd.unwrap().value;
        for i in 9..32_u64 {
            let out = c
                .update_full(
                    StopInput {
                        active: true,
                        requested: true,
                        speed: 0.14,
                        held: false,
                        accel: -0.5,
                        previous_value: prev,
                        jerk_u: 1.0,
                        jerk_l: 1.0,
                    },
                    Some(0.),
                    false,
                    Some(motion(i, true, false, false)),
                    true,
                )
                .unwrap();
            assert_eq!(out.stop_req, 1);
            assert!((-0.5..=-0.15).contains(&out.value) && out.value < -0.15);
            prev = out.value;
        }
        assert!((prev - (-0.5)).abs() < 1e-9);
        for i in 32..72_u64 {
            let out = c
                .update_full(
                    StopInput {
                        active: true,
                        requested: true,
                        speed: 0.04,
                        held: false,
                        accel: -0.5,
                        previous_value: prev,
                        jerk_u: 1.0,
                        jerk_l: 1.0,
                    },
                    Some(0.),
                    false,
                    Some(motion(i, true, false, false)),
                    true,
                )
                .unwrap();
            prev = out.value;
        }
        assert!((prev - (-0.15)).abs() < 1e-6);
        let held_out = c
            .update_full(
                StopInput {
                    active: true,
                    requested: true,
                    speed: 0.0,
                    held: true,
                    accel: -0.5,
                    previous_value: prev,
                    jerk_u: 1.0,
                    jerk_l: 1.0,
                },
                Some(0.),
                false,
                Some(motion(72, false, false, false)),
                true,
            )
            .unwrap();
        assert_eq!(held_out.value, 0.);
    }

    #[test]
    fn ev4_restart_releases_only_remaining_extra_braking() {
        let mut c = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        let first = c
            .update_full(
                StopInput {
                    active: true,
                    requested: true,
                    speed: 0.03,
                    held: false,
                    accel: -0.5,
                    previous_value: -0.15,
                    jerk_u: 1.0,
                    jerk_l: 1.0,
                },
                Some(0.),
                false,
                Some(motion(1, false, true, false)),
                true,
            )
            .unwrap();
        assert!((first.value - (-0.15)).abs() < 1e-9);
        let mut previous = first.value;
        for (idx, expected) in [-0.11_f64, -0.07, -0.03, 0.0].into_iter().enumerate() {
            let out = c
                .update_full(
                    StopInput {
                        active: true,
                        requested: false,
                        speed: 0.03,
                        held: false,
                        accel: 0.3,
                        previous_value: previous,
                        jerk_u: 1.0,
                        jerk_l: 1.0,
                    },
                    Some(0.),
                    false,
                    Some(motion(2 + idx as u64, false, true, false)),
                    true,
                )
                .unwrap();
            assert_eq!(out.stop_req, 0);
            assert!((out.raw - 0.3).abs() < 1e-9);
            assert!((out.value - expected).abs() < 1e-6);
            assert_eq!(out.jerk_upper, Some(SCC_STOP_JERK_UPPER));
            previous = out.value;
        }
        // Once extra brake is unwound to 0, ordinary SCC takes over (returns None).
        assert!(c
            .update_full(
                StopInput {
                    active: true,
                    requested: false,
                    speed: 0.03,
                    held: false,
                    accel: 0.3,
                    previous_value: previous,
                    jerk_u: 1.0,
                    jerk_l: 1.0,
                },
                Some(0.),
                false,
                Some(motion(6, false, true, false)),
                true,
            )
            .is_none());
    }

    #[test]
    fn ev4_creep_restart_recovers_only_extra_pedal_handoff_braking() {
        let mut c = CanfdStopping {
            final_taper: true,
            ..Default::default()
        };
        let mut previous = -0.09;
        for i in 0..5_u64 {
            let out = c
                .update_full(
                    StopInput {
                        active: true,
                        requested: true,
                        speed: 0.18,
                        held: false,
                        accel: -0.5,
                        previous_value: previous,
                        jerk_u: 1.0,
                        jerk_l: 1.0,
                    },
                    Some(0.),
                    false,
                    Some(motion(1 + i, false, false, true)),
                    true,
                )
                .unwrap();
            previous = out.value;
        }
        assert!((previous - (-0.15)).abs() < 1e-9);
        for (idx, expected) in [-0.11_f64, -0.07, -0.03].into_iter().enumerate() {
            let out = c
                .update_full(
                    StopInput {
                        active: true,
                        requested: false,
                        speed: 0.18,
                        held: false,
                        accel: 0.06,
                        previous_value: previous,
                        jerk_u: 1.0,
                        jerk_l: 1.0,
                    },
                    Some(0.),
                    false,
                    Some(motion(6 + idx as u64, false, false, true)),
                    true,
                )
                .unwrap();
            assert!((out.value - expected).abs() < 1e-6);
            assert_eq!(out.jerk_upper, Some(SCC_STOP_JERK_UPPER));
            previous = out.value;
        }
        // Extra 0.06 m/s^2 allowance is now exhausted; remaining 0.03 unwinds normally.
        assert!(c
            .update_full(
                StopInput {
                    active: true,
                    requested: false,
                    speed: 0.18,
                    held: false,
                    accel: 0.06,
                    previous_value: previous,
                    jerk_u: 1.0,
                    jerk_l: 1.0,
                },
                Some(0.),
                false,
                Some(motion(9, false, false, true)),
                true,
            )
            .is_none());
    }
}
