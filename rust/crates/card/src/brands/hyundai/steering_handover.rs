//! Source angle-control authority handover; angle commands remain independently limited.
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum State {
    Waiting,
    Blocked,
    Capture,
    Recover,
    Offering,
    Withdrawing,
    Returning,
}
impl State {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Waiting => "waiting",
            Self::Blocked => "blocked",
            Self::Capture => "capture",
            Self::Recover => "recover",
            Self::Offering => "offering",
            Self::Withdrawing => "withdrawing",
            Self::Returning => "returning",
        }
    }
}
#[derive(Serialize)]
pub struct SteeringHandover {
    pub mode: i32,
    pub last_time: Option<f64>,
    pub raw_history: VecDeque<f64>,
    pub history: VecDeque<(f64, f64, f64)>,
    pub force_history: VecDeque<(f64, f64)>,
    pub effort: Option<f64>,
    pub error: f64,
    pub state: State,
    pub cap: f64,
    pub qualify: f64,
    pub release: f64,
    pub strong: f64,
    pub armed_at: Option<f64>,
    pub release_qualify: f64,
    pub offer_since: f64,
    pub offer_effort: f64,
    pub offer_sign: f64,
    pub capture_effort: f64,
    pub capture_since: f64,
    pub previous_driver: f64,
    pub direction_time: f64,
    /// Where the plain 110/s return would be.
    pub slow_return: f64,
    /// The slow return deadline if handback occurred at the minimum.
    pub floor_return_until: Option<f64>,
}
impl Default for SteeringHandover {
    fn default() -> Self {
        Self {
            mode: 0,
            last_time: None,
            raw_history: VecDeque::new(),
            history: VecDeque::new(),
            force_history: VecDeque::new(),
            effort: None,
            error: 0.,
            state: State::Waiting,
            cap: 0.,
            qualify: 0.,
            release: 0.,
            strong: 0.,
            armed_at: None,
            release_qualify: 0.,
            offer_since: 0.,
            offer_effort: 0.,
            offer_sign: 0.,
            capture_effort: 0.,
            capture_since: 0.,
            previous_driver: 0.,
            direction_time: 0.,
            slow_return: 0.,
            floor_return_until: None,
        }
    }
}
#[derive(Clone, Copy, Deserialize)]
pub struct Input {
    pub mode: i32,
    pub now: f64,
    pub baseline: f64,
    pub minimum: f64,
    pub maximum: f64,
    pub driver: f64,
    pub threshold: f64,
    pub pressed: bool,
    /// The driver is helping toward the command; the baseline handles it alone.
    #[serde(default)]
    pub assisting: bool,
    pub target_error: f64,
    pub command_error: f64,
    pub speed: f64,
    pub wheelbase: f64,
    pub steer_ratio: f64,
    pub active: bool,
    pub valid: bool,
}
fn approach(value: f64, target: f64, step: f64) -> f64 {
    value + (-step).max(step.min(target - value))
}
impl SteeringHandover {
    pub fn reset(&mut self, mode: i32, now: Option<f64>) {
        *self = Self {
            mode,
            last_time: now,
            ..Self::default()
        };
    }
    pub fn update(&mut self, i: Input) -> f64 {
        use State::*;
        let mode = if (1..=3).contains(&i.mode) { i.mode } else { 0 };
        if mode == 0 || mode != self.mode || !i.active {
            self.reset(mode, Some(i.now));
            return i.baseline;
        }
        if i.assisting {
            // The controller adopts an owned cap as its baseline, so assistance
            // continues without a jump. Evidence starts over afterwards.
            let owned = (self.state != Waiting).then_some(self.cap);
            self.reset(mode, Some(i.now));
            return owned.unwrap_or(i.baseline);
        }
        let dt = self.last_time.map_or(0., |t| i.now - t);
        self.last_time = Some(i.now);
        let valid = i.valid
            && [
                i.now,
                dt,
                i.baseline,
                i.minimum,
                i.maximum,
                i.driver,
                i.threshold,
                i.target_error,
                i.command_error,
                i.speed,
                i.wheelbase,
                i.steer_ratio,
            ]
            .iter()
            .all(|v| v.is_finite())
            && dt > 0.
            && dt <= 0.03
            && i.threshold > 0.
            && i.wheelbase > 0.
            && i.steer_ratio > 0.
            && 0. <= i.minimum
            && i.minimum < i.maximum
            && 0. <= i.baseline
            && i.baseline <= i.maximum;
        if !valid {
            let owned = self.state != Waiting;
            let cap = self.cap;
            self.reset(mode, Some(i.now));
            if owned {
                self.state = Blocked;
                self.cap = i.baseline.min(cap);
                return self.cap;
            }
            return i.baseline;
        }
        let raw = i.driver.abs() / i.threshold;
        self.direction_time = if i.driver * self.previous_driver > 0. {
            self.direction_time + dt
        } else {
            0.
        };
        self.previous_driver = i.driver;
        if self.raw_history.len() == 3 {
            self.raw_history.pop_front();
        }
        self.raw_history.push_back(raw);
        let mut values = self.raw_history.iter().copied().collect::<Vec<_>>();
        values.sort_by(f64::total_cmp);
        let magnitude = if values.len() % 2 == 1 {
            values[values.len() / 2]
        } else {
            (values[values.len() / 2 - 1] + values[values.len() / 2]) / 2.
        };
        self.effort = Some(
            self.effort
                .map_or(magnitude, |e| e + dt / (0.12 + dt) * (magnitude - e)),
        );
        let effort = self.effort.expect("effort initialized");
        let error = i.target_error.abs().max(i.command_error.abs());
        self.error += dt / (0.08 + dt) * (error - self.error);
        self.history.push_back((i.now, effort, self.error));
        while self.history.len() > 1 && i.now - self.history[0].0 > 0.22 {
            self.history.pop_front();
        }
        let span = i.now - self.history[0].0;
        let effort_change = effort - self.history[0].1;
        let error_change = self.error - self.history[0].2;
        let margin = 3_f64.min(
            (0.8 * i.wheelbase / (i.speed * i.speed).max(25.))
                .atan()
                .to_degrees()
                * i.steer_ratio,
        );
        let error_quality = 0_f64.max(1_f64.min((2. * margin - error.max(self.error)) / margin));
        let converging = error.max(self.error) <= margin || error_change < -0.05;
        let yielding = effort_change <= 0.05;
        let low = !i.pressed && raw <= 0.6 && magnitude <= 0.6;
        self.release = if low { self.release + dt } else { 0. };
        self.strong = if i.pressed && raw > 1. && magnitude > 1. && self.direction_time > 0. {
            self.strong + dt
        } else {
            0.
        };
        if self.strong >= 0.15 {
            self.armed_at = Some(i.now);
        }
        self.force_history.push_back((i.now, raw));
        while self.force_history.len() > 1 && i.now - self.force_history[0].0 > 0.4 {
            self.force_history.pop_front();
        }
        let force_span = i.now - self.force_history[0].0;
        let fall = (self.force_history[0].1 - magnitude) / force_span.max(dt);
        let peak = self
            .force_history
            .iter()
            .map(|v| v.1)
            .fold(f64::NEG_INFINITY, f64::max);
        let candidate = self.armed_at.is_some_and(|t| i.now - t <= 0.5)
            && !i.pressed
            && raw <= 1.
            && magnitude <= 1.
            && peak - magnitude >= 0.25
            && peak >= 1.05
            && fall >= 0.5;
        self.release_qualify = if candidate {
            self.release_qualify + dt
        } else {
            0.
        };
        if (mode == 2 || mode == 3)
            && self.release_qualify >= 0.03
            && i.baseline <= 80.
            && !matches!(self.state, Capture | Recover | Returning)
        {
            if self.state == Waiting {
                self.cap = i.baseline;
            }
            self.state = Capture;
            self.capture_since = i.now;
            self.capture_effort = raw;
            self.armed_at = None;
            self.release_qualify = 0.;
        }
        // A handback at the floor can precede the first baseline increase.
        // Keep that ramp unchanged unless a stable press is confirmed again.
        let watch_speed = (0. ..40.).contains(&(i.speed * 3.6));
        if let Some(until) = self.floor_return_until {
            if self.state == Waiting {
                if i.now > until || !watch_speed || i.baseline >= i.maximum {
                    self.floor_return_until = None;
                } else if i.pressed && raw > 1. && magnitude > 1. && self.direction_time >= 0.1 {
                    self.state = Blocked;
                }
            } else if self.state != Blocked {
                self.floor_return_until = None;
            }
        }
        if matches!(self.state, Capture | Recover) {
            let renewed = i.pressed
                || raw
                    > if self.state == Capture {
                        0.8_f64.max(self.capture_effort + 0.15)
                    } else {
                        0.8
                    };
            if renewed {
                self.state = Blocked;
            } else if self.state == Capture {
                if self.release >= 0.06 {
                    self.state = Recover;
                } else if i.now - self.capture_since >= 0.3 {
                    self.state = Withdrawing;
                    self.offer_effort = effort;
                    self.offer_sign = i.driver;
                }
            }
        }
        if matches!(self.state, Offering | Withdrawing) {
            let reversed = i.driver * self.offer_sign < 0. && raw > 0.7;
            // A release-only capture may still be winding down on a new press.
            let renewed = (mode == 2 && i.pressed)
                || reversed
                || raw > 3.2
                || raw > self.offer_effort + 0.4
                || effort > self.offer_effort + 0.15
                || effort_change > 0.2;
            let elapsed = i.now - self.offer_since;
            if renewed {
                self.state = Blocked;
            } else if self.state == Offering && self.release >= 0.1 {
                self.state = Returning;
                self.slow_return = self.cap;
            } else if self.state == Offering
                && ((elapsed >= 0.6 && self.offer_effort - effort < 0.1) || elapsed >= 1.5)
            {
                self.state = Withdrawing;
            }
        }
        let eligible = (mode == 1 || mode == 3)
            && self.state == Waiting
            && span >= 0.18
            && i.pressed
            && self.direction_time >= 0.2
            && 0.6 < effort
            && effort < 3.
            && raw <= 3.2_f64.min(effort + 0.4)
            && i.baseline <= 80.
            && error_quality > 0.
            && converging
            && yielding;
        self.qualify = if eligible { self.qualify + dt } else { 0. };
        if self.qualify >= 0.25 {
            self.state = Offering;
            self.offer_since = i.now;
            self.offer_effort = effort;
            self.offer_sign = i.driver;
            self.cap = i.baseline;
            self.qualify = 0.;
        }
        match self.state {
            Offering => {
                let strength = raw.max(effort);
                let force_cap = if strength <= 1.3 {
                    80.
                } else if strength <= 2. {
                    80. - (strength - 1.3) * 50.
                } else {
                    i.minimum.max(45. - (strength - 2.) * 20.)
                };
                let desired = i.minimum + (i.maximum.min(force_cap) - i.minimum) * error_quality;
                if desired <= self.cap || (converging && yielding) {
                    self.cap = approach(self.cap, desired, 110. * dt);
                }
            }
            Capture => self.cap = approach(self.cap, i.maximum.min(45.), 110. * dt),
            Recover => {
                let quality = 0.25_f64.max(1_f64.min(margin / margin.max(error).max(self.error)));
                self.cap = approach(
                    self.cap,
                    i.maximum,
                    (i.maximum - i.minimum) / 0.5 * quality * dt,
                );
                if self.cap == i.maximum && i.baseline == i.maximum {
                    self.state = Waiting;
                }
            }
            Withdrawing => {
                self.cap = approach(self.cap, i.minimum, 110. * dt);
                if self.cap == i.minimum {
                    self.state = Blocked;
                }
            }
            Blocked => {
                self.cap = approach(self.cap, i.minimum, 2000. * dt);
                if self.floor_return_until.is_some() {
                    // The fixed baseline step can be faster on a short tick.
                    self.cap = self.cap.min(i.baseline);
                }
                if self.release >= 0.2 && self.cap == i.minimum {
                    self.state = Returning;
                    self.slow_return = self.cap;
                }
            }
            Returning => {
                if i.pressed || raw > 0.8 {
                    self.state = Blocked;
                    self.cap = approach(self.cap, i.minimum, 2000. * dt);
                } else {
                    // A release-only handover has no offer to finish, so at low
                    // speed it runs ahead of the plain 110/s return at the
                    // recover rate, never past the baseline. Driver and error
                    // checks still last as long as the plain one.
                    let low_speed = if mode == 2 {
                        0_f64.max(1_f64.min((40. - i.speed * 3.6) / 10.))
                    } else {
                        0.
                    };
                    let quality = 0.25_f64.max(margin / margin.max(error).max(self.error));
                    let rate = 110. + low_speed * ((i.maximum - i.minimum) / 0.5 * quality - 110.);
                    self.slow_return = approach(
                        self.slow_return,
                        self.slow_return.max(i.baseline),
                        110. * dt,
                    );
                    self.cap = self.slow_return.max(i.baseline.min(self.cap + rate * dt));
                    // Even at full authority, a renewed lean must still yield.
                    if self.slow_return == i.baseline {
                        if mode == 2 && watch_speed && i.baseline == i.minimum {
                            self.floor_return_until = Some(i.now + (i.maximum - i.minimum) / 110.);
                        }
                        self.state = Waiting;
                    }
                }
            }
            Waiting => {}
        }
        if self.state == Waiting {
            self.cap = i.baseline;
            return i.baseline;
        }
        self.cap = i.minimum.max(i.maximum.min(self.cap));
        self.cap
    }
}

/// Source controller freshness clock advances only when model frameId changes.
#[derive(Default)]
pub struct ModelFreshness {
    pub frame: Option<u32>,
    pub time: u64,
}
impl ModelFreshness {
    pub fn update(&mut self, frame: Option<u32>, y_std: Option<f64>, now: u64) -> bool {
        if frame.is_some() && frame != self.frame {
            self.frame = frame;
            self.time = now;
        }
        frame.is_some()
            && now >= self.time
            && now - self.time <= 150_000_000
            && y_std.is_some_and(|value| value.is_finite() && (0. ..=0.3).contains(&value))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn released(mode: i32, kph: f64, error: f64) -> (SteeringHandover, Input) {
        let mut h = SteeringHandover::default();
        let mut input = Input {
            mode,
            now: 0.,
            baseline: 25.,
            minimum: 25.,
            maximum: 250.,
            driver: 0.,
            threshold: 250.,
            pressed: false,
            assisting: false,
            target_error: error,
            command_error: error,
            speed: kph / 3.6,
            wheelbase: 2.82,
            steer_ratio: 14.5,
            active: true,
            valid: true,
        };
        h.update(input);
        h.state = State::Blocked;
        h.cap = 25.;
        input.baseline = 250.;
        (h, input)
    }

    /// Seconds from release until full authority through the returning state.
    fn return_time(mode: i32, kph: f64, error: f64) -> f64 {
        let (mut h, mut input) = released(mode, kph, error);
        let mut previous = 25.;
        let mut full = None;
        for frame in 1..400 {
            input.now = f64::from(frame) / 100.;
            let cap = h.update(input);
            assert!(frame >= 20 || cap == 25.);
            assert!(cap >= previous && cap - previous <= 4.5 + 1e-9);
            if cap == 250. {
                full.get_or_insert(input.now);
            }
            if h.state == State::Waiting {
                assert!((2.1..2.35).contains(&input.now));
                return full.expect("full authority before handback");
            }
            previous = cap;
        }
        panic!("never recovered");
    }

    #[test]
    fn full_low_speed_authority_still_yields_until_the_plain_return_ends() {
        for sign in [-1., 1.] {
            for (force, pressed) in [(220., false), (300., true)] {
                let (mut h, mut input) = released(2, 15., 1.);
                for frame in 1..=100 {
                    input.now = f64::from(frame) / 100.;
                    h.update(input);
                }
                assert_eq!(h.cap, 250.);
                assert!(h.slow_return < 250.);
                (input.driver, input.pressed) = (sign * force, pressed);
                for frame in 101..=112 {
                    input.now = f64::from(frame) / 100.;
                    let expected = (250. - 20. * f64::from(frame - 100)).max(25.);
                    assert!((h.update(input) - expected).abs() < 1e-9);
                }
            }
        }
    }

    #[test]
    fn release_only_returns_sooner_at_low_speed_with_small_error() {
        for sign in [-1., 1.] {
            assert!(return_time(2, 15., sign) < 0.8);
            // Large error, higher speed and the offering mode keep the old rate.
            for (mode, kph, error) in [(2, 15., 40.), (2, 40., 1.), (2, 100., 1.), (3, 15., 1.)] {
                let time = return_time(mode, kph, sign * error);
                assert!((2.1..2.35).contains(&time), "{mode} {kph} {error} {time}");
            }
        }
    }

    #[test]
    fn low_speed_return_keeps_watching_while_the_baseline_still_rises() {
        for sign in [-1., 1.] {
            for growing_error in [false, true] {
                let mut h = SteeringHandover::default();
                let mut input = Input {
                    mode: 2,
                    now: 0.,
                    baseline: 25.,
                    minimum: 25.,
                    maximum: 250.,
                    driver: 0.,
                    threshold: 250.,
                    pressed: false,
                    assisting: false,
                    target_error: sign,
                    command_error: sign,
                    speed: 4.,
                    wheelbase: 2.82,
                    steer_ratio: 14.5,
                    active: true,
                    valid: true,
                };
                h.update(input);
                h.state = State::Returning;
                (h.cap, h.slow_return) = (25., 25.);
                let step = |h: &mut SteeringHandover, i: &mut Input| {
                    i.now += 0.01;
                    h.update(*i)
                };
                for tick in 1..=30 {
                    input.baseline = 25. + 2.8 * f64::from(tick);
                    step(&mut h, &mut input);
                }
                assert!(h.state == State::Returning && (h.cap - 109.).abs() < 1e-9);
                // Passing 40 km/h does not end the checks early.
                input.speed = 40.1 / 3.6;
                step(&mut h, &mut input);
                assert!(h.state == State::Returning);
                input.speed = 4.;
                if growing_error {
                    (input.baseline, input.target_error) = (250., sign * 40.);
                    let before = h.cap;
                    for _ in 0..20 {
                        step(&mut h, &mut input);
                    }
                    assert!(h.cap < before + 40.);
                } else {
                    // An unconfirmed lean yields although the baseline rises.
                    input.driver = sign * 300.;
                    for _ in 0..7 {
                        input.baseline += 2.8;
                        step(&mut h, &mut input);
                    }
                    assert_eq!(h.cap, 25.);
                }
            }
        }
    }

    #[test]
    fn a_new_press_yields_at_once_during_the_faster_return() {
        for sign in [-1., 1.] {
            let mut h = SteeringHandover::default();
            let mut input = Input {
                mode: 2,
                now: 0.,
                baseline: 250.,
                minimum: 25.,
                maximum: 250.,
                driver: 0.,
                threshold: 250.,
                pressed: false,
                assisting: false,
                target_error: 1.,
                command_error: 1.,
                speed: 4.,
                wheelbase: 2.82,
                steer_ratio: 14.5,
                active: true,
                valid: true,
            };
            h.update(input);
            h.state = State::Returning;
            (h.cap, h.slow_return) = (25., 25.);
            for frame in 1..=30 {
                input.now = f64::from(frame) / 100.;
                h.update(input);
            }
            assert!(h.state == State::Returning && h.cap > 150.);
            (input.driver, input.pressed) = (sign * 300., true);
            for frame in 31..=42 {
                input.now = f64::from(frame) / 100.;
                let before = h.cap;
                assert!(h.update(input) < before || before == 25.);
            }
            assert_eq!(h.cap, 25.);
        }
    }

    #[test]
    fn release_only_yields_on_a_light_repress_during_withdrawal() {
        for sign in [-1., 1.] {
            let mut h = SteeringHandover::default();
            for frame in 0..140 {
                let driver = match frame {
                    0..100 => 400.,
                    100..134 => 210.,
                    _ => 255.,
                };
                let cap = h.update(Input {
                    mode: 2,
                    now: f64::from(frame + 1) / 100.,
                    baseline: 25.,
                    minimum: 25.,
                    maximum: 250.,
                    driver: driver * sign,
                    threshold: 250.,
                    pressed: frame < 100 || frame == 139,
                    assisting: false,
                    target_error: 0.5,
                    command_error: 0.5,
                    speed: 15.,
                    wheelbase: 3.,
                    steer_ratio: 14.26,
                    active: true,
                    valid: true,
                });
                if frame == 138 {
                    assert_eq!(h.state, State::Withdrawing);
                    assert!(cap > 25. && cap < 45.);
                } else if frame == 139 {
                    assert_eq!(cap, 25.);
                }
            }
        }
    }

    #[test]
    fn assistance_takes_the_owned_cap_once_and_clears_evidence() {
        for cap in [25., 80., 200.] {
            let mut h = SteeringHandover::default();
            h.reset(3, Some(0.));
            h.state = State::Offering;
            h.cap = cap;
            h.armed_at = Some(0.);
            let mut i = Input {
                mode: 3,
                now: 0.04, // a late frame must not lose the handback
                baseline: 60.,
                minimum: 25.,
                maximum: 250.,
                driver: 400.,
                threshold: 250.,
                pressed: true,
                assisting: true,
                target_error: 8.,
                command_error: 8.,
                speed: 12.,
                wheelbase: 2.82,
                steer_ratio: 16.,
                active: true,
                valid: true,
            };
            assert_eq!(h.update(i), cap);
            assert!(h.state == State::Waiting && h.armed_at.is_none());
            i.now = 0.05;
            assert_eq!(h.update(i), 60.);
        }
    }

    fn floor_handback(mode: i32, kph: f64) -> (SteeringHandover, Input) {
        let (mut h, mut i) = released(mode, kph, 1.);
        i.baseline = i.minimum;
        for _ in 0..23 {
            i.now += 0.01;
            assert_eq!(h.update(i), 25.);
        }
        assert_eq!(h.state, State::Waiting);
        (h, i)
    }

    #[test]
    fn repress_after_minimum_handback_yields_only_when_confirmed() {
        for sign in [-1., 1.] {
            for command in [-6., 6.] {
                let (mut h, mut i) = floor_handback(2, 18.);
                (i.target_error, i.command_error) = (command, command);
                for k in 1..=20 {
                    i.now += 0.01;
                    i.driver = sign * if k <= 17 { 110. } else { 270. };
                    i.baseline = 25. + f64::from(k) * 4.5;
                    assert_eq!(h.update(i), i.baseline);
                }
                // Short tick, legacy already fell by 20.
                i.now += 0.006;
                (i.pressed, i.driver, i.baseline) = (true, sign * 275., 95.);
                assert_eq!(h.update(i), 95.);
                assert_eq!(h.state, State::Blocked);
                (i.pressed, i.driver) = (false, sign * 190.);
                for expected in [75., 55., 35., 25.] {
                    i.now += 0.01;
                    assert!((h.update(i) - expected).abs() < 1e-9);
                }
                i.driver = 0.;
                for _ in 0..19 {
                    i.now += 0.01;
                    assert_eq!(h.update(i), 25.);
                }
                i.baseline = 250.;
                for _ in 0..240 {
                    i.now += 0.01;
                    h.update(i);
                }
                assert_eq!(h.cap, 250.);
            }
        }
    }

    #[test]
    fn floor_handback_never_reduces_normal_recovery() {
        for case in [
            "ordinary",
            "weak",
            "one_spike",
            "reversal",
            "unconfirmed",
            "high",
            "cross",
            "full",
            "timeout",
            "invalid",
            "gap",
            "inactive",
            "mode",
            "offer",
        ] {
            let (mut h, mut i) = floor_handback(
                if case == "offer" { 3 } else { 2 },
                if case == "high" { 42. } else { 18. },
            );
            let mut tick = |mut sample: Input| {
                sample.now += 0.01;
                h.update(sample);
            };
            match case {
                "ordinary" => h.reset(2, Some(i.now)),
                "timeout" => {
                    for _ in 0..210 {
                        tick(i);
                        i.now += 0.01;
                    }
                }
                "gap" => i.now += 0.1,
                "cross" => tick(Input {
                    speed: 40. / 3.6,
                    ..i
                }),
                "full" => tick(Input {
                    baseline: 250.,
                    ..i
                }),
                "inactive" => tick(Input { active: false, ..i }),
                "invalid" => tick(Input { valid: false, ..i }),
                "mode" => tick(Input { mode: 3, ..i }),
                _ => {}
            }
            i.now += 0.01;
            for k in 0..20 {
                i.now += 0.01;
                i.driver = if k >= 16 && case != "one_spike" {
                    270.
                } else {
                    100.
                };
                i.baseline = 100.;
                assert_eq!(h.update(i), 100., "{case}");
            }
            if case == "weak" {
                for torque in [-204., -227., -161., 51., 213., 65.] {
                    i.now += 0.01;
                    (i.driver, i.baseline) = (torque, 105.);
                    assert_eq!(h.update(i), 105.);
                }
            } else {
                i.now += 0.01;
                i.driver = if case == "reversal" { -275. } else { 275. };
                (i.pressed, i.baseline) = (case != "unconfirmed", 80.);
                assert_eq!(h.update(i), 80., "{case}");
            }
            i.now += 0.01;
            (i.pressed, i.driver, i.baseline) = (false, 130., 85.);
            assert_eq!(h.update(i), 85., "{case}");
            assert_eq!(h.state, State::Waiting, "{case}");
        }
    }
}
