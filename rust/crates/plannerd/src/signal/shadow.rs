//! Read-only model-speed comparison, run after publishing the longitudinal plan.
use super::{
    evidence::{evaluate, EvidenceInput, CONFIRM_S},
    transport::Mode,
    PrepareAccel,
};
pub use super::evidence::TopicStatus;
use crate::{
    car_state::CarState,
    carrot::{CarrotPlanner, XState},
    model::Model,
    radar::Radar,
};
use serde_json::{json, Value};

const REPORT_S: f64 = 0.5;

pub struct Input<'a> {
    pub model_mono_ns: u64,
    pub received: f64,
    /// `carState`, `carControl`, `radarState`, and `modelV2`.
    pub services: [TopicStatus; 4],
    pub can_valid: bool,
    pub long_active: bool,
    pub car: &'a CarState,
    pub model: &'a Model,
    pub radar: &'a Radar,
    pub carrot: &'a CarrotPlanner,
    pub prepare_mode: Option<Mode>,
    pub yaw_deg_s: Option<f64>,
    pub target: f64,
    pub should_stop: bool,
}

fn round3(value: f64) -> f64 {
    format!("{value:.3}").parse().unwrap_or(value)
}

fn round4(value: f64) -> f64 {
    format!("{value:.4}").parse().unwrap_or(value)
}

fn x_state_name(state: XState) -> &'static str {
    match state {
        XState::Lead => "lead",
        XState::Cruise => "cruise",
        XState::E2eCruise => "e2eCruise",
        XState::E2eStop => "e2eStop",
        XState::E2ePrepare => "e2ePrepare",
        XState::E2eStopped => "e2eStopped",
        XState::E2eStopPrepare => "e2eStopPrepare",
    }
}

struct Report {
    rule: &'static str,
    phase: &'static str,
    reason: &'static str,
    elapsed_s: f64,
    shadow_a: f64,
    target_delta_kph: f64,
}

#[derive(Debug)]
struct Trial {
    name: &'static str,
    limit: PrepareAccel, // Never share the planner's acceleration limiter.
    since: Option<f64>,
    start: Option<f64>,
    last_report: f64,
    delta_a: f64,
    integral: f64,
}

impl Trial {
    fn new(name: &'static str) -> Self {
        Self {
            name,
            limit: PrepareAccel::default(),
            since: None,
            start: None,
            last_report: f64::NEG_INFINITY,
            delta_a: 0.,
            integral: 0.,
        }
    }

    fn step(
        &mut self,
        now: f64,
        dt: f64,
        previous: f64,
        target: f64,
        enter: bool,
        reason: &'static str,
    ) -> Option<Report> {
        if self.start.is_some() {
            // Integrate the previous interval only. This is a target difference,
            // not an estimate of vehicle response or of the actual stopping distance.
            self.integral += self.delta_a * dt;
        }
        if !reason.is_empty() {
            self.since = None;
            if self.start.is_none() {
                return None;
            }
            let result = self.report(now, "end", reason, target);
            self.limit = PrepareAccel::default();
            self.start = None;
            self.integral = 0.;
            self.delta_a = 0.;
            return Some(result);
        }

        if self.start.is_none() {
            if !enter {
                self.since = None;
                return None;
            }
            let since = *self.since.get_or_insert(now);
            if now - since < CONFIRM_S - 1e-9 {
                return None;
            }
            self.start = Some(now);
        }
        let shadow = self.limit.apply(target, previous, dt, true);
        self.delta_a = target - shadow;
        if self.start == Some(now) {
            return Some(self.report(now, "start", "red_model_drop", shadow));
        }
        if now - self.last_report >= REPORT_S {
            return Some(self.report(now, "sample", "holding", shadow));
        }
        None
    }

    fn report(
        &mut self,
        now: f64,
        phase: &'static str,
        reason: &'static str,
        shadow: f64,
    ) -> Report {
        self.last_report = now;
        let elapsed = self.start.map_or(0., |start| now - start);
        Report {
            rule: self.name,
            phase,
            reason,
            elapsed_s: round3(elapsed),
            shadow_a: shadow,
            target_delta_kph: round4(3.6 * self.integral),
        }
    }
}

/// Observe both replay policies on the model clock. The only output is a log event.
#[derive(Debug)]
pub struct SignalModelShadow {
    trials: [Trial; 2],
    grace: Trial,
    last_match: Option<f64>,
    grace_frames: u64,
    last_ns: u64,
    previous: f64,
    failed: bool,
}

impl Default for SignalModelShadow {
    fn default() -> Self {
        Self::new()
    }
}

impl SignalModelShadow {
    pub fn new() -> Self {
        Self {
            trials: [Trial::new("all_red"), Trial::new("bend")],
            grace: Trial::new("bend_grace"),
            last_match: None,
            grace_frames: 0,
            last_ns: 0,
            previous: 0.,
            failed: false,
        }
    }

    fn reset(&mut self) {
        self.trials = [Trial::new("all_red"), Trial::new("bend")];
        self.grace = Trial::new("bend_grace");
        self.last_match = None;
        self.grace_frames = 0;
        self.last_ns = 0;
        self.previous = 0.;
    }

    pub fn failed(&self) -> bool {
        self.failed
    }

    pub fn record<E>(
        &mut self,
        input: &Input<'_>,
        mut emit: impl FnMut(&str, Value) -> Result<(), E>,
    ) {
        if self.record_inner(input, &mut emit).is_err() {
            self.handle_failure(&mut emit);
        }
    }

    pub fn record_result<I, E>(
        &mut self,
        input: Result<Input<'_>, I>,
        mut emit: impl FnMut(&str, Value) -> Result<(), E>,
    ) {
        let result = match input {
            Ok(ref input) => self.record_inner(input, &mut emit),
            Err(_) => Err(()),
        };
        if result.is_err() {
            self.handle_failure(&mut emit);
        }
    }

    fn handle_failure<E>(&mut self, emit: &mut impl FnMut(&str, Value) -> Result<(), E>) {
        // A malformed optional input or a failed diagnostic must not interrupt planning.
        self.reset();
        if !self.failed {
            self.failed = true;
            let _ = emit(
                "signalModelShadow",
                json!({
                    "phase": "error",
                    "reason": "observation_failed",
                }),
            );
        }
    }

    fn record_inner<E>(
        &mut self,
        input: &Input<'_>,
        emit: &mut impl FnMut(&str, Value) -> Result<(), E>,
    ) -> Result<(), ()> {
        let ns = input.model_mono_ns;
        if ns == self.last_ns {
            return Ok(()); // liveTracks can trigger more than one plan per model frame.
        }
        let now = ns as f64 * 1e-9;
        let mut dt = (i128::from(ns) - i128::from(self.last_ns)) as f64 * 1e-9;
        let previous = self.previous;
        self.last_ns = ns;
        self.previous = if input.target.is_finite() {
            input.target
        } else {
            0.
        };
        let color = input.carrot.signal_observation_color;
        if color != 1
            && self.grace.since.is_none()
            && self.trials.iter().all(|trial| trial.since.is_none())
        {
            return Ok(());
        }

        let cs = input.car;
        let model = input.model;
        let carrot = input.carrot;
        let state = x_state_name(carrot.x_state);
        let evidence = evaluate(&EvidenceInput {
            now,
            dt,
            received: input.received,
            services: input.services,
            can_valid: input.can_valid,
            long_active: input.long_active,
            car: cs,
            model,
            radar: input.radar,
            carrot,
            prepare_mode: input.prepare_mode,
            yaw_deg_s: input.yaw_deg_s,
            target: input.target,
            should_stop: input.should_stop,
        });
        if evidence.reason == "model_gap" {
            dt = 0.;
        }
        // Independent comparison only. A mismatch cannot start or confirm a
        // trial. Both the model and the measured speed must still imply slowing.
        let mut grace_reason = evidence.reason;
        if evidence.reason.is_empty() {
            self.last_match = Some(now);
        } else if self.grace.start.is_some()
            && evidence.brief_mismatch(now, self.last_match, cs.v_ego * 3.6)
        {
            grace_reason = "";
            self.grace_frames += 1;
        }

        let ego_kph = cs.v_ego * 3.6;
        let ego_kph = (cs.v_ego.is_finite() && ego_kph.is_finite()).then_some(ego_kph);
        let target_a = input.target.is_finite().then_some(input.target);
        let prepare_reason = carrot.prepare_decision.as_ref().map(|d| d.reason.as_str());
        let current_target = self.previous;
        let grace_frames = self.grace_frames;
        let [all_red, bend_trial] = &mut self.trials;
        let grace = &mut self.grace;
        for (comparison, trial) in [(false, all_red), (false, bend_trial), (true, grace)] {
            let trial_enter = evidence.enter && (trial.name == "all_red" || evidence.bend);
            let trial_reason = if comparison {
                grace_reason
            } else {
                evidence.reason
            };
            if let Some(report) =
                trial.step(now, dt, previous, current_target, trial_enter, trial_reason)
            {
                let mut payload = json!({
                    "rule": report.rule,
                    "phase": report.phase,
                    "reason": report.reason,
                    "elapsed_s": report.elapsed_s,
                    "shadow_a": report.shadow_a,
                    "target_delta_kph": report.target_delta_kph,
                    "model_mono_ns": ns,
                    "frame_id": model.frame_id,
                    "color": color,
                    "v0_kph": evidence.v0,
                    "v3_kph": evidence.v3,
                    "v5_kph": evidence.v5,
                    "y_end_m": evidence.y,
                    "yaw_deg_s": evidence.yaw,
                    "x_state": state,
                    "ego_kph": ego_kph,
                    "target_a": target_a,
                    "prepare_reason": prepare_reason,
                });
                if comparison {
                    payload["mismatch_frames"] = json!(grace_frames);
                }
                emit(
                    if comparison {
                        "signalModelShadowGrace"
                    } else {
                        "signalModelShadow"
                    },
                    payload,
                )
                .map_err(|_| ())?;
            }
        }
        if !grace_reason.is_empty() {
            self.grace_frames = 0;
            self.last_match = None;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        carrot::TrafficState, parameters::Parameters,
        signal::prepare::Decision as PrepareDecision, Error,
    };
    use openpilot_cereal::log_capnp::LaneChangeState;

    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(match key {
                "MyDrivingMode" => 3,
                "TrafficLightDetectMode" => 2,
                _ => 0,
            })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }

    fn prepare_decision(reason: &str) -> PrepareDecision {
        PrepareDecision {
            ease_only: false,
            ease_entry: false,
            recovering: false,
            active: false,
            entered: false,
            reason: reason.into(),
            track_id: -1,
            distance_range: None,
            track_ids: Vec::new(),
            priority: "none",
            priority_ids: Vec::new(),
            side_green_ids: Vec::new(),
            evidence_kind: "housing",
            support_interval: None,
        }
    }

    struct Harness {
        car: CarState,
        model: Model,
        radar: Radar,
        carrot: CarrotPlanner,
        can_valid: bool,
        long_active: bool,
        valid: [bool; 4],
        alive: [bool; 4],
        prepare_mode: Option<Mode>,
        yaw_deg_s: Option<f64>,
        observer: SignalModelShadow,
        events: Vec<Value>,
        grace_events: Vec<Value>,
        clock: f64,
        model_mono_ns: u64,
    }

    impl Harness {
        fn new() -> Self {
            let ts: Vec<f64> = (0_u32..33)
                .map(|i| 10. * (f64::from(i) / 32.).powi(2))
                .collect();
            let vs: Vec<f64> = ts.iter().map(|t| 20. - t).collect();
            let mut model = Model::default();
            model.velocity.t = ts;
            model.velocity.x = vs;
            model.position.y = vec![0.; 33];
            model.meta.lane_change_state = LaneChangeState::Off;
            let mut carrot = CarrotPlanner::new(&mut Settings).unwrap();
            carrot.x_state = XState::E2eCruise;
            carrot.traffic_state = TrafficState::Green;
            carrot.prepare_decision = Some(prepare_decision("no_red"));
            carrot.signal_observation_color = 1;
            let mut harness = Self {
                car: CarState {
                    v_ego: 20.,
                    ..CarState::default()
                },
                model,
                radar: Radar::default(),
                carrot,
                can_valid: true,
                long_active: true,
                valid: [true; 4],
                alive: [true; 4],
                prepare_mode: Some(Mode::Prepare),
                yaw_deg_s: Some(0.),
                observer: SignalModelShadow::new(),
                events: Vec::new(),
                grace_events: Vec::new(),
                clock: 100.,
                model_mono_ns: 0,
            };
            harness.run(1, 0., 0.05); // establish the previous plan
            harness
        }

        fn mismatch(&mut self, offset: f64, slope: f64) {
            self.model.velocity.x = self
                .model
                .velocity
                .t
                .iter()
                .map(|t| 20. + offset / 3.6 - slope * t)
                .collect();
        }

        fn record_current(&mut self, target: f64, should_stop: bool) {
            let services = std::array::from_fn(|i| TopicStatus {
                valid: self.valid[i],
                alive: self.alive[i],
                receive_time: self.clock,
            });
            let input = Input {
                model_mono_ns: self.model_mono_ns,
                received: self.clock + 0.01,
                services,
                can_valid: self.can_valid,
                long_active: self.long_active,
                car: &self.car,
                model: &self.model,
                radar: &self.radar,
                carrot: &self.carrot,
                prepare_mode: self.prepare_mode,
                yaw_deg_s: self.yaw_deg_s,
                target,
                should_stop,
            };
            let events = &mut self.events;
            let grace_events = &mut self.grace_events;
            self.observer.record(&input, |name, event| -> Result<(), ()> {
                let encoded = serde_json::to_string(&event).unwrap();
                assert!(!encoded.contains("NaN"));
                if name == "signalModelShadowGrace" {
                    assert_eq!(event["rule"], "bend_grace");
                    grace_events.push(event);
                    return Ok(());
                }
                assert_eq!(name, "signalModelShadow");
                events.push(event);
                Ok(())
            });
        }

        fn run(&mut self, n: usize, target: f64, step: f64) {
            for _ in 0..n {
                self.clock += step;
                self.model_mono_ns = (self.clock * 1e9).round() as u64;
                self.model.frame_id += 1;
                self.record_current(target, false);
            }
        }
    }

    #[test]
    fn red_then_green_independent_trials_and_no_control_writes() {
        let mut h = Harness::new();
        h.run(11, 0., 0.05);
        let phases: Vec<_> = h
            .events
            .iter()
            .map(|e| (e["phase"].as_str().unwrap(), e["rule"].as_str().unwrap()))
            .collect();
        assert_eq!(phases, vec![("start", "all_red")]);
        let first = &h.events[0];
        assert!((first["v3_kph"].as_f64().unwrap() - 61.2).abs() < 1e-6);
        assert!((first["v5_kph"].as_f64().unwrap() - 54.).abs() < 1e-6);
        assert_eq!(first["prepare_reason"], "no_red");
        assert_eq!(first["x_state"], "e2eCruise");
        h.model.position.y[32] = -8.;
        h.run(11, 0., 0.05);
        let starts: Vec<_> = h
            .events
            .iter()
            .filter(|e| e["phase"] == "start")
            .map(|e| e["rule"].as_str().unwrap())
            .collect();
        assert_eq!(starts, vec!["all_red", "bend"]);
        h.run(45, 0., 0.05);
        assert!((h.events.last().unwrap()["shadow_a"].as_f64().unwrap() - (-0.5)).abs() < 1e-9);
        h.carrot.signal_observation_color = 2;
        h.run(40, 0., 0.05);
        let ends: Vec<_> = h.events.iter().filter(|e| e["phase"] == "end").collect();
        assert_eq!(ends.len(), 2);
        assert!(ends
            .iter()
            .all(|e| e["reason"] == "green" && e["shadow_a"].as_f64() == Some(0.)));
        let d0 = ends[0]["target_delta_kph"].as_f64().unwrap();
        let d1 = ends[1]["target_delta_kph"].as_f64().unwrap();
        assert!(d0 > d1 && d1 > 0.);
        assert!(h.events.len() < 18);
        assert!(!h.carrot.prepare_control_active && h.carrot.x_state == XState::E2eCruise);
        assert!(h.long_active);
    }

    #[test]
    fn yaw_entry_stronger_braking_and_recovery() {
        let mut h = Harness::new();
        h.yaw_deg_s = Some(-1.6);
        h.run(12, -1., 0.05);
        assert_eq!(h.events.len(), 2);
        assert!(h
            .events
            .iter()
            .all(|e| e["shadow_a"].as_f64() == Some(-1.)));
        h.yaw_deg_s = None;
        h.model.velocity.x = h.model.velocity.t.iter().map(|t| 20. - 0.25 * t).collect();
        h.carrot.x_state = XState::E2eStopPrepare;
        h.run(10, -1., 0.05);
        h.model.velocity.x = vec![20.; 33];
        h.run(1, 0., 0.05);
        let last_two = &h.events[h.events.len() - 2..];
        assert!(last_two.iter().all(|e| e["phase"] == "end"
            && e["reason"] == "model_recovered"
            && e["target_delta_kph"].as_f64() == Some(0.)));
    }

    #[test]
    fn curve_needs_both_red_and_a_sustained_model_drop() {
        let mut h = Harness::new();
        h.model.position.y[32] = 10.;
        h.carrot.signal_observation_color = 0;
        h.run(25, 0., 0.05);
        h.carrot.signal_observation_color = 1;
        h.model.velocity.x = vec![20.; 33];
        h.run(25, 0., 0.05);
        h.model.velocity.x = h.model.velocity.t.iter().map(|t| 20. - t).collect();
        h.model.meta.lane_change_state = LaneChangeState::LaneChangeStarting;
        h.run(25, 0., 0.05);
        h.model.meta.lane_change_state = LaneChangeState::Off;
        h.run(9, 0., 0.05);
        assert!(h.events.is_empty());
    }

    #[test]
    fn target_difference_integrates_only_completed_intervals() {
        let mut h = Harness::new();
        h.run(11, 0., 0.05);
        h.run(1, 0., 0.05);
        h.carrot.signal_observation_color = 2;
        h.run(1, 0., 0.05);
        let last = h.events.last().unwrap();
        let expected = 3.6 * 0.05 * (0.0125 + 0.025);
        assert!((last["target_delta_kph"].as_f64().unwrap() - expected).abs() < 0.00005);
        assert!((last["elapsed_s"].as_f64().unwrap() - 0.1).abs() < 1e-9);
    }

    #[test]
    fn cancel_and_clear_history() {
        let reasons = [
            "brake",
            "gas",
            "lane_change",
            "lead",
            "lost_red",
            "mixed",
            "disabled",
            "invalid_input",
            "invalid_trajectory",
            "model_gap",
            "planner_handover",
            "control_inactive",
            "speed",
            "speed_mismatch",
        ];
        for reason in reasons {
            let mut h = Harness::new();
            h.run(14, 0., 0.05);
            match reason {
                "brake" => h.car.brake_pressed = true,
                "gas" => h.car.gas_pressed = true,
                "lane_change" => h.car.right_blinker = true,
                "lead" => {
                    h.radar.lead_two.status = true;
                    h.radar.lead_two.d_rel = 50.;
                }
                "lost_red" => h.carrot.signal_observation_color = 0,
                "mixed" => h.carrot.signal_observation_color = 3,
                "disabled" => h.prepare_mode = Some(Mode::Off),
                "invalid_input" => h.valid[2] = false,
                "invalid_trajectory" => h.model.velocity.x[32] = f64::NAN,
                "model_gap" => {}
                "planner_handover" => h.carrot.x_state = XState::E2eStop,
                "control_inactive" => h.long_active = false,
                "speed" => h.car.v_ego = 5.,
                "speed_mismatch" => h.model.velocity.x = vec![10.; 33],
                _ => unreachable!(),
            }
            let step = if reason == "model_gap" { 0.25 } else { 0.05 };
            h.run(1, 0., step);
            let last = h.events.last().unwrap();
            assert_eq!(last["phase"], "end", "{reason}");
            assert_eq!(last["reason"], reason, "{reason}");
            assert!(h.observer.trials.iter().all(|trial| trial.since.is_none()));
        }
    }

    #[test]
    fn nonfinite_target_cancels_with_null_target_a_and_zero_shadow_a() {
        let mut h = Harness::new();
        h.run(14, 0., 0.05);
        h.run(1, f64::NAN, 0.05);
        let last = h.events.last().unwrap();
        assert_eq!(last["phase"], "end");
        assert_eq!(last["reason"], "invalid_input");
        assert!(last["target_a"].is_null());
        assert_eq!(last["shadow_a"].as_f64(), Some(0.));
    }

    #[test]
    fn no_confirmation_across_gap_or_repeated_radar_trigger() {
        let mut h = Harness::new();
        h.run(9, 0., 0.05);
        for _ in 0..20 {
            h.record_current(-1., false);
        }
        h.run(1, 0., 0.3);
        h.run(10, 0., 0.05);
        assert!(h.events.is_empty());
        h.run(1, 0., 0.05);
        assert_eq!(h.events[0]["phase"], "start");
        assert!((h.events[0]["shadow_a"].as_f64().unwrap() - (-0.0125)).abs() < 1e-9);
    }

    #[test]
    fn diagnostic_failure_cannot_escape() {
        let mut h = Harness::new();
        for _ in 0..15 {
            h.clock += 0.05;
            h.model_mono_ns = (h.clock * 1e9).round() as u64;
            h.model.frame_id += 1;
            let services = std::array::from_fn(|i| TopicStatus {
                valid: h.valid[i],
                alive: h.alive[i],
                receive_time: h.clock,
            });
            let input = Input {
                model_mono_ns: h.model_mono_ns,
                received: h.clock + 0.01,
                services,
                can_valid: h.can_valid,
                long_active: h.long_active,
                car: &h.car,
                model: &h.model,
                radar: &h.radar,
                carrot: &h.carrot,
                prepare_mode: h.prepare_mode,
                yaw_deg_s: h.yaw_deg_s,
                target: 0.,
                should_stop: false,
            };
            h.observer
                .record(&input, |_, _| -> Result<(), &'static str> {
                    Err("log sink unavailable")
                });
        }
        assert!(h.observer.failed());
        assert!(!h.carrot.prepare_control_active);

        let mut observer = SignalModelShadow::new();
        let mut errors = Vec::new();
        for _ in 0..2 {
            observer.record_result(Err::<Input<'_>, _>("bad input"), |name, value| {
                assert_eq!(name, "signalModelShadow");
                errors.push(value);
                Ok::<(), ()>(())
            });
        }
        assert!(observer.failed());
        assert_eq!(errors.len(), 1);
        assert_eq!(errors[0]["phase"], "error");
        assert_eq!(errors[0]["reason"], "observation_failed");
    }

    #[test]
    fn comparison_never_arms_during_mismatch() {
        let mut h = Harness::new();
        h.model.position.y[32] = -12.;
        h.run(9, 0., 0.05);
        h.mismatch(6., 1.5);
        h.run(30, 0., 0.05);
        h.mismatch(0., 1.5);
        h.run(10, 0., 0.05);
        assert!(h.grace_events.is_empty() && h.events.is_empty());
        h.run(1, 0., 0.05);
        assert_eq!(
            h.grace_events[0]["frame_id"],
            h.events.last().unwrap()["frame_id"]
        );
    }

    #[test]
    fn short_offset_only_extends_the_active_bend_comparison() {
        let mut h = Harness::new();
        h.yaw_deg_s = Some(2.);
        h.run(15, 0., 0.05);
        h.mismatch(6., 1.5);
        h.run(5, 0., 0.05);
        let last_two: Vec<_> = h.events[h.events.len() - 2..]
            .iter()
            .map(|e| e["reason"].as_str().unwrap())
            .collect();
        assert_eq!(last_two, vec!["speed_mismatch", "speed_mismatch"]);
        assert_eq!(h.grace_events.len(), 1);
        h.mismatch(0., 1.5);
        h.run(3, 0., 0.05);
        h.carrot.signal_observation_color = 2;
        h.run(1, 0., 0.05);
        let end = h.grace_events.last().unwrap();
        assert_eq!(end["phase"], "end");
        assert_eq!(end["reason"], "green");
        assert_eq!(end["mismatch_frames"].as_u64(), Some(5));
        assert!(
            end["target_delta_kph"].as_f64().unwrap()
                > h.events.last().unwrap()["target_delta_kph"].as_f64().unwrap()
        );
        h.carrot.signal_observation_color = 1;
        h.run(11, 0., 0.05);
        assert_eq!(
            h.grace_events.last().unwrap()["mismatch_frames"].as_u64(),
            Some(0)
        );
    }

    #[test]
    fn comparison_rejects_prolonged_large_or_recovered_offsets() {
        for (offset, slope, frames) in [
            (6., 1.5, 6),
            (-6., 1.5, 6),
            (8.1, 1.5, 1),
            (6., 0.5, 1),
            (-6., 0.1, 1),
        ] {
            let mut h = Harness::new();
            h.model.position.y[32] = 8.;
            h.run(11, 0., 0.05);
            h.mismatch(offset, slope);
            h.run(frames, 0., 0.05);
            let last = h.grace_events.last().unwrap();
            assert_eq!(last["reason"], "speed_mismatch", "offset={offset} slope={slope}");
            assert_eq!(
                last["mismatch_frames"].as_u64(),
                Some((frames - 1) as u64),
                "offset={offset} slope={slope}"
            );
        }
    }

    #[test]
    fn mismatch_never_delays_other_exits() {
        for reason in [
            "lost_red",
            "brake",
            "lead",
            "model_gap",
            "planner_handover",
            "lane_change",
            "invalid_input",
        ] {
            let mut h = Harness::new();
            h.model.position.y[32] = 8.;
            h.run(11, 0., 0.05);
            h.mismatch(6., 1.5);
            h.run(1, 0., 0.05);
            match reason {
                "lost_red" => h.carrot.signal_observation_color = 0,
                "brake" => h.car.brake_pressed = true,
                "lead" => {
                    h.radar.lead_one.status = true;
                    h.radar.lead_one.d_rel = 20.;
                }
                "planner_handover" => h.carrot.x_state = XState::E2eStop,
                "lane_change" => h.car.right_blinker = true,
                "invalid_input" => h.valid[3] = false,
                "model_gap" => {}
                _ => unreachable!(),
            }
            let step = if reason == "model_gap" { 0.2 } else { 0.05 };
            h.run(1, 0., step);
            assert_eq!(h.grace_events.last().unwrap()["reason"], reason, "{reason}");
            assert!(h.observer.grace.since.is_none(), "{reason}");
        }
    }
}
