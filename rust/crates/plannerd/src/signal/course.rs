//! Optional red-light speed assistance for closed-course trials.
use super::{
    evidence::{evaluate, EvidenceInput, TopicStatus, CONFIRM_S},
    start::front,
    transport::{numeric, Mode},
    PrepareAccel,
};
use crate::{
    car_state::CarState,
    carrot::{CarrotPlanner, XState},
    model::Model,
    radar::Radar,
    traffic_stop::entry_allowed,
    Error,
};
use serde_json::{json, Value};

pub const MAX_RUN: f64 = 3.0;
pub const MAX_REDUCTION: f64 = 0.5;
pub const REARM_S: f64 = 10.0;

fn truthy(value: &Value) -> bool {
    match value {
        Value::Null => false,
        Value::Bool(v) => *v,
        Value::Array(v) => !v.is_empty(),
        Value::Object(v) => !v.is_empty(),
        Value::String(v) => !v.is_empty(),
        Value::Number(v) => v.as_f64() != Some(0.),
    }
}

fn extract_camera_red(obs: Option<&Value>, now: f64) -> Result<Option<(String, i64, f64)>, Error> {
    let malformed = || Error::Contract("malformed course observation");
    let Some(obs) = obs.filter(|v| truthy(v)) else {
        return Ok(None);
    };
    let obj = obs.as_object().ok_or_else(malformed)?;
    let timestamp = obj
        .get("timestamp")
        .and_then(numeric)
        .ok_or_else(malformed)?;
    if !timestamp.is_finite() || !(0. ..=0.30).contains(&(now - timestamp)) {
        return Ok(None);
    }
    let session = obj.get("session").ok_or_else(malformed)?;
    if !truthy(session) {
        return Ok(None);
    }
    let Some(session_str) = session.as_str() else {
        return Ok(None);
    };
    let frame_id = obj.get("frame_id").ok_or_else(malformed)?;
    let Some(frame_id) = frame_id
        .as_i64()
        .or_else(|| frame_id.as_bool().map(i64::from))
    else {
        return Ok(None);
    };
    if frame_id < 0 {
        return Ok(None);
    }
    let tracks = obj
        .get("tracks")
        .and_then(Value::as_array)
        .ok_or_else(malformed)?;
    let mut red = false;
    for track in tracks {
        let track = track.as_object().ok_or_else(malformed)?;
        let age = track.get("age").ok_or_else(malformed)?;
        if numeric(age) != Some(0.) {
            continue;
        }
        let box_val = track.get("box").ok_or_else(malformed)?;
        let bounds: Option<[f64; 4]> = serde_json::from_value(box_val.clone()).ok();
        let Some(bounds) = bounds else {
            continue;
        };
        if !front(bounds) {
            continue;
        }
        let raw = track
            .get("evidence")
            .and_then(Value::as_object)
            .and_then(|ev| ev.get("raw"))
            .ok_or_else(malformed)?
            .as_str();
        let state = track.get("state").ok_or_else(malformed)?.as_str();
        if raw == Some("green") || state == Some("green") {
            return Ok(None);
        }
        if raw == Some("red") && state == Some("red") {
            let observations = track
                .get("observations")
                .and_then(numeric)
                .ok_or_else(malformed)?;
            if observations >= 3. {
                red = true;
            }
        }
    }
    Ok(red.then(|| (session_str.to_owned(), frame_id, timestamp)))
}

/// Require a confirmed, currently visible track from the preparation camera
/// transport too. The display color alone is insufficient for this trial.
pub fn current_red(obs: Option<&Value>, now: f64) -> bool {
    extract_camera_red(obs, now).ok().flatten().is_some()
}

pub struct CourseInput<'a> {
    pub model_mono_ns: u64,
    /// `carState`, `carControl`, `radarState`, and `modelV2`.
    pub services: [TopicStatus; 4],
    /// `selfdriveState` and `controlsState`.
    pub state_services: [TopicStatus; 2],
    pub can_valid: bool,
    pub long_active: bool,
    pub drive: bool,
    pub enabled: bool,
    pub experimental: bool,
    pub force_decel: bool,
    pub car: &'a CarState,
    pub model: &'a Model,
    pub radar: &'a Radar,
    pub carrot: &'a CarrotPlanner,
    pub prepare_mode: Option<Mode>,
    pub yaw_deg_s: Option<f64>,
    pub course_observation: Option<&'a Value>,
}

#[derive(Debug)]
pub struct BendRun {
    since: Option<f64>,
    start: Option<f64>,
    last_match: Option<f64>,
    last_camera: Option<(String, i64, f64)>,
    last_model: u64,
    limit: PrepareAccel,
    reason: &'static str,
}

impl Default for BendRun {
    fn default() -> Self {
        Self::new()
    }
}

impl BendRun {
    pub fn new() -> Self {
        Self {
            since: None,
            start: None,
            last_match: None,
            last_camera: None,
            last_model: 0,
            limit: PrepareAccel::default(),
            reason: "waiting",
        }
    }

    pub fn start(&self) -> Option<f64> {
        self.start
    }

    pub fn reason(&self) -> &'static str {
        self.reason
    }

    fn reject(&mut self, reason: &'static str) -> Option<f64> {
        self.since = None;
        self.last_match = None;
        self.last_camera = None;
        self.reason = reason;
        None
    }

    pub fn step(
        &mut self,
        input: &CourseInput<'_>,
        target: f64,
        previous: f64,
        now: f64,
    ) -> Result<Option<f64>, Error> {
        let cs = input.car;
        let carrot = input.carrot;
        let ns = input.model_mono_ns;
        let dt = (i128::from(ns) - i128::from(self.last_model)) as f64 * 1e-9;
        self.last_model = ns;
        if let Some(start) = self.start {
            if now - start >= MAX_RUN - 1e-9 {
                return Ok(self.reject("time_limit"));
            }
        }
        if !input.drive
            || cs.standstill
            || !input.enabled
            || input.experimental
            || input.force_decel
            || !input.state_services.iter().all(|s| s.fresh(now))
            || !entry_allowed(cs.steering_angle_deg)
            || carrot.traffic_starting_count != 0
            || carrot.user_stop_distance >= 0.
            || carrot.soft_hold_active != 0
            || !matches!(carrot.config.traffic_light_mode, 1 | 2)
            || carrot.prepare_control_active
            || carrot.x_state != XState::E2eCruise
        {
            return Ok(self.reject("handover"));
        }
        // Reject duplicate model frames as well as gaps. No radar-only extension.
        let t = ns as f64 * 1e-9;
        let evidence = evaluate(&EvidenceInput {
            now: t,
            dt,
            received: now,
            services: input.services,
            can_valid: input.can_valid,
            long_active: input.long_active,
            car: cs,
            model: input.model,
            radar: input.radar,
            carrot,
            prepare_mode: input.prepare_mode,
            yaw_deg_s: input.yaw_deg_s,
            target,
            should_stop: false,
        });
        if !evidence.reason.is_empty() {
            if self.start.is_none() || !evidence.brief_mismatch(t, self.last_match, cs.v_ego * 3.6)
            {
                return Ok(self.reject(evidence.reason));
            }
        } else {
            self.last_match = Some(t);
        }
        let Some(camera) = extract_camera_red(input.course_observation, now)? else {
            return Ok(self.reject("camera"));
        };
        if let Some((session, frame, stamp)) = &self.last_camera {
            if (&camera.0, camera.1, camera.2) != (session, *frame, *stamp) {
                let dt_cam = camera.2 - *stamp;
                if camera.0 != *session || camera.1 <= *frame || !(dt_cam > 0. && dt_cam <= 0.25) {
                    return Ok(self.reject("camera_gap"));
                }
            }
        }
        self.last_camera = Some(camera);
        if self.start.is_none() {
            if !evidence.enter || !evidence.bend || target <= -0.5 {
                return Ok(self.reject("entry"));
            }
            let since = *self.since.get_or_insert(t);
            if t - since < CONFIRM_S - 1e-9 {
                return Ok(None);
            }
            self.start = Some(now);
        }
        self.reason = "active";
        let cap = self.limit.apply(target, previous, dt, true);
        Ok(Some((target - MAX_REDUCTION).max(cap)))
    }
}

/// Recheck the switch on every enabled cycle. Require a new approach after each intervention.
#[derive(Debug, Default)]
pub struct CourseSession {
    run: Option<BendRun>,
    next_poll: f64,
    next_report: f64,
    rearm_after: Option<f64>,
}

impl CourseSession {
    pub fn for_vehicle(
        openpilot_longitudinal_control: bool,
        passive: bool,
        not_car: bool,
    ) -> Option<Self> {
        if !openpilot_longitudinal_control || passive || not_car {
            return None;
        }
        Some(Self::new())
    }

    pub fn new() -> Self {
        Self::default()
    }

    pub fn run(&self) -> Option<&BendRun> {
        self.run.as_ref()
    }

    pub fn poll_throttled(&self, now: f64) -> bool {
        now < self.next_poll
    }

    pub fn fail<E>(&mut self, now: f64, emit: &mut impl FnMut(&str, Value) -> Result<(), E>) {
        // An unreadable switch, malformed optional data or a diagnostic error must
        // leave the original planner output untouched.
        self.next_poll = now + 0.5;
        let _ = self.end(now, "error", emit);
    }

    fn end<E>(
        &mut self,
        now: f64,
        reason: &'static str,
        emit: &mut impl FnMut(&str, Value) -> Result<(), E>,
    ) -> Result<(), E> {
        let run = self.run.take();
        if let Some(run) = run {
            if let Some(start) = run.start {
                self.rearm_after = Some(now + REARM_S);
                emit(
                    "signalModelCourse",
                    json!({
                        "phase": "end",
                        "reason": reason,
                        "elapsed_s": now - start,
                    }),
                )?;
            }
        }
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    pub fn limit<S, E>(
        &mut self,
        input: &CourseInput<'_>,
        target: f64,
        previous: f64,
        now: f64,
        blocked: bool,
        mut read_switch: impl FnMut() -> Result<bool, S>,
        mut emit: impl FnMut(&str, Value) -> Result<(), E>,
    ) -> f64 {
        if now < self.next_poll {
            return target;
        }
        match self.limit_inner(
            input,
            target,
            previous,
            now,
            blocked,
            &mut read_switch,
            &mut emit,
        ) {
            Ok(result) => result,
            Err(()) => {
                self.fail(now, &mut emit);
                target
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn limit_inner<S, E>(
        &mut self,
        input: &CourseInput<'_>,
        target: f64,
        previous: f64,
        now: f64,
        blocked: bool,
        read_switch: &mut impl FnMut() -> Result<bool, S>,
        emit: &mut impl FnMut(&str, Value) -> Result<(), E>,
    ) -> Result<f64, ()> {
        if !read_switch().map_err(|_| ())? {
            self.next_poll = now + 0.5;
            self.end(now, "off", emit).map_err(|_| ())?;
            return Ok(target);
        }
        if let Some(rearm_after) = self.rearm_after {
            if now < rearm_after || input.carrot.signal_observation_color != 2 {
                return Ok(target);
            }
            self.rearm_after = None;
        }
        if blocked || !previous.is_finite() {
            self.end(now, "planner", emit).map_err(|_| ())?;
            return Ok(target);
        }
        let run = self.run.get_or_insert_with(BendRun::new);
        let started = run.start.is_some();
        let result = run.step(input, target, previous, now).map_err(|_| ())?;
        let Some(result) = result else {
            let reason = run.reason;
            if started {
                self.end(now, reason, emit).map_err(|_| ())?;
            }
            return Ok(target);
        };
        if !started || now >= self.next_report {
            let start = run.start.ok_or(())?;
            self.next_report = now + 0.5;
            emit(
                "signalModelCourse",
                json!({
                    "phase": if started { "sample" } else { "start" },
                    "frame_id": input.model.frame_id,
                    "elapsed_s": now - start,
                    "target_a": target,
                    "limited_a": result,
                }),
            )
            .map_err(|_| ())?;
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        carrot::TrafficState,
        parameters::Parameters,
        signal::{
            evidence::MAX_GAP_S,
            longitudinal::{Constraints, Input as SignalInput, Output as SignalOutput},
            prepare::Decision as PrepareDecision,
        },
        tesla_traffic_stop::Decision as TrafficDecision,
        types::{MpcSource, PlannerMode},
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

    struct StepOpts {
        park: bool,
        target: f64,
        dt: f64,
        camera: bool,
        reset: bool,
    }

    impl Default for StepOpts {
        fn default() -> Self {
            Self {
                park: false,
                target: 0.,
                dt: 0.05,
                camera: true,
                reset: false,
            }
        }
    }

    struct Rig {
        car: CarState,
        model: Model,
        radar: Radar,
        carrot: CarrotPlanner,
        can_valid: bool,
        long_active: bool,
        drive: bool,
        enabled: bool,
        experimental: bool,
        force_decel: bool,
        valid: [bool; 4],
        alive: [bool; 4],
        state_valid: [bool; 2],
        state_alive: [bool; 2],
        prepare_mode: Option<Mode>,
        yaw_deg_s: Option<f64>,
        course_observation: Option<Value>,
        params_enabled: bool,
        params_error: bool,
        session: CourseSession,
        constraints: Constraints,
        model_course_active: bool,
        fcw: bool,
        mpc_mode: PlannerMode,
        mpc_source: MpcSource,
        mpc_solution_status: i32,
        stop_line_decision: Option<TrafficDecision>,
        output_should_stop: bool,
        output_a_target: f64,
        output_v_target_now: f64,
        output_j_target_now: f64,
        a_desired: f64,
        coasting_target: f64,
        clock: f64,
        model_mono_ns: u64,
        events: Vec<Value>,
    }

    impl Rig {
        fn new() -> Self {
            let ts: Vec<f64> = (0_u32..33)
                .map(|i| 10. * (f64::from(i) / 32.).powi(2))
                .collect();
            let vs: Vec<f64> = ts.iter().map(|t| 20. - t).collect();
            let mut model = Model::default();
            model.velocity.t = ts;
            model.velocity.x = vs;
            model.position.y = vec![0.; 33];
            model.position.y[32] = -10.;
            model.meta.lane_change_state = LaneChangeState::Off;
            let mut carrot = CarrotPlanner::new(&mut Settings).unwrap();
            carrot.config.traffic_light_mode = 2;
            carrot.x_state = XState::E2eCruise;
            carrot.traffic_state = TrafficState::Green;
            carrot.prepare_decision = Some(prepare_decision("no_red"));
            carrot.signal_observation_color = 1;
            carrot.user_stop_distance = -1.;
            carrot.traffic_starting_count = 0;
            carrot.soft_hold_active = 0;
            Self {
                car: CarState {
                    v_ego: 20.,
                    a_ego: 0.,
                    steering_angle_deg: 0.,
                    ..CarState::default()
                },
                model,
                radar: Radar::default(),
                carrot,
                can_valid: true,
                long_active: true,
                drive: true,
                enabled: false,
                experimental: false,
                force_decel: false,
                valid: [true; 4],
                alive: [true; 4],
                state_valid: [true; 2],
                state_alive: [true; 2],
                prepare_mode: Some(Mode::Prepare),
                yaw_deg_s: Some(0.),
                course_observation: None,
                params_enabled: true,
                params_error: false,
                session: CourseSession::new(),
                constraints: Constraints::default(),
                model_course_active: false,
                fcw: false,
                mpc_mode: PlannerMode::Acc,
                mpc_source: MpcSource::Cruise,
                mpc_solution_status: 0,
                stop_line_decision: None,
                output_should_stop: false,
                output_a_target: 0.,
                output_v_target_now: 20.,
                output_j_target_now: 0.,
                a_desired: 0.,
                coasting_target: 0.,
                clock: 100.,
                model_mono_ns: 0,
                events: Vec::new(),
            }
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

        fn step(&mut self, opts: StepOpts) -> f64 {
            self.clock += opts.dt;
            self.drive = !opts.park;
            self.car.standstill = opts.park;
            self.car.v_ego = if opts.park { 0. } else { 20. };
            self.long_active = !opts.park;
            self.enabled = !opts.park;
            self.model_mono_ns = (self.clock * 1e9).round() as u64;
            self.model.frame_id += 1;
            if opts.camera {
                self.course_observation = Some(json!({
                    "timestamp": self.clock - 0.12,
                    "session": "test",
                    "frame_id": self.model.frame_id,
                    "tracks": [{
                        "state": "red",
                        "age": 0.,
                        "observations": 6,
                        "box": [620, 250, 670, 265],
                        "evidence": {"raw": "red"},
                    }],
                }));
            }
            self.output_a_target = opts.target;
            self.a_desired = opts.target;
            self.output_v_target_now = self.car.v_ego;
            self.output_j_target_now = 0.;
            self.coasting_target = 0.;

            let now = self.clock + 0.01;
            let reset = opts.park || opts.reset;
            let services = std::array::from_fn(|i| TopicStatus {
                valid: self.valid[i],
                alive: self.alive[i],
                receive_time: self.clock,
            });
            let state_services = std::array::from_fn(|i| TopicStatus {
                valid: self.state_valid[i],
                alive: self.state_alive[i],
                receive_time: self.clock,
            });
            let stop_line_blocks = self
                .stop_line_decision
                .as_ref()
                .is_some_and(|d| d.active || d.warn || d.fault);
            let mpc_blocked = reset
                || self.fcw
                || self.mpc_mode != PlannerMode::Acc
                || stop_line_blocks
                || self.mpc_solution_status != 0
                || self.mpc_source != MpcSource::Cruise
                || self.coasting_target > 0.;
            let signal_input = SignalInput {
                ease_only: false,
                ease_entry: false,
                recovering: false,
                now,
                dt: 0.05,
                prepare_active: self
                    .carrot
                    .prepare_decision
                    .as_ref()
                    .is_some_and(|d| d.active),
                control_active: self.carrot.prepare_control_active,
                hold: false,
                reset,
                gas: self.car.gas_pressed,
                brake: self.car.brake_pressed,
                acc: self.mpc_mode == PlannerMode::Acc,
                lead_one: self.radar.lead_one.status,
                lead_two: self.radar.lead_two.status,
                lead_one_distance: self.radar.lead_one.d_rel,
                lead_two_distance: self.radar.lead_two.d_rel,
                soft_hold_active: self.car.soft_hold_active,
                ego_speed: self.car.v_ego,
                ego_accel: self.car.a_ego,
            };
            let mut output = SignalOutput {
                should_stop: self.output_should_stop,
                speed: self.output_v_target_now,
                accel: self.output_a_target,
                jerk: self.output_j_target_now,
                a_desired: self.a_desired,
                coasting: self.coasting_target,
            };
            let should_stop = output.should_stop;
            let course_input = CourseInput {
                model_mono_ns: self.model_mono_ns,
                services,
                state_services,
                can_valid: self.can_valid,
                long_active: self.long_active,
                drive: self.drive,
                enabled: self.enabled,
                experimental: self.experimental,
                force_decel: self.force_decel,
                car: &self.car,
                model: &self.model,
                radar: &self.radar,
                carrot: &self.carrot,
                prepare_mode: self.prepare_mode,
                yaw_deg_s: self.yaw_deg_s,
                course_observation: self.course_observation.as_ref(),
            };
            let params_enabled = self.params_enabled;
            let params_error = self.params_error;
            let session = &mut self.session;
            let events = &mut self.events;
            let active = self.constraints.apply_with_course(
                &signal_input,
                &mut output,
                |target, previous, elapsed, prepare_active| {
                    let blocked = prepare_active
                        || mpc_blocked
                        || should_stop
                        || !(0. < elapsed && elapsed <= MAX_GAP_S);
                    session.limit(
                        &course_input,
                        target,
                        previous,
                        now,
                        blocked,
                        || {
                            if params_error {
                                Err("switch read failure")
                            } else {
                                Ok(params_enabled)
                            }
                        },
                        |name, fields| -> Result<(), ()> {
                            assert_eq!(name, "signalModelCourse");
                            events.push(fields);
                            Ok(())
                        },
                    )
                },
            );
            self.model_course_active = active;
            self.output_should_stop = output.should_stop;
            self.output_v_target_now = output.speed;
            self.output_a_target = output.accel;
            self.output_j_target_now = output.jerk;
            self.a_desired = output.a_desired;
            self.coasting_target = output.coasting;
            assert!(self.output_a_target <= opts.target);
            self.output_a_target
        }

        fn step_default(&mut self) -> f64 {
            self.step(StepOpts::default())
        }
    }

    fn activate(r: &mut Rig) {
        for _ in 0..11 {
            assert_eq!(r.step_default(), 0.);
        }
        assert!((r.step_default() - (-0.0125)).abs() < 1e-9);
        assert!(r.model_course_active);
        assert_eq!(r.events.last().unwrap()["phase"], "start");
    }

    #[test]
    fn vehicle_capability_gates_course_session() {
        assert!(CourseSession::for_vehicle(true, false, false).is_some());
        assert!(CourseSession::for_vehicle(false, false, false).is_none());
        assert!(CourseSession::for_vehicle(true, true, false).is_none());
        assert!(CourseSession::for_vehicle(true, false, true).is_none());
    }

    #[test]
    fn switch_can_be_enabled_without_park_and_disabled_during_trial() {
        let mut r = Rig::new();
        r.params_enabled = false;
        for _ in 0..50 {
            assert_eq!(
                r.step(StepOpts {
                    target: 0.23,
                    ..Default::default()
                }),
                0.23
            );
        }
        assert!(r.events.is_empty());
        r.params_enabled = true;
        let min_a = (0..45)
            .map(|_| r.step_default())
            .fold(f64::INFINITY, f64::min);
        assert!(min_a < 0.);
        r.params_enabled = false;
        assert_eq!(r.step_default(), 0.);
        assert!(!r.model_course_active);
        assert_eq!(r.events.last().unwrap()["reason"], "off");
    }

    #[test]
    fn rearm_requires_cooldown_and_green() {
        let mut r = Rig::new();
        activate(&mut r);
        r.carrot.signal_observation_color = 2;
        assert_eq!(r.step_default(), 0.);
        r.carrot.signal_observation_color = 1;
        for _ in 0..220 {
            assert_eq!(r.step_default(), 0.);
        }
        r.carrot.signal_observation_color = 2;
        assert_eq!(r.step_default(), 0.);
        r.carrot.signal_observation_color = 1;
        let min_a = (0..12)
            .map(|_| r.step_default())
            .fold(f64::INFINITY, f64::min);
        assert!(min_a < 0.);
    }

    #[test]
    fn one_bounded_run_preserves_stronger_braking_and_never_stops() {
        let mut r = Rig::new();
        activate(&mut r);
        assert!(r.output_v_target_now < r.car.v_ego && r.output_j_target_now < 0.);
        assert_eq!(
            r.step(StepOpts {
                target: -1.7,
                ..Default::default()
            }),
            -1.7
        );
        assert!(
            r.step(StepOpts {
                target: 0.8,
                ..Default::default()
            }) >= 0.3
        );
        let results: Vec<f64> = (0..64).map(|_| r.step_default()).collect();
        let min_res = results.iter().copied().fold(f64::INFINITY, f64::min);
        assert!((min_res - (-0.5)).abs() < 1e-12);
        assert_eq!(*results.last().unwrap(), 0.);
        assert_eq!(r.events.last().unwrap()["reason"], "time_limit");
        assert!(!r.output_should_stop && !r.carrot.prepare_control_active);
        for _ in 0..30 {
            assert_eq!(r.step_default(), 0.);
        }
    }

    #[test]
    fn exits_without_rearming_on_every_fault() {
        let faults = [
            "brake",
            "gas",
            "lead",
            "recovery",
            "straight_green",
            "lane_change",
            "invalid",
            "stale_camera",
            "green_camera",
            "session",
            "gap",
            "repeat",
            "force_decel",
            "steering",
            "handover",
            "fcw",
            "solver",
            "stop",
            "park",
            "mode",
            "reset",
            "params_error",
            "malformed",
        ];
        for fault in faults {
            let mut r = Rig::new();
            activate(&mut r);
            let mut opts = StepOpts::default();
            match fault {
                "brake" => r.car.brake_pressed = true,
                "gas" => r.car.gas_pressed = true,
                "lead" => {
                    r.radar.lead_one.status = true;
                    r.radar.lead_one.d_rel = 40.;
                }
                "recovery" => r.mismatch(0., 0.),
                "straight_green" => r.carrot.signal_observation_color = 2,
                "lane_change" => r.car.right_blinker = true,
                "invalid" => r.valid[2] = false,
                "stale_camera" | "green_camera" | "session" => {
                    opts.camera = false;
                    let obs = r.course_observation.as_mut().unwrap();
                    match fault {
                        "stale_camera" => {
                            let ts = obs["timestamp"].as_f64().unwrap() - 1.;
                            obs["timestamp"] = json!(ts);
                        }
                        "green_camera" => {
                            obs["tracks"][0]["evidence"]["raw"] = json!("green");
                        }
                        "session" => {
                            obs["session"] = json!("new");
                        }
                        _ => unreachable!(),
                    }
                }
                "gap" => opts.dt = 0.2,
                "repeat" => opts.dt = 0.,
                "force_decel" => r.force_decel = true,
                "steering" => r.car.steering_angle_deg = 55.,
                "handover" => r.carrot.x_state = XState::E2eStop,
                "fcw" => r.fcw = true,
                "solver" => r.mpc_solution_status = 1,
                "stop" => r.output_should_stop = true,
                "park" => opts.park = true,
                "mode" => r.prepare_mode = Some(Mode::Observe),
                "reset" => opts.reset = true,
                "params_error" => r.params_error = true,
                "malformed" => {
                    opts.camera = false;
                    r.course_observation.as_mut().unwrap()["tracks"] = json!([null]);
                }
                _ => unreachable!(),
            }
            assert_eq!(r.step(opts), 0., "fault={fault}");
            assert!(!r.model_course_active, "fault={fault}");
            assert!(r.session.run().is_none(), "fault={fault}");
        }
    }

    #[test]
    fn no_display_only_or_straight_entry() {
        let mut r = Rig::new();
        r.step(StepOpts {
            park: true,
            ..Default::default()
        });
        r.course_observation = None;
        for _ in 0..30 {
            assert_eq!(
                r.step(StepOpts {
                    camera: false,
                    ..Default::default()
                }),
                0.
            );
        }
        r.model.position.y[32] = 0.;
        for _ in 0..30 {
            assert_eq!(r.step_default(), 0.);
        }
        assert!(r.events.is_empty());
    }

    #[test]
    fn brief_mismatch_cannot_override_hard_veto() {
        let mut r = Rig::new();
        activate(&mut r);
        r.mismatch(6., 1.5);
        assert!(r.step_default() < 0.);
        r.carrot.signal_observation_color = 0;
        assert_eq!(r.step_default(), 0.);
        assert!(r.session.run().is_none());
    }

    #[test]
    fn normal_prepare_owns_handover_without_stacking_caps() {
        let mut r = Rig::new();
        activate(&mut r);
        r.carrot.prepare_control_active = true;
        r.carrot.prepare_decision.as_mut().unwrap().active = true;
        assert!((r.step_default() - (-0.025)).abs() < 1e-9);
        assert!(!r.model_course_active);
        assert!(r.session.run().is_none());
        assert_eq!(r.events.last().unwrap()["reason"], "planner");
    }

    #[test]
    fn vehicle_traffic_control_has_priority() {
        for field in ["active", "warn", "fault"] {
            let mut r = Rig::new();
            r.stop_line_decision = Some(TrafficDecision {
                active: false,
                hold: false,
                warn: false,
                fault: false,
                distance: 0.,
                required_decel: 0.,
                reason: String::new(),
            });
            activate(&mut r);
            let decision = r.stop_line_decision.as_mut().unwrap();
            match field {
                "active" => decision.active = true,
                "warn" => decision.warn = true,
                "fault" => decision.fault = true,
                _ => unreachable!(),
            }
            assert_eq!(r.step_default(), 0., "field={field}");
            assert!(!r.model_course_active, "field={field}");
            assert!(r.session.run().is_none(), "field={field}");
        }
    }

    #[test]
    fn yaw_only_entry_and_temporary_speed_mismatch_expiry() {
        let mut r = Rig::new();
        r.model.position.y[32] = 0.;
        r.yaw_deg_s = Some(-1.6);
        activate(&mut r);
        r.mismatch(6., 1.5);
        for _ in 0..5 {
            assert!(r.step_default() < 0.);
        }
        assert_eq!(r.step_default(), 0.);
        assert_eq!(r.events.last().unwrap()["reason"], "speed_mismatch");
    }

    #[test]
    fn current_red_requires_fresh_confirmed_front_red_without_green() {
        let valid = json!({
            "timestamp": 100.0,
            "session": "s1",
            "frame_id": 7,
            "tracks": [{
                "state": "red",
                "age": 0.0,
                "observations": 3,
                "box": [620, 250, 670, 265],
                "evidence": {"raw": "red"},
            }],
        });
        assert!(current_red(Some(&valid), 100.25));
        assert!(!current_red(Some(&valid), 100.31));
        assert!(!current_red(Some(&valid), 99.99));
        assert!(!current_red(None, 100.1));

        let mut two_obs = valid.clone();
        two_obs["tracks"][0]["observations"] = json!(2);
        assert!(!current_red(Some(&two_obs), 100.1));

        let mut with_green = valid.clone();
        with_green["tracks"].as_array_mut().unwrap().push(json!({
            "state": "green",
            "age": 0,
            "observations": 1,
            "box": [620, 250, 670, 265],
            "evidence": {"raw": "red"},
        }));
        assert!(!current_red(Some(&with_green), 100.1));
    }

    #[test]
    fn no_entry_without_valid_detection_mode() {
        for mode in [0, 3] {
            let mut r = Rig::new();
            r.carrot.config.traffic_light_mode = mode;
            for _ in 0..30 {
                assert_eq!(r.step_default(), 0.);
            }
            assert!(r.events.is_empty());
        }
    }
}
