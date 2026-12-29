use crate::{
    car_state::CarState,
    driving_mode::{DrivingMode, DrivingModeDetector},
    following::{FollowingTime, GapParameters},
    lane_change_gap::{Plan, Tracker},
    model::Model,
    parameters::Parameters,
    radar::Radar,
    traffic_stop::TrafficStopModelLeadMatcher,
    types::{Personality, PlannerMode},
    window::Window,
    Error,
};
use openpilot_cereal::log_capnp::onroad_event::EventName;
use serde::{Deserialize, Serialize};

mod config;
mod desire;
mod navigation;
mod signal;
mod traffic;
mod update;
pub use config::{lane_change_accel_limit, ramp_lane_change_accel_scale, Config};
pub use signal::{PrepareRead, SignalSource, Signals, StartRead};

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "camelCase")]
pub enum XState {
    Lead,
    Cruise,
    E2eCruise,
    E2eStop,
    E2ePrepare,
    E2eStopped,
    E2eStopPrepare,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum TrafficState {
    Off,
    Red,
    Green,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(rename_all = "camelCase", default, deny_unknown_fields)]
pub struct Navigation {
    pub atc_type: String,
    pub traffic_state: i32,
    pub active_carrot: i32,
    pub x_turn_info: i32,
    pub x_dist_to_turn: f64,
    pub desired_speed: f64,
    pub desired_source: String,
    #[serde(skip)]
    pub stamp_ns: u64,
    #[serde(skip)]
    pub selected_goal: Option<(f64, f64)>,
    pub vehicle_navi_junction_type: u8,
    pub vehicle_navi_junction_distance: i32,
}

pub struct Input<'a> {
    pub car: &'a CarState,
    pub model: &'a Model,
    pub radar: &'a Radar,
    pub personality: Personality,
    pub navigation: Option<&'a Navigation>,
    pub navigation_receive_time: Option<f64>,
    pub mode_checks: bool,
    pub lane_valid: bool,
    pub model_ns: u64,
    pub radar_ns: u64,
    pub car_ns: u64,
    pub live_tracks_ns: u64,
    pub sensors_valid: bool,
    pub pose_ns: u64,
    pub pose_valid: bool,
    pub yaw_rate: f64,
}

#[derive(Debug)]
pub struct CarrotPlanner {
    pub config: Config,
    pub frame: u64,
    params_count: u32,
    pub driving_mode: DrivingMode,
    driving_mode_last: DrivingMode,
    disable_auto: bool,
    detector: DrivingModeDetector,
    pub safe_factor: f64,
    pub follow_factor: f64,
    pub lead_response: i32,
    pub following: FollowingTime,
    pub traffic_state: TrafficState,
    pub x_state: XState,
    last_model_ns: Option<u64>,
    model_updated: bool,
    stop_filter: Window<3>,
    stop_filter2: Window<15>,
    velocity_filter: Window<10>,
    pub fake_cruise_distance: f64,
    pub x_stop: f64,
    pub actual_stop_distance: f64,
    stopping_count: u32,
    pub traffic_starting_count: u32,
    pub user_stop_distance: f64,
    start_sign_count: u64,
    stop_sign_count: u64,
    pub comfort_brake: f64,
    pub soft_hold_active: i32,
    pub lane_change_active: bool,
    pub lane_change_gap: Plan,
    lane_change_tracker: Tracker,
    lane_change_model_ns: u64,
    pub lane_change_ignore_lead_active: bool,
    lc_ignore_active_session: bool,
    lc_ignore_started_s: f64,
    lc_ignore_entry_id: Option<i32>,
    lc_ignore_last_drel: Option<f64>,
    lc_ignore_departed: bool,
    pub lane_change_accel_boost: bool,
    pub lane_change_restore_follow: bool,
    pub lane_change_closing: bool,
    pub(crate) lane_change_follow_margin: Option<f64>,
    lane_change_closing_track: Option<(i32, u64)>,
    lane_change_boost_hold: f64,
    lane_change_accel_scale: f64,
    pub desire_state: f64,
    pub desire_state_count: u64,
    traffic_state_carrot: i32,
    pub(crate) carrot_stay_stop: bool,
    pub eco_target_speed: f64,
    pub active_carrot: i32,
    pub distance_to_turn: f64,
    pub atc_type: String,
    pub atc_active: bool,
    pub navi_decel_active: bool,
    curve_decel_active: bool,
    pub paddle_stop: bool,
    pub paddle_hint_v: f64,
    stop_x_rate_limited: Option<f64>,
    matcher: TrafficStopModelLeadMatcher,
    pub traffic_stop_model_lead_offset: f64,
    last_event_time: f64,
    pub events: Vec<EventName>,
    pub cruise_speed: f64,
    pub stop_distance: f64,
    pub mode: PlannerMode,
    pub signal_detection_suspended: bool,
    pub signal_observation_color: u8,
    pub signal_green_active: bool,
    pub signal_lead_present: bool,
    pub start_decision: Option<crate::signal::start::Decision>,
    pub prepare_decision: Option<crate::signal::prepare::Decision>,
    pub prepare_control_active: bool,
    start_guard: crate::signal::start::Guard,
    signal_stop_owned: bool,
    red_stop: crate::signal::red_stop::RedStop,
    pub paint_stop: crate::signal::paint_stop::PaintStop,
    stop_prepare: crate::signal::prepare::Prepare,
    pub vehicle_navi_junction_accel_limited: bool,
}

impl CarrotPlanner {
    pub fn new(parameters: &mut impl Parameters) -> Result<Self, Error> {
        let driving_mode = DrivingMode::from_setting(parameters.integer("MyDrivingMode")?);
        // Snapshot the preset and step at startup. The braking margin refreshes separately.
        let preset = parameters.integer("TFollowPreset").unwrap_or(0);
        let step = parameters.integer_or_default("TFollowStep", 0).unwrap_or(0);
        let config = Config {
            gaps: GapParameters {
                gaps: crate::following::gap_seconds(preset, step),
                ..Default::default()
            },
            automatic_mode: parameters.integer("MyDrivingModeAuto")?,
            comfort_brake: config::read_comfort_brake(parameters)?,
            ..Config::default()
        };
        Ok(Self {
            config,
            frame: 0,
            params_count: 0,
            driving_mode,
            driving_mode_last: driving_mode,
            disable_auto: false,
            detector: DrivingModeDetector::default(),
            safe_factor: 1.,
            follow_factor: 1.,
            lead_response: 0,
            following: FollowingTime::default(),
            traffic_state: TrafficState::Off,
            x_state: XState::Cruise,
            last_model_ns: None,
            model_updated: false,
            stop_filter: Window::default(),
            stop_filter2: Window::default(),
            velocity_filter: Window::default(),
            fake_cruise_distance: 0.,
            x_stop: 0.,
            actual_stop_distance: 0.,
            stopping_count: 0,
            traffic_starting_count: 0,
            user_stop_distance: -1.,
            start_sign_count: 0,
            stop_sign_count: 0,
            comfort_brake: crate::following::FOLLOW_BRAKE,
            soft_hold_active: 0,
            lane_change_active: false,
            lane_change_gap: Plan::default(),
            lane_change_tracker: Tracker::default(),
            lane_change_model_ns: 0,
            lane_change_ignore_lead_active: false,
            lc_ignore_active_session: false,
            lc_ignore_started_s: 0.,
            lc_ignore_entry_id: None,
            lc_ignore_last_drel: None,
            lc_ignore_departed: false,
            lane_change_accel_boost: false,
            lane_change_restore_follow: false,
            lane_change_closing: false,
            lane_change_follow_margin: None,
            lane_change_closing_track: None,
            lane_change_boost_hold: 0.,
            lane_change_accel_scale: 1.,
            desire_state: 0.,
            desire_state_count: 0,
            traffic_state_carrot: 0,
            carrot_stay_stop: false,
            eco_target_speed: 0.,
            active_carrot: 0,
            distance_to_turn: 0.,
            atc_type: String::new(),
            atc_active: false,
            navi_decel_active: false,
            curve_decel_active: false,
            paddle_stop: false,
            paddle_hint_v: 1e3,
            stop_x_rate_limited: None,
            matcher: TrafficStopModelLeadMatcher::default(),
            traffic_stop_model_lead_offset: 0.,
            last_event_time: 0.,
            events: Vec::new(),
            cruise_speed: 0.,
            stop_distance: 0.,
            mode: PlannerMode::Acc,
            signal_detection_suspended: false,
            signal_observation_color: 0,
            signal_green_active: false,
            signal_lead_present: false,
            start_decision: None,
            prepare_decision: None,
            prepare_control_active: false,
            start_guard: crate::signal::start::Guard::default(),
            signal_stop_owned: false,
            red_stop: crate::signal::red_stop::RedStop::default(),
            paint_stop: Default::default(),
            stop_prepare: crate::signal::prepare::Prepare::default(),
            vehicle_navi_junction_accel_limited: false,
        })
    }

    // Camera loss breaks consecutive observations. Keep stops already
    // owned by the driver or the signal guard.
    pub(crate) fn interrupt_model(&mut self) {
        self.last_model_ns = None;
        self.model_updated = false;
        self.start_sign_count = 0;
        self.stop_sign_count = 0;
        self.traffic_state_carrot = 0;
        self.velocity_filter.clear();
        self.stop_filter.clear();
        self.stop_filter2.clear();
        self.matcher.clear_pending();
        self.detector.reset_evidence();
        self.desire_state_count = 0;
        self.lane_change_tracker.reset();
        self.lane_change_model_ns = 0;
        self.reset_lane_change_ignore_lead();
        self.lane_change_accel_boost = false;
        self.lane_change_restore_follow = false;
        self.lane_change_closing = false;
        self.lane_change_follow_margin = None;
        self.lane_change_closing_track = None;
        self.lane_change_boost_hold = 0.;
        self.lane_change_accel_scale = 1.;
    }

    // Several liveTracks ticks may use the same camera result. Only a newer
    // model advances sample windows and frame-based confirmations.
    fn observe_model(&mut self, stamp: u64) {
        // No process tick is guaranteed during a gap of ten model periods.
        if let Some(last) = self.last_model_ns {
            if stamp.saturating_sub(last) >= 500_000_000 {
                self.interrupt_model();
            }
        }
        self.model_updated = self.last_model_ns.is_none_or(|last| stamp > last);
        if self.model_updated {
            self.last_model_ns = Some(stamp);
        } else if self.last_model_ns.is_some_and(|last| stamp < last) {
            self.start_sign_count = 0;
        }
    }

    /// `teslaTrafficStopTakeover` / `teslaTrafficStopWarning`, added every
    /// cycle as carrot's `events.add` does.
    pub fn add_tesla_event(&mut self, takeover: bool, _clock: &mut impl FnMut() -> f64) {
        let event = if takeover {
            EventName::TeslaTrafficStopTakeover
        } else {
            EventName::TeslaTrafficStopWarning
        };
        if !self.events.contains(&event) {
            self.insert_event(event);
        }
    }

    fn add_event(&mut self, event: EventName, clock: &mut impl FnMut() -> f64) {
        let now = clock();
        if now - self.last_event_time > 5. {
            self.insert_event(event);
            self.last_event_time = now;
        }
    }

    fn insert_event(&mut self, event: EventName) {
        let index = self
            .events
            .partition_point(|value| u16::from(*value) <= u16::from(event));
        self.events.insert(index, event);
    }
    fn add_signal_event(&mut self, event: EventName, clock: &mut impl FnMut() -> f64) {
        if !self.signal_lead_present {
            self.add_event(event, clock);
        }
    }
    fn insert_signal_event(&mut self, event: EventName) {
        if !self.signal_lead_present {
            self.insert_event(event);
        }
    }
}

impl<'a> Input<'a> {
    // A cached lead can still be a physical obstacle, but a missing or
    // invalid radar observation cannot release a traffic stop.
    fn traffic_lead(&self) -> bool {
        let lead = &self.radar.lead_one;
        self.mode_checks
            && self.radar_ns != 0
            && lead.status
            && lead.d_rel.is_finite()
            && lead.d_rel > 0.
    }

    fn lead_in_stop_range(&self, stop: f64) -> bool {
        signal::lead_in_stop_range(self.traffic_lead(), self.radar.lead_one.d_rel, stop)
    }

    pub fn current_navigation(&self, clock: &mut impl FnMut() -> f64) -> Option<&'a Navigation> {
        let navigation = self.navigation?;
        if let Some(received) = self.navigation_receive_time {
            let age = clock() - received;
            if !(0. ..=1.).contains(&age) {
                return None;
            }
        }
        (0. < navigation.desired_speed && navigation.desired_speed <= 250.).then_some(navigation)
    }
}

#[cfg(test)]
mod signal_refresh_tests {
    use super::*;
    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(if key == "MyDrivingMode" { 3 } else { 0 })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
        fn optional_float(&mut self, _: &'static str) -> Result<Option<f64>, Error> {
            Ok(None)
        }
    }
    #[test]
    fn lead_mutes_only_signal_notices_without_consuming_cooldown() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.signal_lead_present = true;
        let mut calls = 0;
        planner.add_signal_event(EventName::TrafficSignGreen, &mut || {
            calls += 1;
            10.
        });
        planner.insert_signal_event(EventName::AudioRefuse);
        assert!(planner.events.is_empty());
        assert_eq!(calls, 0);
        planner.signal_lead_present = false;
        planner.add_signal_event(EventName::TrafficSignGreen, &mut || 10.);
        planner.insert_signal_event(EventName::AudioRefuse);
        assert!(planner.events.contains(&EventName::TrafficSignGreen));
        assert!(planner.events.contains(&EventName::AudioRefuse));
    }
    #[test]
    fn lead_handover_requires_positive_finite_range_and_strict_stop_boundary() {
        for (present, distance, stop, expected) in [
            (true, 11.999, 10., true),
            (true, 12., 10., false),
            (true, 0., 10., false),
            (true, -1., 10., false),
            (false, 5., 10., false),
            (true, f64::NAN, 10., false),
            (true, 5., f64::INFINITY, false),
            (true, f64::INFINITY, 10., false),
        ] {
            assert_eq!(
                super::signal::lead_in_stop_range(present, distance, stop),
                expected
            );
        }
    }
    #[test]
    fn following_lead_temporarily_removes_veto_without_erasing_red_memory() {
        use crate::signal::transport::Context;
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.x_state = XState::E2eStopped;
        let car = CarState::default();
        let model = Model::default();
        let radar = Radar::default();
        let input = Input {
            car: &car,
            model: &model,
            radar: &radar,
            personality: Personality::Standard,
            navigation: None,
            navigation_receive_time: None,
            mode_checks: false,
            lane_valid: false,
            model_ns: 0,
            radar_ns: 0,
            car_ns: 0,
            live_tracks_ns: 0,
            sensors_valid: false,
            pose_ns: 0,
            pose_valid: false,
            yaw_rate: 0.,
        };
        for i in 0..=4 {
            let t = f64::from(i) * 0.2;
            let read = StartRead {
                context: Context {
                    now: t,
                    enabled: true,
                    valid: true,
                    drive: true,
                },
                observation: Some(
                    serde_json::json!({"timestamp":t,"frame_id":i,"session":"camera","tracks":[{"box":[640,250,680,270],"raw":"red"}]}),
                ),
            };
            planner.signal_start(&input, Some(&read), false);
        }
        assert!(planner.start_decision.as_ref().unwrap().hold);
        for (t, following) in [(1., true), (1.2, true), (1.4, false)] {
            let read = StartRead {
                context: Context {
                    now: t,
                    enabled: true,
                    valid: true,
                    drive: true,
                },
                observation: Some(
                    serde_json::json!({"timestamp":t,"frame_id":t*1000.,"session":"camera","tracks":[{"box":[640,250,680,270],"raw":"unknown"}]}),
                ),
            };
            planner.signal_start(&input, Some(&read), following);
            let decision = planner.start_decision.as_ref().unwrap();
            assert_eq!(decision.hold, !following);
            assert!(!decision.released && !decision.green_confirmed);
            assert_eq!(planner.start_guard.snapshot()["hold"], true);
            if following {
                assert!(!decision.warn);
                assert_eq!(planner.start_guard.snapshot()["warned"], false);
            }
        }
    }
}

#[cfg(test)]
mod stop_release_tests {
    use super::*;
    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(match key {
                "MyDrivingMode" => 3,
                "TrafficLightDetectMode" => 2,
                "PaddleSignalPriority" => 1,
                _ => 0,
            })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
        fn optional_float(&mut self, _: &'static str) -> Result<Option<f64>, Error> {
            Ok(None)
        }
    }

    fn observation<'a>(car: &'a CarState, model: &'a Model, radar: &'a Radar) -> Input<'a> {
        Input {
            car,
            model,
            radar,
            personality: Personality::Standard,
            navigation: None,
            navigation_receive_time: None,
            mode_checks: false,
            lane_valid: false,
            model_ns: 0,
            radar_ns: 0,
            car_ns: 0,
            live_tracks_ns: 0,
            sensors_valid: false,
            pose_ns: 0,
            pose_valid: false,
            yaw_rate: 0.,
        }
    }

    fn step(planner: &mut CarrotPlanner, input: &Input<'_>) -> Result<(), Error> {
        planner.update(
            input,
            80.,
            PlannerMode::Acc,
            &mut Settings,
            &mut || 100.,
            &mut || 100.,
        )?;
        Ok(())
    }

    struct Road;
    impl crate::signal::prepare::Geometry for Road {
        fn paint_enabled(&self) -> bool {
            true
        }
        fn paint_camera(&self) -> Option<[f64; 4]> {
            Some([0., 0., 0., 1.2])
        }
        fn range(&mut self, _: [f64; 4], _: bool) -> Option<[f64; 2]> {
            None
        }
        fn alignment(&mut self, _: &crate::signal::priority::Candidate) -> Option<[f64; 2]> {
            None
        }
        fn night(&self) -> bool {
            true
        }
    }

    fn red_frame(frame: i64) -> serde_json::Value {
        serde_json::json!({"version":1,"session":"same","frame_id":frame,"timestamp":frame as f64 * 0.05,
          "stream":"road","size":[1344,760],"tracks":[
            {"id":1,"box":[667,260,707,270],"age":0,"state":"red","observations":10,
             "evidence":{"raw":"red","source":"detected","quality":0.7,"red_score":0.8,"green_score":0}}]})
    }

    fn signal_step(
        p: &mut CarrotPlanner,
        i: &Input<'_>,
        now: f64,
        frame: serde_json::Value,
        actuate: bool,
        turning: bool,
    ) -> Result<(), Error> {
        let context = crate::signal::transport::Context {
            now,
            enabled: true,
            valid: true,
            drive: true,
        };
        let mut source = Signals {
            suspended: false,
            start: context.clone(),
            start_observation: None,
            prepare: context,
            prepare_observation: Some(frame),
            prepare_actuate: actuate,
            turning,
            geometry: &mut Road,
        };
        p.update_with_signals(
            i,
            80.,
            PlannerMode::Acc,
            &mut Settings,
            &mut || now,
            &mut || now,
            Some(&mut source),
        )?;
        Ok(())
    }

    #[test]
    fn measured_line_is_independent_of_cruising_model_and_rechecks_vetoes() -> Result<(), Error> {
        for veto in ["none", "observe", "turn", "brake", "gas", "lead", "indicator", "steer"] {
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            let mut model = Model::default();
            model.position.x = vec![160.; 33];
            model.position.y = vec![0.; 33];
            model.velocity.x = vec![5.; 33];
            let car = CarState {
                v_ego: 5.,
                v_ego_cluster: 5.,
                gas_pressed: veto == "gas",
                brake_pressed: veto == "brake",
                right_blinker: veto == "indicator",
                steering_angle_deg: if veto == "steer" { 12. } else { 0. },
                ..CarState::default()
            };
            let mut radar = Radar::default();
            radar.lead_two.status = veto == "lead";
            for k in 0..10 {
                let mut input = observation(&car, &model, &radar);
                input.model_ns = (k + 1) as u64 * 50_000_000;
                let mut o = red_frame(k);
                let mut second = o["tracks"][0].clone();
                o["tracks"][0]["box"] = serde_json::json!([592, 240, 632, 260]);
                second["id"] = serde_json::json!(2);
                second["box"] = serde_json::json!([712, 240, 752, 260]);
                o["tracks"].as_array_mut().unwrap().push(second);
                let d = 20. - 0.25 * k as f64;
                o["paint"] = serde_json::json!([
                    380. + 1369.8 / d - 0.5, 380. + 1369.8 / (d + 0.65) + 0.5,
                    240., 380. + 1369.8 / (d + 3.), 1141.5 / (d + 3.)
                ]);
                signal_step(&mut planner, &input, k as f64 * 0.05, o, veto != "observe", veto == "turn")?;
            }
            assert_eq!(planner.stop_distance, 1000.);
            if veto == "none" {
                assert!((planner.paint_stop.target.unwrap() - 12.25).abs() < 1e-8);
            } else {
                assert_eq!(planner.paint_stop.target, None, "{veto}");
            }
        }
        Ok(())
    }

    #[test]
    fn indicated_bend_can_cross_velocity_before_lateral_threshold() -> Result<(), Error> {
        for case in [
            "right",
            "bridge_opposite",
            "bridge_hazards",
            "bridge_flip",
            "bridge_cancel",
            "left",
            "opposite",
            "unmarked",
            "hazards",
            "straight",
            "speed",
            "mismatch",
            "gas",
            "brake",
            "green",
            "weak",
            "changed",
            "elapsed",
            "unconfirmed",
            "two_templates",
            "side_green",
            "second_head",
            "jump",
            "poor_match",
            "stale",
            "turning",
            "observe",
        ] {
            let mut p = CarrotPlanner::new(&mut Settings)?;
            let radar = Radar::default();
            let mut car = CarState {
                v_ego: 4.8,
                v_ego_cluster: 4.8,
                left_blinker: matches!(case, "left" | "opposite" | "hazards"),
                right_blinker: !matches!(case, "left" | "opposite" | "unmarked"),
                ..CarState::default()
            };
            let mut model = Model::default();
            let sign = if case == "left" { -1. } else { 1. };
            for k in 0..36 {
                let bend = k >= 13;
                if bend && case == "mismatch" {
                    p.actual_stop_distance = 12.;
                }
                car.gas_pressed = bend && case == "gas";
                car.brake_pressed = bend && case == "brake";
                if k >= 27 {
                    if matches!(case, "bridge_opposite" | "bridge_hazards") {
                        car.left_blinker = true;
                    }
                    if matches!(case, "bridge_opposite" | "bridge_cancel") {
                        car.right_blinker = false;
                    }
                }
                let y = if k >= 27 && case == "bridge_flip" {
                    -5.6
                } else if !bend {
                    3.9
                } else if case == "straight" {
                    1.
                } else if k < 25 || k == 30 || case == "elapsed" {
                    4.1
                } else {
                    5.6
                };
                model.position.x = vec![28.; 33];
                if bend {
                    model.position.x[32] = 27.5 - (k - 13) as f64 * 0.24;
                }
                model.position.y = vec![sign * y; 33];
                model.velocity.x = vec![
                    4.8,
                    if !bend {
                        3.3
                    } else if case == "speed" {
                        5.2
                    } else {
                        3.8
                    },
                ];
                let mut input = observation(&car, &model, &radar);
                input.model_ns = (k + 1) as u64 * 50_000_000;
                let mut o = red_frame(k);
                let t = &mut o["tracks"][0];
                if k == 20 || k == 30 || (k == 21 && case == "two_templates") {
                    t["evidence"]["source"] = serde_json::json!("causal_template");
                    t["evidence"]["match_score"] =
                        serde_json::json!(if case == "poor_match" { 0.90 } else { 0.98 });
                    if case == "jump" {
                        t["box"] = serde_json::json!([678, 260, 718, 270]);
                    }
                }
                if bend {
                    match case {
                        "green" => t["evidence"]["raw"] = serde_json::json!("green"),
                        "weak" => t["evidence"]["quality"] = serde_json::json!(0.5),
                        "changed" => t["id"] = serde_json::json!(k),
                        _ => {}
                    }
                } else if case == "unconfirmed" {
                    t["id"] = serde_json::json!(k);
                }
                if bend && matches!(case, "side_green" | "second_head") {
                    let mut other = t.clone();
                    other["id"] = serde_json::json!(9);
                    other["box"] = serde_json::json!([100, 260, 140, 270]);
                    if case == "side_green" {
                        other["state"] = serde_json::json!("green");
                    }
                    o["tracks"].as_array_mut().unwrap().push(other);
                }
                let before = p.stop_distance;
                let delay = if case == "stale" && k == 20 {
                    0.18
                } else {
                    0.1
                };
                signal_step(
                    &mut p,
                    &input,
                    k as f64 * 0.05 + delay,
                    o,
                    case != "observe",
                    bend && case == "turning",
                )?;
                if k == 12 {
                    assert!((20. ..30.).contains(&p.stop_distance));
                }
                if matches!(case, "right" | "left") && k >= 15 {
                    assert_eq!(p.traffic_state, TrafficState::Red);
                    assert!(
                        (p.stop_distance - (before - 0.24)).abs() < 1e-6,
                        "{case} {k}"
                    );
                }
                if case.starts_with("bridge_") && k == 26 {
                    assert!(p.red_stop.retaining && p.stop_distance < 30., "{case}");
                }
                if case.starts_with("bridge_") && k == 27 {
                    assert_eq!(p.red_stop.retaining, case == "bridge_cancel", "{case}");
                    break;
                }
                if bend && p.stop_distance >= 1000. {
                    break;
                }
            }
            assert_eq!(
                p.stop_distance < 1000.,
                matches!(case, "right" | "left" | "bridge_cancel"),
                "{case}"
            );
        }
        Ok(())
    }

    #[test]
    fn confirmed_line_survives_turn_prediction_to_standstill_only_in_assist() -> Result<(), Error> {
        for veto in [
            "none", "observe", "brake", "gas", "second", "turning", "green", "stale", "changed",
        ] {
            let mut p = CarrotPlanner::new(&mut Settings)?;
            let mut m = Model::default();
            let mut car = CarState {
                left_blinker: true,
                ..CarState::default()
            };
            let mut radar = Radar::default();
            for k in 0..80 {
                let turn = k >= 10;
                car.v_ego = if turn {
                    (7. - (k - 10) as f64 * 0.11).max(0.)
                } else {
                    7.
                };
                car.v_ego_cluster = car.v_ego;
                car.brake_pressed = turn && veto == "brake";
                car.gas_pressed = turn && veto == "gas";
                radar.lead_two.status = turn && veto == "second";
                radar.lead_two.d_rel = 80.;
                m.position.x = vec![if turn { 55. } else { 24. }; 33];
                m.position.y = vec![if turn { -8. } else { 0. }; 33];
                m.velocity.x = vec![7., if turn { 2. } else { 0. }];
                let mut i = observation(&car, &m, &radar);
                i.model_ns = (k + 1) as u64 * 50_000_000;
                let mut o = red_frame(k);
                if turn {
                    match veto {
                        "green" => o["tracks"][0]["evidence"]["raw"] = serde_json::json!("green"),
                        "stale" => o["timestamp"] = serde_json::json!(0.),
                        "changed" => o["session"] = serde_json::json!("restart"),
                        _ => {}
                    }
                }
                let before = p.stop_distance;
                signal_step(
                    &mut p,
                    &i,
                    k as f64 * 0.05,
                    o,
                    !turn || veto != "observe",
                    turn && veto == "turning",
                )?;
                if !turn {
                    continue;
                }
                if veto != "none" {
                    assert!(!p.red_stop.retaining, "{veto}");
                    assert!(p.stop_distance >= 1000., "{veto}");
                    break;
                }
                if car.v_ego >= 0.3 {
                    assert_eq!(p.x_state, XState::E2eStop);
                    assert_eq!(p.traffic_state, TrafficState::Red);
                    assert!(
                        (p.stop_distance - (before - car.v_ego * 0.05).max(0.)).abs() < 1e-6,
                        "{k} {before} {}",
                        p.stop_distance
                    );
                } else {
                    assert_eq!(p.x_state, XState::E2eStopped);
                    assert_eq!(p.cruise_speed, 0.);
                }
            }
        }
        Ok(())
    }

    #[test]
    fn green_releases_e2e_stop_after_five_start_frames() -> Result<(), Error> {
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let radar = Radar::default();
        let mut red = Model::default();
        red.position.x = vec![25.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![11., 0.];
        let mut go = red.clone();
        go.position.x.fill(140.);
        go.velocity.x[1] = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut input = observation(&car, &red, &radar);
        for _ in 0..10 {
            input.model_ns += 50_000_000;
            step(&mut planner, &input)?;
        }
        assert_eq!(planner.traffic_state, TrafficState::Red);
        assert_eq!(planner.x_state, XState::E2eStop);
        assert!((20. ..25.).contains(&planner.stop_distance));
        input.model = &go;
        // Four frames for the ten-sample speed average to reach 4.8 m/s,
        // then five distinct start observations (> 0.2 s) to reach TrafficState::Green
        // and immediately release E2eStop -> E2eCruise (matching origin/main).
        for frame in 1_u64..=9 {
            input.model_ns += 50_000_000;
            for _ in 0..2 {
                input.radar_ns += 25_000_000;
                step(&mut planner, &input)?;
                let count = frame.saturating_sub(4);
                assert_eq!(planner.start_sign_count, count);
                assert_eq!(planner.stop_distance, 1000.);
                if count <= 4 {
                    assert_eq!(planner.traffic_state, TrafficState::Off);
                    assert_eq!(planner.x_state, XState::E2eStop);
                } else {
                    assert_eq!(planner.traffic_state, TrafficState::Green);
                    assert_eq!(planner.x_state, XState::E2eCruise);
                }
            }
        }
        Ok(())
    }

    #[test]
    fn gap_relief_needs_matching_model_and_lamp_directions() -> Result<(), Error> {
        use crate::lane_change_gap::Reason;
        use openpilot_cereal::log_capnp::{LaneChangeDirection as D, LaneChangeState};
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut model = Model::default();
        model.meta.lane_change_state = LaneChangeState::LaneChangeStarting;
        model.meta.desire_state = vec![0., 0., 0., 0.7, 0.3];
        let radar = Radar::default();
        let mut stamp = 0;
        for (direction, left, right, expected) in [
            (D::Left, true, false, 0.7),
            (D::Left, false, true, 0.),
            (D::Right, true, true, 0.),
            (D::Right, false, false, 0.),
            (D::None, false, true, 0.),
            (D::Right, false, true, 0.3),
            (D::Left, true, false, 0.7),
        ] {
            let car = CarState {
                left_blinker: left,
                right_blinker: right,
                v_ego: 11.,
                ..CarState::default()
            };
            model.meta.lane_change_direction = direction;
            stamp += 50_000_000;
            let mut input = observation(&car, &model, &radar);
            input.model_ns = stamp;
            input.radar_ns = stamp;
            input.lane_valid = true;
            planner.observe_model(stamp);
            planner.update_desire(&input)?;
            assert!(planner.lane_change_active);
            assert_eq!(planner.desire_state, expected);
            assert_eq!(planner.desire_state_count, u64::from(expected > 0.));
            if expected == 0. {
                assert_eq!(planner.lane_change_tracker.direction(), 0);
                assert_eq!(planner.lane_change_gap.reason, Reason::InvalidInput);
                assert_eq!(planner.lane_change_gap.confidence, 0.);
            }
        }
        Ok(())
    }

    #[test]
    fn invalid_change_desire_drops_gap_credit_and_restarts_counting() -> Result<(), Error> {
        use crate::lane_change_gap::Reason;
        use openpilot_cereal::log_capnp::LaneChangeState;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let car = CarState {
            left_blinker: true,
            v_ego: 11.,
            ..CarState::default()
        };
        let radar = Radar::default();
        let mut model = Model::default();
        model.meta.lane_change_state = LaneChangeState::LaneChangeStarting;
        model.meta.lane_change_direction = openpilot_cereal::log_capnp::LaneChangeDirection::Left;
        let desires = [Some(0.7), None, Some(f64::NAN), Some(1.1), Some(0.6)];
        for (index, value) in desires.into_iter().enumerate() {
            model.meta.desire_state = vec![0.; 3];
            model.meta.desire_state.extend(value);
            let mut input = observation(&car, &model, &radar);
            input.model_ns = (index as u64 + 1) * 50_000_000;
            input.radar_ns = input.model_ns;
            input.lane_valid = true;
            planner.observe_model(input.model_ns);
            planner.update_desire(&input)?;
            assert!(planner.lane_change_active);
            if index == 0 || index == 4 {
                assert_eq!(planner.desire_state_count, 1);
                assert_eq!(planner.desire_state, value.unwrap());
            } else {
                assert_eq!(planner.desire_state_count, 0);
                assert_eq!(planner.desire_state, 0.);
                assert_eq!(planner.lane_change_gap.reason, Reason::InvalidInput);
                assert_eq!(planner.lane_change_gap.confidence, 0.);
                assert!(planner.lane_change_gap.targets.is_empty());
            }
        }
        Ok(())
    }

    #[test]
    fn slow_roll_holds_stop_target_while_higher_speed_releases_on_off_and_green() -> Result<(), Error>
    {
        let radar = Radar::default();
        // Below 3 m/s (origin/main stop_hold): off/green go frames keep the stop target
        // dead-reckoning without jumping to 140 m or exiting E2eStop.
        {
            let speed = 2.;
            let car = CarState {
                v_ego: speed,
                ..CarState::default()
            };
            let mut red = Model::default();
            red.position.x = vec![40.; 33];
            red.position.y = vec![0.; 33];
            red.velocity.x = vec![speed, 0.];
            let mut go = red.clone();
            go.position.x.fill(140.);
            go.velocity.x[1] = 12.;
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            let mut input = observation(&car, &red, &radar);
            for _ in 0..10 {
                input.model_ns += 50_000_000;
                step(&mut planner, &input)?;
            }
            assert_eq!(planner.traffic_state, TrafficState::Red);
            assert_eq!(planner.x_state, XState::E2eStop);
            let mut remaining = planner.stop_distance;
            input.model = &go;
            for _ in 0..12 {
                input.model_ns += 50_000_000;
                remaining -= speed * 0.05;
                for _ in 0..2 {
                    input.radar_ns += 25_000_000;
                    step(&mut planner, &input)?;
                    assert_eq!(planner.x_state, XState::E2eStop);
                    assert!((planner.stop_distance - remaining).abs() < 1e-9);
                }
            }
            assert_eq!(planner.traffic_state, TrafficState::Green);
        }
        // At 11 m/s (>= 3 m/s, no stop_hold): an Off frame drops the MPC stop target to 1000 m,
        // and five green start frames exit E2eStop -> E2eCruise immediately.
        {
            let speed = 11.;
            let car = CarState {
                v_ego: speed,
                ..CarState::default()
            };
            let mut red = Model::default();
            red.position.x = vec![40.; 33];
            red.position.y = vec![0.; 33];
            red.velocity.x = vec![speed, 0.];
            let mut uncertain = red.clone();
            uncertain.position.x.fill(140.);
            let mut go = uncertain.clone();
            go.velocity.x[1] = 12.;
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            let mut input = observation(&car, &red, &radar);
            for _ in 0..10 {
                input.model_ns += 50_000_000;
                step(&mut planner, &input)?;
            }
            assert_eq!(planner.traffic_state, TrafficState::Red);
            assert_eq!(planner.x_state, XState::E2eStop);
            for frame in 0..=9 {
                input.model = if frame == 0 { &uncertain } else { &go };
                input.model_ns += 50_000_000;
                for _ in 0..2 {
                    input.radar_ns += 25_000_000;
                    step(&mut planner, &input)?;
                    if frame == 0 {
                        assert_eq!(planner.traffic_state, TrafficState::Off);
                        assert_eq!(planner.start_sign_count, 0);
                    }
                    assert_eq!(planner.stop_distance, 1000.);
                    if planner.start_sign_count <= 4 {
                        assert_eq!(planner.x_state, XState::E2eStop);
                    } else {
                        assert_eq!(planner.x_state, XState::E2eCruise);
                    }
                }
            }
            assert_eq!(planner.start_sign_count, 5);
        }
        Ok(())
    }
    #[test]
    fn a_pedal_or_near_lead_still_overrides_a_pending_green() -> Result<(), Error> {
        let car = CarState {
            v_ego: 2.,
            ..CarState::default()
        };
        let gas = CarState {
            gas_pressed: true,
            ..car.clone()
        };
        let radar = Radar::default();
        let mut near = radar.clone();
        near.lead_one.status = true;
        near.lead_one.d_rel = 12.;
        let mut go = Model::default();
        go.position.x = vec![140.; 33];
        go.position.y = vec![0.; 33];
        go.velocity.x = vec![2., 12.];
        for (driver, leads, expected) in [
            (&gas, &radar, XState::E2eCruise),
            (&car, &near, XState::Lead),
        ] {
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            planner.x_state = XState::E2eStop;
            planner.actual_stop_distance = 25.;
            planner.stop_distance = 25.;
            planner.x_stop = 25.;
            let mut input = observation(&car, &go, &radar);
            input.model_ns = 50_000_000;
            step(&mut planner, &input)?;
            assert_eq!(planner.start_sign_count, 1);
            assert_eq!(planner.x_state, XState::E2eStop);
            assert!(planner.stop_distance < 25.);
            input.car = driver;
            input.radar = leads;
            input.radar_ns += 25_000_000;
            input.mode_checks = true;
            step(&mut planner, &input)?;
            assert_eq!(planner.x_state, expected);
            assert_eq!(planner.stop_distance, 1000.);
            assert_eq!(planner.start_sign_count, 1);
        }
        Ok(())
    }

    #[test]
    fn a_stale_lead_cannot_hide_red_or_take_over_a_stop() -> Result<(), Error> {
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let mut red = Model::default();
        red.position.x = vec![25.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![11., 0.];
        let mut radar = Radar::default();
        radar.lead_one.status = true;
        radar.lead_one.d_rel = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut input = observation(&car, &red, &radar);
        input.radar_ns = 25_000_000;
        for _ in 0..3 {
            input.model_ns += 50_000_000;
            step(&mut planner, &input)?;
            assert_eq!(planner.traffic_state, TrafficState::Red);
            assert_eq!(planner.x_state, XState::E2eStop);
            assert!(planner.stop_distance < 25.);
        }
        input.mode_checks = true;
        input.radar_ns = input.model_ns;
        step(&mut planner, &input)?;
        assert_eq!(planner.x_state, XState::Lead);
        assert_eq!(planner.stop_distance, 1000.);
        Ok(())
    }

    #[test]
    fn camera_loss_restarts_green_confirmation_and_keeps_the_line() -> Result<(), Error> {
        let car = CarState {
            v_ego: 2.,
            ..CarState::default()
        };
        let mut go = Model::default();
        go.position.x = vec![140.; 33];
        go.position.y = vec![0.; 33];
        go.velocity.x = vec![2., 12.];
        let radar = Radar::default();
        for explicit_loss in [false, true] {
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            planner.x_state = XState::E2eStop;
            planner.actual_stop_distance = 40.;
            planner.stop_distance = 40.;
            planner.x_stop = 40.;
            let mut input = observation(&car, &go, &radar);
            for _ in 0..4 {
                input.model_ns += 50_000_000;
                step(&mut planner, &input)?;
            }
            assert_eq!(planner.start_sign_count, 4);
            let distance = planner.stop_distance;
            if explicit_loss {
                planner.interrupt_model();
                input.model_ns += 50_000_000;
            } else {
                input.model_ns += 500_000_000;
            }
            step(&mut planner, &input)?;
            assert_eq!(planner.start_sign_count, 1);
            assert_eq!(planner.x_state, XState::E2eStop);
            assert!((planner.stop_distance - (distance - 2. * 0.05)).abs() < 1e-9);
        }
        Ok(())
    }

    #[test]
    fn radar_refresh_does_not_double_congestion_time_or_stop_travel() -> Result<(), Error> {
        let car = CarState {
            v_ego: 2.,
            ..CarState::default()
        };
        let mut model = Model::default();
        model.position.x = vec![8.; 33];
        model.position.y = vec![0.; 33];
        model.velocity.x = vec![2., 0.];
        let mut radar = Radar::default();
        radar.lead_one.status = true;
        radar.lead_one.d_rel = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut input = observation(&car, &model, &radar);
        input.mode_checks = true;
        planner.x_state = XState::E2eStop;
        planner.user_stop_distance = 5.;
        let mut remaining = 5.;
        for frame in 1..=6 {
            input.model_ns += 50_000_000;
            remaining -= 2. * 0.05;
            for _ in 0..2 {
                input.radar_ns += 25_000_000;
                step(&mut planner, &input)?;
                let safe = planner.detector.mode(1) == DrivingMode::Safe;
                assert_eq!(safe, frame == 6);
                assert_eq!(planner.stop_distance, remaining);
                assert_eq!(planner.user_stop_distance, remaining);
            }
        }
        Ok(())
    }

    #[test]
    fn two_planner_ticks_per_camera_frame_still_require_five_greens() -> Result<(), Error> {
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        planner.x_state = XState::E2eStop;
        planner.stop_distance = 1000.;
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let mut model = Model::default();
        model.position.x = vec![140.; 33];
        model.position.y = vec![0.; 33];
        model.velocity.x = vec![11., 12.];
        let mut shorter = model.clone();
        shorter.position.x[31] = 100.;
        shorter.velocity.x[1] = 10.;
        let radar = Radar::default();
        let mut input = observation(&car, &model, &radar);
        for frame in 1..=5 {
            input.model = if frame == 2 { &shorter } else { &model };
            input.model_ns = frame * 50_000_000;
            for _ in 0..2 {
                input.radar_ns += 25_000_000;
                step(&mut planner, &input)?;
                if frame == 2 {
                    // Stop medians are 140 and 120. A second tick adds no weight.
                    assert_eq!(planner.x_stop, 130.);
                    assert_eq!(planner.velocity_filter.mean()?, 11.);
                }
                assert_eq!(planner.start_sign_count, frame);
                assert_eq!(planner.x_state == XState::E2eCruise, frame == 5);
            }
        }
        planner.observe_model(input.model_ns - 50_000_000);
        assert!(!planner.model_updated);
        assert_eq!(planner.start_sign_count, 0);
        Ok(())
    }

    #[test]
    fn green_releases_e2e_stop_immediately_unless_stop_hold_is_active() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let (model, radar) = (Model::default(), Radar::default());
        let input = observation(&car, &model, &radar);
        // origin/main: TrafficState::Green releases E2eStop immediately (start_sign_count > 4)
        // unless stop_hold (paddle_stop or slow_roll < 3 m/s) is active.
        for (count, hold, released) in [
            (5, false, true),
            (19, false, true),
            (20, false, true),
            (5, true, false),
            (40, true, false),
        ] {
            planner.x_state = XState::E2eStop;
            planner.traffic_state = TrafficState::Green;
            planner.start_sign_count = count;
            let (mut cruise, mut stop_model) = (20., 50.);
            planner
                .transition(
                    &input,
                    &mut cruise,
                    [50., 50.],
                    &mut stop_model,
                    (TrafficState::Red, hold, false),
                    &mut || 100.,
                )
                .unwrap();
            assert_eq!(planner.x_state == XState::E2eCruise, released, "{count}");
        }
    }

    #[test]
    fn base_comfort_brake_is_2_5_and_red_stop_caps_at_2_16() -> Result<(), Error> {
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        assert!((planner.comfort_brake - 2.5).abs() < 1e-9);
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let radar = Radar::default();
        let mut go = Model::default();
        go.position.x = vec![140.; 33];
        go.position.y = vec![0.; 33];
        go.velocity.x = vec![11., 11.];
        let mut input = observation(&car, &go, &radar);
        input.model_ns = 50_000_000;
        step(&mut planner, &input)?;
        assert_eq!(planner.x_state, XState::E2eCruise);
        assert!((planner.comfort_brake - 2.5).abs() < 1e-9);

        let mut red = go;
        red.position.x = vec![25.; 33];
        red.velocity.x = vec![11., 0.];
        let mut red_input = observation(&car, &red, &radar);
        red_input.model_ns = 50_000_000;
        for _ in 0..3 {
            red_input.model_ns += 50_000_000;
            step(&mut planner, &red_input)?;
        }
        assert_eq!(planner.x_state, XState::E2eStop);
        assert!((planner.comfort_brake - 2.4 * 0.9).abs() < 1e-9);
        Ok(())
    }

    #[test]
    fn comfort_brake_param_applies_to_e2e_stop_cap() -> Result<(), Error> {
        struct CustomComfort(Option<f64>);
        impl Parameters for CustomComfort {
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
            fn optional_float(&mut self, key: &'static str) -> Result<Option<f64>, Error> {
                Ok(if key == "ComfortBrake" { self.0 } else { None })
            }
        }
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let radar = Radar::default();
        let mut red = Model::default();
        red.position.x = vec![25.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![11., 0.];

        let mut low_params = CustomComfort(Some(18.));
        let mut planner = CarrotPlanner::new(&mut low_params)?;
        let mut input = observation(&car, &red, &radar);
        for _ in 0..3 {
            input.model_ns += 50_000_000;
            planner.update(
                &input,
                80.,
                PlannerMode::Acc,
                &mut low_params,
                &mut || 100.,
                &mut || 100.,
            )?;
        }
        assert_eq!(planner.x_state, XState::E2eStop);
        assert!((planner.comfort_brake - 1.8 * 0.9).abs() < 1e-9);

        // ComfortBrake=30 -> 3.0 * 0.9 = 2.7, capped by mode_comfort_brake (2.5).
        let mut high_params = CustomComfort(Some(30.));
        let mut planner_high = CarrotPlanner::new(&mut high_params)?;
        let mut input = observation(&car, &red, &radar);
        for _ in 0..3 {
            input.model_ns += 50_000_000;
            planner_high.update(
                &input,
                80.,
                PlannerMode::Acc,
                &mut high_params,
                &mut || 100.,
                &mut || 100.,
            )?;
        }
        assert_eq!(planner_high.x_state, XState::E2eStop);
        assert!((planner_high.comfort_brake - 2.5).abs() < 1e-9);
        Ok(())
    }

    #[test]
    fn paddle_stop_takes_light_behind_moving_lead_survives_flicker_and_cancels() -> Result<(), Error>
    {
        let mut red = Model::default();
        red.position.x = vec![40.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![10.; 33];
        red.velocity.x[1..].fill(0.);
        let mut go = red.clone();
        go.position.x = (0..33).map(|i| 140. * i as f64 / 32.).collect();
        go.velocity.x = vec![10.; 33];
        go.velocity.x[1..].fill(15.);

        let mut car = CarState {
            v_ego: 10.,
            paddle_stop_active: true,
            ..CarState::default()
        };
        let mut radar = Radar::default();
        radar.lead_one.status = true;
        radar.lead_one.d_rel = 30.;
        radar.lead_one.v_lead = 8.;

        // 1. Moving lead yields to light during paddle stop (vCruise=0).
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut ns = 0_u64;
        let run = |planner: &mut CarrotPlanner,
                   car: &CarState,
                   model: &Model,
                   radar: &Radar,
                   cruise_kph: f64,
                   ns: &mut u64,
                   n: usize|
         -> Result<(), Error> {
            for _ in 0..n {
                *ns += 50_000_000;
                let mut input = observation(car, model, radar);
                input.model_ns = *ns;
                input.radar_ns = *ns;
                input.mode_checks = true;
                planner.update(
                    &input,
                    cruise_kph,
                    PlannerMode::Acc,
                    &mut Settings,
                    &mut || 100.,
                    &mut || 100.,
                )?;
            }
            Ok(())
        };
        run(&mut planner, &car, &red, &radar, 0., &mut ns, 20)?;
        assert_eq!(planner.traffic_state, TrafficState::Red);
        assert_eq!(planner.x_state, XState::E2eStop);
        assert!(planner.paddle_stop);
        assert_eq!(planner.paddle_hint_v, 1e3);

        // 2. Green flicker after hand-off (vCruise restored to 80) keeps stop & does not jump to 140 m.
        let before = planner.stop_distance;
        run(&mut planner, &car, &go, &radar, 80., &mut ns, 25)?;
        assert_eq!(planner.traffic_state, TrafficState::Green);
        assert_eq!(planner.x_state, XState::E2eStop);
        assert!(planner.stop_distance <= before && planner.stop_distance < 300.);

        // 3. Card dropping paddleStopActive (+ paddle cancel) releases latch and green exits stop.
        car.paddle_stop_active = false;
        run(&mut planner, &car, &go, &radar, 80., &mut ns, 25)?;
        assert!(!planner.paddle_stop);
        assert_ne!(planner.x_state, XState::E2eStop);

        // 4. Stopped lead (vLead <= 1.0) is still followed even during paddle stop.
        radar.lead_one.v_lead = 0.;
        car.paddle_stop_active = true;
        let mut stopped_lead = CarrotPlanner::new(&mut Settings)?;
        let mut ns2 = 0;
        run(&mut stopped_lead, &car, &red, &radar, 0., &mut ns2, 20)?;
        assert_eq!(stopped_lead.x_state, XState::Lead);

        // 5. Paddle hint before light is seen eases down at 0.6 m/s^2 to 30 km/h floor.
        let open_car = CarState {
            v_ego: 16.7,
            paddle_stop_active: true,
            ..CarState::default()
        };
        let empty_radar = Radar::default();
        let mut hint_planner = CarrotPlanner::new(&mut Settings)?;
        let mut ns3 = 0;
        run(&mut hint_planner, &open_car, &go, &empty_radar, 0., &mut ns3, 20)?;
        assert!(!hint_planner.stopping());
        assert!((hint_planner.cruise_speed - (16.7 - 0.6)).abs() < 0.05);
        run(&mut hint_planner, &open_car, &go, &empty_radar, 0., &mut ns3, 400)?;
        assert!((hint_planner.cruise_speed - 30. / 3.6).abs() < 1e-3);

        // 6. PaddleSignalPriority=false disables paddle latch & hint (keeps v_cruise == 0).
        let mut off_planner = CarrotPlanner::new(&mut Settings)?;
        off_planner.config.paddle_signal_priority = false;
        let mut ns4 = 0;
        run(&mut off_planner, &open_car, &go, &empty_radar, 0., &mut ns4, 10)?;
        assert!(!off_planner.paddle_stop);
        assert_eq!(off_planner.cruise_speed, 0.);

        // 7. Paddle after gas cancels the 10 s red-ignore counter.
        let mut after_gas = CarrotPlanner::new(&mut Settings)?;
        let mut ns5 = 0;
        let mut gas_car = CarState {
            v_ego: 10.,
            paddle_stop_active: false,
            ..CarState::default()
        };
        run(&mut after_gas, &gas_car, &red, &empty_radar, 80., &mut ns5, 5)?;
        assert_eq!(after_gas.x_state, XState::E2eStop);
        gas_car.gas_pressed = true;
        run(&mut after_gas, &gas_car, &red, &empty_radar, 80., &mut ns5, 1)?;
        gas_car.gas_pressed = false;
        run(&mut after_gas, &gas_car, &red, &empty_radar, 80., &mut ns5, 5)?;
        assert_eq!(after_gas.x_state, XState::E2eCruise);
        gas_car.paddle_stop_active = true;
        run(&mut after_gas, &gas_car, &red, &empty_radar, 0., &mut ns5, 1)?;
        assert_eq!(after_gas.x_state, XState::E2eStop);
        Ok(())
    }
}
