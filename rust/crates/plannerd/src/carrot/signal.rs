//! Final owner phases; runtime observation/geometry acquisition stays outside.
use super::{CarrotPlanner, DrivingMode, Input, TrafficState, XState};
use crate::signal::{
    prepare::{self, Geometry},
    priority::Candidate,
    start,
    transport::Context,
};
use openpilot_cereal::log_capnp::onroad_event::EventName;
use serde_json::Value;
pub(super) fn lead_in_stop_range(present: bool, distance: f64, stop: f64) -> bool {
    present && distance.is_finite() && distance > 0. && stop.is_finite() && distance - stop < 2.
}
pub struct Signals<'a> {
    pub suspended: bool,
    pub start: Context,
    pub start_observation: Option<Value>,
    pub prepare: Context,
    pub prepare_observation: Option<Value>,
    pub prepare_actuate: bool,
    pub turning: bool,
    pub geometry: &'a mut dyn Geometry,
}
pub struct StartRead {
    pub context: Context,
    pub observation: Option<Value>,
}
pub struct PrepareRead<'a> {
    pub context: Context,
    pub observation: Option<Value>,
    pub actuate: bool,
    pub turning: bool,
    pub mode_changed: bool,
    pub geometry: &'a mut dyn Geometry,
}
/// Acquisition occurs at the same owner phases as source, after any parameter
/// I/O and immediately before the corresponding state machine is evaluated.
pub trait SignalSource {
    fn policy(&mut self) -> Result<bool, crate::Error>;
    fn start(&mut self) -> Result<StartRead, crate::Error>;
    fn prepare(&mut self) -> Result<PrepareRead<'_>, crate::Error>;
    fn record_start(
        &mut self,
        _decision: &start::Decision,
        _speed: f64,
        _distance: f64,
    ) -> Result<(), crate::Error> {
        Ok(())
    }
    fn record_prepare(&mut self, _decision: &prepare::Decision) -> Result<(), crate::Error> {
        Ok(())
    }
    #[allow(clippy::too_many_arguments)]
    fn course_limit(
        &mut self,
        _session: &mut crate::signal::course::CourseSession,
        _input: &Input<'_>,
        _carrot: &CarrotPlanner,
        target: f64,
        _previous: f64,
        _now: f64,
        _blocked: bool,
    ) -> f64 {
        target
    }
}
impl SignalSource for Signals<'_> {
    fn policy(&mut self) -> Result<bool, crate::Error> {
        Ok(self.suspended)
    }
    fn start(&mut self) -> Result<StartRead, crate::Error> {
        Ok(StartRead {
            context: self.start.clone(),
            observation: self.start_observation.clone(),
        })
    }
    fn prepare(&mut self) -> Result<PrepareRead<'_>, crate::Error> {
        Ok(PrepareRead {
            context: self.prepare.clone(),
            observation: self.prepare_observation.clone(),
            actuate: self.prepare_actuate,
            turning: self.turning,
            mode_changed: false,
            geometry: self.geometry,
        })
    }
}
struct GeometryRef<'a>(&'a mut dyn Geometry);
impl Geometry for GeometryRef<'_> {
    fn range(&mut self, bounds: [f64; 4], night: bool) -> Option<[f64; 2]> {
        self.0.range(bounds, night)
    }
    fn alignment(&mut self, candidate: &Candidate) -> Option<[f64; 2]> {
        self.0.alignment(candidate)
    }
    fn night_follow(&mut self, bounds: [f64; 4]) -> Option<[f64; 2]> {
        self.0.night_follow(bounds)
    }
    fn night(&self) -> bool {
        self.0.night()
    }
}
impl CarrotPlanner {
    pub(super) fn signal_policy(&mut self, input: &Input<'_>, suspended: bool) {
        if suspended != self.signal_detection_suspended {
            self.velocity_filter.clear();
            self.stop_sign_count = 0;
            self.start_sign_count = 0;
        }
        self.signal_detection_suspended = suspended;
        if suspended
            && input.car.soft_hold_active == 0
            && self.user_stop_distance < 0.
            && matches!(
                self.x_state,
                XState::E2eStop | XState::E2eStopped | XState::E2ePrepare | XState::E2eStopPrepare
            )
        {
            self.x_state = XState::E2eCruise;
            self.actual_stop_distance = 0.;
            self.stopping_count = 0;
        }
    }
    pub(super) fn signal_start(
        &mut self,
        input: &Input<'_>,
        signals: Option<&StartRead>,
        lead_follow: bool,
    ) -> bool {
        self.signal_observation_color = 0;
        self.signal_green_active = false;
        let Some(s) = signals else {
            self.start_decision = None;
            return false;
        };
        let context = &s.context;
        let request = start::Input {
            now: context.now,
            observation: s.observation.clone(),
            enabled: context.enabled && !self.signal_detection_suspended,
            valid: context.valid,
            drive: context.drive,
            gas: input.car.gas_pressed,
            speed: input.car.v_ego,
            departure: self.traffic_state == TrafficState::Green
                || input.traffic_lead()
                || !self.stopping(),
        };
        self.signal_observation_color = start::observation_color(&request);
        let can_use_green = matches!(
            self.x_state,
            XState::E2eStop | XState::E2eStopped | XState::E2eCruise
        ) && self.soft_hold_active == 0
            && !self.carrot_stay_stop
            && self.user_stop_distance < 0.
            && !(input.car.brake_pressed
                || input.car.gas_pressed
                || input.car.left_blinker
                || input.car.right_blinker)
            && self.config.traffic_light_mode == 2
            && self.driving_mode != DrivingMode::High;
        let model_go = can_use_green
            && self.traffic_state == TrafficState::Green
            && (input.car.standstill || !self.start_guard.holding())
            && !input.traffic_lead()
            && !input.radar.lead_two.status
            && input
                .model
                .position
                .x
                .last()
                .is_some_and(|x| x.is_finite() && *x > 20.)
            && input
                .model
                .velocity
                .x
                .last()
                .is_some_and(|v| v.is_finite() && *v > 5.)
            && input.model.position.y.last().is_some_and(|y| y.abs() < 2.);
        let mut decision = self.start_guard.update_with_model(&request, model_go);
        if lead_follow && decision.hold {
            self.start_guard.clear_unemitted_warning();
            decision = start::Decision {
                reason: "lead_follow".into(),
                ..start::Decision::default()
            };
        }
        if decision.green_confirmed && input.car.v_ego < 5. / 3.6 && can_use_green {
            self.traffic_state = TrafficState::Green;
            self.signal_green_active = true;
            if decision.released
                && self.x_state == XState::E2eStopped
                && input.car.standstill
                && input.car.v_ego.abs() < 0.1
            {
                self.stopping_count = 0;
            }
        }
        if decision.warn {
            self.insert_signal_event(EventName::AudioRefuse);
        }
        let hold = decision.hold;
        self.start_decision = Some(decision);
        hold
    }
    // An indicator alone does not discard an existing stop before the vehicle turns.
    pub(super) fn retain_model_stop(
        &mut self,
        input: &Input<'_>,
        mode: crate::types::PlannerMode,
        read: Option<&PrepareRead<'_>>,
    ) -> bool {
        let car = input.car;
        let m = input.model;
        let x = m.position.x.last().copied().unwrap_or(f64::NAN);
        let y = m.position.y.last().copied().unwrap_or(f64::NAN);
        let v = m.velocity.x.last().copied().unwrap_or(f64::NAN);
        let first = m.velocity.x.first().copied().unwrap_or(f64::NAN);
        let model_stop =
            self.traffic_state == TrafficState::Red && y.abs() < 5. && v < 3_f64.max(0.7 * first);
        // Only constrain a stop carried through the indicated bend.
        // Allow ordinary cancellation, but reject the opposite lamp or path.
        let agrees = self.red_stop.bridge_right.is_none_or(|right| {
            (y > 0.) == right
                && !(if right {
                    car.left_blinker
                } else {
                    car.right_blinker
                })
        });
        let accepted = read.filter(|s| {
            (model_stop || agrees)
                && self.x_state == XState::E2eStop
                && self.actual_stop_distance > 0.
                && self.actual_stop_distance <= 60.
                && (0.3..82. / 3.6).contains(&car.v_ego)
                && s.actuate
                && !s.mode_changed
                && s.context.enabled
                && s.context.valid
                && s.context.drive
                && !s.turning
                && car.is_forward_driving()
                && !self.signal_detection_suspended
                && mode == crate::types::PlannerMode::Acc
                && self.driving_mode != DrivingMode::High
                && self.config.traffic_light_mode != 0
                && !input.radar.lead_one.status
                && !input.radar.lead_two.status
                && !car.gas_pressed
                && !car.brake_pressed
                && !self.paddle_stop
                && self.soft_hold_active == 0
                && self.user_stop_distance < 0.
                && self.traffic_starting_count == 0
                && crate::traffic_stop::entry_allowed(car.steering_angle_deg)
                && x > 0.
                && x < 120.
                && y.is_finite()
                && v.is_finite()
                && first.is_finite()
        });
        // A slow, indicated bend can cross the velocity threshold just before
        // 5 m lateral displacement. Keep only an already consistent endpoint.
        let transition = self.traffic_state != TrafficState::Green
            && (3. ..25. / 3.6).contains(&car.v_ego)
            && self.actual_stop_distance > 10.
            && self.actual_stop_distance <= 40.
            && (x - self.actual_stop_distance).abs() <= 4.
            && (3. ..5.).contains(&y.abs())
            && (0. ..5.).contains(&v)
            && v < first
            && car.left_blinker != car.right_blinker
            && car.right_blinker == (y > 0.);
        let retain = self.red_stop.update(
            accepted.and_then(|s| s.observation.as_ref()),
            accepted.map_or(0., |s| s.context.now),
            model_stop,
            self.traffic_state == TrafficState::Off
                && (transition || (y.abs() >= 5. && v < 5_f64.max(0.7 * first))),
            transition,
        );
        if retain && transition {
            self.red_stop.bridge_right = Some(y > 0.);
        }
        retain
    }

    pub(super) fn signal_prepare(&mut self, input: &Input<'_>, signals: Option<PrepareRead<'_>>) {
        let Some(s) = signals else {
            self.paint_stop.clear();
            self.prepare_decision = None;
            self.prepare_control_active = false;
            return;
        };
        if s.mode_changed {
            self.stop_prepare.reset_mode();
        }
        let context = &s.context;
        let car = input.car;
        self.paint_stop.update(crate::signal::paint_stop::Input {
            observation: s.observation.as_ref(),
            now: context.now,
            speed: car.v_ego,
            enabled: s.geometry.paint_enabled()
                && s.actuate
                && !s.mode_changed
                && context.enabled
                && context.drive
                && car.is_forward_driving()
                && !self.signal_detection_suspended
                && self.mode == crate::types::PlannerMode::Acc
                && self.driving_mode != DrivingMode::High
                && matches!(self.config.traffic_light_mode, 1 | 2)
                && self.soft_hold_active == 0
                && self.user_stop_distance < 0.,
            driver: car.gas_pressed || car.brake_pressed || self.paddle_stop,
            straight: context.valid
                && !s.turning
                && !self.lane_change_active
                && !car.left_blinker
                && !car.right_blinker
                && car.steering_angle_deg.abs() <= 8.
                && !matches!(self.signal_observation_color, 2 | 3)
                && !self.signal_green_active,
            entry: matches!(self.x_state, XState::E2eCruise | XState::E2eStopPrepare)
                && self.traffic_starting_count == 0
                && !input.radar.lead_one.status
                && !input.radar.lead_two.status,
            camera: s.geometry.paint_camera(),
        });
        let request = prepare::Input {
            now: context.now,
            observation: s.observation.clone(),
            enabled: context.enabled
                && !self.signal_detection_suspended
                && self.driving_mode != DrivingMode::High
                && self.config.traffic_light_mode != 0,
            valid: context.valid,
            drive: context.drive,
            speed: input.car.v_ego,
            gas: input.car.gas_pressed,
            brake: input.car.brake_pressed,
            lead: crate::signal::prepare_lead_blocked(input.radar),
            turning: s.turning || input.car.left_blinker || input.car.right_blinker,
            model_stopping: matches!(
                self.x_state,
                XState::E2eStop | XState::E2eStopped | XState::E2ePrepare
            ),
            entry_allowed: self.traffic_starting_count == 0
                && self.user_stop_distance < 0.
                && self.mode == crate::types::PlannerMode::Acc
                && self.soft_hold_active == 0,
        };
        let decision = self
            .stop_prepare
            .update(&request, &mut GeometryRef(s.geometry));
        self.prepare_control_active = (decision.active || decision.ease_only) && s.actuate;
        if self.prepare_control_active && decision.active {
            self.x_state = XState::E2eStopPrepare;
        }
        if decision.entered {
            self.insert_signal_event(EventName::TrafficSignChanged);
        }
        self.prepare_decision = Some(decision);
    }
    pub fn signal_snapshot(&self) -> Value {
        serde_json::json!({"start":self.start_guard.snapshot(),"prepare":self.stop_prepare.snapshot()})
    }
}
