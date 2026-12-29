use crate::{
    carrot::{self, CarrotPlanner},
    coasting::CruiseCoastingPlan,
    longitudinal_mpc::{LongitudinalMpc, Reference},
    model::Model,
    parameters::Parameters,
    radar::Radar,
    Error,
};
use openpilot_cereal::car_capnp::car_control::actuators::LongControlState;
use openpilot_control_policy::{drive::TIMES, math::interp};
use openpilot_runtime_core::filters::FirstOrderFilter;
use std::path::Path;

mod coasting;
mod lead_margin;
mod target;
mod transitions;
pub use transitions::selected_goal;
mod update;

#[derive(Clone, Copy, Debug, serde::Deserialize)]
pub struct Vehicle {
    pub longitudinal_control: bool,
    pub volkswagen_meb: bool,
    /// carrot `create_tesla_traffic_stop`: Tesla, openpilot longitudinal,
    /// not dashcam-only, CAN_TRAFFIC_STOP.
    pub tesla_traffic_stop: bool,
    #[serde(skip)]
    pub tesla_dash: Option<crate::tesla_dash_speed::Model>,
    #[serde(default, rename = "is_ev4", deserialize_with = "legacy_profile")]
    pub profile: openpilot_drive_profiles::Profile,
    #[serde(default)]
    pub smooth_lead_stop_car: bool,
    #[serde(default)]
    pub passive: bool,
    #[serde(default)]
    pub not_car: bool,
}

// Replay fixtures written before profile support only carry the old is_ev4 flag.
// Production uses the CarParams fingerprint in Config::decode.
fn legacy_profile<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<openpilot_drive_profiles::Profile, D::Error> {
    Ok(if <bool as serde::Deserialize>::deserialize(d)? {
        openpilot_drive_profiles::drive_profile("KIA_EV4")
    } else {
        openpilot_drive_profiles::Profile::default()
    })
}

pub struct Input<'a> {
    pub carrot: carrot::Input<'a>,
    pub enabled: bool,
    pub experimental: bool,
    pub control_state: LongControlState,
    pub force_deceleration: bool,
    pub desired_curvature: f64,
    pub curvature: f64,
    pub coasting_checks: bool,
    pub navigation_seen: bool,
    /// carState fields and `teslaTrafficControl` for the stop-line constraint.
    pub tesla: crate::tesla_traffic_stop::Car,
    pub car_updated_valid: bool,
    /// The same stop-line sample from the NOO model (`nooAux`, drivingd
    /// `noo_aux.rs`) with this carState, when drivingd publishes one.
    pub noo: Option<crate::tesla_traffic_stop::Car>,
    /// Raw `carControl.longActive`.
    pub long_active: bool,
    /// `carControl.longActive` and all checks of carState, carControl,
    /// selfdriveState, controlsState and modelV2.
    pub long_active_checks: bool,
    /// `radarState` valid, `carControl.longActive`, and all checks of
    /// radarState, carState and carControl.
    pub closing_merge_checks: bool,
    /// `radarState` valid and all checks of carState, carControl and radarState.
    pub smooth_lead_checks: bool,
    /// `carControl.longActive`, all checks of the queue-follow inputs, and
    /// radarState published within 150 ms of carState.
    pub queue_checks: bool,
    /// Active, non-parallax control and all six inputs fresh in the boot clock.
    pub lead_margin_checks: bool,
    /// Vehicle pitch in radians from `carControl.orientationNED[1]` when len == 3.
    pub pitch_rad: Option<f64>,
    /// Decoded `liveTracks` points when seen, valid and alive.
    pub live_tracks: Option<&'a [crate::radar::RadarPoint]>,
    /// `liveTracks` logMonoTime ns when `live_tracks` is Some, else 0.
    pub live_tracks_ns: u64,
    /// BOOTTIME in ns for native sensor samples. Cereal publications use MONOTONIC.
    pub boot_ns: u64,
    /// Closely sampled (MONOTONIC, BOOTTIME) pair in ns for acceleration transitions.
    pub transition_time: (u64, u64),
}

// Camera and live radar wakeups may share one radarState selection.
#[derive(Default)]
struct TrackHistory {
    stamp: u64,
    ids: [Option<i32>; 2],
}

impl TrackHistory {
    fn observe(&mut self, frames: &mut [u64; 2], radar: &Radar, stamp: u64, valid: bool) -> bool {
        let ids = [&radar.lead_one, &radar.lead_two].map(|lead| {
            let id = lead.radar_track_id;
            (lead.status && lead.radar && id >= 0).then_some(id)
        });
        if !valid
            || stamp == 0
            || stamp < self.stamp
            || (stamp == self.stamp && ids != self.ids)
            || (ids[0].is_some() && ids[0] == ids[1])
        {
            self.ids = [None; 2];
            *frames = [0; 2];
            return false;
        }
        if stamp == self.stamp {
            return true;
        }
        let continuous = crate::fast_radar::selection_fresh(self.stamp, stamp);
        for i in 0..2 {
            frames[i] = match ids[i] {
                None => 0,
                Some(_) if continuous && ids[i] == self.ids[i] => frames[i].saturating_add(1),
                Some(_) => 1,
            };
        }
        self.stamp = stamp;
        self.ids = ids;
        true
    }
}

// Slow settings are refreshed once per second (every 20 ticks at 20 Hz, plus
// the first update because elapsed_s starts at 1.0), matching longitudinal_planner.py.
#[derive(Debug)]
pub(super) struct SlowParams {
    elapsed_s: f64,
    pub(super) coasting_percent: i32,
    pub(super) lead2_predecel_enabled: bool,
    pub(super) long_actuator_delay_cs: f64,
    pub(super) v_ego_stopping: f64,
    pub(super) smooth_lead_stop_enabled: bool,
}

impl SlowParams {
    fn new() -> Self {
        Self {
            elapsed_s: 1.,
            coasting_percent: 0,
            lead2_predecel_enabled: false,
            long_actuator_delay_cs: 0.,
            v_ego_stopping: 0.5,
            smooth_lead_stop_enabled: false,
        }
    }

    pub(super) fn refresh_if_due(
        &mut self,
        dt: f64,
        parameters: &mut impl Parameters,
    ) -> Result<bool, Error> {
        self.elapsed_s += dt;
        if self.elapsed_s >= 1. {
            self.elapsed_s = 0.;
            self.coasting_percent = parameters.integer("CruiseCoastingPercent")?.clamp(0, 10);
            self.lead2_predecel_enabled = parameters.boolean("Lead2PreDecelEnable")?;
            self.long_actuator_delay_cs = parameters.float("LongActuatorDelay")?;
            self.v_ego_stopping = parameters.stopping_speed()?;
            self.smooth_lead_stop_enabled = parameters.boolean("SmoothLeadStop")?;
            return Ok(true);
        }
        Ok(false)
    }
}

pub struct LongitudinalPlanner {
    vehicle: Vehicle,
    pub mpc: LongitudinalMpc,
    pub fcw: bool,
    dt: f64,
    pub desired_acceleration: f64,
    desired_speed: FirstOrderFilter,
    pub target_acceleration: f64,
    pub base_acceleration: f64,
    lane_change_accel_releasing: bool,
    transitions: transitions::Transitions,
    transition_clock: openpilot_control_policy::transition_clock::TransitionClock,
    pub smooth_lead_stop: bool,
    pub smooth_lead_track_id: i32,
    pub smooth_lead_min_range: f64,
    pub smooth_lead_accel: f64,
    pub smooth_lead_jerk: f64,
    pub target_speed: f64,
    pub target_jerk: f64,
    pub should_stop: bool,
    lead_margin: lead_margin::LeadMargin,
    pub lead_preview: f64,
    pub preview_action_time: f64,
    pub preview_acceleration: f64,
    track_history: TrackHistory,
    pub track_frames: [u64; 2],
    pub speed_trajectory: [f64; 17],
    pub accel_trajectory: [f64; 17],
    pub jerk_trajectory: [f64; 17],
    pub cluster_ratio: f64,
    reset_decel_timer: u64,
    reset_decel_start: f64,
    gas_tok_hold_s: f64,
    was_long_active: bool,
    pub cruise_kph: f64,
    coasting: CruiseCoastingPlan,
    pub coasting_percent: i32,
    slow_params: SlowParams,
    pub coasting_target: f64,
    lead2_predecel: crate::lead2_predecel::Lead2PreDecelTracker,
    pub lead2_predecel_decision: crate::lead2_predecel::Lead2PreDecelDecision,
    queue_follow: crate::queue_follow::QueueFollow,
    since_standstill: f64,
    signal_constraints: crate::signal::longitudinal::Constraints,
    pub model_course_active: bool,
    model_course: Option<crate::signal::course::CourseSession>,
    tesla_stop: Option<crate::tesla_traffic_stop::TeslaTrafficStop>,
    tesla_dash: Option<crate::tesla_dash_speed::DashSpeed>,
    /// The stop-line decision the MPC and the stop hold follow: Tesla CAN, or
    /// the NOO model on other cars with NooSignalStop 1.
    pub stop_line_decision: Option<crate::tesla_traffic_stop::Decision>,
    pub(crate) noo_stop: crate::noo_signal_stop::StopMonitor,
    /// Shadow decisions are logged with enabled=false and cannot reach the MPC.
    pub noo: Option<(
        crate::tesla_traffic_stop::Car,
        crate::tesla_traffic_stop::Decision,
    )>,
    tesla_blended: bool,
}

impl LongitudinalPlanner {
    pub fn load(
        vehicle: Vehicle,
        directory: &Path,
        speed: f64,
        acceleration: f64,
        dt: f64,
    ) -> Result<Self, Error> {
        let tesla_stop = vehicle
            .tesla_traffic_stop
            .then(crate::tesla_traffic_stop::TeslaTrafficStop::default);
        let model_course = crate::signal::course::CourseSession::for_vehicle(
            vehicle.longitudinal_control,
            vehicle.passive,
            vehicle.not_car,
        );
        Ok(Self {
            tesla_stop,
            tesla_dash: vehicle
                .tesla_dash
                .map(crate::tesla_dash_speed::DashSpeed::new),
            stop_line_decision: None,
            noo_stop: Default::default(),
            noo: None,
            tesla_blended: false,
            vehicle,
            mpc: LongitudinalMpc::load(directory, crate::types::PlannerMode::Acc, dt)?,
            fcw: false,
            dt,
            desired_acceleration: acceleration,
            desired_speed: FirstOrderFilter::new(speed, 2., dt, true),
            target_acceleration: 0.,
            base_acceleration: 0.,
            lane_change_accel_releasing: false,
            transitions: Default::default(),
            transition_clock: Default::default(),
            smooth_lead_stop: false,
            smooth_lead_track_id: -1,
            smooth_lead_min_range: 0.,
            smooth_lead_accel: 0.,
            smooth_lead_jerk: 0.,
            target_speed: 0.,
            target_jerk: 0.,
            should_stop: false,
            lead_margin: Default::default(),
            lead_preview: 0.,
            preview_action_time: 0.,
            preview_acceleration: 0.,
            track_history: TrackHistory::default(),
            track_frames: [0; 2],
            speed_trajectory: [0.; 17],
            accel_trajectory: [0.; 17],
            jerk_trajectory: [0.; 17],
            cluster_ratio: 1.,
            reset_decel_timer: 0,
            reset_decel_start: 0.,
            gas_tok_hold_s: 0.,
            was_long_active: false,
            cruise_kph: 0.,
            coasting: CruiseCoastingPlan::default(),
            coasting_percent: 0,
            slow_params: SlowParams::new(),
            coasting_target: 0.,
            lead2_predecel: crate::lead2_predecel::Lead2PreDecelTracker::default(),
            lead2_predecel_decision: crate::lead2_predecel::Lead2PreDecelDecision::default(),
            queue_follow: Default::default(),
            // No standstill seen yet: StopGo departure assist needs a real stop first.
            since_standstill: f64::INFINITY,
            signal_constraints: crate::signal::longitudinal::Constraints::default(),
            model_course_active: false,
            model_course,
        })
    }

    /// Owner hook after MPC target selection and coasting. The runtime supplies
    /// current validated observer decisions and monotonic time on every update.
    pub fn apply_signal_constraints(&mut self, input: &crate::signal::longitudinal::Input) {
        let mut output = crate::signal::longitudinal::Output {
            should_stop: self.should_stop,
            speed: self.target_speed,
            accel: self.target_acceleration,
            jerk: self.target_jerk,
            a_desired: self.desired_acceleration,
            coasting: self.coasting_target,
        };
        self.signal_constraints.apply(input, &mut output);
        self.model_course_active = false;
        self.should_stop = output.should_stop;
        self.target_speed = output.speed;
        self.target_acceleration = output.accel;
        self.target_jerk = output.jerk;
        self.desired_acceleration = output.a_desired;
        self.coasting_target = output.coasting;
    }

    pub fn signal_constraint_snapshot(&self) -> serde_json::Value {
        self.signal_constraints.snapshot()
    }

    pub fn parse_model(model: &Model) -> Result<Reference, Error> {
        let mut result = Reference {
            x: [0.; 13],
            speed: [0.; 13],
            acceleration: [0.; 13],
            jerk: [0.; 13],
        };
        if model.position.x.len() == 33
            && model.velocity.x.len() == 33
            && model.acceleration.x.len() == 33
        {
            for (i, time) in crate::longitudinal_mpc::TIMES.iter().enumerate() {
                result.x[i] = interp(*time, &TIMES, &model.position.x)?;
                result.speed[i] = interp(*time, &TIMES, &model.velocity.x)?;
                result.acceleration[i] = interp(*time, &TIMES, &model.acceleration.x)?;
            }
        }
        Ok(result)
    }

    pub(crate) fn observe_tracks(&mut self, radar: &Radar, stamp: u64, valid: bool) -> bool {
        self.track_history
            .observe(&mut self.track_frames, radar, stamp, valid)
    }

    fn set_speed_filter(&mut self, value: f64) {
        self.desired_speed = FirstOrderFilter::new(value, 2., self.dt, true);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lead::Lead;

    fn selection(first: i32, second: i32) -> Radar {
        let lead = |id| Lead {
            status: true,
            radar: true,
            radar_track_id: id,
            ..Lead::default()
        };
        Radar {
            lead_one: lead(first),
            lead_two: lead(second),
            ..Radar::default()
        }
    }

    #[test]
    fn three_radar_selections_are_required_even_with_faster_planner_ticks() {
        let mut history = TrackHistory::default();
        let mut frames = [0; 2];
        let radar = selection(0, 7);
        for i in 1..=3 {
            for _ in 0..3 {
                assert!(history.observe(&mut frames, &radar, i * 50_000_000, true));
                assert_eq!(frames, [i; 2]);
            }
        }
        let next = selection(8, 7);
        assert!(history.observe(&mut frames, &next, 200_000_000, true));
        assert_eq!(frames, [1, 4]);
        assert!(history.observe(&mut frames, &next, 350_000_000, true));
        assert_eq!(frames, [2, 5]);
        assert!(history.observe(&mut frames, &next, 500_000_001, true));
        assert_eq!(frames, [1, 1]);
    }

    #[test]
    fn inconsistent_or_invalid_observations_break_confirmation() {
        let radar = selection(3, 7);
        for (stamp, current, valid) in [
            (0, radar.clone(), true),
            (90, radar.clone(), true),
            (100, selection(7, 3), true),
            (110, selection(7, 7), true),
            (u64::MAX, radar.clone(), false),
        ] {
            let mut history = TrackHistory::default();
            let mut frames = [0; 2];
            assert!(history.observe(&mut frames, &radar, 50, true));
            assert!(history.observe(&mut frames, &radar, 100, true));
            assert!(!history.observe(&mut frames, &current, stamp, valid));
            assert_eq!(frames, [0, 0]);
            let mut recovered = radar.clone();
            recovered.lead_two.radar = false;
            assert!(history.observe(&mut frames, &recovered, 150, true));
            assert_eq!(frames, [1, 0]);
        }
    }

    #[test]
    fn slow_params_cache_actuator_delay_and_stopping_speed_at_1hz() {
        struct CountingParams {
            delay_cs: f64,
            stopping_mps: f64,
            delay_reads: usize,
            stopping_reads: usize,
        }
        impl Parameters for CountingParams {
            fn integer(&mut self, _key: &'static str) -> Result<i32, Error> {
                Ok(3)
            }
            fn float(&mut self, key: &'static str) -> Result<f64, Error> {
                if key == "LongActuatorDelay" {
                    self.delay_reads += 1;
                    return Ok(self.delay_cs);
                }
                Ok(0.)
            }
            fn stopping_speed(&mut self) -> Result<f64, Error> {
                self.stopping_reads += 1;
                Ok(self.stopping_mps)
            }
        }

        let mut cache = SlowParams::new();
        let mut params = CountingParams {
            delay_cs: 20.,
            stopping_mps: 0.4,
            delay_reads: 0,
            stopping_reads: 0,
        };
        // First update refreshes immediately (elapsed_s starts at 1.0).
        assert!(cache.refresh_if_due(0.05, &mut params).unwrap());
        assert_eq!(params.delay_reads, 1);
        assert_eq!(params.stopping_reads, 1);
        assert_eq!(cache.long_actuator_delay_cs, 20.);
        assert_eq!(cache.v_ego_stopping, 0.4);
        assert_eq!(cache.coasting_percent, 3);

        // Mutate underlying params; next 19 ticks at 20 Hz must reuse cached values.
        params.delay_cs = 35.;
        params.stopping_mps = 0.6;
        for _ in 0..19 {
            assert!(!cache.refresh_if_due(0.05, &mut params).unwrap());
        }
        assert_eq!(params.delay_reads, 1);
        assert_eq!(params.stopping_reads, 1);
        assert_eq!(cache.long_actuator_delay_cs, 20.);
        assert_eq!(cache.v_ego_stopping, 0.4);

        // 20th tick reaches 1.0 s and refreshes both values.
        assert!(cache.refresh_if_due(0.05, &mut params).unwrap());
        assert_eq!(params.delay_reads, 2);
        assert_eq!(params.stopping_reads, 2);
        assert_eq!(cache.long_actuator_delay_cs, 35.);
        assert_eq!(cache.v_ego_stopping, 0.6);
    }
}
