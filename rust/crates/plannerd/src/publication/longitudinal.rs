use super::values;
use crate::{
    carrot::{CarrotPlanner, TrafficState, XState},
    fast_radar::FastReason,
    longitudinal_planner::LongitudinalPlanner,
    number::float32,
    types::MpcSource,
    Error,
};
use capnp::{message::Builder, serialize};
use num_traits::ToPrimitive;
use openpilot_cereal::log_capnp::{
    event,
    longitudinal_plan::{self, FastLeadReason, LongitudinalPlanSource, PlanningTrigger},
    onroad_event::EventName,
};

#[derive(Clone, Copy)]
pub struct Metadata {
    pub now_ns: u64,
    pub valid: bool,
    pub model_ns: u64,
    pub radar_ns: u64,
    pub live_ns: u64,
    pub planner_seconds: f64,
    pub fast_seconds: f64,
    pub fast_mask: u8,
    pub fast_id: i32,
    pub trigger: PlanningTrigger,
    pub fast_reason: FastReason,
    pub lead_status: bool,
}

impl Metadata {
    pub(crate) fn fcw(self, owner: &LongitudinalPlanner) -> bool {
        owner.fcw
            || (self.valid
                && owner
                    .mpc
                    .fcw_boundary
                    .warning(self.now_ns, self.model_ns, self.radar_ns))
    }
}

pub fn longitudinal(
    owner: &LongitudinalPlanner,
    carrot: &CarrotPlanner,
    meta: Metadata,
) -> Result<Vec<u8>, Error> {
    let mut message = Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(meta.valid);
    event.set_log_mono_time(meta.now_ns);
    let mut plan = event.init_longitudinal_plan();
    plan.set_model_mono_time(meta.model_ns);
    plan.reborrow()
        .get_deprecated()
        .set_radar_state_mono_time(meta.radar_ns);
    let difference = (i128::from(meta.now_ns) - i128::from(meta.model_ns))
        .to_f64()
        .ok_or(Error::Contract("publication timestamp difference"))?;
    plan.set_processing_delay(float32(difference / 1e9)?);
    plan.set_solver_execution_time(float32(owner.mpc.times[0])?);
    plan.set_planner_execution_time(float32(meta.planner_seconds)?);
    plan.set_live_tracks_mono_time(meta.live_ns);
    plan.set_fast_lead_track_id(meta.fast_id);
    plan.set_fast_lead_mask(meta.fast_mask);
    plan.set_planning_trigger(meta.trigger);
    plan.set_fast_radar_execution_time(float32(meta.fast_seconds)?);
    plan.set_fast_lead_reason(reason(meta.fast_reason));
    values(plan.reborrow().init_speeds(17), &owner.speed_trajectory)?;
    values(plan.reborrow().init_accels(17), &owner.accel_trajectory)?;
    values(plan.reborrow().init_jerks(17), &owner.jerk_trajectory)?;
    plan.set_has_lead(meta.lead_status);
    plan.set_longitudinal_plan_source(source(owner.mpc.source));
    plan.set_fcw(meta.fcw(owner));
    plan.set_a_target(float32(owner.target_acceleration)?);
    plan.set_a_target_base(float32(owner.base_acceleration)?);
    plan.set_lead_preview_seconds(float32(owner.lead_preview)?);
    plan.set_lead_preview_action_time(float32(owner.preview_action_time)?);
    plan.set_lead_preview_accel(float32(owner.preview_acceleration)?);
    plan.set_a_change_cost(float32(owner.mpc.change_cost)?);
    plan.set_traffic_stop_model_lead_offset(float32(carrot.traffic_stop_model_lead_offset)?);
    plan.set_v_target_now(float32(owner.target_speed)?);
    plan.set_j_target_now(float32(owner.target_jerk)?);
    plan.set_should_stop(owner.should_stop);
    write_smooth_lead_stop(
        plan.reborrow(),
        owner.smooth_lead_stop,
        owner.smooth_lead_track_id,
        owner.smooth_lead_min_range,
        owner.smooth_lead_accel,
        owner.smooth_lead_jerk,
    )?;
    plan.set_allow_brake(true);
    plan.set_allow_throttle(true);
    plan.set_signal_detection_suspended(carrot.signal_detection_suspended);
    plan.set_signal_observation_color(carrot.signal_observation_color);
    plan.set_signal_assist_action(crate::signal::longitudinal::action(
        carrot.start_decision.as_ref().is_some_and(|d| d.hold),
        carrot
            .prepare_decision
            .as_ref()
            .is_some_and(|d| d.active || d.ease_only),
        carrot.prepare_control_active,
        owner.model_course_active,
        carrot.signal_green_active,
    ));
    plan.set_x_state(match carrot.x_state {
        XState::Lead => 0,
        XState::Cruise => 1,
        XState::E2eCruise => 2,
        XState::E2eStop => 3,
        XState::E2ePrepare => 4,
        XState::E2eStopped => 5,
        XState::E2eStopPrepare => 6,
    });
    plan.set_traffic_state(match carrot.traffic_state {
        TrafficState::Off => 0,
        TrafficState::Red => 1,
        TrafficState::Green => 2,
    });
    plan.set_cruise_target(float32(owner.cruise_kph)?);
    plan.set_cruise_coasting_target(float32(owner.coasting_target)?);
    plan.set_cruise_coasting_percent(
        u8::try_from(owner.coasting_percent)
            .map_err(|_| Error::Contract("coasting percentage publication"))?,
    );
    plan.set_t_follow(float32(owner.mpc.following_time)?);
    plan.set_desired_distance(float32(owner.mpc.desired_distance)?);
    write_events(plan.reborrow(), &carrot.events)?;
    plan.set_my_driving_mode(i32::from(carrot.driving_mode));
    Ok(serialize::write_message_to_words(&message))
}

fn write_smooth_lead_stop(
    mut plan: longitudinal_plan::Builder<'_>,
    active: bool,
    track_id: i32,
    min_range: f64,
    accel: f64,
    jerk: f64,
) -> Result<(), Error> {
    plan.set_smooth_lead_stop(active);
    if active {
        plan.set_smooth_lead_track_id(track_id);
        plan.set_smooth_lead_min_range(float32(min_range)?);
        plan.set_smooth_lead_accel(float32(accel)?);
        plan.set_smooth_lead_jerk(float32(jerk)?);
    }
    Ok(())
}

fn write_events(
    mut plan: longitudinal_plan::Builder<'_>,
    names: &[EventName],
) -> Result<(), Error> {
    let mut events = plan.reborrow().init_events(
        u32::try_from(names.len()).map_err(|_| Error::Contract("planning event count"))?,
    );
    for (index, name) in names.iter().enumerate() {
        if !matches!(
            name,
            EventName::AudioRefuse
                | EventName::TrafficStopping
                | EventName::TrafficSignGreen
                | EventName::TrafficSignChanged
                | EventName::TeslaTrafficStopTakeover
                | EventName::TeslaTrafficStopWarning
        ) {
            return Err(Error::Contract("unrecognized Carrot planner event"));
        }
        let mut event = events
            .reborrow()
            .get(u32::try_from(index).map_err(|_| Error::Contract("planning event index"))?);
        event.set_name(*name);
        event.set_warning(true);
    }
    Ok(())
}

fn source(source: MpcSource) -> LongitudinalPlanSource {
    match source {
        MpcSource::Lead0 => LongitudinalPlanSource::Lead0,
        MpcSource::Lead1 => LongitudinalPlanSource::Lead1,
        MpcSource::Cruise => LongitudinalPlanSource::Cruise,
        MpcSource::E2e => LongitudinalPlanSource::E2e,
    }
}

fn reason(reason: FastReason) -> FastLeadReason {
    match reason {
        FastReason::Inactive => FastLeadReason::Inactive,
        FastReason::NotRadarLead => FastLeadReason::NotRadarLead,
        FastReason::SelectionPending => FastLeadReason::SelectionPending,
        FastReason::SelectionUnstable => FastLeadReason::SelectionUnstable,
        FastReason::TrackMissing => FastLeadReason::TrackMissing,
        FastReason::TrackUnmeasured => FastLeadReason::TrackUnmeasured,
        FastReason::NonFinite => FastLeadReason::NonFinite,
        FastReason::InvalidDistance => FastLeadReason::InvalidDistance,
        FastReason::DistanceDiscontinuity => FastLeadReason::DistanceDiscontinuity,
        FastReason::VelocityDiscontinuity => FastLeadReason::VelocityDiscontinuity,
        FastReason::Active => FastLeadReason::Active,
        FastReason::RadarStateInvalid => FastLeadReason::RadarStateInvalid,
        FastReason::LiveTracksInvalid => FastLeadReason::LiveTracksInvalid,
        FastReason::SelectionStale => FastLeadReason::SelectionStale,
    }
}

/// `nooStop`: the NOO stop-line decision and its input, every cycle it runs.
pub fn noo_stop(owner: &LongitudinalPlanner, now_ns: u64) -> Result<Option<Vec<u8>>, Error> {
    let Some((car, decision)) = owner.noo.as_ref() else {
        return Ok(None);
    };
    let mut message = Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(true);
    event.set_log_mono_time(now_ns);
    let mut m = event.init_noo_stop();
    m.set_enabled(owner.noo_stop.enabled);
    m.set_active(decision.active);
    m.set_hold(decision.hold);
    m.set_warn(decision.warn);
    m.set_fault(decision.fault);
    m.set_distance(decision.distance as f32);
    m.set_required_decel(decision.required_decel as f32);
    m.set_reason(decision.reason.as_str());
    m.set_light(car.light);
    m.set_stop_line_distance(car.stop_line_distance as f32);
    m.set_v_ego(car.v_ego as f32);
    Ok(Some(serialize::write_message_to_words(&message)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::ReaderOptions;

    #[test]
    fn tesla_traffic_stop_events_serialize_and_unknown_events_fail() -> Result<(), Error> {
        let mut message = Builder::new_default();
        let root = message.init_root::<event::Builder<'_>>();
        let plan = root.init_longitudinal_plan();
        write_events(
            plan,
            &[
                EventName::TeslaTrafficStopTakeover,
                EventName::TeslaTrafficStopWarning,
            ],
        )?;
        let bytes = serialize::write_message_to_words(&message);
        let decoded = serialize::read_message(bytes.as_slice(), ReaderOptions::new())?;
        let event::LongitudinalPlan(plan) = decoded.get_root::<event::Reader<'_>>()?.which()?
        else {
            panic!("expected longitudinalPlan");
        };
        let events = plan?.get_events()?;
        assert_eq!(events.len(), 2);
        assert_eq!(events.get(0).get_name()?, EventName::TeslaTrafficStopTakeover);
        assert!(events.get(0).get_warning());
        assert_eq!(events.get(1).get_name()?, EventName::TeslaTrafficStopWarning);
        assert!(events.get(1).get_warning());

        let mut bad_message = Builder::new_default();
        let bad_plan = bad_message
            .init_root::<event::Builder<'_>>()
            .init_longitudinal_plan();
        let err = write_events(bad_plan, &[EventName::ResumeBlocked]).unwrap_err();
        assert!(matches!(
            err,
            Error::Contract("unrecognized Carrot planner event")
        ));
        Ok(())
    }

    #[test]
    fn smooth_lead_stop_serializes_fields_only_when_active() -> Result<(), Error> {
        let mut active_msg = Builder::new_default();
        write_smooth_lead_stop(
            active_msg
                .init_root::<event::Builder<'_>>()
                .init_longitudinal_plan(),
            true,
            42,
            12.25,
            -0.75,
            -0.35,
        )?;
        let active_bytes = serialize::write_message_to_words(&active_msg);
        let decoded = serialize::read_message(active_bytes.as_slice(), ReaderOptions::new())?;
        let event::LongitudinalPlan(plan) = decoded.get_root::<event::Reader<'_>>()?.which()?
        else {
            panic!("expected longitudinalPlan");
        };
        let plan = plan?;
        assert!(plan.get_smooth_lead_stop());
        assert_eq!(plan.get_smooth_lead_track_id(), 42);
        assert!((f64::from(plan.get_smooth_lead_min_range()) - 12.25).abs() < 1e-6);
        assert!((f64::from(plan.get_smooth_lead_accel()) - (-0.75)).abs() < 1e-6);
        assert!((f64::from(plan.get_smooth_lead_jerk()) - (-0.35)).abs() < 1e-6);

        let mut inactive_msg = Builder::new_default();
        write_smooth_lead_stop(
            inactive_msg
                .init_root::<event::Builder<'_>>()
                .init_longitudinal_plan(),
            false,
            42,
            12.25,
            -0.75,
            -0.35,
        )?;
        let inactive_bytes = serialize::write_message_to_words(&inactive_msg);
        let decoded = serialize::read_message(inactive_bytes.as_slice(), ReaderOptions::new())?;
        let event::LongitudinalPlan(plan) = decoded.get_root::<event::Reader<'_>>()?.which()?
        else {
            panic!("expected longitudinalPlan");
        };
        let plan = plan?;
        assert!(!plan.get_smooth_lead_stop());
        assert_eq!(plan.get_smooth_lead_track_id(), 0);
        assert_eq!(plan.get_smooth_lead_min_range(), 0.0);
        assert_eq!(plan.get_smooth_lead_accel(), 0.0);
        assert_eq!(plan.get_smooth_lead_jerk(), 0.0);
        Ok(())
    }
}
