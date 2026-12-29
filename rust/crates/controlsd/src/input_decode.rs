use crate::{config::text, inputs::*, Error};
use openpilot_cereal::{
    car_capnp::car_state::GearShifter,
    log_capnp::{self, event},
};
use openpilot_messaging::{
    driving_gear, lead_entry,
    state::{State, Topic},
};

macro_rules! service {
    ($state:expr, $name:literal, $variant:ident) => {
        match $state.topic($name)?.event()?.which()? {
            event::$variant(value) => value?,
            _ => return Err(Error::Contract("unexpected subscribed service")),
        }
    };
}
fn inhibits_controls(event: log_capnp::onroad_event::Reader<'_>) -> bool {
    use log_capnp::onroad_event::EventName;
    matches!(
        event.get_name(),
        Ok(EventName::PandaCanFault
            | EventName::StockSccFault
            | EventName::StockSccLeadFrozen
            | EventName::StockSccLeadUnavailable
            | EventName::StockFcaFault)
    )
}

fn floats(values: capnp::primitive_list::Reader<'_, f32>) -> Vec<f64> {
    values.iter().map(f64::from).collect()
}
fn ordinal<T: Into<u16>>(value: Result<T, capnp::NotInSchema>) -> u16 {
    match value {
        Ok(v) => v.into(),
        Err(capnp::NotInSchema(v)) => v,
    }
}

pub fn decode_model(state: &State, centering: bool) -> Result<Model, Error> {
    let model = service!(state, "modelV2", ModelV2);
    let meta = model.get_meta()?;
    let jetlink = model.get_jetlink()?;
    let phase = meta.get_lane_change_state().ok();
    let route = meta
        .get_assistant_lane_signal_route()
        .ok()
        .and_then(|t| t.to_str().ok());
    // A malformed route must not fall back to the ordinary lamp path.
    let side = phase
        .and(route)
        .and_then(|_| meta.get_lane_change_direction().ok());
    let eof_ns = model.get_timestamp_eof();
    let action = model.get_action()?;
    let mut value = Model {
        turn_guide: crate::turn_guide::decode(model),
        hipass: crate::hipass_guide::decode(model),
        desired_curvature: f64::from(action.get_desired_curvature()),
        parallax: crate::carrot_cruise::ParallaxAction {
            mode: action.get_parallax_mode(),
            section: action.get_parallax_section(),
            acceleration: f64::from(action.get_parallax_acceleration()),
            curvature: f64::from(action.get_parallax_curvature()),
            should_stop: action.get_parallax_should_stop(),
        },
        jetlink_latched: jetlink.get_loss_latched(),
        jetlink: jetlink.get_source() == Ok(log_capnp::jetlink_frame_status::Source::Jetlink),
        // An unknown phase inhibits centering but cannot request a lamp.
        eof: eof_ns as f64 * 1e-9,
        eof_ns,
        turn_sign: match meta.get_desire() {
            Ok(log_capnp::Desire::TurnLeft) => -1,
            Ok(log_capnp::Desire::TurnRight) => 1,
            _ => 0,
        },
        maneuver: meta.get_desire() != Ok(log_capnp::Desire::None),
        lane_change: phase != Some(log_capnp::LaneChangeState::Off),
        lane_change_active: !matches!(
            phase,
            Some(log_capnp::LaneChangeState::Off | log_capnp::LaneChangeState::PreLaneChange)
        ),
        lane_change_starting: phase == Some(log_capnp::LaneChangeState::LaneChangeStarting),
        lane_left: side == Some(log_capnp::LaneChangeDirection::Left),
        lane_right: side == Some(log_capnp::LaneChangeDirection::Right),
        assistant_id: meta
            .get_assistant_lane_signal_id()
            .ok()
            .and_then(|t| t.to_str().ok())
            .unwrap_or_default()
            .to_owned(),
        assistant_route: route.unwrap_or_default().to_owned(),
        desire: floats(meta.get_desire_state()?),
        orientation_x: floats(model.get_orientation()?.get_x()?),
        orientation_y: floats(model.get_orientation()?.get_y()?),
        acceleration_y: floats(model.get_acceleration()?.get_y()?),
        ..Model::default()
    };
    if centering {
        let lines = model.get_lane_lines()?;
        value.lane_lines_len = lines.len() as usize;
        if lines.len() > 1 {
            let left = lines.get(1);
            value.lane_x = floats(left.get_x()?);
            value.left_y = floats(left.get_y()?);
        }
        if lines.len() > 2 {
            value.right_x = floats(lines.get(2).get_x()?);
            value.right_y = floats(lines.get(2).get_y()?);
        }
        let probs = model.get_lane_line_probs()?;
        value.lane_probs_len = probs.len() as usize;
        if let Some(prob) = probs.iter().next() {
            value.far_left_prob = f64::from(prob);
        }
        if probs.len() > 1 {
            value.left_prob = f64::from(probs.get(1));
        }
        if probs.len() > 2 {
            value.right_prob = f64::from(probs.get(2));
        }
        if lines.len() > 3 && probs.len() > 3 {
            value.outer_y = floats(lines.get(3).get_y()?);
            value.outer_prob = f64::from(probs.get(3));
        }
        let lane_std = model.get_lane_line_stds()?;
        value.confident_lanes = lines.len() == 4
            && probs.len() == 4
            && lane_std.len() == 4
            && [1, 2].into_iter().all(|i| {
                (0.9..=1.).contains(&f64::from(probs.get(i)))
                    && lane_std.get(i) > 0.
                    && f64::from(lane_std.get(i)) < 0.15
            });
        let edges = model.get_road_edges()?;
        let stds = model.get_road_edge_stds()?;
        value.road_edges_len = edges.len() as usize;
        value.road_edge_stds_len = stds.len() as usize;
        if edges.len() >= 2 && stds.len() >= 2 {
            for i in 0..2u32 {
                let edge = edges.get(i);
                value.edges[i as usize] = Some((
                    floats(edge.get_x()?),
                    floats(edge.get_y()?),
                    f64::from(stds.get(i)),
                ));
            }
        }
        let position = model.get_position()?;
        value.path_x = floats(position.get_x()?);
        value.path_y = floats(position.get_y()?);
        value.path_t = floats(position.get_t()?);
    }
    Ok(value)
}

// Delivery of a new plan does not renew its underlying sensor timestamps.
fn transition_fresh(now: u64, plan: u64, radar: u64, model_input: u64, radar_input: u64) -> bool {
    [plan, radar]
        .into_iter()
        .all(|stamp| now.checked_sub(stamp).is_some_and(|age| age <= 100_000_000))
        && [model_input, radar_input].into_iter().all(|stamp| {
            stamp > 0
                && stamp <= plan
                && now.checked_sub(stamp).is_some_and(|age| age <= 150_000_000)
        })
}

// Both the stop-object display and coasting depend on a current plan and
// radar. A stalled control loop or delayed delivery must not extend 200 ms.
fn current_motion(topic: &Topic, frame: i64, now: f64) -> bool {
    let now_ns = (now * 1e9).round() as u64;
    (0..=20).contains(&frame.saturating_sub(topic.receive_frame))
        && topic.fresh(now, 0.2)
        && topic.log_mono_time != 0
        && now_ns
            .checked_sub(topic.log_mono_time)
            .is_some_and(|age| age <= 200_000_000)
}

// Match controlsd.py:287-288,333: valid and 0 <= now - recv_time < 0.25 s.
fn recent_valid(state: &State, names: &[&str], now: f64) -> bool {
    names.iter().all(|k| {
        state
            .topic(k)
            .is_ok_and(|t| t.seen && t.valid && (0.0..0.25).contains(&(now - t.receive_time)))
    })
}

// Match carrot_cruise.py: modelV2/longitudinalPlan/carState valid+alive with
// logMonoTime age in [0, 0.15) s and model.timestampEof age in [0, 0.20) s.
fn parallax_fresh(state: &State, now: f64, eof_ns: u64) -> bool {
    ["modelV2", "longitudinalPlan", "carState"]
        .into_iter()
        .all(|name| {
            state.topic(name).is_ok_and(|t| {
                t.seen
                    && t.valid
                    && t.alive
                    && (0.0..0.15).contains(&(now - t.log_mono_time as f64 * 1e-9))
            })
        })
        && (0.0..0.20).contains(&(now - eof_ns as f64 * 1e-9))
}

pub fn decode(state: &State, now: f64) -> Result<Inputs, Error> {
    decode_with_model(state, now, decode_model(state, true)?)
}

pub fn decode_with_model(state: &State, now: f64, model: Model) -> Result<Inputs, Error> {
    let car = service!(state, "carState", CarState);
    let cruise = car.get_cruise_state()?;
    let gear = car.get_gear_shifter();
    let lead_entry = if lead_entry::fresh(state, "carState", now)? {
        lead_entry::decode(state, car, now)?
    } else {
        None
    };
    let narrow_road = (4.0..40. / 3.6).contains(&f64::from(car.get_v_ego()))
        && car.get_vehicle_navi_available()
        && !car.get_navi_motorway()
        && !car.get_vehicle_navi_controlled_access_road()
        && !car.get_vehicle_navi_curve_road_allowed()
        && !car.get_vehicle_navi_mainline()
        && car.get_vehicle_navi_junction_type() == 0
        && car
            .get_vehicle_navi_lane_count()
            .max(car.get_vehicle_navi_mapped_lane_count())
            <= 1
        && (car.get_vehicle_navi_turn_info() <= 0 || car.get_vehicle_navi_turn_distance() > 60.)
        && !(car.get_turn_signal_driver_valid() && car.get_turn_signal_driver_direction() != 0)
        && !car.get_left_blindspot()
        && !car.get_right_blindspot();
    let driver_signal =
        car.get_turn_signal_driver_valid() && car.get_turn_signal_driver_direction() != 0;
    let motion_valid = state.topic("carState")?.valid
        && !car.get_vehicle_sensors_invalid()
        && !car.get_paddle_stop_active()
        && !car.get_cruise_cancel_state()
        && car.get_activate_cruise() >= 0;
    let car = CarState {
        speed: f64::from(car.get_v_ego()),
        accel: f64::from(car.get_a_ego()),
        steer_angle: f64::from(car.get_steering_angle_deg()),
        steer_rate: f64::from(car.get_steering_rate_deg()),
        steer_torque: f64::from(car.get_steering_torque()),
        steering_pressed: car.get_steering_pressed(),
        paddle_pause: car.get_paddle_pause(),
        blinker: car.get_left_blinker() || car.get_right_blinker(),
        hipass_clear: !car.get_left_blindspot()
            && !car.get_right_blindspot()
            && !car.get_navi_roundabout(),
        turn_guide_clear: car.get_left_blinker()
            && !car.get_right_blinker()
            && !car.get_left_blindspot()
            && !car.get_right_blindspot()
            && !car.get_navi_roundabout(),
        driver_signal,
        can_valid: car.get_can_valid(),
        can_timeout: car.get_can_timeout(),
        drive: gear == Ok(GearShifter::Drive),
        parking_brake: car.get_parking_brake(),
        brake_hold: car.get_brake_hold_active(),
        driving_gear: driving_gear(gear),
        park: gear == Ok(GearShifter::Park),
        lat_enabled: car.get_lat_enabled(),
        fault_temporary: car.get_steer_fault_temporary(),
        fault_permanent: car.get_steer_fault_permanent(),
        standstill: car.get_standstill(),
        brake: car.get_brake_pressed(),
        regen_braking: car.get_regen_braking(),
        gas: car.get_gas_pressed(),
        soft_hold: car.get_soft_hold_active() > 0,
        carrot_cruise: car.get_carrot_cruise() > 0,
        parallax_section: if car.get_cruise_cancel_state() || car.get_activate_cruise() < 0 {
            0
        } else {
            car.get_parallax_auto_state()
        },
        cruise_enabled: cruise.get_enabled(),
        cruise_standstill: cruise.get_standstill(),
        cruise: f64::from(car.get_v_cruise()),
        cluster: f64::from(car.get_v_cruise_cluster()),
        cluster_ratio: f64::from(car.get_v_clu_ratio()),
        steer_curvature: f64::from(car.get_steering_curvature()),
        navi_motorway: car.get_navi_motorway(),
        navi_controlled_access: car.get_vehicle_navi_controlled_access_road(),
        navi_turn_info: car.get_vehicle_navi_turn_info(),
        navi_turn_distance: f64::from(car.get_vehicle_navi_turn_distance()),
        navi_turn_source: car.get_vehicle_navi_turn_source(),
        navi_mainline: car.get_vehicle_navi_mainline(),
        navi_turn_display_type: car.get_vehicle_navi_turn_display_type(),
        navi_turn_distance_unconfirmed: car.get_vehicle_navi_turn_distance_unconfirmed(),
        navi_available: car.get_vehicle_navi_available(),
        navi_notice_distance: f64::from(car.get_vehicle_navi_turn_notice_distance()),
        navi_notice_speed_valid: car.get_vehicle_navi_turn_notice_speed_valid(),
        navi_tunnel: car.get_navi_tunnel(),
        navi_roundabout: car.get_navi_roundabout(),
    };
    let live = service!(state, "liveParameters", LiveParameters);
    let center_to_front_ratio = f64::from(live.get_center_to_front_ratio());
    let live = LiveParameters {
        stiffness: f64::from(live.get_stiffness_factor()),
        ratio: f64::from(live.get_steer_ratio()),
        offset: f64::from(live.get_angle_offset_deg()),
        roll: f64::from(live.get_roll()),
        valid: live.get_valid(),
        sensor_valid: live.get_sensor_valid(),
        posenet_valid: live.get_posenet_valid(),
    };
    let torque = service!(state, "liveTorqueParameters", LiveTorqueParameters);
    let torque = TorqueParameters {
        use_params: torque.get_use_params(),
        factor: torque.get_lat_accel_factor_filtered(),
        offset: torque.get_lat_accel_offset_filtered(),
        friction: torque.get_friction_coefficient_filtered(),
    };
    let driving = service!(state, "selfdriveState", SelfdriveState);
    let topic = state.topic("selfdriveState")?;
    // Use the service's ordinary ten-period liveness window, including during replay.
    let current = topic.seen
        && topic.valid
        && (0. ..10. / topic.service.frequency).contains(&(now - topic.receive_time));
    let selfdrive = Selfdrive {
        current,
        enabled: current && driving.get_enabled(),
        active: current && driving.get_active(),
        soft_disabling: driving.get_state()
            == Ok(log_capnp::selfdrive_state::OpenpilotState::SoftDisabling),
        personality: ordinal(driving.get_personality()),
        visual_alert: ordinal(driving.get_alert_hud_visual()),
        alert_type: driving
            .get_alert_type()
            .ok()
            .and_then(|text| text.to_str().ok())
            .unwrap_or_default()
            .to_owned(),
    };
    let plan = service!(state, "longitudinalPlan", LongitudinalPlan);
    let mut longitudinal = LongPlan {
        smooth_lead: None,
        acceleration: f64::from(plan.get_a_target()),
        speed: f64::from(plan.get_v_target_now()),
        jerk: f64::from(plan.get_j_target_now()),
        stop: plan.get_should_stop(),
        speeds: floats(plan.get_speeds()?),
        has_lead: plan.get_has_lead(),
        x_state: plan.get_x_state(),
        coast_target: f64::from(plan.get_cruise_coasting_target()),
        coast_percent: plan.get_cruise_coasting_percent(),
        cruise_source: plan.get_longitudinal_plan_source()
            == Ok(log_capnp::longitudinal_plan::LongitudinalPlanSource::Cruise),
        fcw: plan.get_fcw(),
        cruise_target: f64::from(plan.get_cruise_target()),
        traffic_state: plan.get_traffic_state(),
        signal_observation_color: plan.get_signal_observation_color(),
        desired_distance: f64::from(plan.get_desired_distance()),
    };
    let lateral = service!(state, "lateralPlan", LateralPlan);
    let lateral_topic = state.topic("lateralPlan")?;
    let early_route_fresh = recent_valid(
        state,
        &["carState", "modelV2", "radarState", "carrotMan"],
        now,
    );
    let path_topics_fresh = early_route_fresh && recent_valid(state, &["lateralPlan"], now);
    let curve_clear = !driver_signal && path_topics_fresh;
    let lateral = LateralPlan {
        valid: lateral_topic.seen && lateral_topic.valid,
        model_mono_time: lateral.get_model_mono_time(),
        lane_lines: lateral.get_use_lane_lines(),
        solution_valid: lateral.get_mpc_solution_valid(),
        psis: floats(lateral.get_psis()?),
        curvatures: floats(lateral.get_curvatures()?),
        distances: floats(lateral.get_distances()?),
    };
    let radar = service!(state, "radarState", RadarState);
    let errors = radar.get_radar_errors()?;
    let radar_healthy = !errors.get_can_error()
        && !errors.get_radar_fault()
        && !errors.get_wrong_config()
        && !errors.get_radar_unavailable_temporary();
    let lead = radar.get_lead_one()?;
    let other = radar.get_lead_two()?;
    if plan.get_smooth_lead_stop()
        && lead.get_status()
        && lead.get_radar()
        && lead.get_v_lead().abs() <= 0.25
        && lead.get_radar_track_id() == plan.get_smooth_lead_track_id()
        && lead.get_d_rel().is_finite()
        && plan.get_smooth_lead_min_range() >= 0.
        && lead.get_d_rel() >= plan.get_smooth_lead_min_range()
        && (!other.get_status()
            || other.get_radar_track_id() == lead.get_radar_track_id()
            || other.get_d_rel() > lead.get_d_rel() + 2.)
    {
        longitudinal.smooth_lead = Some([
            f64::from(plan.get_smooth_lead_accel()),
            f64::from(plan.get_smooth_lead_jerk()),
        ]);
    }
    let narrow_clear = narrow_road
        && radar_healthy
        && !radar.get_closing_merge()
        && !radar.get_lead_cut_in_risk()?.get_status()
        && [lead, other, radar.get_lead_left()?, radar.get_lead_right()?]
            .iter()
            .all(|l| !l.get_status() || l.get_d_rel() >= 40.)
        && [
            radar.get_leads_center()?,
            radar.get_leads_left()?,
            radar.get_leads_right()?,
            radar.get_leads_left2()?,
            radar.get_leads_right2()?,
            radar.get_leads_cut_in()?,
        ]
        .iter()
        .all(|list| list.iter().all(|l| l.get_d_rel() >= 40.))
        && path_topics_fresh;
    let closing_merge = radar.get_closing_merge();
    let radar = Radar {
        lead: Lead {
            probability: f64::from(lead.get_model_prob()),
            status: lead.get_status(),
            distance: f64::from(lead.get_d_rel()),
            relative_speed: f64::from(lead.get_v_rel()),
            speed: f64::from(lead.get_v_lead()),
            y_rel: f64::from(lead.get_y_rel()),
            radar: lead.get_radar(),
            path: f64::from(lead.get_d_path()),
        },
        lead_two: radar.get_lead_two()?.get_status(),
        cut_in: radar.get_lead_cut_in_risk()?.get_status(),
        radar_fault: errors.get_radar_fault(),
    };
    let output = service!(state, "carOutput", CarOutput).get_actuators_output()?;
    let carrot = if state.topic("carrotMan")?.fresh(now, 1.) {
        let carrot = service!(state, "carrotMan", CarrotMan);
        Carrot {
            desired: f64::from(carrot.get_desired_speed()),
            turn_speed: f64::from(carrot.get_v_turn_speed()),
            active: carrot.get_active_carrot(),
            turn_distance: f64::from(carrot.get_x_dist_to_turn()),
            speed_type: carrot.get_x_spd_type(),
            speed_limit: f64::from(carrot.get_x_spd_limit()),
            turn_type: text(carrot.get_atc_type()?)?,
            road_limit: f64::from(carrot.get_n_road_limit_speed()),
            turn_info: carrot.get_x_turn_info(),
            sdi: text(carrot.get_sz_sdi_descr()?)?,
            desired_source: text(carrot.get_desired_source()?)?,
            external_route_active: carrot.get_external_route_active(),
            vehicle_navi_atc_active: carrot.get_vehicle_navi_atc_active(),
            vehicle_navi_atc_blocked: carrot.get_vehicle_navi_atc_blocked(),
        }
    } else {
        Carrot::default()
    };
    let carrot_fresh = carrot.desired > 0. && carrot.desired <= 250.;
    let parallax_fresh = parallax_fresh(state, now, model.eof_ns);
    let plan_topic = state.topic("longitudinalPlan")?;
    let radar_topic = state.topic("radarState")?;
    let assistance = state.topic("driverAssistance")?;
    let startup = crate::readiness::decode(state)?;
    let mut input = Inputs {
        transition: TransitionInputs {
            motion_valid,
            current: state.all_checks(&[
                "longitudinalPlan",
                "modelV2",
                "carState",
                "selfdriveState",
                "radarState",
            ])? && (0..=10)
                .contains(&state.frame().saturating_sub(radar_topic.receive_frame))
                && transition_fresh(
                    (now * 1e9).round() as u64,
                    plan_topic.log_mono_time,
                    radar_topic.log_mono_time,
                    plan.get_model_mono_time(),
                    plan.get_deprecated().get_radar_state_mono_time(),
                ),
            allow_throttle: plan.get_allow_throttle(),
            signal_action: plan.get_signal_assist_action(),
            smooth_stop: plan.get_smooth_lead_stop(),
            closing_merge,
            track_id: lead.get_radar_track_id(),
            lead_speed: f64::from(lead.get_v_lead()),
            lead_accel: f64::from(lead.get_a_lead_k()),
        },
        lead_entry,
        early_route_fresh,
        curve_clear,
        narrow_clear: narrow_clear && (carrot.turn_info <= 0 || carrot.turn_distance > 60.),
        now,
        startup,
        car,
        live,
        torque,
        selfdrive,
        model,
        longitudinal,
        lateral,
        radar,
        carrot,
        output_torque: f64::from(output.get_torque()),
        output_angle: f64::from(output.get_steering_angle_deg()),
        output_curvature: f64::from(output.get_curvature()),
        delay: f64::from(service!(state, "liveDelay", LiveDelay).get_lateral_delay()),
        delay_from_controls_target: service!(state, "liveDelay", LiveDelay)
            .get_from_controls_target(),
        delay_estimated: state.all_checks(&["liveDelay"])?
            && service!(state, "liveDelay", LiveDelay).get_status()
                == Ok(log_capnp::live_delay_data::Status::Estimated),
        override_long: service!(state, "onroadEvents", OnroadEvents)
            .iter()
            .any(|event| event.get_override_longitudinal()),
        vehicle_fault: service!(state, "onroadEvents", OnroadEvents)
            .iter()
            .any(inhibits_controls),
        monitoring_disabled: service!(state, "driverMonitoringState", DriverMonitoringState)
            .get_dm2_disabled(),
        distracted: service!(state, "driverMonitoringState", DriverMonitoringState)
            .get_alert_level()
            == Ok(log_capnp::driver_monitoring_state::AlertLevel::Three),
        assistance_valid: assistance.seen && assistance.valid && assistance.alive,
        torque_checks: state.all_checks(&["liveTorqueParameters"])?,
        model_checks: startup.services.model.checks,
        carrot_fresh,
        parallax_fresh,
        // Only export a current, enabled DM warning (including AlwaysOnDM).
        driver_monitoring_alert: {
            let dm = service!(state, "driverMonitoringState", DriverMonitoringState);
            if !state.all_checks(&["driverMonitoringState"])? || dm.get_dm2_disabled() {
                0
            } else {
                match dm.get_alert_level() {
                    Ok(log_capnp::driver_monitoring_state::AlertLevel::One) => 1,
                    Ok(log_capnp::driver_monitoring_state::AlertLevel::Two) => 2,
                    Ok(log_capnp::driver_monitoring_state::AlertLevel::Three) => 3,
                    _ => 0,
                }
            }
        },
        center_to_front_ratio,
        radar_current: radar_healthy
            && current_motion(radar_topic, state.frame(), now)
            && state.all_checks(&["radarState"])?,
        stop_object_inputs: radar_healthy
            && current_motion(plan_topic, state.frame(), now)
            && current_motion(radar_topic, state.frame(), now)
            && state.all_checks(&["longitudinalPlan", "radarState"])?,
        frame: state.frame(),
        plan_age: (state.frame() - plan_topic.receive_frame) as f64 * 0.01,
        times: InputTimes {
            car: state.topic("carState")?.log_mono_time,
            live: state.topic("liveParameters")?.log_mono_time,
            nav: state.topic("carrotMan")?.log_mono_time,
            radar: radar_topic.log_mono_time,
            lateral: state.topic("lateralPlan")?.log_mono_time,
            selfdrive: state.topic("selfdriveState")?.log_mono_time,
            events: state.topic("onroadEvents")?.log_mono_time,
        },
        long_time: plan_topic.log_mono_time,
        model_time: state.topic("modelV2")?.log_mono_time,
        ..Inputs::default()
    };
    if input.assistance_valid {
        let assistance = service!(state, "driverAssistance", DriverAssistance);
        input.left_depart = assistance.get_left_lane_departure();
        input.right_depart = assistance.get_right_lane_departure();
    }
    if state.topic("liveCalibration")?.updated {
        let values = service!(state, "liveCalibration", LiveCalibration).get_rpy_calib()?;
        if values.len() != 3 {
            return Err(Error::Contract("calibration dimensions"));
        }
        input.calibration = Some([values.get(0), values.get(1), values.get(2)].map(f64::from));
    }
    if state.topic("livePose")?.updated {
        let pose = service!(state, "livePose", LivePose);
        let orientation = pose.get_orientation_n_e_d()?;
        let angular = pose.get_angular_velocity_device()?;
        input.pose = Some(Pose {
            orientation: [
                orientation.get_x(),
                orientation.get_y(),
                orientation.get_z(),
            ]
            .map(f64::from),
            angular: [angular.get_x(), angular.get_y(), angular.get_z()].map(f64::from),
        });
    }
    Ok(input)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn confirmed_controller_faults_inhibit_controls() {
        use log_capnp::onroad_event::{Builder, EventName};
        for (name, inhibit) in [
            (EventName::PandaCanFault, true),
            (EventName::StockSccFault, true),
            (EventName::StockSccLeadFrozen, true),
            (EventName::StockSccLeadUnavailable, true),
            (EventName::StockFcaFault, true),
            (EventName::GasPressedOverride, false),
        ] {
            let mut msg = capnp::message::Builder::new_default();
            let mut event = msg.init_root::<Builder<'_>>();
            event.set_name(name);
            assert_eq!(inhibits_controls(event.into_reader()), inhibit);
        }
    }

    #[test]
    fn transition_checks_both_message_ages_and_the_planners_original_sensor_times() {
        let now = 1_000_000_000;
        let valid = |t: [u64; 4]| transition_fresh(now, t[0], t[1], t[2], t[3]);
        let times = [900_000_000, 900_000_000, 850_000_000, 850_000_000];
        assert!(valid(times));
        for i in 0..4 {
            for stamp in [0, times[i] - 1, now + 1] {
                let mut stale = times;
                stale[i] = stamp;
                assert!(!valid(stale));
            }
        }
        assert!(!valid([times[0], now, times[0] + 1, times[3]]));
        assert!(!valid([times[0], now, times[2], times[0] + 1]));
    }

    #[test]
    fn expired_lane_departure_is_not_replayed_on_the_hud() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.init_driver_assistance().set_left_lane_departure(true);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1., &[bytes]).unwrap();
        assert!(decode(&state, 1.).unwrap().left_depart);
        state.update(3., &[]).unwrap();
        let expired = decode(&state, 3.).unwrap();
        assert!(!expired.assistance_valid && !expired.left_depart);
    }

    #[test]
    fn a_queued_or_future_plan_is_not_made_current_by_delivery() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time(1_000_000_000);
        let _ = event.init_longitudinal_plan();
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1.05, &[bytes]).unwrap();
        let plan = state.topic("longitudinalPlan").unwrap();
        let frame = state.frame();
        assert!(current_motion(plan, frame + 20, 1.2));
        assert!(!current_motion(plan, frame + 21, 1.2));
        assert!(!current_motion(plan, frame, 1.200_001));
        assert!(!current_motion(plan, frame, 1.04));
        message
            .get_root::<event::Builder>()
            .unwrap()
            .set_log_mono_time(2_000_000_000);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1.3, &[bytes]).unwrap();
        let future = state.topic("longitudinalPlan").unwrap();
        assert!(!current_motion(future, state.frame(), 1.3));
    }

    #[test]
    fn navigation_expires_for_steering_and_display_even_while_the_topic_is_alive() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        let mut carrot = event.init_carrot_man();
        carrot.set_desired_speed(75);
        carrot.set_v_turn_speed(-50);
        carrot.set_atc_type("turn left");
        carrot.set_active_carrot(3);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(10., std::slice::from_ref(&bytes)).unwrap();

        let fresh = decode(&state, 11.).unwrap();
        assert!(fresh.carrot_fresh);
        assert_eq!(fresh.carrot.turn_speed, -50.);
        assert_eq!(fresh.carrot.turn_type, "turn left");
        state.update(11.01, &[]).unwrap();
        assert!(state.topic("carrotMan").unwrap().alive);
        let expired = decode(&state, 11.01).unwrap();
        assert!(!expired.carrot_fresh);
        assert_eq!(expired.carrot.turn_speed, 0.);
        assert!(expired.carrot.turn_type.is_empty());
        assert_eq!(expired.carrot.active, 0);
        state.update(12., &[bytes]).unwrap();
        assert!(!decode(&state, 11.99).unwrap().carrot_fresh);
        assert!(decode(&state, 12.).unwrap().carrot_fresh);
    }

    #[test]
    fn braking_history_cannot_bridge_cancel_or_a_paddle_stop() {
        for (cancel, activate, paddle, expected) in [
            (false, 0, false, true),
            (true, 0, false, false),
            (false, -1, false, false),
            (false, 0, true, false),
        ] {
            let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder>();
            event.set_valid(true);
            event.set_log_mono_time(1_000_000_000);
            let mut car = event.init_car_state();
            car.set_cruise_cancel_state(cancel);
            car.set_activate_cruise(activate);
            car.set_paddle_stop_active(paddle);
            let bytes = capnp::serialize::write_message_to_words(&message);
            state.update(1., &[bytes]).unwrap();
            let decoded = decode(&state, 1.01).unwrap();
            assert_eq!(decoded.transition.motion_valid, expected);
        }
    }

    #[test]
    fn engagement_expires_between_publications_and_returns_with_a_valid_state() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        let mut driving = event.init_selfdrive_state();
        driving.set_active(true);
        driving.set_enabled(true);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1., std::slice::from_ref(&bytes)).unwrap();
        assert!(decode(&state, 1.02).unwrap().selfdrive.enabled);
        let expired = decode(&state, 1.11).unwrap().selfdrive;
        assert!(!expired.current && !expired.active && !expired.enabled);
        state.update(1.12, &[bytes]).unwrap();
        assert!(decode(&state, 1.13).unwrap().selfdrive.active);
        message
            .get_root::<event::Builder>()
            .unwrap()
            .set_valid(false);
        state
            .update(1.14, &[capnp::serialize::write_message_to_words(&message)])
            .unwrap();
        assert!(!decode(&state, 1.14).unwrap().selfdrive.enabled);
    }

    #[test]
    fn early_route_fresh_and_lane_metadata_decoding() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let make = |fill: &dyn Fn(&mut event::Builder<'_>)| {
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder>();
            event.set_valid(true);
            fill(&mut event);
            capnp::serialize::write_message_to_words(&message)
        };
        let cs = make(&|ev| {
            let mut c = ev.reborrow().init_car_state();
            c.set_can_valid(true);
            c.set_vehicle_navi_turn_info(2);
            c.set_vehicle_navi_turn_distance(54.);
            c.set_vehicle_navi_turn_display_type(0x43);
            c.set_vehicle_navi_turn_notice_distance(21.);
            c.set_vehicle_navi_turn_notice_speed_valid(true);
            c.set_vehicle_navi_turn_distance_unconfirmed(true);
            c.set_turn_signal_driver_valid(true);
            c.set_turn_signal_driver_direction(2);
        });
        let radar = make(&|ev| {
            let mut r = ev.reborrow().init_radar_state();
            r.reborrow().init_radar_errors().set_radar_fault(true);
            let mut lead = r.init_lead_one();
            lead.set_status(true);
            lead.set_d_rel(14.);
            lead.set_v_lead(9.);
            lead.set_y_rel(0.25);
        });
        let nav = make(&|ev| {
            let mut n = ev.reborrow().init_carrot_man();
            n.set_vehicle_navi_atc_active(true);
            n.set_x_turn_info(2);
            n.set_x_dist_to_turn(54);
            n.set_atc_type("atc right");
        });
        let model = |lc: log_capnp::LaneChangeState, prob_len: u32| {
            make(&|ev| {
                let mut m = ev.reborrow().init_model_v2();
                let mut meta = m.reborrow().init_meta();
                meta.set_lane_change_state(lc);
                if lc == log_capnp::LaneChangeState::PreLaneChange {
                    meta.set_lane_change_alert_direction(log_capnp::LaneChangeDirection::Left);
                } else {
                    meta.set_lane_change_direction(log_capnp::LaneChangeDirection::Left);
                }
                let mut probs = m.reborrow().init_lane_line_probs(prob_len);
                for i in 0..prob_len {
                    probs.set(i, 0.2);
                }
                let mut pos = m.init_position();
                let mut t = pos.reborrow().init_t(2);
                t.set(0, 0.);
                t.set(1, 0.5);
            })
        };
        state
            .update(
                10.0,
                &[
                    cs,
                    radar,
                    nav,
                    model(log_capnp::LaneChangeState::PreLaneChange, 4),
                ],
            )
            .unwrap();
        let d = decode(&state, 10.20).unwrap();
        assert!(d.early_route_fresh);
        assert!(d.model.lane_change && !d.model.lane_change_active);
        // An alert side alone cannot request a lamp or steering maneuver.
        assert!(!d.model.lane_left && !d.model.lane_right && !d.model.maneuver);
        assert_eq!(d.model.lane_probs_len, 4);
        assert_eq!(d.model.path_t, vec![0., 0.5]);
        assert!(d.car.driver_signal && d.car.navi_turn_distance_unconfirmed);
        assert_eq!(d.car.navi_turn_display_type, 0x43);
        assert_eq!(d.car.navi_notice_distance, 21.);
        assert!(d.car.navi_notice_speed_valid);
        assert!(d.carrot.vehicle_navi_atc_active);
        assert!(d.radar.radar_fault && d.radar.lead.speed == 9. && d.radar.lead.y_rel == 0.25);

        // Age >= 0.25 s expires early_route_fresh.
        assert!(!decode(&state, 10.25).unwrap().early_route_fresh);

        // Active lane change phase marks lane_change_active, and short probs record real length.
        state
            .update(
                10.05,
                &[model(log_capnp::LaneChangeState::LaneChangeStarting, 2)],
            )
            .unwrap();
        let starting = decode(&state, 10.10).unwrap();
        assert!(starting.model.lane_change && starting.model.lane_change_active);
        assert!(starting.model.lane_left && !starting.model.lane_right);
        assert_eq!(starting.model.lane_probs_len, 2);
    }

    #[test]
    fn turn_guide_decode_requires_real_lane_probabilities_and_driver_side_vetoes() {
        for case in [
            "clear",
            "off",
            "monitor",
            "missing",
            "short",
            "strong",
            "lane_one",
            "continuity",
            "mismatch",
            "corrupt",
            "connected",
            "both",
            "blind",
            "roundabout",
        ] {
            let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
            let make = |fill: &dyn Fn(&mut event::Builder<'_>)| {
                let mut msg = capnp::message::Builder::new_default();
                let mut ev = msg.init_root::<event::Builder>();
                ev.set_valid(true);
                ev.set_log_mono_time(10_000_000_000);
                fill(&mut ev);
                capnp::serialize::write_message_to_words(&msg)
            };
            let model = make(&|ev| {
                let mut m = ev.reborrow().init_model_v2();
                if case == "missing" {
                    return;
                }
                if case != "short" {
                    m.set_lane_line_probs(
                        &[0., if case == "strong" { 0.6 } else { 0.05 }, 0.03, 0.][..],
                    )
                    .unwrap();
                }
                let mut g = m.init_turn_guide();
                g.set_mode(match case {
                    "off" => 0,
                    "monitor" => 1,
                    _ => 2,
                });
                g.set_phase(2);
                g.set_matches(12);
                g.set_support(if case == "continuity" { 3 } else { 10 });
                g.set_entry_lane(if case == "lane_one" { 1 } else { 2 });
                g.set_entry_count(4);
                g.set_exit_pair(if case == "connected" { 2 } else { 0 });
                g.set_color(1);
                g.set_center_y(-0.96);
                g.set_path_error(0.9);
                g.set_curvature(match case {
                    "mismatch" => -0.01,
                    "corrupt" => f32::NAN,
                    _ => -1.92 / (64. + 0.96 * 0.96),
                });
            });
            let cs = make(&|ev| {
                let mut c = ev.reborrow().init_car_state();
                c.set_left_blinker(true);
                c.set_right_blinker(case == "both");
                c.set_right_blindspot(case == "blind");
                c.set_navi_roundabout(case == "roundabout");
            });
            state.update(10.02, &[model, cs]).unwrap();
            for centering in [false, true] {
                let m = decode_model(&state, centering).unwrap();
                let cs = decode_with_model(&state, 10.02, m).unwrap();
                assert_eq!(
                    cs.model.turn_guide.is_some() && cs.car.turn_guide_clear,
                    case == "clear",
                    "{case} centering={centering}"
                );
            }
        }
    }

    #[test]
    fn decodes_model_eof_far_left_prob_and_plan_timestamp() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let make = |mono_ns: u64, fill: &dyn Fn(&mut event::Builder<'_>)| {
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder>();
            event.set_valid(true);
            event.set_log_mono_time(mono_ns);
            fill(&mut event);
            capnp::serialize::write_message_to_words(&message)
        };
        let model = make(10_000_000_000, &|ev| {
            let mut m = ev.reborrow().init_model_v2();
            m.set_timestamp_eof(9_999_123_456);
            let mut probs = m.init_lane_line_probs(4);
            probs.set(0, 0.37);
            probs.set(1, 0.91);
            probs.set(2, 0.82);
            probs.set(3, 0.14);
        });
        let lateral = make(10_050_000_000, &|ev| {
            let mut l = ev.reborrow().init_lateral_plan();
            l.set_model_mono_time(9_980_000_000);
        });
        state.update(10.10, &[model, lateral]).unwrap();
        let d = decode(&state, 10.10).unwrap();
        assert_eq!(d.model.eof_ns, 9_999_123_456);
        assert!((d.model.far_left_prob - 0.37).abs() < 1e-6);
        assert!((d.model.left_prob - 0.91).abs() < 1e-6);
        assert!((d.model.right_prob - 0.82).abs() < 1e-6);
        assert!(d.lateral.valid);
        assert_eq!(d.lateral.model_mono_time, 9_980_000_000);
    }

    #[test]
    fn live_delay_estimated_requires_checks_and_estimated_status() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let make = |valid: bool,
                    status: log_capnp::live_delay_data::Status,
                    delay: f32,
                    from_controls_target: bool| {
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder>();
            event.set_valid(valid);
            let mut ld = event.init_live_delay();
            ld.set_status(status);
            ld.set_lateral_delay(delay);
            ld.set_from_controls_target(from_controls_target);
            capnp::serialize::write_message_to_words(&message)
        };
        // Seed 4 Hz liveDelay cadence (0.25 s intervals) so FrequencyTracker marks it healthy.
        state
            .update(
                1.0,
                &[make(
                    true,
                    log_capnp::live_delay_data::Status::Unestimated,
                    0.25,
                    false,
                )],
            )
            .unwrap();
        assert!(!decode(&state, 1.0).unwrap().delay_estimated);

        state
            .update(
                1.25,
                &[make(
                    true,
                    log_capnp::live_delay_data::Status::Unestimated,
                    0.25,
                    false,
                )],
            )
            .unwrap();
        assert!(state.all_checks(&["liveDelay"]).unwrap());
        let unestimated = decode(&state, 1.25).unwrap();
        assert!((unestimated.delay - 0.25).abs() < 1e-6);
        assert!(!unestimated.delay_from_controls_target);
        assert!(!unestimated.delay_estimated);

        state
            .update(
                1.50,
                &[make(
                    true,
                    log_capnp::live_delay_data::Status::Estimated,
                    0.35,
                    true,
                )],
            )
            .unwrap();
        let estimated = decode(&state, 1.50).unwrap();
        assert!((estimated.delay - 0.35).abs() < 1e-6);
        assert!(estimated.delay_from_controls_target);
        assert!(estimated.delay_estimated);

        state
            .update(
                1.75,
                &[make(
                    false,
                    log_capnp::live_delay_data::Status::Estimated,
                    0.45,
                    false,
                )],
            )
            .unwrap();
        let invalid = decode(&state, 1.75).unwrap();
        assert!(!invalid.delay_from_controls_target);
        assert!(!invalid.delay_estimated);
    }

    #[test]
    fn decodes_parallax_action_carrot_cruise_sign_and_freshness_windows() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let make = |valid: bool, mono_ns: u64, fill: &dyn Fn(&mut event::Builder<'_>)| {
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder>();
            event.set_valid(valid);
            event.set_log_mono_time(mono_ns);
            fill(&mut event);
            capnp::serialize::write_message_to_words(&message)
        };
        let cs = |valid: bool, mono_ns: u64, cruise: i16| {
            make(valid, mono_ns, &|ev| {
                ev.reborrow().init_car_state().set_carrot_cruise(cruise);
            })
        };
        let plan = |valid: bool, mono_ns: u64| {
            make(valid, mono_ns, &|ev| {
                let _ = ev.reborrow().init_longitudinal_plan();
            })
        };
        let model = |valid: bool, mono_ns: u64, eof_ns: u64| {
            make(valid, mono_ns, &|ev| {
                let mut m = ev.reborrow().init_model_v2();
                m.set_timestamp_eof(eof_ns);
                let mut action = m.init_action();
                action.set_parallax_mode(2);
                action.set_parallax_section(3);
                action.set_parallax_acceleration(-0.6);
                action.set_parallax_curvature(0.0025);
                action.set_parallax_should_stop(true);
            })
        };

        let base_ns = 20_000_000_000u64;
        state
            .update(
                20.0,
                &[
                    cs(true, base_ns, 1),
                    plan(true, base_ns),
                    model(true, base_ns, base_ns),
                ],
            )
            .unwrap();
        let fresh = decode(&state, 20.10).unwrap();
        assert!(fresh.parallax_fresh);
        assert!(fresh.car.carrot_cruise);
        assert_eq!(fresh.model.parallax.mode, 2);
        assert_eq!(fresh.model.parallax.section, 3);
        assert!((fresh.model.parallax.acceleration - -0.6).abs() < 1e-6);
        assert!((fresh.model.parallax.curvature - 0.0025).abs() < 1e-6);
        assert!(fresh.model.parallax.should_stop);

        // Topic logMonoTime age >= 0.15 s fails freshness (avoid 20.15 - 20.0 f64 rounding).
        assert!(decode(&state, 20.149).unwrap().parallax_fresh);
        assert!(!decode(&state, 20.151).unwrap().parallax_fresh);
        // Future logMonoTime fails freshness.
        assert!(!decode(&state, 19.99).unwrap().parallax_fresh);

        // model.timestampEof age >= 0.20 s fails freshness even with fresh topics.
        state
            .update(
                20.15,
                &[
                    cs(true, 20_150_000_000, -1),
                    plan(true, 20_150_000_000),
                    model(true, 20_150_000_000, 19_949_000_000),
                ],
            )
            .unwrap();
        let late_eof = decode(&state, 20.15).unwrap();
        assert!(!late_eof.parallax_fresh);
        assert!(
            !late_eof.car.carrot_cruise,
            "negative carrotCruise must stay false"
        );

        // Invalid modelV2 fails freshness.
        state
            .update(
                20.16,
                &[
                    cs(true, 20_160_000_000, 1),
                    plan(true, 20_160_000_000),
                    model(false, 20_160_000_000, 20_160_000_000),
                ],
            )
            .unwrap();
        assert!(!decode(&state, 20.16).unwrap().parallax_fresh);

        // Cancellation must win even if a still-fresh model echoes the same section.
        for (cancel, activate, expected) in [(false, 0, 3), (true, 0, 0), (false, -1, 0)] {
            let car = make(true, 20_170_000_000, &|ev| {
                let mut car = ev.reborrow().init_car_state();
                car.set_parallax_auto_state(3);
                car.set_cruise_cancel_state(cancel);
                car.set_activate_cruise(activate);
            });
            let plan = make(true, 20_170_000_000, &|ev| {
                ev.reborrow()
                    .init_longitudinal_plan()
                    .set_signal_observation_color(3);
            });
            let model = make(true, 20_170_000_000, &|ev| {
                let mut m = ev.reborrow().init_model_v2();
                m.set_timestamp_eof(20_170_000_000);
                let mut action = m.init_action();
                action.set_parallax_mode(3);
                action.set_parallax_section(3);
            });
            state.update(20.17, &[car, plan, model]).unwrap();
            let input = decode(&state, 20.18).unwrap();
            assert!(input.parallax_fresh);
            assert_eq!(input.model.parallax.section, 3);
            assert_eq!(input.car.parallax_section, expected);
            assert_eq!(input.longitudinal.signal_observation_color, 3);
        }
    }
}
