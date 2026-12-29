use crate::Error;
use openpilot_cereal::{
    car_capnp::car_state,
    custom_capnp::carrot_man,
    log_capnp::{self, model_data_v2, radar_state},
};
use openpilot_desire::{
    helper::{DesireHelper, WaitReason},
    types::{Car, Indicator, Input, Lead, Model, Navigation, State},
};

fn floats(values: capnp::primitive_list::Reader<'_, f32>) -> Vec<f64> {
    values.iter().map(f64::from).collect()
}

fn lead(value: radar_state::lead_data::Reader<'_>) -> Lead {
    Lead {
        status: value.get_status(),
        d_rel: value.get_d_rel().into(),
        v_rel: Some(value.get_v_rel().into()),
        v_lead: Some(value.get_v_lead().into()),
        radar_track_id: value.get_radar_track_id().into(),
    }
}

#[path = "ev4_wire.rs"]
mod ev4_wire;

pub fn desire_input(
    ev4: bool,
    car: car_state::Reader<'_>,
    model: model_data_v2::Reader<'_>,
    navigation: carrot_man::Reader<'_>,
    lane: Option<&crate::bus::NavLane>,
    radar: radar_state::Reader<'_>,
    lateral_active: bool,
    indicator: Indicator,
) -> Result<Input, Error> {
    let lanes = model.get_lane_lines()?;
    let edges = model.get_road_edges()?;
    let probs = model.get_lane_line_probs()?;
    let meta = model.get_meta()?;
    let desires = meta.get_desire_state()?;
    if lanes.len() != 4 || edges.len() != 2 || probs.len() != 4 || desires.len() != 8 {
        return Err(Error::Contract("invalid model geometry for desire"));
    }
    let mut lane_line_x = std::array::from_fn(|_| Vec::new());
    let mut lane_lines = std::array::from_fn(|_| Vec::new());
    for (i, lane) in lanes.iter().enumerate() {
        lane_line_x[i] = floats(lane.get_x()?);
        lane_lines[i] = floats(lane.get_y()?);
    }
    let road_edges = [floats(edges.get(0).get_y()?), floats(edges.get(1).get_y()?)];
    let position = model.get_position()?;
    let road = ev4_wire::road(ev4, car, model, navigation, radar)?;
    let radar_extent = road.radar_lane_extent;
    let controlled = road.controlled;
    let ev4_controlled = ev4 && controlled;
    // ssikssik-man can veto a maneuver; check the newer control sample as well.
    let nav_allowed = !navigation.get_vehicle_navi_atc_blocked()
        && (!navigation.get_vehicle_navi_atc_requires_long()
            || (indicator.valid && indicator.long_active && !car.get_brake_pressed()));
    Ok(Input {
        lane_observation: openpilot_desire::types::LaneObservation {
            lane: if car.get_can_valid() {
                car.get_vehicle_navi_current_lane()
            } else {
                0
            },
            count: car.get_vehicle_navi_lane_count(),
            mapped: car.get_vehicle_navi_mapped_lane_count(),
            external_lanes: if indicator.navigation_valid
                && navigation.get_external_route_active()
                && !navigation.get_vehicle_navi_atc_active()
            {
                navigation.get_atc_lane_count()
            } else {
                0
            },
            ev4_controlled,
            controlled,
            radar_extent,
        },
        ev4: Some(road),
        car: Car {
            // A cached CAN bit cannot authorize a maneuver on a stale control/model frame.
            can_valid: indicator.valid && car.get_can_valid() && !car.get_can_timeout(),
            left_blinker: car.get_left_blinker(),
            right_blinker: car.get_right_blinker(),
            v_ego: car.get_v_ego().into(),
            a_ego: car.get_a_ego().into(),
            trailer_connected: car.get_trailer_connected(),
            steering_torque: car.get_steering_torque().into(),
            steering_pressed: car.get_steering_pressed(),
            steering_angle_deg: car.get_steering_angle_deg().into(),
            left_lane_line: car.get_left_lane_line().into(),
            right_lane_line: car.get_right_lane_line().into(),
            left_blindspot: car.get_left_blindspot(),
            right_blindspot: car.get_right_blindspot(),
            blinker_lever: car.get_blinker_lever(),
            blinker_lamp: car.get_blinker_lamp(),
            stalk_counts: [
                car.get_left_blinker_stalk_count(),
                car.get_right_blinker_stalk_count(),
            ],
            drive: car.get_gear_shifter() == Ok(car_state::GearShifter::Drive),
            driving_gear: openpilot_messaging::driving_gear(car.get_gear_shifter()),
            steer_fault_temporary: car.get_steer_fault_temporary(),
            steer_fault_permanent: car.get_steer_fault_permanent(),
            lane_line_info_mono_time: car.get_lane_line_info_mono_time(),
            cruise_cancel_state: car.get_cruise_cancel_state(),
            turn_signal_driver_valid: car.get_turn_signal_driver_valid(),
            turn_signal_driver_direction: car.get_turn_signal_driver_direction(),
            auto_turn_signal_ready_request_id: car.get_auto_turn_signal_ready_request_id(),
            vehicle_sensors_invalid: car.get_vehicle_sensors_invalid(),
            standstill: car.get_standstill(),
        },
        model: Model {
            lane_lines,
            road_edges,
            lane_line_probs: std::array::from_fn(|i| f64::from(probs.get(i as u32))),
            desire_state: std::array::from_fn(|i| f64::from(desires.get(i as u32))),
            orientation_rate_z: floats(model.get_orientation_rate()?.get_z()?),
            lane_line_x,
            position_t: floats(position.get_t()?),
            position_x: floats(position.get_x()?),
            position_y: floats(position.get_y()?),
            frame_id: model.get_frame_id(),
            road_edge_stds: {
                let stds = model.get_road_edge_stds()?;
                std::array::from_fn(|i| {
                    if (i as u32) < stds.len() {
                        f64::from(stds.get(i as u32))
                    } else {
                        f64::NAN
                    }
                })
            },
            desire_prediction: floats(meta.get_desire_prediction()?),
        },
        navigation: Navigation {
            atc_type: if nav_allowed {
                navigation.get_atc_type()?.to_str()?.to_owned()
            } else {
                "none".to_owned()
            },
            atc_blocked: !nav_allowed,
            command_index: navigation.get_carrot_cmd_index().into(),
            command: navigation.get_carrot_cmd()?.to_str()?.to_owned(),
            argument: navigation.get_carrot_arg()?.to_str()?.to_owned(),
            x_turn_info: navigation.get_x_turn_info(),
            x_dist_to_turn: f64::from(navigation.get_x_dist_to_turn()),
            lane_count: lane.map_or(0, |l| l.count),
            current_lane: lane.map_or(0, |l| l.current),
            lanes_on_route: lane.map_or_else(Vec::new, |l| l.on_route.clone()),
            lane_distance: lane.map_or(0., |l| l.distance),
            // Filled by the caller from xiaogeVision (md recognizer).
            stop_line_m: None,
            // Filled by the caller from the NOO aux head.
            noo_line_block: [false; 2],
            noo_turn_lines: None,
        },
        leads: [lead(radar.get_lead_left()?), lead(radar.get_lead_right()?)],
        objects: [
            radar.get_leads_left()?.iter().map(lead).collect(),
            radar.get_leads_right()?.iter().map(lead).collect(),
        ],
        lateral_active,
        lane_change_prob: f64::from(desires.get(3)) + f64::from(desires.get(4)),
        indicator,
    })
}

/// Record the inputs actually sampled by this decision, before later lamp feedback.
pub fn apply_ev4_diagnostic(
    mut model: model_data_v2::Builder<'_>,
    helper: &DesireHelper,
    input: &Input,
    car_ns: u64,
    radar_ns: u64,
) -> Result<(), Error> {
    let Some(road) = input.ev4.as_ref().filter(|_| helper.ev4_enabled) else {
        return Ok(());
    };
    let cfg = &helper.config.ev4;
    let mut d = model.reborrow().get_meta()?.init_ev4_lane_decision();
    d.set_car_state_mono_time(car_ns);
    d.set_radar_state_mono_time(radar_ns);
    d.set_sample_mono_time((input.indicator.now * 1e9) as u64);
    d.set_input_valid(input.indicator.assistant_valid && input.car.can_valid);
    d.set_blinker_lever(input.car.blinker_lever);
    d.set_rear_display_active(road.rear_display_active);
    d.set_rear_diagnostic(road.rear_diagnostic);
    d.set_rear_observation_mono_time(road.rear_observation_ns);
    d.set_rear_inputs_available(road.rear_available);
    d.set_rear_object_clear(road.rear_object_clear);
    d.set_driver_blinker(helper.driver_blinker_state);
    d.set_commanded_lamps(input.indicator.commanded_lamps);
    d.set_remote_lane(helper.remote_lane());
    if road.lead && road.radar {
        d.set_lead_id(i32::try_from(road.id).unwrap_or(-1));
    }
    if let Some(t) = road.return_lead.filter(|t| t.radar) {
        d.set_return_lead_id(t.radar_track_id);
    }
    d.set_would_repass(road.return_would_repass(input.car.v_ego));
    d.set_crossed(helper.lane_crossed());
    d.set_cancel_reason(helper.ev4_cancel_reason);
    d.set_pass_enabled(cfg.pass);
    d.set_return_enabled(cfg.return_after_pass);
    d.set_min_speed_kph(cfg.min_speed as u8);
    d.set_drop_percent(cfg.drop as u8);
    d.set_max_drop_percent(cfg.max_drop as u8);
    d.set_fast_diff_kph(cfg.fast_diff as u8);
    d.set_slow_time_sec(cfg.slow_time as u8);
    d.set_cooldown_sec(cfg.cooldown as u8);
    d.set_keep_right_sec(cfg.keep_right_time as u8);
    d.set_cooldown_remaining_sec(helper.ev4_cooldown() as f32);
    d.set_return_pending(helper.ev4_return_pending());
    let (reason, wait, clear) = helper.ev4_return_progress();
    d.set_return_wait_reason(reason);
    d.set_return_wait_sec(wait);
    d.set_return_clear_sec(clear);
    d.set_lane_change_end(helper.ev4_change_end);
    d.set_manual_bsd_start(helper.ev4_manual_bsd_start);
    d.set_city_no_line_frames(helper.city_no_line_frames);
    d.set_city_recovery_mask(
        u8::from(helper.city_recovery[0] > 0) | (u8::from(helper.city_recovery[1] > 0) << 1),
    );
    Ok(())
}

pub fn apply_desire(
    mut model: model_data_v2::Builder<'_>,
    helper: &DesireHelper,
    radar_display_fresh: bool,
) -> Result<(), Error> {
    let mut meta = model.reborrow().get_meta()?;
    meta.set_lane_change_state(match helper.lane_change_state {
        State::Off => log_capnp::LaneChangeState::Off,
        State::PreLaneChange => log_capnp::LaneChangeState::PreLaneChange,
        State::Starting => log_capnp::LaneChangeState::LaneChangeStarting,
        State::Finishing => log_capnp::LaneChangeState::LaneChangeFinishing,
    });
    meta.set_lane_change_direction(log_capnp::LaneChangeDirection::try_from(u16::from(
        helper.lane_change_direction,
    ))?);
    let (lane, count, sensor, confidence) = helper.display_lane_position();
    let mut position = meta.reborrow().init_lane_position();
    position.set_current_lane(lane);
    position.set_lane_count(count);
    position.set_sensor_estimate(sensor);
    position.set_confidence_percent(confidence);
    meta.set_desire_log(&helper.desire_log);
    meta.set_lane_change_blinker_hold(log_capnp::LaneChangeDirection::try_from(u16::from(
        helper.blinker_hold_direction,
    ))?);
    meta.set_lever_turn(helper.lever_turn);
    meta.set_lane_width_left(helper.left.lane_width as f32);
    meta.set_lane_width_right(helper.right.lane_width as f32);
    meta.set_distance_to_road_edge_left(helper.left.dist_to_edge as f32);
    meta.set_distance_to_road_edge_right(helper.right.dist_to_edge as f32);
    meta.set_desire(log_capnp::Desire::try_from(u16::from(helper.desire))?);
    meta.set_lane_change_prob(helper.lane_change_ll_prob as f32);
    meta.set_model_turn_speed(200.0);
    meta.set_lane_change_available_left(helper.lane_change_available_left);
    meta.set_lane_change_available_right(helper.lane_change_available_right);
    meta.set_corner_blocked_left(radar_display_fresh && helper.left.corner_blocked);
    meta.set_corner_blocked_right(radar_display_fresh && helper.right.corner_blocked);
    let direction = |value: u8| log_capnp::LaneChangeDirection::try_from(u16::from(value));
    let nanos = |seconds: f64| (seconds * 1e9) as u64;
    meta.set_lane_change_alert_direction(direction(helper.lane_change_alert_direction)?);
    use log_capnp::LaneChangeWaitReason as Reason;
    meta.set_lane_change_wait_reason(match helper.lane_change_wait_reason {
        WaitReason::None => Reason::None,
        WaitReason::Steering => Reason::Steering,
        WaitReason::Blindspot => Reason::Blindspot,
        WaitReason::Rear => Reason::Rear,
        WaitReason::Front => Reason::Front,
        WaitReason::Side => Reason::Side,
        WaitReason::Lane => Reason::Lane,
        WaitReason::Line => Reason::Line,
        WaitReason::Dashed => Reason::Dashed,
        WaitReason::Delay => Reason::Delay,
        WaitReason::Crossing => Reason::Crossing,
        WaitReason::Route => Reason::Route,
        WaitReason::Lever => Reason::Lever,
        WaitReason::Signal => Reason::Signal,
        WaitReason::DriverSignal => Reason::DriverSignal,
        WaitReason::Inputs => Reason::Inputs,
        WaitReason::Restricted => Reason::Restricted,
        WaitReason::Clearance => Reason::Clearance,
    });
    meta.set_auto_turn_signal(direction(helper.auto_turn_signal)?);
    meta.set_auto_turn_signal_lane_change(helper.auto_turn_signal_lane_change);
    meta.set_atc_lane_change(helper.atc_lane_change);
    meta.set_ev4_pass_diagnostic(helper.ev4_pass_diagnostic());
    meta.set_auto_overtake_direction(direction(helper.auto_overtake_direction)?);
    meta.set_keep_right_lane_change(helper.keep_right_lane_change);
    meta.set_lane_change_double(helper.lane_change_double);
    meta.set_city_lane_signal_request_mono_time(helper.city_lane_signal_request_ns);
    meta.set_auto_turn_signal_direction(direction(helper.tesla.signal_direction)?);
    meta.set_auto_turn_signal_request_id(helper.tesla.signal_request_id);
    meta.set_assistant_lane_signal_id(helper.assistant.signal_id());
    meta.set_assistant_lane_signal_route(helper.assistant.signal_route());
    let boundary = &helper.boundary_indicator;
    meta.set_manual_lane_indicator(direction(boundary.request_direction)?);
    meta.set_manual_lane_indicator_mono_time(nanos(boundary.request_time));
    let observation = helper.model_indicator.active.as_ref();
    meta.set_observed_indicator(direction(observation.map_or(0, |a| a.direction()))?);
    meta.set_observed_indicator_mono_time(nanos(helper.model_indicator.request_time));
    meta.set_observed_indicator_source(helper.model_indicator.reason);
    meta.set_indicator_isolation_mask(boundary.blocked);
    meta.set_indicator_journal_mono_time(nanos(helper.indicator_journal_time));
    let (prepare, source) = helper.indicator_preparation();
    meta.set_indicator_prepare_direction(direction(prepare)?);
    meta.set_indicator_prepare_source(source);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn corner_display_follows_side_obstacle_hold_and_current_radar() -> Result<(), Error> {
        let mut model = capnp::message::Builder::new_default();
        model.init_root::<model_data_v2::Builder>().init_meta();
        let mut helper = DesireHelper::default();
        let clear = Lead::default();
        let primary = Lead {
            status: true,
            d_rel: 3.0,
            ..Lead::default()
        };
        let corner = Lead {
            radar_track_id: 1661,
            ..primary.clone()
        };
        helper.right.update_obstacles(
            25.0,
            &primary,
            false,
            false,
            std::slice::from_ref(&corner),
        );
        helper
            .right
            .update_obstacles(25.0, &clear, false, false, &[]);
        assert!(helper.right.side_object_detected);
        for fresh in [true, false] {
            apply_desire(model.get_root()?, &helper, fresh)?;
            let meta = model
                .get_root_as_reader::<model_data_v2::Reader>()?
                .get_meta()?;
            assert_eq!(meta.get_corner_blocked_right(), fresh);
            assert!(!meta.get_corner_blocked_left());
        }
        helper
            .right
            .update_obstacles(25.0, &primary, false, false, &[]);
        assert!(helper.right.side_object_detected);
        assert!(!helper.right.corner_blocked);
        helper
            .right
            .update_obstacles(25.0, &corner, false, false, &[]);
        assert!(helper.right.corner_blocked);
        for _ in 0..10 {
            helper
                .right
                .update_obstacles(25.0, &clear, false, false, &[]);
        }
        assert!(!helper.right.side_object_detected && !helper.right.corner_blocked);
        Ok(())
    }

    #[test]
    fn desire_keeps_lane_axes_and_road_edges_in_model_order() -> Result<(), Error> {
        use capnp::message::Builder;

        let mut message = Builder::new_default();
        let mut model = message.init_root::<model_data_v2::Builder>();
        let mut lanes = model.reborrow().init_lane_lines(4);
        for i in 0..4 {
            let mut lane = lanes.reborrow().get(i);
            lane.set_x(&[10. + i as f32][..])?;
            lane.set_y(&[i as f32 - 2.][..])?;
        }
        let mut edges = model.reborrow().init_road_edges(2);
        edges.reborrow().get(0).set_y(&[-6_f32][..])?;
        edges.get(1).set_y(&[7_f32][..])?;
        model.reborrow().init_lane_line_probs(4);
        model.init_meta().init_desire_state(8);

        let mut car = Builder::new_default();
        let mut nav = Builder::new_default();
        let mut radar = Builder::new_default();
        car.init_root::<car_state::Builder>()
            .set_gear_shifter(car_state::GearShifter::Sport);
        nav.init_root::<carrot_man::Builder>();
        radar.init_root::<radar_state::Builder>();
        let input = desire_input(
            false,
            car.get_root_as_reader()?,
            message.get_root_as_reader()?,
            nav.get_root_as_reader()?,
            None,
            radar.get_root_as_reader()?,
            false,
            Indicator::default(),
        )?;
        assert_eq!(input.model.lane_line_x.map(|x| x[0]), [10., 11., 12., 13.]);
        assert_eq!(input.model.lane_lines.map(|y| y[0]), [-2., -1., 0., 1.]);
        assert_eq!(input.model.road_edges.map(|y| y[0]), [-6., 7.]);
        assert_eq!((input.car.drive, input.car.driving_gear), (false, true));
        Ok(())
    }

    #[test]
    fn publishes_lane_source_and_uncertainty_without_changing_control() -> Result<(), Error> {
        use capnp::message::Builder;
        use openpilot_desire::types::Config;

        let mut model = Builder::new_default();
        let mut data = model.init_root::<model_data_v2::Builder>();
        let mut lanes = data.reborrow().init_lane_lines(4);
        for (i, y) in [-5.25, -1.75, 1.75, 5.25].into_iter().enumerate() {
            lanes.reborrow().get(i as u32).set_y(&[y; 33][..])?;
        }
        data.reborrow().set_lane_line_probs(&[1.; 4][..])?;
        let mut edges = data.reborrow().init_road_edges(2);
        edges.reborrow().get(0).set_y(&[-5.25; 33][..])?;
        edges.get(1).set_y(&[8.75; 33][..])?;
        data.reborrow().init_orientation_rate().init_z(33);
        data.init_meta().init_desire_state(8);

        let mut car = Builder::new_default();
        car.init_root::<car_state::Builder>();
        let mut nav = Builder::new_default();
        nav.init_root::<carrot_man::Builder>();
        let mut radar = Builder::new_default();
        let mut radar_data = radar.init_root::<radar_state::Builder>();
        let mut leads = radar_data.reborrow().init_leads_right2(3);
        for (i, (active, d, y)) in [(true, 45., -7.), (false, 50., -12.), (true, 121., -13.)]
            .into_iter()
            .enumerate()
        {
            let mut lead = leads.reborrow().get(i as u32);
            lead.set_status(active);
            lead.set_d_rel(d);
            lead.set_y_rel(y);
        }
        for ev4 in [false, true] {
            let mut helper = DesireHelper::default().with_ev4(ev4);
            let mut control = DesireHelper::default().with_ev4(ev4);
            // Sensor fallback: base 35 + both road edges 30 + valid right radar lead 5.
            let sensor_fallback = (2, 4, true, 70);
            for (valid, lane, count, mapped, expected) in [
                (true, 2, 4, 4, (2, 4, false, 100)),
                (true, 2, 4, 0, (2, 4, false, 100)),
                (true, 2, 4, 3, (2, 0, false, 0)),
                (true, 4, 4, 3, (0, 0, false, 0)),
                (true, 2, 3, 4, (2, 0, false, 0)),
                (true, 2, 4, 4, (2, 4, false, 100)),
                (false, 1, 2, 2, sensor_fallback),
                (true, 3, 15, 0, sensor_fallback),
                (true, 0, 0, 0, sensor_fallback),
                (true, 1, 3, 3, (1, 3, false, 100)),
            ] {
                let mut c = car.get_root::<car_state::Builder>()?;
                c.set_can_valid(valid);
                c.set_vehicle_navi_current_lane(lane);
                c.set_vehicle_navi_lane_count(count);
                c.set_vehicle_navi_mapped_lane_count(mapped);
                let mut input = desire_input(
                    ev4,
                    car.get_root_as_reader()?,
                    model.get_root_as_reader()?,
                    nav.get_root_as_reader()?,
                    None,
                    radar.get_root_as_reader()?,
                    false,
                    Indicator {
                        valid: true,
                        ..Default::default()
                    },
                )?;
                assert_eq!(input.lane_observation.radar_extent, [0., 7.]);
                // Allow the side-availability counters to settle before dropout.
                for _ in 0..5 {
                    input.indicator.now += 0.05;
                    helper.update(&input, Config::default, |_| None).unwrap();
                    let mut reference = input.clone();
                    reference.lane_observation = Default::default();
                    control
                        .update(&reference, Config::default, |_| None)
                        .unwrap();
                    assert_eq!(helper.ev4_lane_position(), control.ev4_lane_position());
                    assert_eq!(helper.desire, control.desire);
                }
                apply_desire(model.get_root()?, &helper, false)?;
                let wire = capnp::serialize::write_message_to_words(&model);
                let read = capnp::serialize::read_message(&wire[..], Default::default())?;
                let p = read
                    .get_root::<model_data_v2::Reader>()?
                    .get_meta()?
                    .get_lane_position();
                assert_eq!(
                    (
                        p.get_current_lane(),
                        p.get_lane_count(),
                        p.get_sensor_estimate(),
                        p.get_confidence_percent()
                    ),
                    expected,
                    "ev4={ev4} valid={valid} lane={lane}/{count} mapped={mapped}"
                );
            }
        }
        Ok(())
    }

    #[test]
    fn ev4_snapshot_is_optional_and_keeps_the_decision_input() -> Result<(), Error> {
        let mut model = capnp::message::Builder::new_default();
        model.init_root::<model_data_v2::Builder>().init_meta();
        let mut helper = DesireHelper::default();
        let mut input = Input::default();
        input.ev4 = Some(openpilot_desire::ev4::Road {
            return_lead: Some(openpilot_desire::ev4::Track {
                radar: true,
                radar_track_id: 34,
                distance: 137.,
                relative: -5.2,
                path: -3.,
                ..Default::default()
            }),
            ..Default::default()
        });
        input.car.v_ego = 29.;
        input.indicator.commanded_lamps = 2;
        input.car.blinker_lever = 1;
        input.ev4.as_mut().unwrap().rear_observation_ns = 8;
        apply_ev4_diagnostic(model.get_root()?, &helper, &input, 11, 22)?;
        assert!(!model
            .get_root_as_reader::<model_data_v2::Reader>()?
            .get_meta()?
            .has_ev4_lane_decision());
        helper.ev4_enabled = true;
        helper.config.ev4.cooldown = 13;
        helper.ev4_change_end = 2;
        apply_ev4_diagnostic(model.get_root()?, &helper, &input, 11, 22)?;
        apply_desire(model.get_root()?, &helper, false)?;
        let d = model
            .get_root_as_reader::<model_data_v2::Reader>()?
            .get_meta()?
            .get_ev4_lane_decision()?;
        assert_eq!(
            (d.get_car_state_mono_time(), d.get_radar_state_mono_time()),
            (11, 22)
        );
        assert_eq!((d.get_lead_id(), d.get_return_lead_id()), (-1, 34));
        assert_eq!((d.get_commanded_lamps(), d.get_cooldown_sec()), (2, 13));
        assert!(d.get_would_repass());
        assert_eq!(
            (
                d.get_return_wait_reason(),
                d.get_return_wait_sec(),
                d.get_return_clear_sec()
            ),
            (0, 0., 0.)
        );
        assert_eq!(d.get_lane_change_end(), 2);
        assert!(!d.get_manual_bsd_start());
        assert_eq!(
            (d.get_blinker_lever(), d.get_rear_observation_mono_time()),
            (1, 8)
        );
        Ok(())
    }

    #[test]
    fn wait_alert_roundtrips_without_setting_control_direction() -> Result<(), Error> {
        use log_capnp::LaneChangeDirection as LCD;

        let mut helper = DesireHelper::default();
        helper.lane_change_state = State::PreLaneChange;
        let mut model = capnp::message::Builder::new_default();
        model.init_root::<model_data_v2::Builder>().init_meta();
        for (side, expected) in [(1, LCD::Left), (2, LCD::Right), (0, LCD::None)] {
            helper.lane_change_alert_direction = side;
            helper.lane_change_wait_reason = if side == 0 {
                WaitReason::None
            } else {
                WaitReason::Rear
            };
            apply_desire(model.get_root()?, &helper, false)?;
            let wire = capnp::serialize::write_message_to_words(&model);
            let read = capnp::serialize::read_message(&wire[..], Default::default())?;
            let meta = read.get_root::<model_data_v2::Reader>()?.get_meta()?;
            assert_eq!(meta.get_lane_change_alert_direction()?, expected);
            use log_capnp::LaneChangeWaitReason as Reason;
            assert_eq!(
                meta.get_lane_change_wait_reason()?,
                if side == 0 {
                    Reason::None
                } else {
                    Reason::Rear
                }
            );
            assert_eq!(meta.get_lane_change_direction()?, LCD::None);
            assert_eq!(meta.get_lane_change_blinker_hold()?, LCD::None);
            assert_eq!(meta.get_auto_turn_signal()?, LCD::None);
        }
        Ok(())
    }

    #[test]
    fn apply_desire_roundtrips_overtake_keep_right_double_and_city_signal_fields(
    ) -> Result<(), Error> {
        use capnp::message::Builder;

        let mut helper = DesireHelper::default();
        helper.auto_overtake_direction = 1;
        helper.keep_right_lane_change = true;
        helper.lane_change_double = true;
        helper.city_lane_signal_request_ns = 12_345_678_900;

        let mut model = Builder::new_default();
        model.init_root::<model_data_v2::Builder>().init_meta();
        apply_desire(model.get_root()?, &helper, false)?;

        let wire = capnp::serialize::write_message_to_words(&model);
        let read = capnp::serialize::read_message(&wire[..], Default::default())?;
        let meta = read.get_root::<model_data_v2::Reader>()?.get_meta()?;
        assert_eq!(
            meta.get_auto_overtake_direction()?,
            log_capnp::LaneChangeDirection::Left
        );
        assert!(meta.get_keep_right_lane_change());
        assert!(meta.get_lane_change_double());
        assert_eq!(
            meta.get_city_lane_signal_request_mono_time(),
            12_345_678_900
        );

        // Also verify right-return direction and false/zero defaults.
        helper.auto_overtake_direction = 2;
        helper.keep_right_lane_change = false;
        helper.lane_change_double = false;
        helper.city_lane_signal_request_ns = 0;
        apply_desire(model.get_root()?, &helper, false)?;
        let wire = capnp::serialize::write_message_to_words(&model);
        let read = capnp::serialize::read_message(&wire[..], Default::default())?;
        let meta = read.get_root::<model_data_v2::Reader>()?.get_meta()?;
        assert_eq!(
            meta.get_auto_overtake_direction()?,
            log_capnp::LaneChangeDirection::Right
        );
        assert!(!meta.get_keep_right_lane_change());
        assert!(!meta.get_lane_change_double());
        assert_eq!(meta.get_city_lane_signal_request_mono_time(), 0);
        Ok(())
    }

    #[test]
    fn non_ev4_desire_input_populates_road_tracks_md_mono_time_and_curve_only_speed_cap(
    ) -> Result<(), Error> {
        use capnp::message::Builder;

        let mut model = Builder::new_default();
        let mut data = model.init_root::<model_data_v2::Builder>();
        let mut lanes = data.reborrow().init_lane_lines(4);
        for (i, y) in [-5.4, -1.8, 1.8, 5.4].into_iter().enumerate() {
            lanes.reborrow().get(i as u32).set_y(&[y; 33][..])?;
        }
        data.reborrow().set_lane_line_probs(&[1.; 4][..])?;
        let mut edges = data.reborrow().init_road_edges(2);
        edges.reborrow().get(0).set_y(&[-8.; 33][..])?;
        edges.get(1).set_y(&[8.; 33][..])?;
        data.reborrow().init_orientation_rate().init_z(33);
        data.init_meta().init_desire_state(8);

        let mut car = Builder::new_default();
        {
            let mut c = car.init_root::<car_state::Builder>();
            c.set_can_valid(true);
            c.set_left_blindspot_oem(true);
            c.set_right_blindspot_oem(true);
            c.set_vehicle_navi_controlled_access_road(true);
        }

        let mut radar = Builder::new_default();
        {
            let mut r = radar.init_root::<radar_state::Builder>();
            r.set_md_mono_time(9_876_543_210);
            let mut left = r.reborrow().init_leads_left(1);
            {
                let mut l = left.reborrow().get(0);
                l.set_status(true);
                l.set_d_rel(35.0);
                l.set_v_rel(-2.0);
                l.set_d_path(3.2);
                l.set_y_rel(3.2);
                l.set_radar(true);
                l.set_radar_track_id(12);
            }
            let mut cut_in = r.reborrow().init_leads_cut_in(1);
            {
                let mut l = cut_in.reborrow().get(0);
                l.set_status(true);
                l.set_d_rel(18.0);
                l.set_v_rel(-3.0);
                l.set_d_path(2.5);
                l.set_y_rel(2.5);
                l.set_radar(true);
                l.set_radar_track_id(19);
            }
        }

        let mut nav = Builder::new_default();
        {
            let mut n = nav.init_root::<carrot_man::Builder>();
            n.set_desired_speed(80);
            n.set_desired_source("cam");
        }

        let non_ev4_cam = desire_input(
            false,
            car.get_root_as_reader()?,
            model.get_root_as_reader()?,
            nav.get_root_as_reader()?,
            None,
            radar.get_root_as_reader()?,
            true,
            Indicator {
                valid: true,
                ..Default::default()
            },
        )?;
        assert!(!non_ev4_cam.lane_observation.ev4_controlled);
        let road = non_ev4_cam.ev4.as_ref().expect("road populated for non-EV4");
        assert!(road.controlled);
        assert_eq!(road.oem_blind, [true, true]);
        assert_eq!(road.md_mono_time, 9_876_543_210);
        assert_eq!(road.speed_cap, None);
        assert_eq!(road.tracks[0].len(), 2);
        assert!(road.tracks[0][0].radar);
        assert_eq!(road.tracks[0][0].radar_track_id, 12);
        assert!(!road.tracks[0][0].cut_in);
        assert!(road.tracks[0][1].radar);
        assert_eq!(road.tracks[0][1].radar_track_id, 19);
        assert!(road.tracks[0][1].cut_in);

        // EV4 includes "cam" in speed_cap and sets ev4_controlled = true.
        let ev4_cam = desire_input(
            true,
            car.get_root_as_reader()?,
            model.get_root_as_reader()?,
            nav.get_root_as_reader()?,
            None,
            radar.get_root_as_reader()?,
            true,
            Indicator {
                valid: true,
                ..Default::default()
            },
        )?;
        assert!(ev4_cam.lane_observation.ev4_controlled);
        assert!((ev4_cam.ev4.as_ref().unwrap().speed_cap.unwrap() - 80. / 3.6).abs() < 1e-6);

        // Curve-only sources ("hda_curve") apply to non-EV4 too.
        nav.get_root::<carrot_man::Builder>()?
            .set_desired_source("hda_curve");
        let non_ev4_curve = desire_input(
            false,
            car.get_root_as_reader()?,
            model.get_root_as_reader()?,
            nav.get_root_as_reader()?,
            None,
            radar.get_root_as_reader()?,
            true,
            Indicator {
                valid: true,
                ..Default::default()
            },
        )?;
        assert!(
            (non_ev4_curve.ev4.as_ref().unwrap().speed_cap.unwrap() - 80. / 3.6).abs() < 1e-6
        );
        Ok(())
    }

    #[test]
    fn non_ev4_right_oem_blindspot_blocks_automatic_right_atc_end_to_end() -> Result<(), Error> {
        use capnp::message::Builder;
        use openpilot_desire::types::Config;

        let mut model = Builder::new_default();
        let mut data = model.init_root::<model_data_v2::Builder>();
        let mut lanes = data.reborrow().init_lane_lines(4);
        for (i, y) in [-5.4, -1.8, 1.8, 5.4].into_iter().enumerate() {
            lanes.reborrow().get(i as u32).set_y(&[y; 33][..])?;
        }
        data.reborrow().set_lane_line_probs(&[1.; 4][..])?;
        let mut edges = data.reborrow().init_road_edges(2);
        edges.reborrow().get(0).set_y(&[-8.; 33][..])?;
        edges.get(1).set_y(&[8.; 33][..])?;
        data.reborrow().init_orientation_rate().init_z(33);
        let mut desires = data.init_meta().init_desire_state(8);
        desires.set(4, 0.5);

        let mut car = Builder::new_default();
        {
            let mut c = car.init_root::<car_state::Builder>();
            c.set_can_valid(true);
            c.set_v_ego(20.0);
            c.set_gear_shifter(car_state::GearShifter::Drive);
            c.set_right_lane_line(10);
            c.set_tbt_rear_inputs_available(true);
            c.set_tbt_right_rear_blocked(false);
            c.set_right_blindspot(false);
            c.set_right_blindspot_oem(true);
        }
        let mut nav = Builder::new_default();
        nav.init_root::<carrot_man::Builder>();
        let mut radar = Builder::new_default();
        radar.init_root::<radar_state::Builder>();

        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let cfg = Config {
            atc_without_bsd: true,
            ..Config::default()
        };
        helper.config = cfg.clone();

        let mut now = 10.0;
        let step = |helper: &mut DesireHelper,
                    car: &mut Builder<capnp::message::HeapAllocator>,
                    nav: &Builder<capnp::message::HeapAllocator>,
                    now: &mut f64|
         -> Result<State, Error> {
            *now += 0.05;
            car.get_root::<car_state::Builder>()?
                .set_lane_line_info_mono_time(((*now - 0.01) * 1e9) as u64);
            let input = desire_input(
                false,
                car.get_root_as_reader()?,
                model.get_root_as_reader()?,
                nav.get_root_as_reader()?,
                None,
                radar.get_root_as_reader()?,
                true,
                Indicator {
                    now: *now,
                    valid: true,
                    assistant_valid: true,
                    navigation_valid: true,
                    ..Default::default()
                },
            )?;
            helper.update(&input, || cfg.clone(), |_| None)?;
            Ok(helper.lane_change_state)
        };

        // Settle right lane geometry first.
        for _ in 0..25 {
            step(&mut helper, &mut car, &nav, &mut now)?;
        }

        // Request right ATC with rightBlindspotOem = true: must stay blocked in PreLaneChange.
        nav.get_root::<carrot_man::Builder>()?
            .set_atc_type("fork right");
        for _ in 0..15 {
            let state = step(&mut helper, &mut car, &nav, &mut now)?;
            assert_ne!(state, State::Starting);
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange);

        // Clearing rightBlindspotOem allows fresh dashes to start the automatic right ATC move.
        car.get_root::<car_state::Builder>()?
            .set_right_blindspot_oem(false);
        let mut started = false;
        for _ in 0..10 {
            if step(&mut helper, &mut car, &nav, &mut now)? == State::Starting {
                started = true;
                break;
            }
        }
        assert!(started);
        assert_eq!(helper.lane_change_direction, 2);
        Ok(())
    }

    #[test]
    fn stock_navigation_maneuver_needs_current_longitudinal_control() -> Result<(), Error> {
        use capnp::message::Builder;

        let mut model = Builder::new_default();
        let mut data = model.init_root::<model_data_v2::Builder>();
        let mut lanes = data.reborrow().init_lane_lines(4);
        for i in 0..4 {
            lanes.reborrow().get(i).set_y(&[0.; 33][..])?;
        }
        data.reborrow().set_lane_line_probs(&[1.; 4][..])?;
        let mut edges = data.reborrow().init_road_edges(2);
        edges.reborrow().get(0).set_y(&[-8.; 33][..])?;
        edges.get(1).set_y(&[8.; 33][..])?;
        data.reborrow().init_orientation_rate().init_z(33);
        data.init_meta().init_desire_state(8);
        let mut radar = Builder::new_default();
        radar.init_root::<radar_state::Builder>();
        // (requires long, man veto, indicator valid, long active, brake) -> allowed
        for (requires, veto, valid, long, brake, allowed) in [
            (false, false, false, false, true, true),
            (true, false, true, true, false, true),
            (true, false, true, false, false, false),
            (true, false, false, true, false, false),
            (true, false, true, true, true, false),
            (false, true, true, true, false, false),
        ] {
            let mut car = Builder::new_default();
            car.init_root::<car_state::Builder>().set_brake_pressed(brake);
            let mut nav = Builder::new_default();
            {
                let mut n = nav.init_root::<carrot_man::Builder>();
                n.set_atc_type("turn right");
                n.set_vehicle_navi_atc_requires_long(requires);
                n.set_vehicle_navi_atc_blocked(veto);
            }
            let input = desire_input(
                false,
                car.get_root_as_reader()?,
                model.get_root_as_reader()?,
                nav.get_root_as_reader()?,
                None,
                radar.get_root_as_reader()?,
                true,
                Indicator {
                    now: 10.,
                    valid,
                    long_active: long,
                    ..Default::default()
                },
            )?;
            assert_eq!(input.navigation.atc_blocked, !allowed);
            let expected = if allowed { "turn right" } else { "none" };
            assert_eq!(input.navigation.atc_type, expected);
        }
        Ok(())
    }
}
