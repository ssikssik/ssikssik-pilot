use crate::{
    serv::{CarrotServ, Decision},
    Error,
};
use num_traits::ToPrimitive;
use openpilot_cereal::log_capnp::{event, nav_instruction};
use openpilot_navd::geometry::Coordinate;

fn integer(value: f64) -> Result<i32, Error> {
    value
        .trunc()
        .to_i32()
        .ok_or(Error::Contract("cereal Int32 conversion"))
}
fn float(value: f64) -> Result<f32, Error> {
    value
        .to_f32()
        .ok_or(Error::Contract("cereal Float32 conversion"))
}
fn count(value: usize) -> Result<u32, Error> {
    u32::try_from(value).map_err(|_| Error::Contract("cereal list size"))
}

pub fn route(coordinates: &[Coordinate], timestamp: u64, route_id: u64) -> Result<Vec<u8>, Error> {
    let mut output = capnp::message::Builder::new_default();
    let mut event = output.init_root::<event::Builder>();
    event.set_log_mono_time(timestamp);
    event.set_valid(true);
    let mut route = event.init_nav_route();
    route.set_carrot_route_id(route_id);
    let mut list = route.init_coordinates(count(coordinates.len())?);
    for (i, coordinate) in coordinates.iter().enumerate() {
        let mut point = list.reborrow().get(count(i)?);
        point.set_latitude(float(coordinate.latitude)?);
        point.set_longitude(float(coordinate.longitude)?);
    }
    Ok(capnp::serialize::write_message_to_words(&output))
}

pub fn carrot(
    state: &CarrotServ,
    decision: &Decision,
    remote: &str,
    timestamp: u64,
    paths: &str,
) -> Result<Vec<u8>, Error> {
    if state.main_text_python_json.is_some() {
        return Err(Error::Contract("cereal main text UTF-8 encoding"));
    }
    if state.command.handler_failed || !state.command.command_text || !state.command.argument_text {
        return Err(Error::Contract("command publication text"));
    }
    let mut output = capnp::message::Builder::new_default();
    let mut event = output.init_root::<event::Builder>();
    event.set_log_mono_time(timestamp);
    event.set_valid(true);
    let mut carrot = event.init_carrot_man();
    carrot.set_active_carrot(
        i32::try_from(state.nav.active_carrot)
            .map_err(|_| Error::Contract("active carrot Int32"))?,
    );
    carrot.set_n_road_limit_speed(integer(decision.published_road_limit)?);
    carrot.set_remote(remote);
    carrot.set_x_spd_type(
        i32::try_from(state.nav.speed_type).map_err(|_| Error::Contract("speed type Int32"))?,
    );
    carrot.set_x_spd_limit(integer(state.nav.speed_limit)?);
    carrot.set_x_spd_dist(integer(state.nav.speed_distance)?);
    carrot.set_x_spd_count_down(
        i32::try_from(state.speed.left_speed_seconds)
            .map_err(|_| Error::Contract("speed countdown Int32"))?,
    );
    carrot.set_x_turn_info(
        i32::try_from(state.nav.turn_info).map_err(|_| Error::Contract("turn Int32"))?,
    );
    carrot.set_x_dist_to_turn(integer(state.nav.x_turn_distance)?);
    carrot.set_x_turn_count_down(
        i32::try_from(state.speed.left_turn_seconds)
            .map_err(|_| Error::Contract("turn countdown Int32"))?,
    );
    carrot.set_atc_type(decision.atc_type.as_str());
    carrot.set_vehicle_navi_atc_active(decision.vehicle_navi_atc_active);
    carrot.set_vehicle_navi_atc_requires_long(decision.vehicle_navi_atc_requires_long);
    carrot.set_vehicle_navi_atc_blocked(decision.vehicle_navi_atc_blocked);
    carrot.set_atc_city_curve_status(state.turn_status_reader.city_status);
    carrot.set_atc_city_radius_m(state.turn_status_reader.city_radius_m);
    carrot.set_atc_city_curve_reason(state.turn_status_reader.city_reason);
    carrot.set_atc_lane_count(decision.atc_lane_count);
    carrot.set_atc_recommended_lane_mask(decision.atc_recommended_lane_mask);
    carrot.set_v_turn_speed(integer(decision.vturn_speed)?);
    carrot.set_sz_pos_road_name(format!("{} {}", state.nav.road_name, decision.debug_text).trim());
    let main_text = state
        .vehicle_navi_guidance
        .as_ref()
        .filter(|g| g.nav_type == "notification")
        .map_or(state.nav.main_text.as_str(), |g| g.label.as_str());
    carrot.set_sz_t_b_t_main_text(main_text);
    carrot.set_desired_speed(integer(decision.desired_speed)?);
    let mut decel_candidates = carrot
        .reborrow()
        .init_deceleration_candidates(count(decision.deceleration_candidates.len())?);
    for (index, candidate) in decision.deceleration_candidates.iter().enumerate() {
        let mut item = decel_candidates.reborrow().get(count(index)?);
        item.set_source(candidate.source.as_str());
        item.set_speed_kph(float(candidate.speed_kph)?);
        item.set_target_kph(float(candidate.target_kph)?);
        item.set_distance_m(float(candidate.distance_m)?);
    }
    carrot.set_desired_source(decision.source.as_str());
    carrot.set_carrot_cmd_index(
        i32::try_from(state.command.command_index).map_err(|_| Error::Contract("command Int32"))?,
    );
    carrot.set_carrot_cmd(state.command.command.as_str());
    carrot.set_carrot_arg(state.command.argument.as_str());
    carrot.set_traffic_state(
        i32::try_from(state.traffic_state).map_err(|_| Error::Contract("traffic Int32"))?,
    );
    carrot.set_x_pos_angle(float(state.gps.bearing)?);
    carrot.set_x_pos_lat(float(state.gps.latitude)?);
    carrot.set_x_pos_lon(float(state.gps.longitude)?);
    carrot.set_x_pos_speed(float(decision.position_speed)?);
    carrot.set_position_fix_mono_time((state.gps.last_calculate * 1e9).max(0.) as u64);
    carrot.set_position_mono_time((state.gps.position_mono_time * 1e9).max(0.) as u64);
    carrot.set_position_source(state.gps.position_source);
    carrot.set_position_heading_valid(state.gps.position_heading_valid);
    carrot.set_n_go_pos_dist(integer(state.nav.goal_distance)?);
    carrot.set_n_go_pos_time(integer(state.nav.goal_time)?);
    carrot.set_sz_sdi_descr(state.sdi_description(decision).as_str());
    carrot.set_navi_paths(paths);
    carrot.set_left_sec(
        i32::try_from(state.speed.carrot_left_seconds)
            .map_err(|_| Error::Contract("left seconds Int32"))?,
    );
    carrot.set_vehicle_navi_active(decision.vehicle_display.0);
    carrot.set_vehicle_navi_speed(
        i32::try_from(decision.vehicle_display.1)
            .map_err(|_| Error::Contract("vehicle speed Int32"))?,
    );
    carrot.set_vehicle_navi_section_active(decision.vehicle_display.2);
    carrot.set_vehicle_navi_available(decision.vehicle_available);
    let selection = state.projected.as_ref().map(|p| &p.selection);
    let owner = selection.and_then(|s| s.snapshot.as_ref());
    carrot.set_navi_owner(owner.map_or("", |s| s.source.name()));
    carrot.set_external_route_active(external_route_connected(state));
    carrot.set_navi_session_id(owner.map_or("", |s| s.session_id.as_str()));
    carrot.set_navi_sequence(owner.map_or(0, |s| s.sequence));
    carrot.set_navi_owner_age_ms(
        selection
            .and_then(|s| s.owner_age_s)
            .map_or(Ok(-1), |v| integer(v * 1000.))?,
    );
    carrot.set_navi_safety_age_ms(
        selection
            .and_then(|s| s.safety_age_s)
            .map_or(Ok(-1), |v| integer(v * 1000.))?,
    );
    carrot.set_navi_lifecycle(owner.map_or("idle", |s| match s.lifecycle {
        crate::sources::Lifecycle::Idle => "idle",
        crate::sources::Lifecycle::Guiding => "guiding",
        crate::sources::Lifecycle::Stopped => "stopped",
        crate::sources::Lifecycle::Arrived => "arrived",
    }));
    carrot.set_navi_control_allowed(owner.is_some() && state.has_control);
    carrot.set_navi_safety_rejection(decision.safety_rejection.as_str());
    carrot.set_decel_provider(decision.decel_provider.as_str());
    carrot.set_decel_reason(decision.source.as_str());
    let lanes_text = format!(
        "{}{}",
        state
            .nav
            .atc_lanes
            .map_or(String::new(), |(here, before)| format!("{here},{before}")),
        state
            .nav
            .atc_lane_changes
            .map_or(String::new(), |k| format!(",t{k}"))
    );
    carrot.set_atc_lanes(lanes_text.as_str());
    carrot.set_vehicle_navi_curve_current_speed(float(decision.vehicle_curve_display.0)?);
    carrot.set_vehicle_navi_curve_is_ramp(decision.vehicle_curve_display.1);
    carrot.set_vehicle_navi_junction_type(decision.vehicle_junction_display.0);
    carrot.set_vehicle_navi_junction_side(decision.vehicle_junction_display.1);
    carrot.set_vehicle_navi_junction_distance(decision.vehicle_junction_display.2);
    Ok(capnp::serialize::write_message_to_words(&output))
}

/// carrot_serv `_external_navigation_connected`: connection freshness, not
/// active guidance.
#[cfg(test)]
fn external_navigation_connected(state: &CarrotServ) -> bool {
    state.navi_active || state.nav.active_count > 0 || state.nav.active_kisa_count > 0
}

/// carrot c5bbdfd8f `_external_route_connected`: a Carrot app owning TBT and
/// the route. Waze (KISA) supplies speed and hazards only, so Mapbox guidance
/// keeps running beside it.
pub fn external_route_connected(state: &CarrotServ) -> bool {
    state.navi_active || state.nav.active_count > 0
}

pub fn instruction(
    state: &CarrotServ,
    decision: &Decision,
    fallback: Option<nav_instruction::Reader<'_>>,
    timestamp: u64,
) -> Result<Vec<u8>, Error> {
    let mut output = capnp::message::Builder::new_default();
    let mut event = output.init_root::<event::Builder>();
    event.set_log_mono_time(timestamp);
    event.set_valid(false);
    if state.speed.external_active && state.nav.active_carrot > 1 && state.nav.active_kisa_count <= 0 {
        event.set_valid(true);
        let mut instruction = event.init_nav_instruction_carrot();
        instruction.set_distance_remaining(float(state.nav.goal_distance)?);
        instruction.set_time_remaining(float(state.nav.goal_time)?);
        instruction.set_time_remaining_typical(float(state.nav.goal_time)?);
        instruction.set_speed_limit(float(if decision.published_road_limit > 0. {
            decision.published_road_limit / 3.6
        } else {
            0.
        })?);
        instruction.set_maneuver_distance(float(state.nav.turn_distance)?);
        let secondary = if state.nav.far_direction.is_empty() {
            state.nav.near_direction.clone()
        } else {
            format!("{}[{}]", state.nav.near_direction, state.nav.far_direction)
        };
        instruction.set_maneuver_secondary_text(secondary.as_str());
        instruction.set_maneuver_primary_text(state.nav.main_text.as_str());
        let current = crate::serv::turn_mapping(state.nav.turn_type, true);
        let next = crate::serv::turn_mapping(state.nav.next_turn_type, true);
        instruction.set_maneuver_type(current.0);
        instruction.set_maneuver_modifier(current.1);
        let length = if state.nav.turn_type < 0 {
            0
        } else if state.nav.next_turn_distance >= state.nav.turn_distance {
            2
        } else {
            1
        };
        let mut maneuvers = instruction.init_all_maneuvers(length);
        if length > 0 {
            let mut item = maneuvers.reborrow().get(0);
            item.set_distance(float(state.nav.x_turn_distance)?);
            item.set_type(current.0);
            item.set_modifier(current.1);
        }
        if length > 1 {
            let mut item = maneuvers.reborrow().get(1);
            item.set_distance(float(state.nav.next_turn_distance)?);
            item.set_type(next.0);
            item.set_modifier(next.1);
        }
    } else if state.vehicle_navi_tbt_active && state.nav.turn_info > 0 {
        let (nav_type, nav_modifier) = crate::serv::vehicle_tbt::vehicle_navi_tbt_maneuver(
            state.vehicle_navi_tbt_display_type,
            state.nav.turn_info,
        );
        if nav_type != "invalid" {
            event.set_valid(true);
            let mut instruction = event.init_nav_instruction_carrot();
            instruction.set_speed_limit(float(if state.nav.road_limit > 0. {
                state.nav.road_limit / 3.6
            } else {
                0.
            })?);
            let dist = float(state.nav.x_turn_distance.max(0.))?;
            instruction.set_maneuver_distance(dist);
            instruction.set_maneuver_primary_text(state.nav.main_text.as_str());
            instruction.set_maneuver_type(nav_type);
            instruction.set_maneuver_modifier(nav_modifier);
            // An unsided fork is useful on the HUD. The model encodes a bare fork as keep-straight.
            if state.nav.turn_info == 11 {
                instruction.init_all_maneuvers(0);
            } else {
                let mut maneuvers = instruction.init_all_maneuvers(1);
                let mut item = maneuvers.reborrow().get(0);
                item.set_distance(dist);
                item.set_type(nav_type);
                item.set_modifier(nav_modifier);
            }
        } else {
            event.init_nav_instruction_carrot();
        }
    } else if let Some(guidance) = &state.vehicle_navi_guidance {
        event.set_valid(true);
        let mut instruction = event.init_nav_instruction_carrot();
        instruction.set_speed_limit(float(if state.nav.road_limit > 0. {
            state.nav.road_limit / 3.6
        } else {
            0.
        })?);
        let dist = float(guidance.distance)?;
        instruction.set_maneuver_distance(dist);
        instruction.set_maneuver_type(guidance.nav_type);
        instruction.set_maneuver_modifier(guidance.modifier);
        instruction.set_maneuver_primary_text(guidance.label.as_str());
        // Keep notifications out of the driving model's maneuver list.
        if guidance.nav_type == "notification" {
            instruction.init_all_maneuvers(0);
        } else {
            let mut maneuvers = instruction.init_all_maneuvers(1);
            let mut item = maneuvers.reborrow().get(0);
            item.set_distance(dist);
            item.set_type(guidance.nav_type);
            item.set_modifier(guidance.modifier);
        }
    } else if let Some(fallback) = fallback.filter(|_| !external_route_connected(state)) {
        // carrot_serv.py: with no Carrot route app connected, navd's (Mapbox)
        // instruction is republished, valid, so a destination set on Carrot
        // Web drives the N16 navigation inputs without a phone app. Waze's
        // road limit replaces Mapbox's while Waze is connected (c5bbdfd8f).
        event.set_valid(true);
        event.set_nav_instruction_carrot(fallback)?;
        if state.nav.active_kisa_count > 0 {
            let limit = if state.nav.road_limit > 0. {
                state.nav.road_limit / 3.6
            } else {
                0.
            };
            if let event::NavInstructionCarrot(Ok(mut instruction)) =
                event.reborrow().which().map_err(capnp::Error::from)?
            {
                instruction.set_speed_limit(float(limit)?);
            }
        }
    } else {
        event.init_nav_instruction_carrot();
    }
    Ok(capnp::serialize::write_message_to_words(&output))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serialized_route_and_clear_carry_the_selected_id() -> Result<(), Error> {
        for points in [vec![Coordinate::new(37., 127.)], vec![]] {
            let bytes = route(&points, 400, 123)?;
            let message =
                capnp::serialize::read_message(&mut bytes.as_slice(), Default::default())?;
            let event = message.get_root::<event::Reader<'_>>()?;
            assert_eq!(event.get_log_mono_time(), 400);
            let event::Which::NavRoute(selected) = event.which()? else {
                panic!("expected navRoute")
            };
            let selected = selected?;
            assert_eq!(selected.get_carrot_route_id(), 123);
            assert_eq!(selected.get_coordinates()?.len() as usize, points.len());
        }
        Ok(())
    }

    fn serv() -> CarrotServ {
        let settings = serde_json::from_value(serde_json::json!({"bump_speed":0.,"bump_time":0.,"bump_end_distance":0.,"control_end":0.,"rear_hold_distance":0.,"control_mode":0,"vehicle_can_control":0,"school_control":false,"camera_control_mode":0,"safety_factor":0.,"deceleration":0.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":0.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"en"})).unwrap();
        CarrotServ::new(settings)
    }

    /// navd's instruction stands in only while no external navigation is
    /// connected, as carrot_serv's `elif not _external_navigation_connected()`.
    #[test]
    fn navd_instruction_only_without_external_navigation() {
        let mut state = serv();
        assert!(!external_navigation_connected(&state));
        state.navi_active = true;
        assert!(external_navigation_connected(&state));
        state.navi_active = false;
        state.nav.active_count = 1;
        assert!(external_navigation_connected(&state));
        state.nav.active_count = 0;
        state.nav.active_kisa_count = 1;
        assert!(external_navigation_connected(&state));
    }

    #[test]
    fn stock_bump_curve_or_section_does_not_clobber_mapbox_instruction_fallback() -> Result<(), Error> {
        let mut fallback_msg = capnp::message::Builder::new_default();
        {
            let mut nav = fallback_msg.init_root::<nav_instruction::Builder<'_>>();
            nav.set_maneuver_primary_text("Mapbox Exit");
            nav.set_maneuver_type("turn");
            nav.set_maneuver_modifier("right");
            nav.set_maneuver_distance(120.);
            nav.set_speed_limit(22.2);
        }
        let fallback_reader = fallback_msg.get_root_as_reader::<nav_instruction::Reader<'_>>()?;
        let decision = Decision {
            desired_speed: 60.,
            source: "hda_bump".into(),
            atc_type: String::new(),
            route_speed: 0.,
            vturn_speed: 0.,
            published_road_limit: 80.,
            rear_holding: false,
            rear_remaining: 0.,
            vehicle_display: (false, 0, false),
            vehicle_available: true,
            vehicle_curve_display: (0., false),
            vehicle_junction_display: (0, 0, 0),
            safety_rejection: String::new(),
            decel_provider: String::new(),
            debug_text: String::new(),
            position_speed: 0.,
            deceleration_candidates: Vec::new(),
            vehicle_navi_atc_active: false,
            vehicle_navi_atc_requires_long: false,
            vehicle_navi_atc_blocked: false,
            atc_lane_count: 0,
            atc_recommended_lane_mask: 0,
        };

        // Stock vNAVI bump/curve/school/section sets active_carrot to 4/5/6 while
        // external_active is false; Mapbox fallback must remain intact.
        for active_carrot in [4, 5, 6] {
            let mut state = serv();
            state.speed.external_active = false;
            state.nav.active_carrot = active_carrot;
            let bytes = instruction(&state, &decision, Some(fallback_reader), 1_000)?;
            let message =
                capnp::serialize::read_message(&mut bytes.as_slice(), Default::default())?;
            let event = message.get_root::<event::Reader<'_>>()?;
            assert!(event.get_valid());
            let event::Which::NavInstructionCarrot(Ok(nav)) = event.which()? else {
                panic!("expected navInstructionCarrot");
            };
            assert_eq!(nav.get_maneuver_primary_text()?.to_str().unwrap(), "Mapbox Exit");
            assert_eq!(nav.get_maneuver_type()?.to_str().unwrap(), "turn");
            assert!((nav.get_maneuver_distance() - 120.).abs() < 1e-3);
        }

        // Once external navigation is active, external instruction takes precedence.
        let mut ext = serv();
        ext.speed.external_active = true;
        ext.nav.active_carrot = 2;
        ext.nav.main_text = "External Turn".into();
        ext.nav.turn_type = 1;
        ext.nav.turn_distance = 55.;
        ext.nav.x_turn_distance = 55.;
        let bytes = instruction(&ext, &decision, Some(fallback_reader), 2_000)?;
        let message = capnp::serialize::read_message(&mut bytes.as_slice(), Default::default())?;
        let event = message.get_root::<event::Reader<'_>>()?;
        assert!(event.get_valid());
        let event::Which::NavInstructionCarrot(Ok(nav)) = event.which()? else {
            panic!("expected navInstructionCarrot");
        };
        assert_eq!(nav.get_maneuver_primary_text()?.to_str().unwrap(), "External Turn");
        assert!((nav.get_maneuver_distance() - 55.).abs() < 1e-3);
        Ok(())
    }

    #[test]
    fn carrot_man_serializes_deceleration_candidates_for_hud() -> Result<(), Error> {
        use crate::serv::DecelerationCandidate;

        let state = serv();
        let decision = Decision {
            desired_speed: 55.,
            source: "hda_bump".into(),
            atc_type: String::new(),
            route_speed: 250.,
            vturn_speed: 250.,
            published_road_limit: 50.,
            rear_holding: false,
            rear_remaining: 0.,
            vehicle_display: (false, 0, false),
            vehicle_available: true,
            vehicle_curve_display: (0., false),
            vehicle_junction_display: (0, 0, 0),
            safety_rejection: String::new(),
            decel_provider: "hda".into(),
            debug_text: String::new(),
            position_speed: 30.,
            deceleration_candidates: vec![
                DecelerationCandidate {
                    source: "hda_bump".into(),
                    speed_kph: 32.5,
                    target_kph: 25.0,
                    distance_m: 20.0,
                },
                DecelerationCandidate {
                    source: "route".into(),
                    speed_kph: 65.0,
                    target_kph: 65.0,
                    distance_m: -1.0,
                },
            ],
            vehicle_navi_atc_active: false,
            vehicle_navi_atc_requires_long: false,
            vehicle_navi_atc_blocked: false,
            atc_lane_count: 0,
            atc_recommended_lane_mask: 0,
        };
        let bytes = carrot(&state, &decision, "", 123_456, "")?;
        let message = capnp::serialize::read_message(&mut bytes.as_slice(), Default::default())?;
        let event = message.get_root::<event::Reader<'_>>()?;
        let event::Which::CarrotMan(Ok(cm)) = event.which()? else {
            panic!("expected carrotMan");
        };
        let candidates = cm.get_deceleration_candidates()?;
        assert_eq!(candidates.len(), 2);
        let first = candidates.get(0);
        assert_eq!(first.get_source()?.to_str().unwrap(), "hda_bump");
        assert!((first.get_speed_kph() - 32.5).abs() < 1e-4);
        assert!((first.get_target_kph() - 25.0).abs() < 1e-4);
        assert!((first.get_distance_m() - 20.0).abs() < 1e-4);
        let second = candidates.get(1);
        assert_eq!(second.get_source()?.to_str().unwrap(), "route");
        assert!((second.get_distance_m() + 1.0).abs() < 1e-4);
        Ok(())
    }

    #[test]
    fn carrot_and_instruction_round_trip_stock_vnavi_and_7714_lanes() -> Result<(), Error> {
        use crate::serv::VehicleNaviGuidance;

        let mut fallback_msg = capnp::message::Builder::new_default();
        {
            let mut nav = fallback_msg.init_root::<nav_instruction::Builder<'_>>();
            nav.set_maneuver_primary_text("Mapbox Fallback");
            nav.set_maneuver_type("turn");
            nav.set_maneuver_modifier("left");
            nav.set_maneuver_distance(90.);
        }
        let fallback_reader = fallback_msg.get_root_as_reader::<nav_instruction::Reader<'_>>()?;

        let decision = Decision {
            desired_speed: 60.,
            source: "hda_atc".into(),
            atc_type: "fork right".into(),
            route_speed: 250.,
            vturn_speed: 250.,
            published_road_limit: 80.,
            rear_holding: false,
            rear_remaining: 0.,
            vehicle_display: (false, 0, false),
            vehicle_available: true,
            vehicle_curve_display: (0., false),
            vehicle_junction_display: (0, 0, 0),
            safety_rejection: String::new(),
            decel_provider: "hda".into(),
            debug_text: String::new(),
            position_speed: 60.,
            deceleration_candidates: Vec::new(),
            vehicle_navi_atc_active: true,
            vehicle_navi_atc_requires_long: true,
            vehicle_navi_atc_blocked: true,
            atc_lane_count: 4,
            atc_recommended_lane_mask: 0b1100,
        };

        // CarrotMan round-trip for vehicleNaviAtcActive, atcLaneCount, atcRecommendedLaneMask.
        let mut state = serv();
        state.nav.road_limit = 72.;
        state.turn_status_reader.city_status = 6;
        state.turn_status_reader.city_radius_m = 16.;
        let cm_bytes = carrot(&state, &decision, "", 500, "")?;
        let cm_msg = capnp::serialize::read_message(&mut cm_bytes.as_slice(), Default::default())?;
        let cm_ev = cm_msg.get_root::<event::Reader<'_>>()?;
        let event::Which::CarrotMan(Ok(cm)) = cm_ev.which()? else {
            panic!("expected carrotMan");
        };
        assert!(cm.get_vehicle_navi_atc_active());
        assert_eq!(
            (cm.get_atc_city_curve_status(), cm.get_atc_city_radius_m()),
            (6, 16.)
        );
        assert!(cm.get_vehicle_navi_atc_requires_long() && cm.get_vehicle_navi_atc_blocked());
        assert_eq!(cm.get_atc_lane_count(), 4);
        assert_eq!(cm.get_atc_recommended_lane_mask(), 0b1100);

        state.turn_status_reader.city_status = 3;
        state.turn_status_reader.city_radius_m = 0.;
        state.turn_status_reader.city_reason = 17;
        let angle_bytes = carrot(&state, &decision, "", 501, "")?;
        let angle_msg =
            capnp::serialize::read_message(&mut angle_bytes.as_slice(), Default::default())?;
        let event::Which::CarrotMan(Ok(angle)) =
            angle_msg.get_root::<event::Reader<'_>>()?.which()?
        else {
            panic!("expected carrotMan");
        };
        assert_eq!(angle.get_atc_city_curve_reason(), 17);

        // Instruction Branch 2: turn_info == 2 emits 1 maneuver; turn_info == 11 emits empty allManeuvers.
        state.vehicle_navi_tbt_active = true;
        state.vehicle_navi_tbt_display_type = 0x43;
        state.nav.turn_info = 2;
        state.nav.x_turn_distance = 45.;
        state.nav.main_text = "Right turn".into();
        let b2 = instruction(&state, &decision, Some(fallback_reader), 600)?;
        let m2 = capnp::serialize::read_message(&mut b2.as_slice(), Default::default())?;
        let e2 = m2.get_root::<event::Reader<'_>>()?;
        assert!(e2.get_valid());
        let event::Which::NavInstructionCarrot(Ok(n2)) = e2.which()? else { panic!() };
        assert_eq!(n2.get_maneuver_type()?.to_str().unwrap(), "turn");
        assert_eq!(n2.get_maneuver_modifier()?.to_str().unwrap(), "right");
        assert_eq!(n2.get_all_maneuvers()?.len(), 1);
        assert!((n2.get_speed_limit() - 20.).abs() < 1e-3);

        state.nav.turn_info = 11;
        state.vehicle_navi_tbt_display_type = 0x95;
        state.nav.main_text = "Fork".into();
        let b11 = instruction(&state, &decision, Some(fallback_reader), 700)?;
        let m11 = capnp::serialize::read_message(&mut b11.as_slice(), Default::default())?;
        let e11 = m11.get_root::<event::Reader<'_>>()?;
        assert!(e11.get_valid());
        let event::Which::NavInstructionCarrot(Ok(n11)) = e11.which()? else { panic!() };
        assert_eq!(n11.get_maneuver_type()?.to_str().unwrap(), "fork");
        assert_eq!(n11.get_maneuver_modifier()?.to_str().unwrap(), "");
        assert_eq!(n11.get_all_maneuvers()?.len(), 0);

        // Branch 2 with invalid nav_type (turn_info == 5) must NOT fall through to Mapbox fallback.
        state.nav.turn_info = 5;
        state.vehicle_navi_tbt_display_type = 0;
        let b_inv = instruction(&state, &decision, Some(fallback_reader), 800)?;
        let m_inv = capnp::serialize::read_message(&mut b_inv.as_slice(), Default::default())?;
        let e_inv = m_inv.get_root::<event::Reader<'_>>()?;
        assert!(!e_inv.get_valid());

        // Branch 3: vehicle_navi_guidance (roundabout / straight).
        state.vehicle_navi_tbt_active = false;
        state.nav.turn_info = -1;
        state.vehicle_navi_guidance = Some(VehicleNaviGuidance {
            nav_type: "roundabout",
            modifier: "right",
            distance: 15.,
            label: "Roundabout exit".into(),
        });
        let b3 = instruction(&state, &decision, Some(fallback_reader), 900)?;
        let m3 = capnp::serialize::read_message(&mut b3.as_slice(), Default::default())?;
        let e3 = m3.get_root::<event::Reader<'_>>()?;
        assert!(e3.get_valid());
        let event::Which::NavInstructionCarrot(Ok(n3)) = e3.which()? else { panic!() };
        assert_eq!(n3.get_maneuver_type()?.to_str().unwrap(), "roundabout");
        assert_eq!(n3.get_maneuver_modifier()?.to_str().unwrap(), "right");
        assert_eq!(n3.get_maneuver_primary_text()?.to_str().unwrap(), "Roundabout exit");
        assert_eq!(n3.get_all_maneuvers()?.len(), 1);
        for (modifier, label) in [
            ("sharp right", "4시 방향 우회전"),
            ("slight left", "10시 방향 좌회전"),
        ] {
            state.vehicle_navi_guidance = Some(VehicleNaviGuidance {
                nav_type: "notification",
                modifier,
                distance: 22.,
                label: label.into(),
            });
            let bytes = instruction(&state, &decision, None, 950)?;
            let msg = capnp::serialize::read_message(&mut bytes.as_slice(), Default::default())?;
            let e = msg.get_root::<event::Reader<'_>>()?;
            assert!(e.get_valid());
            let event::Which::NavInstructionCarrot(Ok(n)) = e.which()? else {
                panic!()
            };
            assert_eq!(n.get_maneuver_primary_text()?.to_str().unwrap(), label);
            assert_eq!(n.get_maneuver_type()?.to_str().unwrap(), "notification");
            assert_eq!(n.get_maneuver_modifier()?.to_str().unwrap(), modifier);
            assert_eq!(n.get_maneuver_distance(), 22.);
            assert_eq!(n.get_all_maneuvers()?.len(), 0);
            let bytes = carrot(&state, &decision, "", 950, "")?;
            let msg = capnp::serialize::read_message(&mut bytes.as_slice(), Default::default())?;
            let event::Which::CarrotMan(Ok(cm)) = msg.get_root::<event::Reader<'_>>()?.which()?
            else {
                panic!()
            };
            assert_eq!(cm.get_sz_t_b_t_main_text()?.to_str().unwrap(), label);
            assert_eq!(cm.get_x_turn_info(), -1);
        }
        Ok(())
    }
}
