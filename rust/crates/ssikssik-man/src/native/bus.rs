use crate::{
    curve::ModelPath,
    navigation::v2,
    serv::{CarState, GpsInput, InstructionInput, VehicleNaviExitPoint},
    Error,
};
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{event, nav_instruction, LaneChangeDirection, LaneChangeState},
};
use openpilot_messaging::state::State;
use openpilot_navd::geometry::Coordinate;

#[path = "bus_v2.rs"]
mod navi;

pub struct Inputs {
    pub car: Option<CarState>,
    pub selfdrive_alive: bool,
    pub distance_traveled: f64,
    pub selfdrive_active: bool,
    pub model: ModelPath,
    pub model_usable: bool,
    pub model_stamp: u64,
    pub gps: GpsInput,
    pub v2: Option<v2::Payload>,
    pub v2_alive: bool,
    pub v2_recv_time: f64,
    pub navd_route: Option<Vec<Coordinate>>,
    pub instruction: Option<InstructionInput>,
    pub x_state: i64,
    pub traffic_state: i64,
    pub network_connected: bool,
    /// preLaneChange side from modelV2.meta: 1 left, 2 right, 0 not waiting.
    pub lane_change_wait: u8,
    pub long_active_at: Option<f64>,
    pub speed_calib: crate::speed_calib::SpeedCalibInput,
}

macro_rules! topic {
    ($state:expr,$name:expr,$variant:ident) => {{
        let event::$variant(value) = $state.topic($name)?.event()?.which()? else {
            return Err(Error::Contract("cereal service union"));
        };
        value?
    }};
}

fn text(value: capnp::text::Reader<'_>) -> Result<String, Error> {
    value
        .to_str()
        .map(str::to_owned)
        .map_err(|_| Error::Contract("invalid cereal UTF-8"))
}
pub fn car(reader: car_state::Reader<'_>) -> Result<CarState, Error> {
    Ok(CarState {
        v_ego: f64::from(reader.get_v_ego()),
        a_ego: f64::from(reader.get_a_ego()),
        v_clu_ratio: f64::from(reader.get_v_clu_ratio()),
        v_ego_cluster: f64::from(reader.get_v_ego_cluster()),
        v_cruise: f64::from(reader.get_v_cruise()),
        cruise_speed: f64::from(reader.get_cruise_state()?.get_speed()),
        cruise_speed_cluster: f64::from(reader.get_cruise_state()?.get_speed_cluster()),
        log_carrot: text(reader.get_log_carrot()?)?,
        speed_limit: f64::from(reader.get_speed_limit()),
        vehicle_navi_road_limit: f64::from(reader.get_vehicle_navi_road_limit()),
        speed_limit_distance: f64::from(reader.get_speed_limit_distance()),
        speed_bump_distance: f64::from(reader.get_speed_bump_distance()),
        school_zone_active: reader.get_school_zone_active(),
        vehicle_navi_active: reader.get_vehicle_navi_active(),
        vehicle_navi_speed: f64::from(reader.get_vehicle_navi_speed()),
        vehicle_navi_section_active: reader.get_vehicle_navi_section_active(),
        vehicle_navi_available: reader.get_vehicle_navi_available(),
        vehicle_navi_curve_distance: f64::from(reader.get_vehicle_navi_curve_distance()),
        vehicle_navi_curve_speed: f64::from(reader.get_vehicle_navi_curve_speed()),
        vehicle_navi_curve_curvature: f64::from(reader.get_vehicle_navi_curve_curvature()),
        vehicle_navi_curve_route_active: reader.get_vehicle_navi_curve_route_active(),
        vehicle_navi_curve_route_state: reader.get_vehicle_navi_curve_route_state(),
        vehicle_navi_curve_target_speed: f64::from(reader.get_vehicle_navi_curve_target_speed()),
        vehicle_navi_curve_is_ramp: reader.get_vehicle_navi_curve_is_ramp(),
        navi_motorway: reader.get_navi_motorway(),
        vehicle_navi_controlled_access_road: reader.get_vehicle_navi_controlled_access_road(),
        vehicle_navi_curve_road_allowed: reader.get_vehicle_navi_curve_road_allowed(),
        vehicle_navi_junction_type: reader.get_vehicle_navi_junction_type(),
        vehicle_navi_junction_side: reader.get_vehicle_navi_junction_side(),
        vehicle_navi_junction_distance: f64::from(reader.get_vehicle_navi_junction_distance()),
        vehicle_navi_junction_lane: reader.get_vehicle_navi_junction_lane(),
        vehicle_navi_frw_info: reader.get_vehicle_navi_frw_info(),
        cruise_cancel_state: reader.get_cruise_cancel_state(),
        navi_tunnel: reader.get_navi_tunnel(),
        navi_roundabout: reader.get_navi_roundabout(),
        vehicle_navi_turn_info: reader.get_vehicle_navi_turn_info(),
        vehicle_navi_turn_distance: f64::from(reader.get_vehicle_navi_turn_distance()),
        vehicle_navi_turn_notice_distance: f64::from(
            reader.get_vehicle_navi_turn_notice_distance(),
        ),
        vehicle_navi_turn_notice_speed_valid: reader.get_vehicle_navi_turn_notice_speed_valid(),
        vehicle_navi_turn_next_distance: f64::from(reader.get_vehicle_navi_turn_next_distance()),
        vehicle_navi_turn_display_type: reader.get_vehicle_navi_turn_display_type(),
        vehicle_navi_current_lane: reader.get_vehicle_navi_current_lane(),
        vehicle_navi_lane_count: reader.get_vehicle_navi_lane_count(),
        vehicle_navi_exit_points: reader
            .get_vehicle_navi_exit_points()?
            .iter()
            .map(|p| VehicleNaviExitPoint {
                side: p.get_side(),
                distance: f64::from(p.get_distance()),
            })
            .collect(),
        vehicle_navi_turn_distance_unconfirmed: reader.get_vehicle_navi_turn_distance_unconfirmed(),
        vehicle_navi_mainline: reader.get_vehicle_navi_mainline(),
        vehicle_navi_turn_source: reader.get_vehicle_navi_turn_source(),
        vehicle_navi_isolated_right_fork: reader.get_vehicle_navi_isolated_right_fork(),
        vehicle_navi_adasis_fork_side: reader.get_vehicle_navi_adasis_fork_side(),
        vehicle_navi_adasis_fork_distance: f64::from(
            reader.get_vehicle_navi_adasis_fork_distance(),
        ),
        gear_drive: reader.get_gear_shifter().ok() == Some(car_state::GearShifter::Drive),
        engaged_at: None,
        car_state_invalid: false,
        gas_pressed: reader.get_gas_pressed(),
        brake_pressed: reader.get_brake_pressed(),
        steering_pressed: reader.get_steering_pressed(),
        steering_torque: f64::from(reader.get_steering_torque()),
        steering_angle_deg: f64::from(reader.get_steering_angle_deg()),
        can_valid: reader.get_can_valid(),
        can_timeout: reader.get_can_timeout(),
        left_blindspot: reader.get_left_blindspot(),
        right_blindspot: reader.get_right_blindspot(),
    })
}

pub fn instruction(reader: nav_instruction::Reader<'_>) -> Result<InstructionInput, Error> {
    Ok(InstructionInput {
        distance_remaining: f64::from(reader.get_distance_remaining()),
        time_remaining: f64::from(reader.get_time_remaining()),
        speed_limit: f64::from(reader.get_speed_limit()),
        maneuver_distance: f64::from(reader.get_maneuver_distance()),
        primary_text: text(reader.get_maneuver_primary_text()?)?,
        kind: text(reader.get_maneuver_type()?)?,
        modifier: text(reader.get_maneuver_modifier()?)?,
    })
}
pub fn fallback(state: &State) -> Result<Option<nav_instruction::Reader<'_>>, Error> {
    let topic = state.topic("navInstruction")?;
    if !topic.alive || !topic.valid {
        return Ok(None);
    }
    Ok(Some(topic!(state, "navInstruction", NavInstruction)))
}

pub fn read(state: &State, gps_service: &str) -> Result<Inputs, Error> {
    let car_topic = state.topic("carState")?;
    let car_reader = topic!(state, "carState", CarState);
    let mut car = if car_topic.alive {
        let mut sample = car(car_reader)?;
        sample.can_valid &= car_topic.valid;
        sample.car_state_invalid = !car_topic.valid;
        Some(sample)
    } else {
        None
    };
    let selfdrive_topic = state.topic("selfdriveState")?;
    let selfdrive_alive = selfdrive_topic.alive;
    let selfdrive = topic!(state, "selfdriveState", SelfdriveState);
    let model = topic!(state, "modelV2", ModelV2);
    let model_topic = state.topic("modelV2")?;
    let model_usable = car_topic.alive && car_topic.valid && model_topic.alive && model_topic.valid;
    let meta = model.get_meta()?;
    let lane_change_wait = if model_usable
        && meta.get_lane_change_state().ok() == Some(LaneChangeState::PreLaneChange)
    {
        match meta.get_lane_change_direction().ok() {
            Some(LaneChangeDirection::Left) => 1,
            Some(LaneChangeDirection::Right) => 2,
            _ => 0,
        }
    } else {
        0
    };
    let control_topic = state.topic("carControl")?;
    let long_active_at = (control_topic.alive
        && control_topic.valid
        && topic!(state, "carControl", CarControl).get_long_active())
    .then_some(control_topic.receive_time);
    if let Some(car) = &mut car {
        let engaged = [car_topic, selfdrive_topic, control_topic]
            .iter()
            .all(|topic| topic.alive && topic.valid)
            && (selfdrive.get_enabled()
                || topic!(state, "carControl", CarControl).get_lat_active());
        car.engaged_at = engaged.then_some(
            car_topic
                .receive_time
                .min(selfdrive_topic.receive_time)
                .min(control_topic.receive_time),
        );
    }
    let xyz = model.get_position()?;
    let model_path = ModelPath {
        x: xyz.get_x()?.iter().map(f64::from).collect(),
        y: xyz.get_y()?.iter().map(f64::from).collect(),
        z: xyz.get_z()?.iter().map(f64::from).collect(),
        velocity: model
            .get_velocity()?
            .get_x()?
            .iter()
            .map(f64::from)
            .collect(),
        yaw_rate: model
            .get_orientation_rate()?
            .get_z()?
            .iter()
            .map(f64::from)
            .collect(),
    };
    let gps_reader = if gps_service == "gpsLocationExternal" {
        topic!(state, gps_service, GpsLocationExternal)
    } else {
        topic!(state, gps_service, GpsLocation)
    };
    let gps_topic = state.topic(gps_service)?;
    let v_ned = gps_reader.get_v_n_e_d()?;
    let gps_v_ned_down = (v_ned.len() == 3).then(|| f64::from(v_ned.get(2)));
    let vehicle = car_reader.get_vehicle_gps()?;
    let gps = GpsInput {
        gps_alive: gps_topic.alive,
        gps_valid: gps_topic.valid,
        gps_received: gps_topic.receive_time,
        gps_speed: f64::from(gps_reader.get_speed()),
        car_valid: car_topic.alive && car_topic.valid,
        vehicle_valid: vehicle.get_valid(),
        vehicle_latitude: vehicle.get_latitude(),
        vehicle_longitude: vehicle.get_longitude(),
        vehicle_stamp: vehicle.get_sample_mono_time() as f64 / 1e9,
        vehicle_heading: vehicle
            .get_heading_valid()
            .then(|| f64::from(vehicle.get_heading_deg())),
        car_updated: car_topic.updated,
        control_updated: state.topic("carControl")?.updated,
        gps_updated: gps_topic.updated,
        has_fix: gps_reader.get_has_fix(),
        bearing_deg: f64::from(gps_reader.get_bearing_deg()),
        latitude: gps_reader.get_latitude(),
        longitude: gps_reader.get_longitude(),
    };
    let navi_topic = state.topic("carrotNavi")?;
    let v2_alive = navi_topic.alive && navi_topic.valid;
    let v2 = if v2_alive && navi_topic.updated {
        Some(navi::read(topic!(state, "carrotNavi", CarrotNavi))?)
    } else {
        None
    };
    let navd_topic = state.topic("navRouteNavd")?;
    let navd_route = if navd_topic.updated && !navd_topic.valid {
        Some(Vec::new())
    } else if navd_topic.updated {
        Some(
            topic!(state, "navRouteNavd", NavRouteNavd)
                .get_coordinates()?
                .iter()
                .map(|p| Coordinate::new(f64::from(p.get_latitude()), f64::from(p.get_longitude())))
                .collect(),
        )
    } else {
        None
    };
    let instruction = fallback(state)?.map(instruction).transpose()?;
    let plan_topic = state.topic("longitudinalPlan")?;
    let plan = topic!(state, "longitudinalPlan", LongitudinalPlan);
    let device_topic = state.topic("deviceState")?;
    let device = topic!(state, "deviceState", DeviceState);
    let speed_calib = crate::speed_calib::SpeedCalibInput {
        device_alive: device_topic.alive,
        device_started: device.get_started(),
        device_mono_ns: device_topic.log_mono_time,
        car_updated: car_topic.updated,
        car_mono_ns: car_topic.log_mono_time,
        v_ego: f64::from(car_reader.get_v_ego()),
        a_ego: f64::from(car_reader.get_a_ego()),
        steering_angle_deg: f64::from(car_reader.get_steering_angle_deg()),
        standstill: car_reader.get_standstill(),
        gps_updated: gps_topic.updated,
        gps_mono_ns: gps_topic.log_mono_time,
        gps_has_fix: gps_reader.get_has_fix(),
        gps_horizontal_accuracy: f64::from(gps_reader.get_horizontal_accuracy()),
        gps_speed_accuracy: f64::from(gps_reader.get_speed_accuracy()),
        gps_speed: f64::from(gps_reader.get_speed()),
        gps_v_ned_down,
    };
    Ok(Inputs {
        car,
        selfdrive_alive,
        distance_traveled: f64::from(selfdrive.get_distance_traveled()),
        selfdrive_active: selfdrive_alive && selfdrive.get_active(),
        model: model_path,
        model_usable,
        model_stamp: model_topic.log_mono_time,
        gps,
        v2,
        v2_alive,
        v2_recv_time: navi_topic.receive_time,
        navd_route,
        instruction,
        x_state: if plan_topic.alive {
            i64::from(plan.get_x_state())
        } else {
            0
        },
        traffic_state: if plan_topic.alive {
            i64::from(plan.get_traffic_state())
        } else {
            0
        },
        network_connected: device.get_network_type()?
            != openpilot_cereal::log_capnp::device_state::NetworkType::None,
        lane_change_wait,
        long_active_at,
        speed_calib,
    })
}

#[cfg(test)]
mod tests {
    use super::read;
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::{Options, State};

    #[test]
    fn projected_notice_distance_is_distinct_from_the_control_distance() {
        let mut msg = capnp::message::Builder::new_default();
        let mut cs = msg.init_root::<super::car_state::Builder>();
        cs.set_vehicle_navi_turn_info(-1);
        cs.set_vehicle_navi_turn_display_type(0x45);
        assert_eq!(
            super::car(cs.reborrow_as_reader())
                .unwrap()
                .vehicle_navi_turn_notice_distance,
            -1.
        );
        assert!(
            !super::car(cs.reborrow_as_reader())
                .unwrap()
                .vehicle_navi_turn_notice_speed_valid
        );
        for (meters, live) in [(558., false), (47., true), (0., false)] {
            cs.set_vehicle_navi_turn_notice_distance(meters);
            cs.set_vehicle_navi_turn_notice_speed_valid(live);
            let car = super::car(cs.reborrow_as_reader()).unwrap();
            assert_eq!(car.vehicle_navi_turn_notice_speed_valid, live);
            assert_eq!(car.vehicle_navi_turn_notice_distance, f64::from(meters));
            assert_eq!(
                (car.vehicle_navi_turn_info, car.vehicle_navi_turn_distance),
                (-1, 0.)
            );
        }
    }

    fn test_state() -> State {
        State::new(
            &[
                "deviceState",
                "carState",
                "controlsState",
                "radarState",
                "longitudinalPlan",
                "modelV2",
                "selfdriveState",
                "carControl",
                "navRouteNavd",
                "gpsLocation",
                "navInstruction",
                "carrotNavi",
            ],
            Options::default(),
        )
        .unwrap()
    }

    fn selfdrive_event(valid: bool, active: bool, distance_traveled: f32, mono_ns: u64) -> Vec<u8> {
        let mut msg = capnp::message::Builder::new_default();
        let mut ev = msg.init_root::<event::Builder<'_>>();
        ev.set_valid(valid);
        ev.set_log_mono_time(mono_ns);
        let mut sd = ev.init_selfdrive_state();
        sd.set_active(active);
        sd.set_distance_traveled(distance_traveled);
        capnp::serialize::write_message_to_words(&msg)
    }

    #[test]
    fn selfdrive_state_gates_on_alive_even_when_valid_is_false() {
        let mut state = test_state();
        state.update(100.0, &[]).unwrap();
        let initial = read(&state, "gpsLocation").unwrap();
        assert!(!initial.selfdrive_alive);
        assert!(!initial.selfdrive_active);

        let bytes = selfdrive_event(false, true, 42.5, 100_100_000_000);
        state.update(100.1, &[bytes]).unwrap();
        let topic = state.topic("selfdriveState").unwrap();
        assert!(topic.alive);
        assert!(!topic.valid);

        let inputs = read(&state, "gpsLocation").unwrap();
        assert!(inputs.selfdrive_alive);
        assert!(inputs.selfdrive_active);
        assert!((inputs.distance_traveled - 42.5).abs() < 1e-6);

        state.update(110.0, &[]).unwrap();
        let stale = read(&state, "gpsLocation").unwrap();
        assert!(!stale.selfdrive_alive);
        assert!(!stale.selfdrive_active);
    }
}
