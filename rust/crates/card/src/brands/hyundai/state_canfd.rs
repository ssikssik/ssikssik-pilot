use super::{
    flags as f,
    parser_inputs::Channel,
    state::State,
    state_fields::{self, float32, int16},
    wire::get,
    Error,
};
use num_traits::ToPrimitive;
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};

pub(super) fn pt(state: &mut State, input: (&str, &str), now: u64) -> Result<f64, Error> {
    state.inputs.signal(Channel::Pt, input.0, input.1, now)
}

pub fn update(state: &mut State, mut ret: car_state::Builder<'_>, now: u64) -> Result<(), Error> {
    if state.config.candidate == "GENESIS_GV80" {
        state.spas2 = state.inputs.values(Channel::Pt, "SPAS2").ok();
    }
    let flags = state.config.flags;
    let observation = state.steering_touch.update_parser(&mut state.inputs.pt)?;
    let mut touch = ret.reborrow().init_steering_touch();
    if let Some(observation) = observation {
        touch.set_available(observation.available);
        touch.set_valid(observation.valid);
        touch.set_touched(observation.touched);
        touch.set_sample_mono_time(observation.sample_mono_time);
        touch.set_raw_status(observation.raw_status);
        touch.set_raw_touch1(observation.raw_touch1);
        touch.set_raw_touch2(observation.raw_touch2);
    }

    let brake = super::fd_powertrain::update(state, ret.reborrow(), now)?;
    state_fields::wheels(
        state,
        ret.reborrow(),
        (
            "WHEEL_SPEEDS",
            [
                "WHEEL_SPEED_1",
                "WHEEL_SPEED_2",
                "WHEEL_SPEED_3",
                "WHEEL_SPEED_4",
            ],
        ),
        now,
    )?;
    // carrot 51058773: optional fresh observations share one clock.
    let latest = state
        .inputs
        .pt
        .last_update
        .max(state.inputs.cam.last_update);
    if state.config.candidate == "KIA_EV4" {
        if let Some(mode) = super::canfd_signals::ev4_drive_mode(&state.inputs, latest) {
            ret.set_vehicle_drive_mode(mode);
            ret.set_vehicle_drive_mode_fresh(true);
        }
        let ev4_now = latest.max(
            state
                .inputs
                .alt
                .as_ref()
                .map_or(0, |alt| alt.last_update),
        );
        ret.set_esp_disabled(state.ev4_driving.esp_disabled(ev4_now));
        let epb =
            ret.reborrow_as_reader().get_parking_brake() || state.ev4_driving.epb_engaged(ev4_now);
        ret.set_parking_brake(epb);
        let v_ego_raw = f64::from(ret.reborrow_as_reader().get_v_ego_raw());
        let snapshot = state.ev4_driving.snapshot(ev4_now, v_ego_raw);
        publish_ev4_driving(&snapshot, ret.reborrow());
    }
    let lamp_412 = super::canfd_signals::fresh_values(
        &state.inputs,
        Channel::Pt,
        "BRAKE_LIGHT_412",
        8,
        latest,
        300_000_000,
    )?
    .is_some_and(|lamp| lamp.get("STOP_LAMP") == Some(&1.));
    ret.set_brake_lights(
        brake
            || pt(state, ("TCS", "BrakeLight"), now)? == 1.
            || lamp_412
            || ret.reborrow_as_reader().get_a_ego() < -0.5,
    );
    if let Some(imu) = super::canfd_signals::fresh_values(
        &state.inputs,
        Channel::Pt,
        "IMU_01_10MS",
        32,
        latest,
        150_000_000,
    )? {
        if let Some(yaw) = imu.get("IMU_YawRtVal") {
            ret.set_yaw_rate(float32(yaw.to_radians())?);
        }
    }
    let angle = if flags & f::ANGLE_CONTROL != 0 {
        pt(state, ("MDPS", "STEERING_ANGLE_2"), now)?
    } else {
        pt(state, ("STEERING_SENSORS", "STEERING_ANGLE"), now)?
    };
    ret.set_steering_angle_deg(float32(-angle)?);
    // 0x125 carries an unsigned magnitude on this shared layout; its direction
    // comes from the same sensor, angle-control cars included (carrot 51058773).
    let mut rate_sign = std::mem::take(&mut state.steering_rate_sign);
    let rate = super::canfd_signals::steering_rate(&mut state.inputs, &mut rate_sign, now, latest);
    state.steering_rate_sign = rate_sign;
    ret.set_steering_rate_deg(float32(rate?)?);
    let previous_trailer = state.trailer_connected;
    let trailer = state
        .inputs
        .captured("trailer_status")?
        .is_some_and(|data| {
            data.get("TRAILER_CONNECTED")
                .is_some_and(|value| *value != 0.)
        });
    if trailer {
        state.trailer_count = 0;
        state.trailer_connected = true;
    } else if state.trailer_connected {
        state.trailer_count += 1;
        if state.trailer_count > 500 {
            state.trailer_connected = false;
        }
    } else {
        state.trailer_count = 0;
    }
    ret.set_trailer_connected(state.trailer_connected);
    if state.trailer_connected != previous_trailer {
        state.inputs.diagnostics.prints.push(format!(
            "[TRAILER_DEBUG] connected={} timeout={}",
            if state.trailer_connected {
                "True"
            } else {
                "False"
            },
            state.trailer_count
        ));
    }
    ret.set_steering_torque(float32(pt(state, ("MDPS", "STEERING_COL_TORQUE"), now)?)?);
    ret.set_steering_torque_eps(float32(pt(state, ("MDPS", "STEERING_OUT_TORQUE"), now)?)?);
    let pressed =
        f64::from(ret.reborrow_as_reader().get_steering_torque()).abs() > state.limits.threshold;
    ret.set_steering_pressed(state.steering_pressed.update(pressed, 5));
    ret.set_steer_fault_temporary(
        pt(state, ("MDPS", "LKA_FAULT"), now)? != 0.
            || pt(state, ("MDPS", "LFA2_FAULT"), now)? != 0.,
    );
    let stalk_sample = match state.inputs.captured("blinker_stalks")? {
        Some(data) => Some([
            get(&data, "LEFT_BLINKER")? != 0.,
            get(&data, "RIGHT_BLINKER")? != 0.,
            get(&data, "LEFT_BLINKER_TAP")? != 0.,
            get(&data, "RIGHT_BLINKER_TAP")? != 0.,
        ]),
        None => None,
    };
    let [lever, left_count, right_count] = state.stalks.update(stalk_sample);
    ret.set_blinker_lever(lever);
    ret.set_left_blinker_stalk_count(left_count);
    ret.set_right_blinker_stalk_count(right_count);
    let blink = match state.inputs.captured("blinkers")? {
        Some(data) => Some(("BLINKERS", data)),
        None => state
            .inputs
            .captured("blinkers_alt")?
            .map(|data| ("BLINKERS_ALT", data)),
    };
    if let Some((lamps_msg, data)) = blink {
        let lamps = [
            get(&data, "LEFT_LAMP")? != 0. || get(&data, "LEFT_LAMP_ALT")? != 0.,
            get(&data, "RIGHT_LAMP")? != 0. || get(&data, "RIGHT_LAMP_ALT")? != 0.,
        ];
        let blink = state.blinkers.lamp(50, lamps[0], lamps[1]);
        ret.set_left_blinker(blink[0]);
        ret.set_right_blinker(blink[1]);
        ret.set_blinker_lamp(if lamps[0] {
            1
        } else if lamps[1] {
            2
        } else {
            0
        });
        if state.config.candidate == "KIA_EV4" && stalk_sample.is_some() {
            ret.set_city_signal_inputs_valid(city_signal_inputs_valid(
                lever,
                lamps,
                state.inputs.pt.last_update,
                state.inputs.stamp(Channel::Pt, "BLINKER_STALKS"),
                state.inputs.stamp(Channel::Pt, lamps_msg),
            ));
        }
    }
    // carrot 51058773: an admitted front-corner BSD adds to either rear side.
    let front = super::canfd_signals::front_bsd(&state.inputs, latest)?;
    let extended_bsm = openpilot_drive_profiles::drive_profile(&state.config.candidate).lane_clear_s > 0.;
    if state.config.bsm {
        if state.bsm_channel.is_none() {
            if state.inputs.pt.seen_addresses.contains(&442) {
                state.bsm_channel = Some(Channel::Pt);
                state
                    .inputs
                    .diagnostics
                    .prints
                    .push("######## BSM in ECAN".into());
            } else if state.inputs.cam.seen_addresses.contains(&442) {
                state.bsm_channel = Some(Channel::Cam);
                state
                    .inputs
                    .diagnostics
                    .prints
                    .push("######## BSM in CAM".into());
            }
        }
        if let Some(channel) = state.bsm_channel {
            let mut left =
                state
                    .inputs
                    .signal(channel, "BLINDSPOTS_REAR_CORNERS", "FL_INDICATOR", now)?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_LEFT_TWO",
                        now,
                    )?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_LEFT_FOUR",
                        now,
                    )?;
            let mut right =
                state
                    .inputs
                    .signal(channel, "BLINDSPOTS_REAR_CORNERS", "FR_INDICATOR", now)?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_RIGHT_TWO",
                        now,
                    )?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_RIGHT_FOUR",
                        now,
                    )?;
            if extended_bsm {
                left += state.inputs.signal(
                    channel,
                    "BLINDSPOTS_REAR_CORNERS",
                    "INDICATOR_LEFT_THREE",
                    now,
                )? + state.inputs.signal(
                    channel,
                    "BLINDSPOTS_REAR_CORNERS",
                    "WARNING_LEFT_STAGE2",
                    now,
                )?;
                right += state.inputs.signal(
                    channel,
                    "BLINDSPOTS_REAR_CORNERS",
                    "INDICATOR_RIGHT_THREE",
                    now,
                )? + state.inputs.signal(
                    channel,
                    "BLINDSPOTS_REAR_CORNERS",
                    "WARNING_RIGHT_STAGE2",
                    now,
                )?;
            }
            // carrot rear_gap.tbt_bsd_inputs: fresh OEM right BSD only, for the
            // optional TBT physical-indicator trigger.
            let available = state.inputs.message_fresh(
                channel,
                "BLINDSPOTS_REAR_CORNERS",
                24,
                latest,
                150_000_000,
            );
            // Lazy registration starts with zeroes, not a confirmed clear lane.
            ret.set_left_blindspot(!available || left > 0.);
            ret.set_right_blindspot(!available || right > 0.);
            let front_right = front.is_some_and(|front| front[1]);
            ret.set_tbt_rear_inputs_available(available);
            ret.set_tbt_right_rear_blocked(!available || right != 0. || front_right);
        }
    }
    if state.config.bsm {
        if let Some([left, right]) = front {
            let reader = ret.reborrow_as_reader();
            let (rear_left, rear_right) =
                (reader.get_left_blindspot(), reader.get_right_blindspot());
            ret.set_left_blindspot(rear_left || left);
            ret.set_right_blindspot(rear_right || right);
        }
        if let Some(adrv) = state.inputs.captured("adrv_0x161")? {
            apply_bca_blindspot(&adrv, ret.reborrow());
        }
        if extended_bsm {
            let reader = ret.reborrow_as_reader();
            let (left, right) = (reader.get_left_blindspot(), reader.get_right_blindspot());
            let rear_blocked = reader.get_tbt_right_rear_blocked() || right;
            ret.set_tbt_right_rear_blocked(rear_blocked);
            ret.set_left_blindspot_oem(left);
            ret.set_right_blindspot_oem(right);
        }
    }
    let previous_main = super::fd_buttons::main(state, now)?;
    super::fd_cruise::update(state, ret.reborrow(), now)?;
    super::fd_corner::update(state, ret.reborrow())?;
    if let Some((parser, radar)) = &mut state.gv80_radar {
        radar.update(parser, ret.reborrow(), latest);
        let reader = ret.reborrow_as_reader();
        let available = reader.get_rear_gap_check_required()
            && reader.get_tbt_rear_inputs_available()
            && state.inputs.message_fresh(Channel::Cam, "LFAHDA_CLUSTER", 16, latest, 150_000_000)
            && state.inputs.message_fresh(Channel::Cam, "ADRV_0x1ea", 32, latest, 150_000_000);
        let blind = [reader.get_left_blindspot(), reader.get_right_blindspot()];
        ret.set_ev4_rear_object_clear(radar.clearance_mask(latest, available, blind));
    }
    let mut camera = false;
    if let Some(data) = state.inputs.captured("hda_info_4a3")? {
        let mut limit = get(&data, "SPEED_LIMIT")?;
        if !state.metric {
            limit *= 1.609344;
        }
        ret.set_speed_limit(float32(if limit < 255. { limit } else { 0. })?);
        camera = get(&data, "MapSource")?.trunc() == 2.;
        if state.time_zone.is_none() {
            let zone = super::local_time::country_zone(
                get(&data, "CountryCode")?.to_i32().ok_or(Error::Numeric)?,
            );
            state.time_zone = Some(zone);
            state.zone = Some(super::local_time::Zone::load(zone)?);
        }
    }
    if state.navigation.wrapped {
        let data = super::state_navigation::data(state)?;
        camera = state.navigation.pv5_camera_warning(&data.input())?;
    } else if let Some(status_limit) = gv80_pe_status_speed_limit_fallback(
        &state.config.candidate,
        state.metric,
        ret.reborrow_as_reader().get_speed_limit(),
        &state.inputs,
    ) {
        ret.set_speed_limit(status_limit);
    }
    let step = if state.capabilities.gear {
        pt(state, ("GEAR", "GEAR_STEP"), now)?
    } else {
        0.
    };
    ret.set_gear_step(int16(step)?);
    if (1..=8).contains(&ret.reborrow_as_reader().get_gear_step())
        && ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Unknown
    {
        ret.set_gear_shifter(GearShifter::Drive);
    }
    if state.capabilities.alt_gear {
        let step = int16(pt(state, ("GEAR_ALT", "GEAR_STEP"), now)?)?;
        // carrot 51058773 / #627: GV80 and GV80 PE GEAR_ALT hold a step only while in Drive.
        let drive = ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Drive;
        ret.set_gear_step(mask_alt_gear_step(&state.config.candidate, drive, step));
    }
    if state.config.candidate == "KIA_EV4" {
        ret.set_gear_step(state.ev4_vgear_step);
    }
    let lanes = state
        .inputs
        .captured("cam_0x2a4")?
        .or(state.inputs.captured("cam_0x362")?);
    // carrot lane_line_time: the exact cached OEM lane description's time.
    ret.set_lane_line_info_mono_time(if state.inputs.captured("cam_0x2a4")?.is_some() {
        state.inputs.captured_stamp("cam_0x2a4")
    } else if lanes.is_some() {
        state.inputs.captured_stamp("cam_0x362")
    } else {
        0
    });
    if let Some(data) = lanes {
        ret.set_left_lane_line(int16(
            get(&data, "LEFT_LANE_COLOR")? * 10. + get(&data, "LEFT_LANE_TYPE")?,
        )?);
        ret.set_right_lane_line(int16(
            get(&data, "RIGHT_LANE_COLOR")? * 10. + get(&data, "RIGHT_LANE_TYPE")?,
        )?);
    }
    if flags & f::EV != 0 {
        if let Some(data) = state.inputs.captured("manual_speed_limit_assist")? {
            ret.reborrow()
                .get_cruise_state()?
                .set_non_adaptive(get(&data, "MSLA_ENABLED")? == 1.);
        }
    }
    if state.capabilities.local_time {
        if let Some(zone) = &state.zone {
            state
                .inputs
                .signal(Channel::Pt, "LOCAL_TIME", "YEAR", now)?;
            if let Some(value) = super::local_time::timestamp(
                zone,
                &state.inputs.values(Channel::Pt, "LOCAL_TIME")?,
            )? {
                ret.set_datetime(value);
            }
        }
    }
    ret.set_acc_faulted(pt(state, ("TCS", "ACCEnable"), now)? != 0.);
    let speed = pt(state, ("CRUISE_BUTTONS_ALT", "CLU_SPEED"), now)? / 3.6;
    state_fields::cluster_speed(state, ret.reborrow(), speed)?;
    let events = super::fd_buttons::events(state, previous_main, now)?;
    // Use the same held-paddle window as SCC. The planner must see Off while
    // moving under regen, but standstill follows the normal stop/start path.
    let stopped = ret.reborrow().get_standstill();
    ret.set_paddle_pause(paddle_pause(flags, state.paddle_hold, stopped));
    let accel_rising = events
        .iter()
        .any(|(pressed, kind)| *pressed && *kind == car_state::button_event::Type::AccelCruise);
    super::state_navigation::update(state, ret.reborrow(), camera, true, accel_rising)?;
    let events = state
        .navigation_policy
        .filter_buttons(events, state.navigation_long_press);
    state_fields::button_list(ret, &events)
}

fn publish_ev4_driving(
    out: &openpilot_can::ev4_driving::Ev4DrivingOutput,
    mut ret: car_state::Builder<'_>,
) {
    if let Some(fg) = out.fuel_gauge {
        ret.set_fuel_gauge(fg);
    }
    if out.charging {
        ret.set_charging(true);
    }
    if let Some(g) = out.lane_geometry {
        let mut geom = ret.reborrow().init_stock_lane_geometry();
        geom.set_received_mono_time(g.received_mono_time);
        if g.left_valid {
            geom.set_left_valid(true);
            geom.set_left_quality(g.left_quality);
            geom.set_left_position_m(g.left_position_m);
            geom.set_left_shape_valid(g.left_shape_valid);
            geom.set_left_heading_rad(g.left_heading_rad);
            geom.set_left_curvature_inv_m(g.left_curvature_inv_m);
        }
        if g.right_valid {
            geom.set_right_valid(true);
            geom.set_right_quality(g.right_quality);
            geom.set_right_position_m(g.right_position_m);
            geom.set_right_shape_valid(g.right_shape_valid);
            geom.set_right_heading_rad(g.right_heading_rad);
            geom.set_right_curvature_inv_m(g.right_curvature_inv_m);
        }
    }
    let src = &out.telemetry;
    let mut t = ret.reborrow().init_ev4_telemetry();
    t.set_display_soc_valid(src.display_soc_valid);
    t.set_display_soc_pct(src.display_soc_pct);
    t.set_bms_soc_valid(src.bms_soc_valid);
    t.set_bms_soc_pct(src.bms_soc_pct);
    t.set_pack_voltage_valid(src.pack_voltage_valid);
    t.set_pack_voltage_v(src.pack_voltage_v);
    t.set_pack_current_valid(src.pack_current_valid);
    t.set_pack_current_a(src.pack_current_a);
    t.set_pack_power_valid(src.pack_power_valid);
    t.set_pack_power_kw(src.pack_power_kw);
    t.set_battery_temp_valid(src.battery_temp_valid);
    t.set_battery_temp_min_c(src.battery_temp_min_c);
    t.set_battery_temp_max_c(src.battery_temp_max_c);
    t.set_cell_voltage_valid(src.cell_voltage_valid);
    t.set_cell_voltage_min_v(src.cell_voltage_min_v);
    t.set_cell_voltage_max_v(src.cell_voltage_max_v);
    t.set_pack_throughput_valid(src.pack_throughput_valid);
    t.set_pack_throughput_kwh(src.pack_throughput_kwh);
    t.set_dte_range_valid(src.dte_range_valid);
    t.set_dte_range_km(src.dte_range_km);
    t.set_consumption_valid(src.consumption_valid);
    t.set_consumption_kwh_per100km(src.consumption_kwh_per100km);
    t.set_consumption_clipped(src.consumption_clipped);
    t.set_efficiency_valid(src.efficiency_valid);
    t.set_efficiency_km_per_kwh(src.efficiency_km_per_kwh);
    t.set_efficiency_clipped(src.efficiency_clipped);
    t.set_power_indicator_mode(src.power_indicator_mode);
    t.set_cluster_overspeed_active(src.cluster_overspeed_active);
    t.set_illumination_valid(src.illumination_valid);
    t.set_illumination_level_raw(src.illumination_level_raw);
    t.set_outdoor_temp_valid(src.outdoor_temp_valid);
    t.set_outdoor_temp_c(src.outdoor_temp_c);
    t.set_low_voltage_valid(src.low_voltage_valid);
    t.set_low_voltage_v(src.low_voltage_v);
    t.set_charge_phase(src.charge_phase);
    t.set_charging_state(src.charging_state);
    t.set_charging_metrics_valid(src.charging_metrics_valid);
    t.set_charging_voltage_v(src.charging_voltage_v);
    t.set_charging_current_a(src.charging_current_a);
    t.set_charging_power_kw(src.charging_power_kw);
    t.set_charging_current_limit_a(src.charging_current_limit_a);
    t.set_charge_time_remaining_valid(src.charge_time_remaining_valid);
    t.set_charge_time_remaining_min(src.charge_time_remaining_min);
    t.set_virtual_gear(src.virtual_gear);
    t.set_shift_position_valid(src.shift_position_valid);
    t.set_shift_position(src.shift_position);
    t.set_motor_torque_valid(src.motor_torque_valid);
    t.set_motor_front_torque_est_nm(src.motor_front_torque_est_nm);
    t.set_motor_rear_torque_est_nm(src.motor_rear_torque_est_nm);
    t.set_powertrain_rpm(src.powertrain_rpm);
    t.set_imu_aux_valid(src.imu_aux_valid);
    t.set_roll_rate_deg_s(src.roll_rate_deg_s);
    t.set_vertical_accel_g(src.vertical_accel_g);
    t.set_epb_state_valid(src.epb_state_valid);
    t.set_epb_state(src.epb_state);
    t.set_map_road_valid(src.map_road_valid);
    t.set_map_functional_road_class(src.map_functional_road_class);
    t.set_map_form_of_way(src.map_form_of_way);
    t.set_map_speed_limit_kph(src.map_speed_limit_kph);
    t.set_left_lane_range_valid(src.left_lane_range_valid);
    t.set_left_lane_start_m(src.left_lane_start_m);
    t.set_left_lane_end_m(src.left_lane_end_m);
    t.set_right_lane_range_valid(src.right_lane_range_valid);
    t.set_right_lane_start_m(src.right_lane_start_m);
    t.set_right_lane_end_m(src.right_lane_end_m);
    t.set_left_boundary_valid(src.left_boundary_valid);
    t.set_left_boundary_offset_m(src.left_boundary_offset_m);
    t.set_right_boundary_valid(src.right_boundary_valid);
    t.set_right_boundary_offset_m(src.right_boundary_offset_m);
    t.set_left_road_edge_valid(src.left_road_edge_valid);
    t.set_left_road_edge_offset_m(src.left_road_edge_offset_m);
    t.set_left_road_edge_end_m(src.left_road_edge_end_m);
    t.set_right_road_edge_valid(src.right_road_edge_valid);
    t.set_right_road_edge_offset_m(src.right_road_edge_offset_m);
    t.set_right_road_edge_end_m(src.right_road_edge_end_m);
}

fn mask_alt_gear_step(candidate: &str, drive: bool, step: i16) -> i16 {
    if matches!(candidate, "GENESIS_GV80" | "GENESIS_GV80_PE") && !(drive && (1..=8).contains(&step))
    {
        0
    } else {
        step
    }
}

fn gv80_pe_status_speed_limit_fallback(
    candidate: &str,
    metric: bool,
    current_speed_limit: f32,
    inputs: &super::parser_inputs::Inputs,
) -> Option<f32> {
    if candidate != "GENESIS_GV80_PE"
        || !metric
        || current_speed_limit != 0.
        || !inputs.message_fresh(
            Channel::Alt,
            "CANFD_NAVI_STATUS_380",
            24,
            inputs.pt.last_update,
            1_000_000_000,
        )
    {
        return None;
    }
    // A-CAN 0x380/24B byte 12 carries cluster speed limit (km/h) as fallback when 0x4A3 reports 0.
    let status_limit = inputs
        .alt
        .as_ref()
        .and_then(|alt| alt.raw.get(&0x380))
        .and_then(|raw| raw.get(12))
        .copied()?;
    (1..255).contains(&status_limit).then(|| f32::from(status_limit))
}

fn paddle_pause(flags: u32, held: u8, stopped: bool) -> bool {
    flags & f::CAMERA_SCC != 0 && held > 0 && !stopped
}

fn city_signal_inputs_valid(
    lever: u8,
    lamps: [bool; 2],
    now: u64,
    stalk_ts: u64,
    lamp_ts: u64,
) -> bool {
    lever == 0
        && !(lamps[0] && lamps[1])
        && [stalk_ts, lamp_ts]
            .into_iter()
            .all(|ts| ts > 0 && now.checked_sub(ts).is_some_and(|age| age < 150_000_000))
}

fn apply_bca_blindspot(adrv: &super::wire::Values, mut ret: car_state::Builder<'_>) {
    let bca_left = adrv.get("BCA_LEFT").is_some_and(|v| *v > 0.);
    let bca_right = adrv.get("BCA_RIGHT").is_some_and(|v| *v > 0.);
    let reader = ret.reborrow_as_reader();
    let left = reader.get_left_blindspot() || bca_left;
    let right = reader.get_right_blindspot() || bca_right;
    let tbt_available = reader.get_tbt_rear_inputs_available();
    let tbt_blocked = reader.get_tbt_right_rear_blocked();
    ret.set_left_blindspot(left);
    ret.set_right_blindspot(right);
    if tbt_available && bca_right {
        ret.set_tbt_right_rear_blocked(tbt_blocked || bca_right);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::wire::values;
    use capnp::message::Builder;

    #[test]
    fn paddle_pause_is_only_for_moving_camera_scc_during_hold() {
        for held in [0, 1, 30] {
            assert_eq!(paddle_pause(f::CAMERA_SCC, held, false), held != 0);
            assert!(!paddle_pause(f::CAMERA_SCC, held, true));
            assert!(!paddle_pause(0, held, false));
        }
    }

    #[test]
    fn ev4_city_signal_inputs_valid_checks_lever_hazards_and_freshness() {
        let now = 1_000_000_000;
        assert!(city_signal_inputs_valid(
            0,
            [false, false],
            now,
            now - 149_999_999,
            now
        ));
        assert!(city_signal_inputs_valid(0, [true, false], now, now, now));
        assert!(!city_signal_inputs_valid(1, [false, false], now, now, now));
        assert!(!city_signal_inputs_valid(2, [false, false], now, now, now));
        assert!(!city_signal_inputs_valid(0, [true, true], now, now, now));
        assert!(!city_signal_inputs_valid(
            0,
            [false, false],
            now,
            now - 150_000_000,
            now
        ));
        assert!(!city_signal_inputs_valid(0, [false, false], now, 0, now));
        assert!(!city_signal_inputs_valid(
            0,
            [false, false],
            now,
            now,
            now + 1
        ));
    }

    #[test]
    fn adrv_0x161_bca_ors_into_blindspot_and_tbt_right_rear_blocked() {
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_tbt_rear_inputs_available(true);
        ret.set_tbt_right_rear_blocked(false);
        let adrv = values(&[("BCA_LEFT", 1.), ("BCA_RIGHT", 2.)]);
        apply_bca_blindspot(&adrv, ret.reborrow());
        let r = ret.reborrow_as_reader();
        assert!(r.get_left_blindspot());
        assert!(r.get_right_blindspot());
        assert!(r.get_tbt_right_rear_blocked());

        // When TBT rear inputs are unavailable, keep tbt_right_rear_blocked untouched
        // (and when BCA_RIGHT == 0, don't block an already-clear TBT rear flag).
        let mut msg2 = Builder::new_default();
        let mut ret2 = msg2.init_root::<car_state::Builder>();
        ret2.set_tbt_rear_inputs_available(true);
        ret2.set_tbt_right_rear_blocked(false);
        let left_only = values(&[("BCA_LEFT", 1.), ("BCA_RIGHT", 0.)]);
        apply_bca_blindspot(&left_only, ret2.reborrow());
        let r2 = ret2.into_reader();
        assert!(r2.get_left_blindspot());
        assert!(!r2.get_right_blindspot());
        assert!(!r2.get_tbt_right_rear_blocked());
    }

    #[test]
    fn gv80_and_gv80_pe_mask_alt_gear_step_outside_drive() {
        for candidate in ["GENESIS_GV80", "GENESIS_GV80_PE"] {
            assert_eq!(mask_alt_gear_step(candidate, true, 5), 5);
            assert_eq!(mask_alt_gear_step(candidate, false, 5), 0);
            assert_eq!(mask_alt_gear_step(candidate, true, 0), 0);
            assert_eq!(mask_alt_gear_step(candidate, true, 9), 0);
        }
        assert_eq!(mask_alt_gear_step("KIA_EV4", false, 5), 5);
    }

    #[test]
    fn gv80_pe_status_380_speed_limit_fallback_requires_fresh_metric_and_zero_4a3() {
        use crate::brands::hyundai::{bus::CanBus, config::CarConfig, parser_inputs::Inputs};
        use openpilot_can::{Frame, Packet};
        use std::path::Path;

        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "GENESIS_GV80_PE".into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.955,
            steer_ratio: 14.5,
            bus: CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            kick: false,
            kick_no_lever: false,
            kick_alt_stalk: false,
            kick_no_stock: false,
            classic_cgw: false,
        };
        let mut inputs = Inputs::new(&path, &cfg, 0).unwrap();
        let mut raw = vec![0u8; 24];
        raw[12] = 80;
        inputs
            .update(&[Packet {
                mono_time: 1_000_000_000,
                frames: vec![Frame {
                    address: 0x380,
                    bus: 1,
                    data: raw,
                }],
            }])
            .unwrap();
        inputs.pt.last_update = 1_500_000_000;
        assert_eq!(
            gv80_pe_status_speed_limit_fallback("GENESIS_GV80_PE", true, 0., &inputs),
            Some(80.)
        );
        // Existing non-zero 0x4A3 speedLimit or non-metric or other platform does not override.
        assert_eq!(
            gv80_pe_status_speed_limit_fallback("GENESIS_GV80_PE", true, 60., &inputs),
            None
        );
        assert_eq!(
            gv80_pe_status_speed_limit_fallback("GENESIS_GV80_PE", false, 0., &inputs),
            None
        );
        assert_eq!(
            gv80_pe_status_speed_limit_fallback("GENESIS_GV80", true, 0., &inputs),
            None
        );
        // Stale (>1 s) 0x380 is rejected.
        inputs.pt.last_update = 2_000_000_001;
        assert_eq!(
            gv80_pe_status_speed_limit_fallback("GENESIS_GV80_PE", true, 0., &inputs),
            None
        );
    }

    #[test]
    fn ev4_0x1ba_decodes_2bit_three_four_and_directional_stage2_warnings() {
        use crate::brands::hyundai::{bus::CanBus, config::CarConfig, parser_inputs::Inputs};
        use openpilot_can::{Frame, Packet};
        use std::path::Path;

        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "KIA_EV4".into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.82,
            steer_ratio: 14.5,
            bus: CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            kick: false,
            kick_no_lever: false,
            kick_alt_stalk: false,
            kick_no_stock: false,
            classic_cgw: false,
        };
        let mut inputs = Inputs::new(&path, &cfg, 0).unwrap();
        let make_frame = |b3: u8, b4: u8, b16: u8, b17: u8, counter: u8| {
            let mut raw = vec![0u8; 24];
            raw[2] = counter;
            raw[3] = b3;
            raw[4] = b4;
            raw[8] = 0x03;
            raw[16] = b16;
            raw[17] = b17;
            raw[23] = 0x0f;
            let mut crc: u16 = 0;
            for byte in raw
                .iter()
                .skip(2)
                .copied()
                .chain(0x1bau32.to_le_bytes().into_iter().take(2))
            {
                crc ^= u16::from(byte) << 8;
                for _ in 0..8 {
                    crc = crc.wrapping_shl(1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
                }
            }
            crc ^= 0x819d;
            raw[0] = (crc & 0xff) as u8;
            raw[1] = (crc >> 8) as u8;
            Frame {
                address: 0x1ba,
                bus: 2,
                data: raw,
            }
        };
        // Register BLINDSPOTS_REAR_CORNERS before the first frame (lazy subscription).
        let _ = inputs
            .signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "INDICATOR_LEFT_TWO", 950_000_000)
            .unwrap();
        // Left Stage 2 alert: b3=0x83, b4=0x84 (WARNING_LEFT_STAGE2=1, WARNING_RIGHT_STAGE2=0)
        inputs
            .update(&[Packet {
                mono_time: 1_000_000_000,
                frames: vec![make_frame(0x83, 0x84, 0x02, 0x09, 1)],
            }])
            .unwrap();
        let now = 1_000_000_000;
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "INDICATOR_LEFT_TWO", now).unwrap(),
            2.
        );
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "INDICATOR_LEFT_THREE", now).unwrap(),
            2.
        );
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "INDICATOR_LEFT_FOUR", now).unwrap(),
            2.
        );
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "WARNING_LEFT_STAGE2", now).unwrap(),
            1.
        );
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "WARNING_RIGHT_STAGE2", now).unwrap(),
            0.
        );

        // Right Stage 2 alert + Left Stage 1: b3=0x43, b4=0x92, b16=0x09, b17=0x45
        inputs
            .update(&[Packet {
                mono_time: 1_050_000_000,
                frames: vec![make_frame(0x43, 0x92, 0x09, 0x45, 2)],
            }])
            .unwrap();
        let now = 1_050_000_000;
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "INDICATOR_RIGHT_THREE", now).unwrap(),
            2.
        );
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "INDICATOR_RIGHT_FOUR", now).unwrap(),
            2.
        );
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "WARNING_RIGHT_STAGE2", now).unwrap(),
            1.
        );
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "WARNING_LEFT_STAGE2", now).unwrap(),
            0.
        );

        // Right tail hold: only INDICATOR_RIGHT_THREE=1 remains active
        inputs
            .update(&[Packet {
                mono_time: 1_100_000_000,
                frames: vec![make_frame(0x03, 0x80, 0x04, 0x01, 3)],
            }])
            .unwrap();
        let now = 1_100_000_000;
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "INDICATOR_RIGHT_TWO", now).unwrap(),
            0.
        );
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "INDICATOR_RIGHT_THREE", now).unwrap(),
            1.
        );
        assert_eq!(
            inputs.signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "INDICATOR_RIGHT_FOUR", now).unwrap(),
            0.
        );
    }
}
