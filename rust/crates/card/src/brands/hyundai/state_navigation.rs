use super::{
    navigation::{
        curve::{
            CurveState, DecodedJunction, JunctionSource, RampContext, TbtAnchor, TbtTracker,
            HDA_TIMEOUT_NS, JUNCTION_MAX_DISTANCE, STUB_EXIT_BRANCH_TYPE, STUB_MERGE_BRANCH_TYPE,
        },
        Input, Output,
    },
    parser_inputs::{Channel, Inputs},
    state::State,
    state_fields::{float32, timestamp},
    wire::{get, Values},
    Error,
};
use openpilot_cereal::car_capnp::car_state;

pub struct NavigationData {
    hda: Option<Values>,
    position: Option<Values>,
    segment: Option<Values>,
    curve_segment: Option<Values>,
    profile: Option<Values>,
    profile_4b8: Option<Values>,
    segment_4b5: Option<Values>,
    position_4de: Option<Values>,
    status: Option<Values>,
    proshort: Option<Values>,
    proshort_4b7: Option<Values>,
    ramp: Option<Values>,
    ramp_4b0: Option<Values>,
    stub: Option<Values>,
    profile_timestamp: u64,
    profile_4b8_timestamp: u64,
    position_timestamp: u64,
    segment_timestamp: u64,
    segment_4b5_timestamp: u64,
    position_4de_timestamp: u64,
    hda_timestamp: u64,
    status_timestamp: u64,
    proshort_timestamp: u64,
    proshort_4b7_timestamp: u64,
    ramp_timestamp: u64,
    ramp_4b0_timestamp: u64,
    stub_timestamp: u64,
    position_4b4_raw: Option<[u8; 8]>,
    segment_4b5_raw: Option<[u8; 8]>,
    segment_batch: Vec<(u64, [u8; 8])>,
    segment_4b5_batch: Vec<(u64, [u8; 8])>,
    stub_batch: Vec<(u64, Option<DecodedJunction>)>,
    profile_slot1_raw: Option<[u8; 8]>,
    status_raw: Option<[u8; 24]>,
    turn_state: Option<(i8, f64, bool)>,
    segment_4b5_size: usize,
    position_4de_size: usize,
    proshort_4b7_size: usize,
    ramp_4b0_size: usize,
    v_ego: f64,
    steering_angle_deg: f64,
    last_update: u64,
    pt_timeout: bool,
    alt_timeout: bool,
    hda_size: usize,
    status_size: usize,
    metric: bool,
}

impl NavigationData {
    pub fn input(&self) -> Input<'_> {
        Input {
            hda: self.hda.as_ref(),
            position: self.position.as_ref(),
            segment: self.segment.as_ref(),
            curve_segment: self.curve_segment.as_ref(),
            profile: self.profile.as_ref(),
            profile_4b8: self.profile_4b8.as_ref(),
            segment_4b5: self.segment_4b5.as_ref(),
            position_4de: self.position_4de.as_ref(),
            status: self.status.as_ref(),
            proshort: self.proshort.as_ref(),
            proshort_4b7: self.proshort_4b7.as_ref(),
            ramp: self.ramp.as_ref(),
            ramp_4b0: self.ramp_4b0.as_ref(),
            stub: self.stub.as_ref(),
            profile_timestamp: self.profile_timestamp,
            profile_4b8_timestamp: self.profile_4b8_timestamp,
            position_timestamp: self.position_timestamp,
            segment_timestamp: self.segment_timestamp,
            segment_4b5_timestamp: self.segment_4b5_timestamp,
            position_4de_timestamp: self.position_4de_timestamp,
            hda_timestamp: self.hda_timestamp,
            status_timestamp: self.status_timestamp,
            proshort_timestamp: self.proshort_timestamp,
            proshort_4b7_timestamp: self.proshort_4b7_timestamp,
            ramp_timestamp: self.ramp_timestamp,
            ramp_4b0_timestamp: self.ramp_4b0_timestamp,
            stub_timestamp: self.stub_timestamp,
            position_4b4_raw: self.position_4b4_raw,
            segment_4b5_raw: self.segment_4b5_raw,
            segment_batch: &self.segment_batch,
            segment_4b5_batch: &self.segment_4b5_batch,
            stub_batch: &self.stub_batch,
            profile_slot1_raw: self.profile_slot1_raw,
            status_raw: self.status_raw,
            turn_state: self.turn_state,
            segment_4b5_size: self.segment_4b5_size,
            position_4de_size: self.position_4de_size,
            proshort_4b7_size: self.proshort_4b7_size,
            ramp_4b0_size: self.ramp_4b0_size,
            v_ego: self.v_ego,
            steering_angle_deg: self.steering_angle_deg,
            last_update: self.last_update,
            pt_timeout: self.pt_timeout,
            alt_timeout: self.alt_timeout,
            hda_size: self.hda_size,
            status_size: self.status_size,
            metric: self.metric,
        }
    }
}

pub fn data(state: &State) -> Result<NavigationData, Error> {
    let wrapped_or_ev4 = state.navigation.wrapped || state.navigation.ev4;
    let ev4_curve_stamp = |name: &str, address: u32, size: usize| -> u64 {
        let ts = timestamp(state, Channel::Pt, name, None);
        let age = i128::from(state.inputs.pt.last_update) - i128::from(ts);
        if ts > 0
            && (0..=HDA_TIMEOUT_NS).contains(&age)
            && state.inputs.pt.raw.get(&address).map(Vec::len) == Some(size)
        {
            ts
        } else {
            0
        }
    };
    Ok(NavigationData {
        hda: state.inputs.captured("hda_info_4a3")?,
        position: state.inputs.captured("navi_position_4b4")?,
        segment: state.inputs.captured("navi_segment_4b9")?,
        // PV5 only: 0x099 feeds the curve route state, never the camera route filter (source does the same).
        curve_segment: state.inputs.captured("navi_curve_segment_099")?,
        profile: state.inputs.captured("navi_profile_4be")?,
        profile_4b8: state.inputs.captured("navi_profile_4b8")?,
        segment_4b5: state.inputs.captured("navi_segment_4b5")?,
        position_4de: state.inputs.captured("navi_position_4de")?,
        status: state.inputs.captured("navi_status_380")?,
        proshort: match state.inputs.captured("navi_proshort_094")? {
            Some(values) => Some(values),
            None if state.navigation.ev4 => state.inputs.captured("navi_proshort")?,
            None => None,
        },
        proshort_4b7: state.inputs.captured("navi_proshort_4b7")?,
        ramp: state.inputs.captured("navi_ramp_098")?,
        ramp_4b0: state.inputs.captured("navi_ramp_4b0")?,
        stub: state.inputs.captured("navi_stub_09a")?,
        profile_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_NAVI_PROFILE_093"
            } else {
                "NEW_MSG_4BE"
            },
            None,
        ),
        // Legacy head units only (carrot a76e989f): PV5/EV4 carry the profile on 0x093.
        profile_4b8_timestamp: if wrapped_or_ev4
            || state.inputs.pt.raw.get(&0x4b8).map(Vec::len) != Some(8)
        {
            0
        } else {
            timestamp(state, Channel::Pt, "NEW_MSG_4B8", None)
        },
        position_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_NAVI_POSITION_363"
            } else {
                "NEW_MSG_4B4"
            },
            None,
        ),
        segment_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_NAVI_SEGMENT_099"
            } else {
                "NEW_MSG_4B9"
            },
            None,
        ),
        segment_4b5_timestamp: if wrapped_or_ev4 {
            0
        } else {
            timestamp(state, Channel::Pt, "NEW_MSG_4B5", None)
        },
        position_4de_timestamp: if wrapped_or_ev4 {
            0
        } else {
            timestamp(state, Channel::Pt, "NEW_MSG_4DE", None)
        },
        hda_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_HDA_INFO_364"
            } else {
                "HDA_INFO_4A3"
            },
            None,
        ),
        status_timestamp: timestamp(state, Channel::Alt, "CANFD_NAVI_STATUS_380", None),
        proshort_timestamp: if state.navigation.ev4 {
            ev4_curve_stamp("CANFD_NAVI_PROSHORT_094", 0x094, 32)
        } else {
            timestamp(
                state,
                Channel::Pt,
                if wrapped_or_ev4 {
                    "CANFD_NAVI_PROSHORT_094"
                } else {
                    "NEW_MSG_4BA"
                },
                None,
            )
        },
        proshort_4b7_timestamp: timestamp(state, Channel::Pt, "NEW_MSG_4B7", None),
        ramp_timestamp: if state.navigation.ev4 {
            ev4_curve_stamp("CANFD_NAVI_RAMP_098", 0x098, 16)
        } else if state.config.candidate == "GENESIS_GV80_PE" {
            ev4_curve_stamp("NEW_MSG_4DC", 0x4dc, 8)
        } else {
            timestamp(state, Channel::Pt, "CANFD_NAVI_RAMP_098", None)
        },
        ramp_4b0_timestamp: timestamp(state, Channel::Pt, "NEW_MSG_4B0", None),
        stub_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_NAVI_STUB_09A"
            } else {
                "NEW_MSG_4BF"
            },
            None,
        ),
        position_4b4_raw: state
            .inputs
            .pt
            .raw
            .get(&0x4B4)
            .and_then(|d| d.as_slice().try_into().ok()),
        segment_4b5_raw: if wrapped_or_ev4 {
            None
        } else {
            state
                .inputs
                .pt
                .raw
                .get(&0x4B5)
                .and_then(|d| d.as_slice().try_into().ok())
        },
        // Only a mode 2 route can hide behind padding. PV5 keeps 0x099 for curves.
        segment_batch: if state.navigation.mode != 2 || state.navigation.wrapped {
            Vec::new()
        } else {
            let address = if state.navigation.ev4 { 0x099 } else { 0x4b9 };
            extract_byte_batch(&state.inputs, address)
        },
        segment_4b5_batch: if wrapped_or_ev4 {
            Vec::new()
        } else {
            extract_4b5_batch(&state.inputs)
        },
        stub_batch: if state.navigation.ev4 {
            Vec::new()
        } else {
            extract_stub_batch(&state.inputs, wrapped_or_ev4)
        },
        profile_slot1_raw: if wrapped_or_ev4 {
            state
                .inputs
                .pt
                .raw
                .get(&0x93)
                .and_then(|d| d.get(16..24))
                .and_then(|slot| slot.try_into().ok())
        } else {
            None
        },
        status_raw: state
            .inputs
            .alt
            .as_ref()
            .and_then(|parser| parser.raw.get(&0x380))
            .and_then(|d| d.as_slice().try_into().ok()),
        turn_state: None,
        segment_4b5_size: state.inputs.pt.raw.get(&0x4B5).map_or(0, Vec::len),
        position_4de_size: state.inputs.pt.raw.get(&0x4DE).map_or(0, Vec::len),
        proshort_4b7_size: state.inputs.pt.raw.get(&0x4B7).map_or(0, Vec::len),
        ramp_4b0_size: state.inputs.pt.raw.get(&0x4B0).map_or(0, Vec::len),
        v_ego: 0.0,
        steering_angle_deg: 0.0,
        last_update: state.inputs.pt.last_update,
        pt_timeout: state.inputs.pt.bus_timeout(),
        alt_timeout: state
            .inputs
            .alt
            .as_ref()
            .is_some_and(openpilot_can::parser::Parser::bus_timeout),
        hda_size: state.inputs.pt.raw.get(&0x364).map_or(0, Vec::len),
        status_size: state
            .inputs
            .alt
            .as_ref()
            .and_then(|parser| parser.raw.get(&0x380))
            .map_or(0, Vec::len),
        metric: state.metric,
    })
}

fn extract_4b5_batch(inputs: &Inputs) -> Vec<(u64, [u8; 8])> {
    let pt = &inputs.pt;
    if pt.dbc.messages.get(&0x4b5).is_none_or(|msg| msg.size != 8) {
        return Vec::new();
    }
    let mut batch = extract_byte_batch(inputs, 0x4b5);
    batch.retain(|(stamp, _)| {
        let age = i128::from(pt.last_update) - i128::from(*stamp);
        *stamp > 0 && (0..=HDA_TIMEOUT_NS).contains(&age)
    });
    batch
}

/// `BYTE_1..BYTE_8` of every frame accepted in this update, with its receive time.
fn extract_byte_batch(inputs: &Inputs, address: u32) -> Vec<(u64, [u8; 8])> {
    let pt = &inputs.pt;
    let (Some(state), Some(msg)) = (pt.states.get(&address), pt.dbc.messages.get(&address)) else {
        return Vec::new();
    };
    let Some(indices): Option<[usize; 8]> = [
        "BYTE_1", "BYTE_2", "BYTE_3", "BYTE_4", "BYTE_5", "BYTE_6", "BYTE_7", "BYTE_8",
    ]
    .into_iter()
    .map(|name| msg.signals.iter().position(|s| s.name == name))
    .collect::<Option<Vec<_>>>()
    .and_then(|v| v.try_into().ok()) else {
        return Vec::new();
    };
    let count = state.all_values.get(indices[0]).map_or(0, Vec::len);
    if count == 0
        || count > state.timestamps.len()
        || state.all_values.iter().any(|v| v.len() != count)
    {
        return Vec::new();
    }
    let start = state.timestamps.len() - count;
    (0..count)
        .map(|i| {
            let raw = indices.map(|index| state.all_values[index][i].trunc() as u8);
            (state.timestamps[start + i], raw)
        })
        .collect()
}

fn extract_stub_batch(
    inputs: &Inputs,
    wrapped_or_ev4: bool,
) -> Vec<(u64, Option<DecodedJunction>)> {
    if !inputs.captures.contains_key("navi_stub_09a") && !inputs.captures.contains_key("navi_stub")
    {
        return Vec::new();
    }
    let (addr, expected_size) = if wrapped_or_ev4 {
        (0x9au32, 24usize)
    } else {
        (0x4bfu32, 8usize)
    };
    let pt = &inputs.pt;
    let (Some(state), Some(msg)) = (pt.states.get(&addr), pt.dbc.messages.get(&addr)) else {
        return Vec::new();
    };
    let signal_index = |name: &str| msg.signals.iter().position(|s| s.name == name);
    let Some(off_idx) = signal_index("STUB_OFFSET") else {
        return Vec::new();
    };
    let count = state.all_values.get(off_idx).map_or(0, Vec::len);
    if msg.size != expected_size
        || count == 0
        || count > state.timestamps.len()
        || state.all_values.iter().any(|v| v.len() != count)
    {
        return Vec::new();
    }
    let (Some(path_idx), Some(btype_idx), Some(ang_idx)) = (
        signal_index("STUB_PATH_INDEX"),
        signal_index("STUB_BRANCH_TYPE"),
        signal_index("STUB_TURN_ANGLE"),
    ) else {
        return Vec::new();
    };
    let start = state.timestamps.len() - count;
    let mut batch = Vec::with_capacity(count);
    for i in 0..count {
        let stamp = state.timestamps[start + i];
        let age = i128::from(pt.last_update) - i128::from(stamp);
        if stamp == 0 || !(0..=HDA_TIMEOUT_NS).contains(&age) {
            continue;
        }
        let btype = state.all_values[btype_idx][i].trunc() as i64;
        let kind = match u32::try_from(btype).ok() {
            Some(STUB_EXIT_BRANCH_TYPE) => Some(1),
            Some(STUB_MERGE_BRANCH_TYPE) => Some(2),
            _ => None,
        };
        let path = state.all_values[path_idx][i].trunc() as i64;
        let offset = state.all_values[off_idx][i].trunc() as i64;
        let decoded = kind.and_then(|kind| {
            if !(0..=(JUNCTION_MAX_DISTANCE as i64)).contains(&offset) || matches!(path, 0 | 63) {
                return None;
            }
            let path_index = u8::try_from(path).ok()?;
            let turn_angle = state.all_values[ang_idx][i];
            let side = if turn_angle > 0.0 {
                2
            } else if turn_angle < 0.0 {
                1
            } else {
                0
            };
            Some(DecodedJunction {
                offset: offset as f64,
                path_index,
                kind,
                length: 0.0,
                lane: 0,
                side,
                source: JunctionSource::Stub,
            })
        });
        batch.push((stamp, decoded));
    }
    batch
}

fn consume_ev4_stub_batch(
    inputs: &Inputs,
    curve: &mut CurveState,
    route_reset: u64,
    odometer: f64,
) {
    let floor = curve.stub_timestamp.max(route_reset);
    let mut latest = curve.stub_timestamp;
    for (stamp, decoded) in extract_stub_batch(inputs, true) {
        if stamp <= floor {
            continue;
        }
        latest = latest.max(stamp);
        if let Some(junction) = decoded {
            if curve.path_index.is_none_or(|p| p == junction.path_index) {
                curve.add_junction(odometer, junction);
            }
        }
    }
    curve.stub_timestamp = latest;
}

fn observe_ev4_tbt(
    inputs: &Inputs,
    tracker: &mut TbtTracker,
    odometer: f64,
    ret: car_state::Reader<'_>,
) -> Result<(bool, Option<TbtAnchor>), Error> {
    let pt = &inputs.pt;
    if ret.get_vehicle_navi_turn_source() != 1
        || !inputs.captures.contains_key("navi_tbt")
        || !inputs.message_fresh(
            Channel::Pt,
            "CANFD_NAVI_TBT_2A3",
            24,
            pt.last_update,
            2_000_000_000,
        )
        || !pt
            .raw
            .get(&0x2a3)
            .is_some_and(|d| d[3..8] == [0; 5] && d[22..24] == [0; 2])
    {
        tracker.reset();
        return Ok((false, None));
    }
    let v = inputs.values(Channel::Pt, "CANFD_NAVI_TBT_2A3")?;
    let icon = get(&v, "TBT_DISPLAY_TYPE")? as u8;
    let raw = get(&v, "TBT_DISTANCE_TURN_POINT")? as u32;
    let scale = get(&v, "TBT_SCALE")? as u8;
    let dec = get(&v, "TBT_DIST_DECIMAL")? as u8;
    let carplay = get(&v, "TBT_SIDE_STREET")? == 65535.;
    let stamp = pt
        .states
        .get(&0x2a3)
        .and_then(|s| s.timestamps.back().copied())
        .unwrap_or_default();
    let key = (carplay && scale == 0 && raw <= 100 && !matches!(icon, 0 | 2 | 3 | 8 | 9))
        .then_some((icon, raw));
    let fresh = stamp
        .checked_sub(tracker.stamp)
        .is_some_and(|dt| dt <= 2_000_000_000);
    if key != tracker.carplay_key || !fresh {
        let reused_distance = key.is_some()
            && tracker.carplay_key.is_some_and(|(_, d)| d == raw)
            && stamp > tracker.stamp
            && stamp - tracker.stamp <= 2_000_000_000;
        tracker.fork_distance_pending = reused_distance && matches!(icon, 0x93 | 0x95);
        tracker.confirm_after = if reused_distance {
            stamp + 150_000_000
        } else {
            0
        };
        tracker.carplay_key = key;
    }
    tracker.stamp = stamp;
    let pending = key.is_some() && (tracker.fork_distance_pending || stamp < tracker.confirm_after);
    let turn_info = ret.get_vehicle_navi_turn_info();
    if pending || turn_info < 0 {
        tracker.anchor = None;
        return Ok((pending, None));
    }
    let dist = if raw == 65535 {
        None
    } else {
        match scale {
            0 => Some(raw),
            1 if dec < 10 => Some(raw * 1000 + u32::from(dec) * 100),
            _ => None,
        }
    };
    let Some(dist) = dist else {
        tracker.anchor = None;
        return Ok((false, None));
    };
    let prev = tracker.anchor.filter(|a| a.3 == carplay);
    let next = (turn_info, ret.get_vehicle_navi_turn_display_type(), dist, carplay);
    if prev != Some(next) {
        tracker.anchor = Some(next);
        tracker.odometer = odometer;
    }
    Ok((false, tracker.anchor.map(|k| (k, tracker.odometer))))
}

pub fn update(
    state: &mut State,
    mut ret: car_state::Builder<'_>,
    camera: bool,
    canfd: bool,
    accel_rising: bool,
) -> Result<(), Error> {
    let (blinkers, yaw_rate, v_ego, steering_angle_deg) = {
        let reader = ret.reborrow_as_reader();
        (
            [reader.get_left_blinker(), reader.get_right_blinker()],
            f64::from(reader.get_yaw_rate()),
            f64::from(reader.get_v_ego()),
            f64::from(reader.get_steering_angle_deg()),
        )
    };
    // The new mode decides which frames of this very update are collected.
    let changed = state.navigation.refresh(&state.settings)?;
    let mut data = data(state)?;
    data.v_ego = v_ego;
    data.steering_angle_deg = steering_angle_deg;
    let (ev4_tbt_pending, ev4_tbt_available) = if canfd && state.navigation.ev4 {
        let pre_odom = state.navigation.total_distance;
        let pending = {
            let pre_input = data.input();
            state.navigation.ev4_guidance.update_tbt(
                &state.inputs,
                &pre_input,
                pre_odom,
                ret.reborrow(),
            )?
        };
        let reader = ret.reborrow_as_reader();
        let t_info = reader.get_vehicle_navi_turn_info();
        if t_info >= 0 {
            data.turn_state = Some((
                t_info,
                f64::from(reader.get_vehicle_navi_turn_distance()),
                reader.get_vehicle_navi_turn_distance_unconfirmed(),
            ));
        }
        (pending, reader.get_vehicle_navi_available())
    } else {
        (false, false)
    };
    let input = data.input();
    if canfd && state.navigation.params_counter == 0 {
        state.navigation_config = super::navigation::policy::Config::read(
            &state.settings,
            &mut state.navigation.camera_policy,
        )?;
    }
    let mut output = Output {
        speed_limit: f64::from(ret.reborrow_as_reader().get_speed_limit()),
        ..Output::default()
    };
    // Capture the current HDA limit before 0x093 can override the camera target.
    if state.navigation.ev4 {
        let fresh = input.hda.is_some()
            && input.hda_timestamp > 0
            && input
                .last_update
                .checked_sub(input.hda_timestamp)
                .is_some_and(|age| i128::from(age) <= HDA_TIMEOUT_NS);
        let mut road_limit = if fresh { output.speed_limit } else { 0. };
        if state.config.candidate == "KIA_EV4" && state.metric && fresh && road_limit <= 0. {
            if let Some((_, _, speed_kph)) = state.ev4_driving.map_road_state(input.last_update) {
                if speed_kph > 0 {
                    road_limit = f64::from(speed_kph);
                }
            }
        }
        ret.set_vehicle_navi_road_limit(float32(road_limit)?);
    }
    let warning = (camera, output.speed_limit);
    let camera = if canfd {
        state
            .navigation
            .update_events(&input, &mut output, camera)?
            || camera
    } else {
        camera
    };
    let context = super::navigation::policy::Context {
        accel_rising,
        gas_tap: if canfd {
            state
                .navigation_policy
                .gas_tap(ret.reborrow_as_reader().get_gas_pressed())
        } else {
            false
        },
        engaged: state.speedcam_engaged,
        cruise_kph: state.speedcam_v_cruise,
        v_ego: f64::from(ret.reborrow_as_reader().get_v_ego()),
        cluster_ratio: f64::from(ret.reborrow_as_reader().get_v_clu_ratio()),
    };
    let camera = if canfd {
        let controlled_access = state.navigation.controlled_access(&input);
        let camera = state.navigation_policy.camera(
            &mut state.navigation,
            &output,
            camera,
            warning,
            context,
            &state.navigation_config,
        )?;
        state.navigation_policy.bump(
            &mut state.navigation,
            &mut output,
            context,
            &state.navigation_config,
            controlled_access,
        );
        camera
    } else {
        camera
    };
    let odometer = state.navigation.total_distance;
    let controlled_segment = if canfd && state.navigation.ev4 {
        if state.navigation.params_counter == 0 {
            state.navigation.ev4_guidance.roundabout_hold =
                state.settings.get_bool("RoundaboutLaneChangeHold")?;
            state.navigation.ev4_guidance.tunnel_hold =
                state.settings.get_bool("TunnelLaneChangeHold")?;
        }
        let recent = |stamp: u64, age: u64| {
            stamp > 0
                && input
                    .last_update
                    .checked_sub(stamp)
                    .is_some_and(|v| v <= age)
        };
        let pos_recent = recent(input.position_timestamp, 1_000_000_000);
        let seg_recent = recent(state.navigation.segment_timestamp, 2_000_000_000);
        let seg_controlled = pos_recent
            && seg_recent
            && state.navigation.route_state <= 1
            && matches!(
                state.navigation.ev4_guidance.road_class(odometer),
                Some(1 | 2)
            );
        let pos_controlled = state.config.candidate == "KIA_EV4"
            && pos_recent
            && !seg_recent
            && state
                .ev4_driving
                .map_road_state(input.last_update)
                .is_some_and(|(frc, fow, _)| matches!(frc, 1 | 2) && fow != 0);
        seg_controlled || pos_controlled
    } else {
        false
    };
    state.navigation.speed_limit(
        &mut output,
        &input,
        camera,
        f64::from(ret.reborrow_as_reader().get_v_ego()),
        changed,
    );
    if canfd {
        state.navigation_long_press = state.navigation_policy.decel_long_press(
            state.cruise_buttons.back().copied().unwrap_or(0),
            &state.navigation_config,
        );
        state.navigation_policy.section(
            &state.navigation,
            &mut output,
            context,
            state.navigation_long_press,
            &state.navigation_config,
        );
        state.speedcam_gas_tok_consumed = state.navigation_policy.gas_consumed;
    }
    ret.set_speed_limit(float32(output.speed_limit)?);
    ret.set_speed_limit_distance(float32(output.speed_limit_distance)?);
    if canfd {
        ret.set_speed_bump_distance(float32(output.bump_distance)?);
        ret.set_school_zone_active(output.school_zone);
        ret.set_vehicle_navi_active(output.active);
        ret.set_vehicle_navi_section_active(output.section_active);
        ret.set_vehicle_navi_speed(float32(output.speed)?);
        ret.set_vehicle_navi_available(output.available || ev4_tbt_available);
        if state.navigation.ev4 {
            ret.set_vehicle_navi_curve_route_active(output.curve.route_active);
            ret.set_vehicle_navi_curve_route_state(output.curve.route_state);
            let route_reset = state
                .navigation
                .route_reset_timestamp
                .max(state.navigation.curve.route_reset_timestamp);
            state.navigation.ev4_guidance.update_post_events(
                &state.inputs,
                &input,
                odometer,
                controlled_segment,
                route_reset,
                ev4_tbt_pending,
                ret.reborrow(),
            )?;
            consume_ev4_stub_batch(
                &state.inputs,
                &mut state.navigation.curve,
                route_reset,
                odometer,
            );
            let (tbt_pending, tbt_anchor) = observe_ev4_tbt(
                &state.inputs,
                &mut state.navigation.curve.tbt_tracker,
                odometer,
                ret.reborrow_as_reader(),
            )?;
            let (tbt_turn_info, tbt_turn_distance) = {
                let reader = ret.reborrow_as_reader();
                if reader.get_vehicle_navi_turn_source() == 1 {
                    (
                        reader.get_vehicle_navi_turn_info(),
                        f64::from(reader.get_vehicle_navi_turn_distance()),
                    )
                } else {
                    (-1, 0.0)
                }
            };
            output.curve = state.navigation.curve.update_outputs_with_context(
                odometer,
                input.hda,
                input.hda_timestamp,
                input.last_update,
                RampContext {
                    is_ev4: true,
                    blinkers,
                    yaw_rate,
                    tbt_turn_info,
                    tbt_turn_distance,
                    tbt_pending,
                    tbt_anchor,
                },
            );
            ret.set_vehicle_navi_curve_distance(float32(output.curve.distance)?);
            ret.set_vehicle_navi_curve_speed(float32(output.curve.speed)?);
            ret.set_vehicle_navi_curve_curvature(float32(output.curve.curvature)?);
            ret.set_vehicle_navi_curve_route_active(output.curve.route_active);
            ret.set_vehicle_navi_curve_route_state(output.curve.route_state);
            ret.set_vehicle_navi_curve_target_speed(float32(output.curve.target_speed)?);
            ret.set_vehicle_navi_curve_is_ramp(output.curve.is_ramp);
            if let Some(shadow) = &mut state.navigation.fork_shadow {
                if let Some(message) = shadow.observe(
                    ret.reborrow_as_reader(),
                    odometer,
                    &state.navigation.curve.curves,
                    &state.navigation.curve.ramp_curves,
                ) {
                    state.inputs.diagnostics.logs.push(crate::core::VehicleLog {
                        level: crate::query::DiagnosticLevel::Info,
                        message,
                    });
                }
            }
        } else {
            if state.navigation.params_counter == 0 {
                state.navigation.non_ev4.roundabout_hold =
                    state.settings.get_bool("RoundaboutLaneChangeHold")?;
                state.navigation.non_ev4.tunnel_hold =
                    state.settings.get_bool("TunnelLaneChangeHold")?;
            }
            let hda = input.hda.filter(|_| {
                input.hda_timestamp > 0
                    && input
                        .last_update
                        .checked_sub(input.hda_timestamp)
                        .is_some_and(|v| v <= 2_000_000_000)
            });
            let hda_fresh = hda.is_some();
            let link = hda
                .and_then(|v| v.get("LinkClass"))
                .copied()
                .unwrap_or_default() as u8;
            let position_recent = input.position_timestamp > 0
                && input
                    .last_update
                    .checked_sub(input.position_timestamp)
                    .is_some_and(|v| v <= 1_000_000_000);
            let segment_recent = state.navigation.segment_timestamp > 0
                && input
                    .last_update
                    .checked_sub(state.navigation.segment_timestamp)
                    .is_some_and(|v| v <= 2_000_000_000);
            ret.set_vehicle_navi_mainline(hda_fresh && link == 1);
            ret.set_vehicle_navi_controlled_access_road(
                hda_fresh
                    && (link == 1
                        || (position_recent
                            && segment_recent
                            && state.navigation.route_state <= 1
                            && input.segment.is_some()
                            && matches!(state.navigation.current_segment_road_class(), 1 | 2))),
            );
            let motorway = input.hda.is_some()
                && input.hda_timestamp > 0
                && input
                    .last_update
                    .checked_sub(input.hda_timestamp)
                    .is_some_and(|v| v <= 1_000_000_000)
                && link == 1;
            let ccnc_162 = state.inputs.captured("ccnc_0x162")?;
            let sign = ccnc_162
                .as_ref()
                .and_then(|v| v.get("SIGNS").copied())
                .unwrap_or_default() as u8;
            let alt_navi_arch = state.navigation.is_alt_legacy_navi_arch();
            let (sign_fresh, legacy_hold) = if state.navigation.gv80_navi {
                let sign_ts = if ccnc_162.is_some() {
                    timestamp(state, Channel::Cam, "CCNC_0x162", None)
                } else {
                    0
                };
                (
                    sign_ts > 0
                        && input
                            .last_update
                            .checked_sub(sign_ts)
                            .is_some_and(|v| v <= 150_000_000),
                    alt_navi_arch && ccnc_162.is_none() && matches!(link, 1 | 2 | 3 | 5),
                )
            } else {
                (true, false)
            };
            let non_ev4 = &mut state.navigation.non_ev4;
            non_ev4.motorway_frames = if motorway {
                non_ev4.motorway_frames.saturating_add(1)
            } else {
                0
            };
            ret.set_navi_motorway(non_ev4.motorway_frames >= 300);
            if sign == 24 && non_ev4.previous_sign != 24 {
                non_ev4.roundabout_frames = 2000;
            }
            non_ev4.previous_sign = sign;
            non_ev4.roundabout_frames = non_ev4.roundabout_frames.saturating_sub(1);
            let tunnel_sign = if sign_fresh { sign } else { 0 };
            non_ev4.tunnel_notice = if tunnel_sign == 16 {
                6000
            } else {
                non_ev4.tunnel_notice.saturating_sub(1)
            };
            let tunnel = hda
                .and_then(|v| v.get("TunnelExist"))
                .is_some_and(|v| *v > 0.);
            if !tunnel {
                non_ev4.tunnel_banned = false;
            } else if non_ev4.tunnel_notice > 0 {
                non_ev4.tunnel_banned = true;
            }
            ret.set_navi_tunnel(
                non_ev4.tunnel_hold && (non_ev4.tunnel_banned || (tunnel && legacy_hold)),
            );
            ret.set_navi_roundabout(
                non_ev4.roundabout_hold
                    && non_ev4.roundabout_frames > 0
                    && ret.reborrow_as_reader().get_v_ego() < 60. / 3.6,
            );
            let tbt_pending = if let Some(tbt_parser) = state.inputs.navi_tbt.as_ref() {
                non_ev4.turn.update_tbt_from_parser(
                    tbt_parser,
                    false,
                    Some(link),
                    None,
                    odometer,
                    ret.reborrow(),
                )?
            } else if state.inputs.captures.contains_key("navi_tbt") {
                non_ev4.turn.update_tbt_from_parser(
                    &state.inputs.pt,
                    false,
                    Some(link),
                    None,
                    odometer,
                    ret.reborrow(),
                )?
            } else {
                ret.set_vehicle_navi_turn_info(-1);
                ret.set_vehicle_navi_turn_distance(0.);
                ret.set_vehicle_navi_turn_next_distance(0.);
                ret.set_vehicle_navi_turn_display_type(0);
                ret.set_vehicle_navi_turn_source(0);
                ret.set_vehicle_navi_stock_tbt_mono_time(0);
                ret.set_vehicle_navi_turn_distance_unconfirmed(false);
                false
            };
            let explicit_turn = {
                let reader = ret.reborrow_as_reader();
                reader.get_vehicle_navi_turn_info() >= 0
                    || reader.get_vehicle_navi_turn_source() == 1
            };
            let gv80_match =
                state
                    .navigation
                    .gv80_navi_match_output(hda, hda_fresh, link, explicit_turn);
            if gv80_match.mapped_lanes > 0
                && ret.reborrow_as_reader().get_vehicle_navi_mapped_lane_count() == 0
            {
                ret.set_vehicle_navi_mapped_lane_count(gv80_match.mapped_lanes);
            }
            if !alt_navi_arch
                && !state.navigation.gv80_navi
                && ret.reborrow_as_reader().get_vehicle_navi_mapped_lane_count() == 0
                && position_recent
            {
                if let Some(pos) = input.position {
                    let offset = pos.get("POS_OFFSET").copied().unwrap_or(8191.) as u16;
                    let lanes = pos.get("MAP_LANE_COUNT").copied().unwrap_or_default() as u8;
                    if offset < 8191 && (1..=6).contains(&lanes) {
                        ret.set_vehicle_navi_mapped_lane_count(lanes);
                    }
                }
            }
            if let Some((turn_info, turn_dist, source_override)) = gv80_match.turn {
                ret.set_vehicle_navi_turn_info(turn_info);
                ret.set_vehicle_navi_turn_distance(float32(turn_dist)?);
                if let Some(source) = source_override {
                    ret.set_vehicle_navi_turn_source(source);
                }
                ret.set_vehicle_navi_available(true);
            }
            // The exit ramp profile is admitted by the turn published above.
            let (tbt_turn_info, tbt_turn_distance) = {
                let reader = ret.reborrow_as_reader();
                (
                    reader.get_vehicle_navi_turn_info(),
                    f64::from(reader.get_vehicle_navi_turn_distance()),
                )
            };
            output.curve = state.navigation.curve.update_outputs_with_context(
                odometer,
                input.hda,
                input.hda_timestamp,
                input.last_update,
                RampContext {
                    is_ev4: false,
                    blinkers,
                    yaw_rate,
                    tbt_turn_info,
                    tbt_turn_distance,
                    tbt_pending,
                    tbt_anchor: state.navigation.non_ev4.turn.tbt_anchor(),
                },
            );
            ret.set_vehicle_navi_curve_distance(float32(output.curve.distance)?);
            ret.set_vehicle_navi_curve_speed(float32(output.curve.speed)?);
            ret.set_vehicle_navi_curve_curvature(float32(output.curve.curvature)?);
            ret.set_vehicle_navi_curve_route_active(output.curve.route_active);
            ret.set_vehicle_navi_curve_route_state(output.curve.route_state);
            ret.set_vehicle_navi_curve_target_speed(float32(output.curve.target_speed)?);
            ret.set_vehicle_navi_curve_is_ramp(output.curve.is_ramp);
            ret.set_vehicle_navi_curve_road_allowed(output.curve.road_allowed);
            ret.set_vehicle_navi_junction_type(output.curve.junction_type);
            ret.set_vehicle_navi_junction_side(output.curve.junction_side);
            ret.set_vehicle_navi_junction_distance(float32(output.curve.junction_distance)?);
            ret.set_vehicle_navi_junction_lane(output.curve.junction_lane);
            ret.set_vehicle_navi_frw_info(output.curve.frw_info);
            let wrapped = state.navigation.wrapped;
            state.navigation.non_ev4.turn.update_adasis_fallback(
                &state.inputs,
                wrapped,
                hda_fresh,
                link,
                odometer,
                ret.reborrow(),
            );
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::{bus::CanBus, config::CarConfig, flags as f, state::CanSetup};
    use capnp::message::Builder;
    use openpilot_can::{Frame, Packet};
    use openpilot_params::Params;
    use std::path::Path;

    #[test]
    fn ev4_guidance_outputs_are_not_overwritten_by_curve_outputs() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "KIA_EV4".into(),
            flags: f::CANFD | f::EV,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.756,
            steer_ratio: 16.,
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
        let mut state = State::new(
            cfg,
            params,
            CanSetup {
                path: &path,
                fingerprints: &[],
                now_ns: 0,
            },
        )
        .unwrap();
        state
            .inputs
            .captures
            .insert("hda_info_4a3", (Channel::Pt, "CANFD_HDA_INFO_364"));
        state
            .inputs
            .captures
            .insert("navi_segment_4b9", (Channel::Pt, "CANFD_NAVI_SEGMENT_099"));
        state
            .inputs
            .captures
            .insert("navi_proshort", (Channel::Pt, "CANFD_NAVI_PROSHORT_094"));
        state
            .inputs
            .captures
            .insert("navi_stub", (Channel::Pt, "CANFD_NAVI_STUB_09A"));

        let now = 1_000_000_000u64;
        // HDA LinkClass=3 (JC), Frwinfo=2
        let mut hda = vec![0u8; 16];
        hda[8] = 3 | (2 << 3);
        // Segment route=1, path=8, road=1
        let mut seg = vec![0u8; 24];
        let seg_p: u64 = (8 << 13) | (1 << 22) | (1 << 24);
        seg[8..16].copy_from_slice(&seg_p.to_le_bytes());
        // Proshort taper kind=1 (exit), offset=200, length=100, lane=3 (raw=6)
        let mut proshort = vec![0u8; 32];
        let ps_p: u64 = 200 | (8 << 13) | (100 << 23) | (1 << 33) | (6 << 43) | (16 << 53);
        proshort[8..16].copy_from_slice(&ps_p.to_le_bytes());
        // Stub diverge (0x49), offset=250, path=8, angle=+22.5 deg (raw=16 -> side=2)
        let mut stub = vec![0u8; 24];
        let st_p: u64 = 250 | (8 << 13) | (0x49 << 24) | (16 << 40);
        stub[8..16].copy_from_slice(&st_p.to_le_bytes());

        state
            .inputs
            .update(&[Packet {
                mono_time: now,
                frames: vec![
                    Frame {
                        address: 0x364,
                        bus: 0,
                        data: hda,
                    },
                    Frame {
                        address: 0x099,
                        bus: 0,
                        data: seg,
                    },
                    Frame {
                        address: 0x094,
                        bus: 0,
                        data: proshort,
                    },
                    Frame {
                        address: 0x09a,
                        bus: 0,
                        data: stub,
                    },
                ],
            }])
            .unwrap();

        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        update(&mut state, ret.reborrow(), false, true, false).unwrap();
        let r = ret.into_reader();
        assert!(r.get_vehicle_navi_curve_road_allowed());
        assert_eq!(r.get_vehicle_navi_frw_info(), 2);
        assert_eq!(r.get_vehicle_navi_junction_type(), 1);
        assert_eq!(r.get_vehicle_navi_junction_side(), 2);
        assert!((r.get_vehicle_navi_junction_distance() - 200.).abs() < 1e-3);
        assert_eq!(r.get_vehicle_navi_junction_lane(), 3);
        assert_eq!(r.get_vehicle_navi_turn_source(), 2);
    }

    fn crc16_fd(address: u32, data: &[u8]) -> u16 {
        let mut crc: u16 = 0;
        for byte in data
            .iter()
            .skip(2)
            .copied()
            .chain(address.to_le_bytes().into_iter().take(2))
        {
            crc ^= u16::from(byte) << 8;
            for _ in 0..8 {
                crc = crc.wrapping_shl(1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
            }
        }
        crc ^ match data.len() {
            8 => 0x5f29,
            16 => 0x041d,
            24 => 0x819d,
            32 => 0x9f5b,
            _ => 0,
        }
    }

    fn ev4_tbt_frame(icon: u8, raw_dist: u16, scale: u8, alive: u8) -> Frame {
        let mut data = vec![0u8; 24];
        data[2] = alive;
        data[8] = icon;
        data[12..14].copy_from_slice(&raw_dist.to_le_bytes());
        data[14] = scale & 0x0f;
        data[17] = 0xf0; // next_scale invalid
        data[20..22].copy_from_slice(&0xffffu16.to_le_bytes());
        let crc = crc16_fd(0x2a3, &data);
        data[0..2].copy_from_slice(&crc.to_le_bytes());
        Frame {
            address: 0x2a3,
            bus: 0,
            data,
        }
    }

    #[test]
    fn ev4_tbt_arms_ramp_curve_from_stub_burst_and_promotes_across_route_2() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "KIA_EV4".into(),
            flags: f::CANFD | f::EV,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.756,
            steer_ratio: 16.,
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
        let mut state = State::new(
            cfg,
            params,
            CanSetup {
                path: &path,
                fingerprints: &[],
                now_ns: 0,
            },
        )
        .unwrap();
        state
            .inputs
            .captures
            .insert("hda_info_4a3", (Channel::Pt, "CANFD_HDA_INFO_364"));
        state
            .inputs
            .captures
            .insert("navi_segment_4b9", (Channel::Pt, "CANFD_NAVI_SEGMENT_099"));
        state
            .inputs
            .captures
            .insert("navi_ramp_098", (Channel::Pt, "CANFD_NAVI_RAMP_098"));
        state
            .inputs
            .captures
            .insert("navi_stub_09a", (Channel::Pt, "CANFD_NAVI_STUB_09A"));
        state
            .inputs
            .captures
            .insert("navi_stub", (Channel::Pt, "CANFD_NAVI_STUB_09A"));
        state
            .inputs
            .captures
            .insert("navi_tbt", (Channel::Pt, "CANFD_NAVI_TBT_2A3"));

        // Tick 1: route=1/path=8, 0x098 JC loop at 360 m, 0x09A burst (0x49 diverge at 200 m
        // followed by trailing 0xA9 MPP frame), and 0x2A3 right fork (0x42) at 200 m.
        let t1 = 1_000_000_000u64;
        let mut hda_fork = vec![0u8; 16];
        hda_fork[8] = 1 | (2 << 3); // LinkClass=1, Frwinfo=2
        let mut seg_active = vec![0u8; 24];
        let seg_p: u64 = (8 << 13) | (1 << 22) | (1 << 24);
        seg_active[8..16].copy_from_slice(&seg_p.to_le_bytes());
        let mut ramp = vec![0u8; 16];
        let ramp_p: u64 = 360 | (9 << 13) | (5 << 23) | (528 << 33) | (1 << 53);
        ramp[8..16].copy_from_slice(&ramp_p.to_le_bytes());
        let mut stub_diverge = vec![0u8; 24];
        let st_p: u64 = 200 | (8 << 13) | (0x49 << 24) | (16 << 40);
        stub_diverge[8..16].copy_from_slice(&st_p.to_le_bytes());
        let mut stub_mpp = vec![0u8; 24];
        let mpp_p: u64 = 200 | (8 << 13) | (0xa9 << 24);
        stub_mpp[8..16].copy_from_slice(&mpp_p.to_le_bytes());

        state
            .inputs
            .update(&[Packet {
                mono_time: t1,
                frames: vec![
                    Frame {
                        address: 0x364,
                        bus: 0,
                        data: hda_fork.clone(),
                    },
                    Frame {
                        address: 0x099,
                        bus: 0,
                        data: seg_active,
                    },
                    Frame {
                        address: 0x098,
                        bus: 0,
                        data: ramp,
                    },
                    Frame {
                        address: 0x09a,
                        bus: 0,
                        data: stub_diverge,
                    },
                    Frame {
                        address: 0x09a,
                        bus: 0,
                        data: stub_mpp,
                    },
                    ev4_tbt_frame(0x42, 200, 0, 1),
                ],
            }])
            .unwrap();

        let mut msg1 = Builder::new_default();
        let mut ret1 = msg1.init_root::<car_state::Builder>();
        update(&mut state, ret1.reborrow(), false, true, false).unwrap();
        let r1 = ret1.into_reader();
        assert_eq!(r1.get_vehicle_navi_turn_source(), 1);
        assert_eq!(r1.get_vehicle_navi_turn_info(), 4);
        assert_eq!(r1.get_vehicle_navi_junction_type(), 1);
        assert_eq!(r1.get_vehicle_navi_junction_side(), 2);
        assert!(r1.get_vehicle_navi_curve_is_ramp());
        assert!(r1.get_vehicle_navi_curve_speed() > 0.0);

        // Tick 2: advance to 155 m, TBT counts down to 45 m (<= 60 m).
        let t2 = 2_000_000_000u64;
        state.navigation.total_distance = 155.0;
        state
            .inputs
            .update(&[Packet {
                mono_time: t2,
                frames: vec![
                    Frame {
                        address: 0x364,
                        bus: 0,
                        data: hda_fork,
                    },
                    ev4_tbt_frame(0x42, 45, 0, 2),
                ],
            }])
            .unwrap();

        let mut msg2 = Builder::new_default();
        let mut ret2 = msg2.init_root::<car_state::Builder>();
        update(&mut state, ret2.reborrow(), false, true, false).unwrap();
        let r2 = ret2.into_reader();
        assert!(r2.get_vehicle_navi_curve_is_ramp());
        assert_eq!(state.navigation.curve.tbt_exit_near_odom, Some(155.0));

        // Tick 3: horizon reset (route == 2) at 190 m promotes the armed 360 m loop curve.
        let t3 = 3_000_000_000u64;
        state.navigation.total_distance = 190.0;
        let mut hda_clear = vec![0u8; 16];
        hda_clear[8] = 1; // LinkClass=1, Frwinfo=0
        let mut seg_reset = vec![0u8; 24];
        let seg_reset_p: u64 = (2 << 22) | (1 << 24);
        seg_reset[8..16].copy_from_slice(&seg_reset_p.to_le_bytes());

        state
            .inputs
            .update(&[Packet {
                mono_time: t3,
                frames: vec![
                    Frame {
                        address: 0x364,
                        bus: 0,
                        data: hda_clear,
                    },
                    Frame {
                        address: 0x099,
                        bus: 0,
                        data: seg_reset,
                    },
                ],
            }])
            .unwrap();

        let mut msg3 = Builder::new_default();
        let mut ret3 = msg3.init_root::<car_state::Builder>();
        update(&mut state, ret3.reborrow(), false, true, false).unwrap();
        let r3 = ret3.into_reader();
        assert_eq!(r3.get_vehicle_navi_curve_route_state(), 2);
        assert!(r3.get_vehicle_navi_curve_is_ramp());
        assert!((f64::from(r3.get_vehicle_navi_curve_distance()) - 170.0).abs() < 1e-2);
    }

    #[test]
    fn non_ev4_canfd_publishes_motorway_tunnel_roundabout_and_dedicated_0x2a3_tbt() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        params.put_bool("RoundaboutLaneChangeHold", true).unwrap();
        params.put_bool("TunnelLaneChangeHold", true).unwrap();
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "GENESIS_GV80".into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.955,
            steer_ratio: 16.,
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
        let mut state = State::new(
            cfg,
            params,
            CanSetup {
                path: &path,
                fingerprints: &[],
                now_ns: 0,
            },
        )
        .unwrap();
        state
            .inputs
            .captures
            .insert("hda_info_4a3", (Channel::Pt, "HDA_INFO_4A3"));
        state
            .inputs
            .cam
            .add("CCNC_0x162", Some(f64::NAN), true, 0)
            .unwrap();
        state
            .inputs
            .captures
            .insert("ccnc_0x162", (Channel::Cam, "CCNC_0x162"));
        let mut packer =
            openpilot_can::packer::Packer::new(std::sync::Arc::clone(&state.inputs.pt.dbc));
        let hda_frame = packer
            .pack(
                "HDA_INFO_4A3",
                &[("LinkClass", 1.0), ("TunnelExist", 1.0), ("TollExist", 1.0)],
                None,
            )
            .unwrap();
        let mut cam_packer =
            openpilot_can::packer::Packer::new(std::sync::Arc::clone(&state.inputs.cam.dbc));
        let ccnc_addr = state.inputs.cam.dbc.names["CCNC_0x162"];
        let ccnc_notice = cam_packer
            .pack("CCNC_0x162", &[("SIGNS", 16.0), ("COUNTER", 1.0)], None)
            .unwrap();

        // Feed 0x4A3 + CCNC_0x162 (SIGNS=16 tunnel notice) + dedicated 24-byte 0x2A3 TBT.
        let now = 1_000_000_000u64;
        state
            .inputs
            .update(&[Packet {
                mono_time: now,
                frames: vec![
                    Frame {
                        address: 0x4a3,
                        bus: 0,
                        data: hda_frame.clone(),
                    },
                    Frame {
                        address: ccnc_addr,
                        bus: 2,
                        data: ccnc_notice,
                    },
                    ev4_tbt_frame(0x42, 200, 0, 1),
                ],
            }])
            .unwrap();
        // Pre-seed 299 motorway frames so the next tick confirms motorway (300 frames).
        state.navigation.non_ev4.motorway_frames = 299;

        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_v_ego(10.0);
        update(&mut state, ret.reborrow(), false, true, false).unwrap();
        let r = ret.into_reader();
        assert!(r.get_navi_motorway());
        assert!(r.get_vehicle_navi_mainline());
        assert!(r.get_vehicle_navi_controlled_access_road());
        assert!(r.get_navi_tunnel());
        // Dedicated 0x2A3 TBT owns turn output (source=1, turn=4) and is NOT overwritten by TollExist=1.
        assert_eq!(r.get_vehicle_navi_turn_source(), 1);
        assert_eq!(r.get_vehicle_navi_turn_info(), 4);

        // Next tick without 0x2A3 (expired after > 2 s) + SIGNS=24 roundabout rise -> TollExist emits turn=6 (~39.9 m) and naviRoundabout=true.
        let t2 = 4_000_000_000u64;
        let ccnc_roundabout = cam_packer
            .pack("CCNC_0x162", &[("SIGNS", 24.0), ("COUNTER", 2.0)], None)
            .unwrap();
        state
            .inputs
            .update(&[Packet {
                mono_time: t2,
                frames: vec![
                    Frame {
                        address: 0x4a3,
                        bus: 0,
                        data: hda_frame.clone(),
                    },
                    Frame {
                        address: ccnc_addr,
                        bus: 2,
                        data: ccnc_roundabout,
                    },
                ],
            }])
            .unwrap();
        let mut msg2 = Builder::new_default();
        let mut ret2 = msg2.init_root::<car_state::Builder>();
        ret2.set_v_ego(10.0);
        update(&mut state, ret2.reborrow(), false, true, false).unwrap();
        let r2 = ret2.into_reader();
        assert!(r2.get_navi_roundabout());
        assert_eq!(r2.get_vehicle_navi_turn_info(), 6);
        assert!((f64::from(r2.get_vehicle_navi_turn_distance()) - 39.9).abs() < 0.05);

        // Passing > 15 m beyond target clears TollExist and enforces 500 m cooldown.
        state.navigation.total_distance = 60.0;
        let t3 = 4_100_000_000u64;
        state
            .inputs
            .update(&[Packet {
                mono_time: t3,
                frames: vec![Frame {
                    address: 0x4a3,
                    bus: 0,
                    data: hda_frame,
                }],
            }])
            .unwrap();
        let mut msg3 = Builder::new_default();
        let mut ret3 = msg3.init_root::<car_state::Builder>();
        ret3.set_v_ego(10.0);
        update(&mut state, ret3.reborrow(), false, true, false).unwrap();
        assert_eq!(ret3.into_reader().get_vehicle_navi_turn_info(), -1);
    }

    #[test]
    fn gv80_4b5_branch_and_a9_tbt_and_4b4_lanes_emit_junction_turn_and_mapped_lanes() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "GENESIS_GV80".into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.955,
            steer_ratio: 16.,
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
        let mut state = State::new(
            cfg,
            params,
            CanSetup {
                path: &path,
                fingerprints: &[],
                now_ns: 0,
            },
        )
        .unwrap();
        state
            .inputs
            .captures
            .insert("hda_info_4a3", (Channel::Pt, "HDA_INFO_4A3"));
        state
            .inputs
            .captures
            .insert("navi_segment_4b5", (Channel::Pt, "NEW_MSG_4B5"));
        state
            .inputs
            .captures
            .insert("navi_position_4b4", (Channel::Pt, "NEW_MSG_4B4"));

        let mut packer =
            openpilot_can::packer::Packer::new(std::sync::Arc::clone(&state.inputs.pt.dbc));
        let hda_ic = packer
            .pack("HDA_INFO_4A3", &[("LinkClass", 2.0), ("Frwinfo", 1.0)], None)
            .unwrap();
        let make_4b5 = |offset: u16, path_idx: u8, btype: u8, road: u8, angle_deg: f64| -> Vec<u8> {
            let header = u32::from(offset & 0x1fff) | (u32::from(path_idx & 0x3f) << 13);
            let h = header.to_le_bytes();
            let raw_angle = ((angle_deg / 1.40625).round() as i8) as u8;
            vec![h[0], h[1], h[2], btype, (road & 7) | 0x08, raw_angle, 0, 0]
        };
        let mut pos_4b4 = vec![0u8; 8];
        let pos_h = (8u32 << 13).to_le_bytes();
        pos_4b4[0..3].copy_from_slice(&pos_h[0..3]);
        pos_4b4[3] = 2; // road_class
        pos_4b4[4] = 4 << 4; // 4 lanes

        state
            .inputs
            .update(&[
                Packet {
                    mono_time: 1_000_000_000,
                    frames: vec![
                        Frame {
                            address: 0x4a3,
                            bus: 0,
                            data: hda_ic,
                        },
                        Frame {
                            address: 0x4b5,
                            bus: 0,
                            data: make_4b5(300, 8, 0x49, 2, 45.0),
                        },
                        Frame {
                            address: 0x4b4,
                            bus: 0,
                            data: pos_4b4,
                        },
                    ],
                },
                Packet {
                    mono_time: 1_010_000_000,
                    frames: vec![Frame {
                        address: 0x4b5,
                        bus: 0,
                        data: make_4b5(180, 8, 0xa9, 2, -90.0),
                    }],
                },
            ])
            .unwrap();

        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        update(&mut state, ret.reborrow(), false, true, false).unwrap();
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_junction_type(), 1);
        assert_eq!(r.get_vehicle_navi_junction_side(), 2);
        assert!((f64::from(r.get_vehicle_navi_junction_distance()) - 300.0).abs() < 1e-3);
        assert_eq!(r.get_vehicle_navi_mapped_lane_count(), 4);
        assert_eq!(r.get_vehicle_navi_turn_info(), 1);
        assert_eq!(r.get_vehicle_navi_turn_source(), 1);
        assert!((f64::from(r.get_vehicle_navi_turn_distance()) - 180.0).abs() < 1e-3);
    }

    #[test]
    fn gv80_confirmed_fork_admits_its_exit_ramp_speed() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "GENESIS_GV80".into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.955,
            steer_ratio: 16.,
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
        let setup = CanSetup {
            path: &path,
            fingerprints: &[],
            now_ns: 0,
        };
        let mut state = State::new(cfg, params, setup).unwrap();
        for (key, message) in [
            ("hda_info_4a3", "HDA_INFO_4A3"),
            ("navi_segment_4b5", "NEW_MSG_4B5"),
            ("navi_ramp_4b0", "NEW_MSG_4B0"),
        ] {
            state.inputs.captures.insert(key, (Channel::Pt, message));
        }
        let mut packer =
            openpilot_can::packer::Packer::new(std::sync::Arc::clone(&state.inputs.pt.dbc));
        let hda = [("LinkClass", 1.0), ("Frwinfo", 2.0)];
        let ramp = [
            ("PROSHORT_OFFSET", 260.),
            ("PROSHORT_PATH_INDEX", 9.),
            ("PROSHORT_DISTANCE", 50.),
            ("PROSHORT_VALUE_0", 700.),
            ("PROSHORT_VALUE_1", 700.),
            ("PROSHORT_PROFILE_TYPE", 1.),
        ];
        // Selected path into a ramp on the right, then the mainline branch it leaves.
        let segment = |offset: u32, kind: u8, sub: u32, angle: i8, fow: u8| {
            let h = (offset | (8 << 13) | (sub << 21)).to_le_bytes();
            vec![h[0], h[1], h[2], kind, 0x09, angle as u8, fow, 0]
        };
        let frame = |address, data| Frame {
            address,
            bus: 0,
            data,
        };
        let hda = packer.pack("HDA_INFO_4A3", &hda, None).unwrap();
        let ramp = packer.pack("NEW_MSG_4B0", &ramp, None).unwrap();
        for (step, frames) in [
            vec![
                frame(0x4a3, hda.clone()),
                frame(0x4b5, segment(254, 0xa9, 0, 11, 0x15)),
            ],
            vec![frame(0x4a3, hda), frame(0x4b5, segment(250, 0x49, 1, -3, 0x42)), frame(0x4b0, ramp)],
        ]
        .into_iter()
        .enumerate()
        {
            let mono_time = 1_000_000_000 + step as u64 * 10_000_000;
            state
                .inputs
                .update(&[Packet { mono_time, frames }])
                .unwrap();
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            update(&mut state, ret.reborrow(), false, true, false).unwrap();
            let r = ret.into_reader();
            if step == 1 {
                assert_eq!(r.get_vehicle_navi_turn_info(), 4);
                assert_eq!(r.get_vehicle_navi_junction_side(), 2);
                assert!(r.get_vehicle_navi_curve_is_ramp());
                assert!(r.get_vehicle_navi_curve_target_speed() > 0.);
            }
        }
    }

    #[test]
    fn non_ev4_legacy_and_pv5_wrapped_emit_selected_route_adasis_turn_and_full_stub_batch() {
        for (candidate, wrapped) in [("HYUNDAI_IONIQ_5", false), ("KIA_PV5", true)] {
            let dir = tempfile::tempdir().unwrap();
            let params = Params::open(dir.path(), "d").unwrap();
            let path = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
            let cfg = CarConfig {
                candidate: candidate.into(),
                flags: f::CANFD,
                ext_flags: 0,
                bsm: true,
                longitudinal: true,
                pcm: false,
                wheel_speed_factor: 1.,
                wheelbase: 2.9,
                steer_ratio: 15.,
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
            let mut state = State::new(
                cfg,
                params,
                CanSetup {
                    path: &path,
                    fingerprints: &[],
                    now_ns: 0,
                },
            )
            .unwrap();
            let (hda_name, pos_name, seg_name, stub_name) = if wrapped {
                (
                    "CANFD_HDA_INFO_364",
                    "CANFD_NAVI_POSITION_363",
                    "CANFD_NAVI_SEGMENT_099",
                    "CANFD_NAVI_STUB_09A",
                )
            } else {
                ("HDA_INFO_4A3", "NEW_MSG_4B4", "NEW_MSG_4B9", "NEW_MSG_4BF")
            };
            state
                .inputs
                .captures
                .insert("hda_info_4a3", (Channel::Pt, hda_name));
            state
                .inputs
                .captures
                .insert("navi_position_4b4", (Channel::Pt, pos_name));
            state.inputs.captures.insert(
                if wrapped {
                    "navi_curve_segment_099"
                } else {
                    "navi_segment_4b9"
                },
                (Channel::Pt, seg_name),
            );
            state
                .inputs
                .captures
                .insert("navi_stub_09a", (Channel::Pt, stub_name));

            let (hda_addr, pos_addr, seg_addr, stub_addr) = if wrapped {
                (0x364u32, 0x363u32, 0x099u32, 0x09au32)
            } else {
                (0x4a3u32, 0x4b4u32, 0x4b9u32, 0x4bfu32)
            };
            let mut packer =
                openpilot_can::packer::Packer::new(std::sync::Arc::clone(&state.inputs.pt.dbc));
            let pack_hda = |packer: &mut openpilot_can::packer::Packer, link: f64| -> Frame {
                Frame {
                    address: hda_addr,
                    bus: 0,
                    data: packer
                        .pack(hda_name, &[("LinkClass", link), ("Frwinfo", 1.0)], None)
                        .unwrap(),
                }
            };
            let pack_pos = |offset: u16| -> Frame {
                let payload = u64::from(offset & 0x1fff).to_le_bytes();
                let mut data = if wrapped { vec![0u8; 16] } else { vec![0u8; 8] };
                let dst = if wrapped { &mut data[8..16] } else { &mut data[0..8] };
                dst.copy_from_slice(&payload);
                Frame {
                    address: pos_addr,
                    bus: 0,
                    data,
                }
            };
            let pack_seg = |path_idx: u8, calc: u8| -> Frame {
                let payload = ((u64::from(path_idx & 0x3f) << 13) | (u64::from(calc & 3) << 22))
                    .to_le_bytes();
                let mut data = if wrapped { vec![0u8; 24] } else { vec![0u8; 8] };
                let dst = if wrapped { &mut data[8..16] } else { &mut data[0..8] };
                dst.copy_from_slice(&payload);
                Frame {
                    address: seg_addr,
                    bus: 0,
                    data,
                }
            };
            let pack_stub = |offset: u16, path_idx: u8, btype: u8, attr: u8, angle_deg: f64| -> Frame {
                let raw_angle = ((angle_deg / 1.40625).round() as i8) as u8;
                let payload = (u64::from(offset & 0x1fff)
                    | (u64::from(path_idx & 0x3f) << 13)
                    | (u64::from(btype) << 24)
                    | (u64::from(attr) << 32)
                    | (u64::from(raw_angle) << 40))
                    .to_le_bytes();
                let mut data = if wrapped { vec![0u8; 24] } else { vec![0u8; 8] };
                let dst = if wrapped { &mut data[8..16] } else { &mut data[0..8] };
                dst.copy_from_slice(&payload);
                Frame {
                    address: stub_addr,
                    bus: 0,
                    data,
                }
            };
            let pack_stub_padding = || -> Frame {
                let mut data = if wrapped { vec![0u8; 24] } else { vec![0u8; 8] };
                let dst = if wrapped { &mut data[8..16] } else { &mut data[0..8] };
                dst.fill(0xff);
                Frame {
                    address: stub_addr,
                    bus: 0,
                    data,
                }
            };

            // Tick 1 (motorway LinkClass=1): STUB batch has diverge 0x49 followed by 0xA9 and all-FF padding.
            // Full batch consumption must still register the diverge junction AND record the 0xA9 turn!
            state
                .inputs
                .update(&[
                    Packet {
                        mono_time: 1_000_000_000,
                        frames: vec![pack_hda(&mut packer, 1.0), pack_pos(10), pack_seg(8, 1)],
                    },
                    Packet {
                        mono_time: 1_010_000_000,
                        frames: vec![pack_stub(260, 8, 0x49, 8, 45.0)],
                    },
                    Packet {
                        mono_time: 1_020_000_000,
                        frames: vec![pack_stub(140, 8, 0xa9, 8, 90.0)],
                    },
                    Packet {
                        mono_time: 1_030_000_000,
                        frames: vec![pack_stub_padding()],
                    },
                ])
                .unwrap();
            let mut msg1 = Builder::new_default();
            let mut ret1 = msg1.init_root::<car_state::Builder>();
            update(&mut state, ret1.reborrow(), false, true, false).unwrap();
            let r1 = ret1.into_reader();
            assert_eq!(r1.get_vehicle_navi_junction_type(), 1, "{candidate}");
            assert_eq!(r1.get_vehicle_navi_junction_side(), 2, "{candidate}");
            assert!(
                (f64::from(r1.get_vehicle_navi_junction_distance()) - 260.0).abs() < 1e-3,
                "{candidate}"
            );
            assert_eq!(r1.get_vehicle_navi_turn_source(), 2, "{candidate}");
            assert_eq!(r1.get_vehicle_navi_turn_info(), -1, "{candidate}");

            // Tick 2 (1.1 s later on ordinary road LinkClass=5): selected-route ADASIS right turn publishes!
            state
                .inputs
                .update(&[Packet {
                    mono_time: 2_150_000_000,
                    frames: vec![pack_hda(&mut packer, 5.0), pack_pos(20)],
                }])
                .unwrap();
            let mut msg2 = Builder::new_default();
            let mut ret2 = msg2.init_root::<car_state::Builder>();
            update(&mut state, ret2.reborrow(), false, true, false).unwrap();
            let r2 = ret2.into_reader();
            assert_eq!(r2.get_vehicle_navi_turn_source(), 2, "{candidate}");
            assert_eq!(r2.get_vehicle_navi_turn_info(), 2, "{candidate}");
            assert!(
                (f64::from(r2.get_vehicle_navi_turn_distance()) - 140.0).abs() < 1e-3,
                "{candidate}"
            );
        }
    }

    #[test]
    fn standard_4b4_and_363_position_populate_mapped_lane_count_for_non_ev4_non_gv80() {
        for (candidate, wrapped, addr, pos_name, payload, expected) in [
            ("HYUNDAI_IONIQ_5", false, 0x4b4u32, "NEW_MSG_4B4", "0c000140005a0890", 2u8),
            ("HYUNDAI_IONIQ_5", false, 0x4b4u32, "NEW_MSG_4B4", "0a000940306c0c00", 3u8),
            (
                "KIA_PV5",
                true,
                0x363u32,
                "CANFD_NAVI_POSITION_363",
                "04dcd1000000000003000540506a4803",
                2u8,
            ),
            ("HYUNDAI_IONIQ_5", false, 0x4b4u32, "NEW_MSG_4B4", "ff1f0140005a0c00", 0u8),
            ("HYUNDAI_IONIQ_5", false, 0x4b4u32, "NEW_MSG_4B4", "0c000140005a1c00", 0u8),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let params = Params::open(dir.path(), "d").unwrap();
            let path = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
            let cfg = CarConfig {
                candidate: candidate.into(),
                flags: f::CANFD,
                ext_flags: 0,
                bsm: true,
                longitudinal: true,
                pcm: false,
                wheel_speed_factor: 1.,
                wheelbase: 2.9,
                steer_ratio: 15.,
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
            let mut state = State::new(
                cfg,
                params,
                CanSetup {
                    path: &path,
                    fingerprints: &[],
                    now_ns: 0,
                },
            )
            .unwrap();
            state.navigation.wrapped = wrapped;
            state
                .inputs
                .captures
                .insert("navi_position_4b4", (Channel::Pt, pos_name));
            let data: Vec<u8> = (0..payload.len())
                .step_by(2)
                .map(|i| u8::from_str_radix(&payload[i..i + 2], 16).unwrap())
                .collect();
            state
                .inputs
                .update(&[Packet {
                    mono_time: 1_000_000_000,
                    frames: vec![Frame {
                        address: addr,
                        bus: 0,
                        data,
                    }],
                }])
                .unwrap();
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            update(&mut state, ret.reborrow(), false, true, false).unwrap();
            assert_eq!(
                ret.into_reader().get_vehicle_navi_mapped_lane_count(),
                expected,
                "{candidate} {payload}"
            );
        }
    }
}
