//! CAN-FD APRK blinker kick (`aprk_blinkers`, `kick_pulse`, `LaneCrossing`)
//! and EV4 parked steering-mismatch DTC clear (`_ev4_park_dtc_clear_msgs`).
//!
//! Direct port of `opendbc/car/hyundai/carcontroller.py`, `lane_crossing.py`,
//! and `hyundaicanfd.py` (`create_spas_messages`, `create_spas_steer`,
//! `_blink_hold_change`, `hazard_request`).
use super::{
    bus::CanBus,
    flags as f,
    parameters::setting_int,
    wire::{CanWriter, Values},
    Error,
};
use openpilot_can::{Frame, Packet};
use openpilot_cereal::{
    car_capnp::{
        car_control,
        car_state::{self, GearShifter},
    },
    log_capnp::{model_data_v2, LaneChangeDirection, LaneChangeState},
};
use openpilot_params::Params;

const APRK_ADDR: u32 = 0x7b1;
const APRK_RESP_ADDR: u32 = 0x7b9;
const APRK_EXT_SESSION: [u8; 8] = [0x02, 0x10, 0x03, 0, 0, 0, 0, 0];
const APRK_COM_DISABLE: [u8; 8] = [0x03, 0x28, 0x83, 0x01, 0, 0, 0, 0];
const APRK_DEFAULT_SESSION: [u8; 8] = [0x02, 0x10, 0x01, 0, 0, 0, 0, 0];
const APRK_TESTER_PRESENT: [u8; 8] = [0x02, 0x3e, 0x80, 0, 0, 0, 0, 0];

const APRK_REPLY_FRAMES: i64 = 40;
const APRK_QUIET_NANOS: i64 = 100_000_000;
const APRK_QUIET_FRAMES: i64 = 10;
const APRK_NO_REPLY_CACHE_NANOS: i64 = 60_000_000_000;

const SPAS2_BURST_OFF: i64 = 10;
const HAZARD_ALT_FRAMES: i64 = 40;
const HAZARD_STOCK_FRAMES: i64 = 35;
const HAZARD_RAW_FIRST: i32 = 10;
const HAZARD_SPAS2_READY: u32 = 122;
const HAZARD_SHOT_HOLD_FRAMES: i64 = 3;
const HAZARD_FAST_PERIOD: i64 = 30;
const HAZARD_FAST_ON: i64 = 20;

const SPAS_STEER_ASK_FRAMES: i64 = 10;
const SPAS_STEER_RATE: f64 = 1.0;
const STEER_ANGLE_TEST_MAX: f64 = 450.0;
const SPAS_ASSIST_MAX_CONFIG_KPH: f64 = 25.0;
const SPAS_ASSIST_SPEED_HYST_KPH: f64 = 1.5;
const SPAS_ASSIST_ACTUAL_ENTER_DEG: f64 = 150.0;
const SPAS_ASSIST_ENTER_DEG: f64 = 165.0;
const SPAS_ASSIST_EXIT_DEG: f64 = 150.0;
const SPAS_ASSIST_RATE: f64 = 1.0;
const SPAS_ASSIST_OVERRIDE_FRAMES: i64 = 15;
const SPAS_ASSIST_ECHO_WAIT_FRAMES: i64 = SPAS_STEER_ASK_FRAMES + 5;
const SPAS_ASSIST_REJECT_COOLDOWN_FRAMES: i64 = 100;

const BLINKER_PULSE_FRAMES: i64 = 100;
const MODEL_HOLD_GAP_FRAMES: i64 = 20;
const MODEL_HOLD_MAX_FRAMES: i64 = 1000;
const TBT_TURN_HOLD_MAX_FRAMES: i64 = 30_000;
const YELLOW_HOLD_FRAMES: i64 = 200;
const MODEL_FLASH_FRAMES: i64 = 70;
const REMOTE_FLASHES: i64 = 3;

const NEAR_M: f64 = 0.9;
const RATE_MPS: f64 = 0.4;
const SEEN_S: f64 = 3.0;
const RELABEL_M: f64 = 0.4;
const RELABEL_HOLD_S: f64 = 2.0;
const COOLDOWN_S: f64 = 5.0;
const FROM_M: f64 = 1.2;
const FROM_S: f64 = 2.0;
const EDGE_ROOM_M: f64 = 2.0;
const EDGE_ROOM_UNSEEN_M: f64 = 3.0;
const OUTER_UNSEEN_S: f64 = 5.0;
const TORQUE_S: f64 = 1.0;

const BLINK_HOLD_CROSS_NEAR_M: f64 = 1.0;
const BLINK_HOLD_CROSS_JUMP_M: f64 = 1.5;
const BLINK_HOLD_RELEASE_PROGRESS: f64 = 0.6;

/// Clear EV4 FR_CMR (0x7C4) & ADAS_DRV (0x730) steering-mismatch DTCs once parked.
#[derive(Debug, Default)]
pub struct Ev4ParkDtcClear {
    enabled: bool,
    dirty: bool,
    start_frame: Option<u32>,
}

impl Ev4ParkDtcClear {
    pub fn new(candidate: &str, flags: u32) -> Self {
        let enabled = candidate == "KIA_EV4"
            && flags & f::HDA2 != 0
            && flags & f::CAMERA_SCC != 0;
        Self {
            enabled,
            dirty: enabled,
            start_frame: None,
        }
    }

    pub fn update(
        &mut self,
        frame: u32,
        bus: CanBus,
        cc: car_control::Reader<'_>,
        cs: car_state::Reader<'_>,
    ) -> Result<Vec<Frame>, Error> {
        self.step(
            frame,
            bus,
            cc.get_enabled(),
            cc.get_lat_active(),
            cs.get_gear_shifter()? == GearShifter::Park,
            cs.get_standstill(),
        )
    }

    fn step(
        &mut self,
        frame: u32,
        bus: CanBus,
        enabled: bool,
        lat_active: bool,
        in_park: bool,
        standstill: bool,
    ) -> Result<Vec<Frame>, Error> {
        if !self.enabled {
            return Ok(Vec::new());
        }
        if lat_active {
            self.dirty = true;
            self.start_frame = None;
            return Ok(Vec::new());
        }
        let parked = in_park && standstill && !enabled && !lat_active;
        if !parked {
            self.start_frame = None;
            return Ok(Vec::new());
        }
        if !self.dirty {
            return Ok(Vec::new());
        }
        let start = *self.start_frame.get_or_insert(frame);
        let elapsed = frame.saturating_sub(start);
        const SCHEDULE: [(u32, [u8; 8]); 4] = [
            (5, [0x04, 0x14, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00]),
            (11, [0x02, 0x10, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00]),
            (16, [0x04, 0x14, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00]),
            (21, [0x02, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00]),
        ];
        for (index, &(step_frame, payload)) in SCHEDULE.iter().enumerate() {
            if elapsed == step_frame {
                if index + 1 == SCHEDULE.len() {
                    self.dirty = false;
                    self.start_frame = None;
                }
                return Ok(vec![
                    Frame {
                        address: 0x7c4,
                        bus: bus.ecan,
                        data: payload.to_vec(),
                    },
                    Frame {
                        address: 0x730,
                        bus: bus.cam,
                        data: payload.to_vec(),
                    },
                ]);
            }
        }
        Ok(Vec::new())
    }
}

/// CAN RX state tracked for CAN-FD `aprk_blinkers`.
#[derive(Debug, Default)]
pub struct AprkRxState {
    pub can_nanos: u64,
    pub stock_nanos: u64,
    pub ack_nanos: u64,
    pub seen_cam_1ea: bool,
    pub controls_ready_count: u32,
}

impl AprkRxState {
    pub fn observe(
        &mut self,
        packets: &[Packet],
        bus: CanBus,
        pt_last_update: u64,
        controls_ready: bool,
    ) {
        self.can_nanos = pt_last_update;
        if controls_ready {
            self.controls_ready_count = self.controls_ready_count.saturating_add(1);
        }
        for packet in packets {
            let ns = packet.mono_time;
            for frame in &packet.frames {
                if frame.bus == bus.ecan && (frame.address == 0x165 || frame.address == 0x16a) {
                    self.stock_nanos = self.stock_nanos.max(ns);
                } else if frame.address == APRK_RESP_ADDR
                    && (frame.bus == bus.ecan || frame.bus == bus.acan)
                    && frame.data.len() >= 3
                    && frame.data[1] == 0x50
                    && frame.data[2] == 0x03
                {
                    self.ack_nanos = self.ack_nanos.max(ns);
                } else if frame.bus == bus.cam && frame.address == 0x1ea {
                    self.seen_cam_1ea = true;
                }
            }
        }
    }
}

#[derive(Debug, Default)]
struct ModelHold {
    crossed: bool,
    released: bool,
    y_min: Option<f64>,
}

impl ModelHold {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn active(&mut self, desire: u8, lanes: Option<[f64; 2]>) -> bool {
        if desire != 3 && desire != 4 {
            self.reset();
            return false;
        }
        if self.released {
            return false;
        }
        if let Some([left_y, right_y]) = lanes {
            let (y_target, y_other) = if desire == 3 {
                (left_y, right_y)
            } else {
                (right_y, left_y)
            };
            let target_abs = y_target.abs();
            let y_min = self
                .y_min
                .map_or(target_abs, |prev| prev.min(target_abs));
            self.y_min = Some(y_min);
            if !self.crossed
                && y_min < BLINK_HOLD_CROSS_NEAR_M
                && target_abs - y_min > BLINK_HOLD_CROSS_JUMP_M
            {
                self.crossed = true;
            }
            let lane_width = target_abs + y_other.abs();
            if self.crossed
                && y_other.abs() >= (BLINK_HOLD_RELEASE_PROGRESS - 0.5) * lane_width
            {
                self.released = true;
                return false;
            }
        }
        true
    }
}

#[derive(Debug)]
struct LaneCrossing {
    frame_id: Option<u32>,
    prev: [Option<(f64, f64)>; 2],
    hist: [Vec<(f64, f64)>; 2],
    rate: [f64; 2],
    seen: [f64; 2],
    outer_seen: [f64; 2],
    hold: f64,
    last: f64,
    torque: Vec<(f64, f64)>,
}

impl Default for LaneCrossing {
    fn default() -> Self {
        Self {
            frame_id: None,
            prev: [None, None],
            hist: [Vec::new(), Vec::new()],
            rate: [0.0, 0.0],
            seen: [-99.0, -99.0],
            outer_seen: [-99.0, -99.0],
            hold: -99.0,
            last: -99.0,
            torque: Vec::new(),
        }
    }
}

#[derive(Debug, Default, Clone, Copy)]
struct ModelSample {
    frame_id: u32,
    lanes: Option<[f64; 2]>,
    probs: Option<[f64; 2]>,
    outer_probs: Option<[f64; 2]>,
    edges: Option<[f64; 2]>,
    lc_state: Option<LaneChangeState>,
    lc_dir_bit: u8,
    auto_turn_bit: u8,
    auto_turn_lane_change: bool,
    iso_mask: u8,
    city_request_ns: u64,
}

impl ModelSample {
    fn read(model: Option<model_data_v2::Reader<'_>>) -> Result<Option<Self>, Error> {
        let Some(model) = model else {
            return Ok(None);
        };
        let meta = model.get_meta()?;
        let lines = model.get_lane_lines()?;
        let probs = model.get_lane_line_probs()?;
        let lanes = if lines.len() >= 3 {
            let l = lines.get(1).get_y()?;
            let r = lines.get(2).get_y()?;
            if !l.is_empty() && !r.is_empty() {
                let ly = f64::from(l.get(0));
                let ry = f64::from(r.get(0));
                (ly.is_finite() && ry.is_finite()).then_some([ly, ry])
            } else {
                None
            }
        } else {
            None
        };
        let inner_probs = if probs.len() >= 3 {
            let lp = f64::from(probs.get(1));
            let rp = f64::from(probs.get(2));
            (lp.is_finite() && rp.is_finite()).then_some([lp, rp])
        } else {
            None
        };
        let outer_probs = if probs.len() > 3 {
            Some([f64::from(probs.get(0)), f64::from(probs.get(3))])
        } else {
            None
        };
        let edges_list = model.get_road_edges()?;
        let edges = if edges_list.len() >= 2 {
            let l = edges_list.get(0).get_y()?;
            let r = edges_list.get(1).get_y()?;
            if !l.is_empty() && !r.is_empty() {
                Some([f64::from(l.get(0)), f64::from(r.get(0))])
            } else {
                None
            }
        } else {
            None
        };
        let dir_bit = |d: Result<LaneChangeDirection, capnp::NotInSchema>| match d {
            Ok(LaneChangeDirection::Left) => 1,
            Ok(LaneChangeDirection::Right) => 2,
            _ => 0,
        };
        Ok(Some(Self {
            frame_id: model.get_frame_id(),
            lanes,
            probs: inner_probs,
            outer_probs,
            edges,
            lc_state: meta.get_lane_change_state().ok(),
            lc_dir_bit: dir_bit(meta.get_lane_change_direction()),
            auto_turn_bit: dir_bit(meta.get_auto_turn_signal()),
            auto_turn_lane_change: meta.get_auto_turn_signal_lane_change(),
            iso_mask: meta.get_indicator_isolation_mask(),
            city_request_ns: meta.get_city_lane_signal_request_mono_time(),
        }))
    }
}

impl LaneCrossing {
    fn update(
        &mut self,
        md: Option<&ModelSample>,
        t: f64,
        allowed: bool,
        torque: f64,
        torque_min: f64,
    ) -> u8 {
        self.torque.retain(|&(ht, _)| t - ht < TORQUE_S);
        self.torque.push((t, torque));
        let Some(md) = md else {
            return 0;
        };
        if self.frame_id == Some(md.frame_id) {
            return 0;
        }
        let (Some(lanes), Some(probs)) = (md.lanes, md.probs) else {
            self.hold = t;
            return 0;
        };
        self.frame_id = Some(md.frame_id);
        let y = [lanes[0].abs(), lanes[1].abs()];
        for i in 0..2 {
            if let Some((py, pt)) = self.prev[i] {
                if (py - y[i]).abs() > RELABEL_M {
                    self.rate[i] = 0.0;
                    self.hold = t;
                } else {
                    self.rate[i] =
                        0.5 * self.rate[i] + 0.5 * (py - y[i]) / (t - pt).max(1e-3);
                }
            }
            self.prev[i] = Some((y[i], t));
            self.hist[i].retain(|&(ht, _)| t - ht < FROM_S);
            self.hist[i].push((t, y[i]));
            if probs[i] > 0.5 {
                self.seen[i] = t;
            }
            if md.outer_probs.is_some_and(|op| op[i] > 0.3) {
                self.outer_seen[i] = t;
            }
        }
        if !allowed || t - self.hold < RELABEL_HOLD_S || t - self.last < COOLDOWN_S {
            return 0;
        }
        if t - self.seen[0].min(self.seen[1]) >= SEEN_S {
            return 0;
        }
        for i in 0..2 {
            let max_hist = self.hist[i]
                .iter()
                .map(|&(_, hy)| hy)
                .fold(f64::NEG_INFINITY, f64::max);
            if y[i] < NEAR_M
                && self.rate[i] > RATE_MPS
                && -self.rate[1 - i] > RATE_MPS
                && max_hist >= FROM_M
                && !self.no_lane_beyond(md, i, y[i], t)
                && self.pushed(i, torque_min)
            {
                self.last = t;
                return if i == 0 { 3 } else { 4 };
            }
        }
        0
    }

    fn pushed(&self, i: usize, torque_min: f64) -> bool {
        let sign = if i == 0 { 1.0 } else { -1.0 };
        self.torque.iter().any(|&(_, q)| sign * q >= torque_min)
    }

    fn no_lane_beyond(&self, md: &ModelSample, i: usize, y: f64, t: f64) -> bool {
        let Some(edges) = md.edges else {
            return false;
        };
        let room = edges[i].abs() - y;
        room < EDGE_ROOM_M
            || (room < EDGE_ROOM_UNSEEN_M && t - self.outer_seen[i] >= OUTER_UNSEEN_S)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum AprkState {
    #[default]
    Idle,
    Ask,
    WaitQuiet,
    Active,
    Failed,
}

#[derive(Debug)]
pub struct AprkBlinkers {
    city_enabled: bool,
    blinker_control: bool,
    blinker_kick_mode: i32,
    spas2_only: i32,
    blinker_kick_model: bool,
    model_flashes: i64,
    blinker_test: i32,
    hazard_test: i32,
    hazard_shot_sent: bool,
    hazard_shot_frame: i64,
    spas_steer_test: i32,
    spas_steer_assist: i32,
    spas_assist_active: bool,
    spas_assist_sending: bool,
    spas_assist_target: f64,
    spas_assist_override_frames: i64,
    spas_assist_cooldown_until: i64,
    spas_angle: f64,
    aprk_state: AprkState,
    aprk_frame: i64,
    aprk_nanos: u64,
    aprk_acked: bool,
    aprk_spas2_only: i32,
    aprk_buses: Vec<u8>,
    aprk_no_reply_at: u64,
    spas2_sent: i64,
    lane_crossing: LaneCrossing,
    driver_crossing_signal: bool,
    driver_crossing_pulse: bool,
    yellow_until: [i64; 2],
    lane_change_prev: Option<LaneChangeState>,
    blinker_side: u8,
    blinker_pulse_start: i64,
    blinker_pulse_end: i64,
    model_pulse: bool,
    model_hold: ModelHold,
    tbt_turn_pulse: bool,
    tbt_turn_timed_out: bool,
    city_request: u64,
    city_last_request: u64,
    city_start: i64,
    remote_blinker: u8,
    remote_pulse: bool,
}

impl Default for AprkBlinkers {
    fn default() -> Self {
        Self {
            city_enabled: false,
            blinker_control: false,
            blinker_kick_mode: 1,
            spas2_only: 0,
            blinker_kick_model: false,
            model_flashes: 0,
            blinker_test: 0,
            hazard_test: 0,
            hazard_shot_sent: false,
            hazard_shot_frame: 0,
            spas_steer_test: 0,
            spas_steer_assist: 0,
            spas_assist_active: false,
            spas_assist_sending: false,
            spas_assist_target: 0.0,
            spas_assist_override_frames: 0,
            spas_assist_cooldown_until: 0,
            spas_angle: 0.0,
            aprk_state: AprkState::Idle,
            aprk_frame: 0,
            aprk_nanos: 0,
            aprk_acked: false,
            aprk_spas2_only: 0,
            aprk_buses: Vec::new(),
            aprk_no_reply_at: 0,
            spas2_sent: -SPAS2_BURST_OFF - 1,
            lane_crossing: LaneCrossing::default(),
            driver_crossing_signal: false,
            driver_crossing_pulse: false,
            yellow_until: [0, 0],
            lane_change_prev: Some(LaneChangeState::Off),
            blinker_side: 0,
            blinker_pulse_start: 0,
            blinker_pulse_end: 0,
            model_pulse: false,
            model_hold: ModelHold::default(),
            tbt_turn_pulse: false,
            tbt_turn_timed_out: false,
            city_request: 0,
            city_last_request: 0,
            city_start: 0,
            remote_blinker: 0,
            remote_pulse: false,
        }
    }
}

fn setting_int_or(params: &Params, key: &str, default: i32) -> Result<i32, Error> {
    match params.get(key)? {
        Some(bytes) if !bytes.is_empty() => setting_int(params, key),
        _ => Ok(default),
    }
}

fn hazard_request(mode: i32, frame: i64) -> bool {
    mode == 1 || (mode == 2 && frame.rem_euclid(HAZARD_FAST_PERIOD) < HAZARD_FAST_ON)
}

fn spas2_burst_on(spas2_only: i32) -> Option<i64> {
    match spas2_only {
        3 => Some(35),
        4 => Some(45),
        _ => None,
    }
}

fn create_spas_messages(
    writer: &mut CanWriter,
    bus: CanBus,
    left: bool,
    right: bool,
    spas2_template: Option<&Values>,
    hazard: bool,
    spas1: bool,
    raw: Option<i32>,
) -> Result<Vec<Frame>, Error> {
    let mut ret = Vec::new();
    if spas1 {
        ret.push(writer.frame("SPAS1", bus.ecan, &Values::new(), None)?);
    }
    let blink = if let Some(raw) = raw {
        raw
    } else if hazard {
        1
    } else if left {
        3
    } else if right {
        4
    } else {
        0
    };
    let mut values = Values::new();
    if let Some(template) = spas2_template {
        for (k, &v) in template {
            if !matches!(&**k, "CHECKSUM" | "COUNTER" | "BYTE18") {
                values.insert(std::sync::Arc::clone(k), v);
            }
        }
    }
    values.insert("BLINKER_CONTROL".into(), f64::from(blink));
    if spas2_template.is_some() && matches!(blink, 3 | 4) {
        values.insert("BYTE18".into(), f64::from(0x40));
    }
    ret.push(writer.frame("SPAS2", bus.ecan, &values, None)?);
    Ok(ret)
}

fn create_spas_steer(
    writer: &mut CanWriter,
    bus: CanBus,
    mode: u8,
    angle: f64,
) -> Result<Vec<Frame>, Error> {
    let mut values = Values::new();
    values.insert("BYTE3".into(), f64::from(0x4b));
    values.insert("NEW_SIGNAL_2".into(), f64::from(mode));
    values.insert("NEW_SIGNAL_1".into(), angle);
    Ok(vec![writer.frame("SPAS1", bus.ecan, &values, None)?])
}

const SPAS_MOVING_THRESHOLD_MS: f64 = 0.10;
const SPAS_MAX_SPEED_MS: f64 = 7.5;

fn spas_steer_tx_allowed(
    cc: car_control::Reader<'_>,
    cs: car_state::Reader<'_>,
    panda_controls_allowed: Option<bool>,
) -> Result<bool, Error> {
    // Mirrors Panda safety_hyundai_canfd.h:
    // spas_speed_ok = (!vehicle_moving && !gas_pressed) || (controls_allowed && !gas_pressed && (vehicle_speed.max <= 7500))
    if cs.get_gas_pressed() {
        return Ok(false);
    }
    let wheels = cs.get_wheel_speeds()?;
    let wheel_moving = [
        wheels.get_fl(),
        wheels.get_fr(),
        wheels.get_rl(),
        wheels.get_rr(),
    ]
    .into_iter()
    .any(|w| f64::from(w).abs() > SPAS_MOVING_THRESHOLD_MS);
    let v_ego_raw = f64::from(cs.get_v_ego_raw()).abs();
    let moving = !cs.get_standstill() || wheel_moving || v_ego_raw > SPAS_MOVING_THRESHOLD_MS;
    if !moving {
        return Ok(true);
    }
    let controls_ok = panda_controls_allowed.unwrap_or(true);
    Ok(cc.get_enabled() && !cs.get_brake_pressed() && controls_ok && v_ego_raw <= SPAS_MAX_SPEED_MS)
}

pub struct UpdateContext<'a> {
    pub frame: u32,
    pub candidate: &'a str,
    pub flags: u32,
    pub bus: CanBus,
    pub steer_threshold: f64,
    pub angle_max: f64,
    pub rx: &'a AprkRxState,
    pub has_adrv_1ea: bool,
    pub spas2_template: Option<&'a Values>,
    pub cc: car_control::Reader<'a>,
    pub cs: car_state::Reader<'a>,
    pub model: Option<model_data_v2::Reader<'a>>,
    pub kick_output_ready: bool,
    pub panda_controls_allowed: Option<bool>,
}

impl AprkBlinkers {
    pub fn city_request(&self) -> u64 {
        self.city_request
    }

    pub fn driver_crossing_pulse(&self) -> bool {
        self.driver_crossing_pulse
    }

    pub fn blinker_side(&self) -> u8 {
        self.blinker_side
    }

    pub fn spas_assist_active(&self) -> bool {
        self.spas_assist_active
    }

    pub fn spas_assist_sending(&self) -> bool {
        self.spas_assist_sending
    }

    pub fn remote_blinker(&self) -> u8 {
        self.remote_blinker
    }

    pub fn set_remote_blinker(&mut self, value: u8) {
        self.remote_blinker = value;
    }

    pub fn refresh(
        &mut self,
        frame: u32,
        candidate: &str,
        params: &Params,
    ) -> Result<(), Error> {
        let phase = frame % 50;
        if phase == 0 {
            self.spas_steer_test = setting_int(params, "SpasSteerTest")?;
            self.spas_steer_assist = setting_int(params, "SpasSteerAssist")?;
            self.hazard_test = setting_int(params, "CanfdHazardTest")?;
            if self.hazard_test != 3 {
                self.hazard_shot_sent = false;
            }
        }
        if phase == 25 || frame == 0 {
            self.city_enabled = candidate == "KIA_EV4"
                && setting_int(params, "AutoBlinkerControl")? == 2
                && !params.get_bool("CanfdBlinkerControl")?;
            self.blinker_control = params.get_bool("CanfdBlinkerKick")?;
            // Use the existing web switch. Never infer opt-in from the SPAS transport.
            let crossing = self.blinker_control && params.get_bool("ManualLaneChangeIndicator")?;
            if crossing != self.driver_crossing_signal {
                self.lane_crossing = LaneCrossing::default();
                self.driver_crossing_signal = crossing;
            }
            self.blinker_kick_mode = setting_int_or(params, "CanfdBlinkerKickMode", 1)?;
            self.spas2_only = setting_int(params, "CanfdBlinkerSpas2Only")?;
            let model_mode = setting_int(params, "CanfdBlinkerKickModelMode")?;
            self.blinker_kick_model = model_mode != 1;
            self.model_flashes = match model_mode {
                2 => 3,
                3 => 5,
                4 => 7,
                _ => 0,
            };
            self.blinker_test = setting_int(params, "CanfdBlinkerMenuTest")?;
        }
        Ok(())
    }

    pub fn should_run(&self, flags: u32) -> bool {
        flags & f::CANFD_SPAS_BLINKERS == 0
            && (self.blinker_control
                || self.blinker_test != 0
                || self.aprk_state != AprkState::Idle
                || self.spas_steer_test != 0
                || self.spas_assist_active
                || self.spas_assist_sending
                || self.remote_blinker != 0
                || self.remote_pulse
                || self.hazard_test != 0
                || self.aprk_no_reply_at != 0)
    }

    /// Evaluate experimental low-speed D-gear RSPA handoff (`SpasSteerAssist`).
    /// Returns `true` when SPAS owns steering and LKAS 0xCB must yield.
    pub fn update_spas_assist(
        &mut self,
        frame: u32,
        flags: u32,
        cc: car_control::Reader<'_>,
        cs: car_state::Reader<'_>,
        mdps_spas_mode: Option<u8>,
        panda_controls_allowed: Option<bool>,
    ) -> Result<bool, Error> {
        let frame = i64::from(frame);
        let angle_control = flags & f::ANGLE_CONTROL != 0;
        let v_kph = f64::from(cs.get_v_ego_raw()) * 3.6;
        let enter_kph = f64::from(self.spas_steer_assist)
            .max(0.0)
            .min(SPAS_ASSIST_MAX_CONFIG_KPH);
        let exit_kph = enter_kph + SPAS_ASSIST_SPEED_HYST_KPH;
        if self.spas_assist_active && cs.get_steering_pressed() {
            self.spas_assist_override_frames += 1;
        } else {
            self.spas_assist_override_frames = 0;
        }
        let spas_driver_override = if self.spas_assist_active {
            self.spas_assist_override_frames >= SPAS_ASSIST_OVERRIDE_FRAMES
        } else {
            cs.get_steering_pressed()
        };
        let spas_eligible = angle_control
            && enter_kph > 0.0
            && cc.get_lat_active()
            && spas_steer_tx_allowed(cc, cs, panda_controls_allowed)?
            && cs.get_gear_shifter()? == GearShifter::Drive
            && !spas_driver_override
            && !cs.get_gas_pressed()
            && flags & f::CANFD_SPAS_BLINKERS == 0
            && self.spas_steer_test == 0
            && frame >= self.spas_assist_cooldown_until;
        self.spas_assist_target = f64::from(cc.get_actuators()?.get_steering_angle_deg());
        if spas_eligible {
            if self.spas_assist_active {
                let spas_age = if self.aprk_state == AprkState::Active {
                    frame - self.aprk_frame
                } else {
                    0
                };
                let mdps_rejected = self.aprk_state == AprkState::Active
                    && mdps_spas_mode.is_some_and(|m| !matches!(m, 4 | 5))
                    && spas_age > SPAS_ASSIST_ECHO_WAIT_FRAMES;
                if mdps_rejected {
                    self.spas_assist_active = false;
                    self.spas_assist_cooldown_until = frame + SPAS_ASSIST_REJECT_COOLDOWN_FRAMES;
                } else {
                    self.spas_assist_active =
                        v_kph <= exit_kph && self.spas_assist_target.abs() >= SPAS_ASSIST_EXIT_DEG;
                }
            } else {
                let actual_deg = f64::from(cs.get_steering_angle_deg());
                let near_lkas_limit = actual_deg.abs() >= SPAS_ASSIST_ACTUAL_ENTER_DEG
                    && actual_deg * self.spas_assist_target > 0.0;
                self.spas_assist_active = v_kph <= enter_kph
                    && near_lkas_limit
                    && self.spas_assist_target.abs() >= SPAS_ASSIST_ENTER_DEG;
            }
        } else {
            self.spas_assist_active = false;
        }
        let spas_age = if self.aprk_state == AprkState::Active {
            frame - self.aprk_frame
        } else {
            0
        };
        let mdps_confirmed = mdps_spas_mode.is_none_or(|m| matches!(m, 4 | 5));
        Ok(self.spas_assist_active
            && self.aprk_state == AprkState::Active
            && (spas_age <= SPAS_ASSIST_ECHO_WAIT_FRAMES || mdps_confirmed))
    }

    pub fn update(
        &mut self,
        writer: &mut CanWriter,
        ctx: UpdateContext<'_>,
    ) -> Result<Vec<Frame>, Error> {
        let frame = i64::from(ctx.frame);
        let cs = ctx.cs;
        let cc = ctx.cc;
        let md = ModelSample::read(ctx.model)?;
        let drive = cs.get_gear_shifter()? == GearShifter::Drive;

        // Stock-navigation city pre-signal (`cityLaneSignalRequestMonoTime`).
        let request = md.map_or(0, |m| m.city_request_ns);
        let previous = self.city_request;
        if request != 0 || previous != 0 {
            let bit = md.map_or(0, |m| m.auto_turn_bit);
            let fresh_request = request > self.city_last_request;
            self.city_last_request = self.city_last_request.max(request);
            let opposite_lamp = if bit == 1 {
                cs.get_right_blinker()
            } else {
                cs.get_left_blinker()
            };
            let eligible = request != 0
                && bit != 0
                && self.city_enabled
                && self.blinker_control
                && self.blinker_kick_model
                && cc.get_lat_active()
                && drive
                && cs.get_can_valid()
                && cs.get_city_signal_inputs_valid()
                && !cs.get_steering_pressed()
                && !cs.get_steer_fault_temporary()
                && !cs.get_steer_fault_permanent()
                && !cs.get_navi_tunnel()
                && !cs.get_navi_roundabout()
                && !cs.get_cruise_cancel_state()
                && !cs.get_trailer_connected()
                && self.remote_blinker == 0
                && self.blinker_test == 0
                && self.hazard_test == 0
                && self.spas_steer_test == 0
                && !self.spas_assist_active
                && md.is_some_and(|m| {
                    m.lc_state == Some(LaneChangeState::PreLaneChange)
                        && m.auto_turn_bit == m.lc_dir_bit
                        && m.auto_turn_lane_change
                        && (m.iso_mask & bit) != 0
                })
                && !opposite_lamp;
            if previous != 0 {
                if eligible
                    && previous == request
                    && bit + 2 == self.blinker_side
                    && frame - self.city_start < 800
                {
                    self.blinker_pulse_end = frame + 2;
                } else {
                    self.city_request = 0;
                    self.blinker_pulse_end = 0;
                    if request == 0
                        && md.is_some_and(|m| m.lc_state == Some(LaneChangeState::LaneChangeStarting))
                        && bit != 0
                        && bit + 2 == self.blinker_side
                        && cc.get_lat_active()
                    {
                        self.model_pulse = true;
                        self.blinker_pulse_start = frame;
                        self.blinker_pulse_end = frame
                            + if self.model_flashes != 0 {
                                self.model_flashes * MODEL_FLASH_FRAMES
                            } else {
                                BLINKER_PULSE_FRAMES
                            };
                    }
                }
            } else if eligible
                && fresh_request
                && frame >= self.blinker_pulse_end
                && !(cs.get_left_blinker()
                    || cs.get_right_blinker()
                    || cs.get_blinker_lamp() != 0)
            {
                self.city_request = request;
                self.city_start = frame;
                self.blinker_pulse_start = frame;
                self.blinker_side = bit + 2;
                self.blinker_pulse_end = frame + 2;
                self.driver_crossing_pulse = false;
                self.remote_pulse = false;
                self.tbt_turn_pulse = false;
                self.model_pulse = false;
                self.model_hold.reset();
            }
        }

        let pulse = self.kick_pulse(frame, cs, md.as_ref(), ctx.steer_threshold)?;
        let spas_park = self.spas_steer_test != 0
            && cs.get_gear_shifter()? == GearShifter::Park
            && cs.get_standstill()
            && !cs.get_steering_pressed()
            && !cs.get_gas_pressed();
        let spas_assist = self.spas_assist_active && !spas_park;
        let spas = spas_park || spas_assist;
        let opposite = if self.blinker_side == 3 {
            cs.get_right_blinker()
        } else {
            cs.get_left_blinker()
        };
        let kick = self.blinker_control && drive && pulse && !opposite;
        let remote = self.remote_pulse && pulse;
        if !(kick || remote) {
            self.driver_crossing_pulse = false;
            self.blinker_pulse_end = self.blinker_pulse_end.min(frame);
            self.model_pulse = false;
            self.tbt_turn_pulse = false;
        }

        let mut haz_mode = if ctx.has_adrv_1ea { 0 } else { self.hazard_test };
        if !matches!(haz_mode, 0..=2)
            && (ctx.rx.controls_ready_count <= HAZARD_SPAS2_READY || ctx.rx.seen_cam_1ea)
        {
            haz_mode = 0;
        }
        if haz_mode != 3 {
            self.hazard_shot_sent = false;
        }
        let hazard = matches!(haz_mode, 1 | 2) || (haz_mode == 3 && !self.hazard_shot_sent);
        let alternate = haz_mode == 4;
        let mut raw = if (HAZARD_RAW_FIRST..=HAZARD_RAW_FIRST + 7).contains(&haz_mode) {
            Some(haz_mode - HAZARD_RAW_FIRST)
        } else {
            None
        };
        if haz_mode == 5 {
            raw = Some(
                if ((frame - self.aprk_frame).div_euclid(HAZARD_STOCK_FRAMES))
                    .rem_euclid(2)
                    == 0
                {
                    2
                } else {
                    1
                },
            );
        }
        let want = matches!(self.blinker_test, 1 | 2)
            || kick
            || remote
            || spas
            || hazard
            || alternate
            || raw.is_some();
        let spas2_only = if spas { 0 } else { self.spas2_only };
        let now = ctx.rx.can_nanos;
        let stock = ctx.rx.stock_nanos;
        let ack = ctx.rx.ack_nanos;
        let stock_age = now as i64 - stock as i64;
        let cache_age = now as i64 - self.aprk_no_reply_at as i64;
        if self.blinker_kick_mode == 0
            || !self.blinker_control
            || !ctx.kick_output_ready
            || !(0..APRK_QUIET_NANOS).contains(&stock_age)
            || ack > self.aprk_no_reply_at
            || !(0..APRK_NO_REPLY_CACHE_NANOS).contains(&cache_age)
        {
            self.aprk_no_reply_at = 0;
        }

        let mut ret = Vec::new();
        let allow_spas_tx = spas_steer_tx_allowed(cc, cs, ctx.panda_controls_allowed)?;
        if spas && ctx.candidate == "KIA_EV4" && f64::from(cs.get_steering_angle_deg()).abs() > ctx.angle_max {
            return self.give_back(writer, ctx.bus, want, allow_spas_tx);
        }
        if !want {
            return self.give_back(writer, ctx.bus, want, allow_spas_tx);
        }
        if self.aprk_state != AprkState::Idle && spas2_only != self.aprk_spas2_only {
            for &bus in &self.aprk_buses {
                ret.push(Frame {
                    address: APRK_ADDR,
                    bus,
                    data: APRK_DEFAULT_SESSION.to_vec(),
                });
            }
            self.aprk_state = AprkState::Idle;
            self.aprk_buses.clear();
            return Ok(ret);
        }
        match self.aprk_state {
            AprkState::Idle if matches!(spas2_only, 1 | 3 | 4) => {
                let start = if spas2_burst_on(spas2_only).is_some() {
                    frame.max(self.spas2_sent + SPAS2_BURST_OFF + 1)
                } else {
                    frame
                };
                self.aprk_state = AprkState::Active;
                self.aprk_frame = start;
                self.aprk_nanos = now;
                self.aprk_acked = false;
                self.aprk_spas2_only = spas2_only;
            }
            AprkState::Idle => {
                if self.aprk_no_reply_at != 0 && !spas {
                    self.aprk_state = AprkState::Active;
                    self.aprk_frame = frame;
                    self.aprk_nanos = now;
                    self.aprk_acked = false;
                    self.aprk_spas2_only = spas2_only;
                } else {
                    self.aprk_buses = vec![ctx.bus.ecan, ctx.bus.acan];
                    self.aprk_spas2_only = spas2_only;
                    for &bus in &self.aprk_buses {
                        ret.push(Frame {
                            address: APRK_ADDR,
                            bus,
                            data: APRK_EXT_SESSION.to_vec(),
                        });
                    }
                    self.aprk_state = AprkState::Ask;
                    self.aprk_frame = frame;
                    self.aprk_nanos = now;
                }
            }
            AprkState::Ask => {
                if ack >= self.aprk_nanos && ack > 0 {
                    self.aprk_no_reply_at = 0;
                    for &bus in &self.aprk_buses {
                        ret.push(Frame {
                            address: APRK_ADDR,
                            bus,
                            data: APRK_COM_DISABLE.to_vec(),
                        });
                    }
                    self.aprk_state = AprkState::WaitQuiet;
                    self.aprk_frame = frame;
                } else if frame - self.aprk_frame >= APRK_REPLY_FRAMES {
                    if spas_park || (!spas_assist && self.blinker_kick_mode == 0) {
                        return self.give_back(writer, ctx.bus, want, allow_spas_tx);
                    }
                    self.aprk_state = AprkState::Active;
                    self.aprk_frame = frame;
                    self.aprk_nanos = now;
                    self.aprk_acked = false;
                    if spas_assist {
                        self.spas_angle = f64::from(cs.get_steering_angle_deg());
                    } else if pulse && !matches!(self.blinker_test, 1 | 2) {
                        self.restart_pulse(frame);
                    }
                    if (0..APRK_QUIET_NANOS).contains(&stock_age) {
                        self.aprk_no_reply_at = now;
                    }
                }
            }
            AprkState::WaitQuiet => {
                if frame - self.aprk_frame >= APRK_QUIET_FRAMES && stock_age >= APRK_QUIET_NANOS {
                    self.aprk_state = AprkState::Active;
                    self.aprk_frame = frame;
                    self.aprk_nanos = now;
                    self.aprk_acked = true;
                    if spas {
                        self.spas_angle = f64::from(cs.get_steering_angle_deg());
                    } else if pulse && !matches!(self.blinker_test, 1 | 2) {
                        self.restart_pulse(frame);
                    }
                } else if frame - self.aprk_frame >= APRK_REPLY_FRAMES {
                    return self.give_back(writer, ctx.bus, want, allow_spas_tx);
                }
            }
            AprkState::Active => {
                if self.aprk_acked && stock > self.aprk_nanos {
                    return self.give_back(writer, ctx.bus, want, allow_spas_tx);
                }
                if frame.rem_euclid(100) == 0 {
                    for &bus in &self.aprk_buses {
                        ret.push(Frame {
                            address: APRK_ADDR,
                            bus,
                            data: APRK_TESTER_PRESENT.to_vec(),
                        });
                    }
                }
                if spas {
                    let mode = if frame - self.aprk_frame <= SPAS_STEER_ASK_FRAMES {
                        4
                    } else {
                        5
                    };
                    if spas_assist {
                        let target = self
                            .spas_assist_target
                            .clamp(-STEER_ANGLE_TEST_MAX, STEER_ANGLE_TEST_MAX);
                        if mode == 4 {
                            // Hold actual wheel angle during mode 4 handshake so mode 5 starts with 0 deg step error.
                            self.spas_angle = f64::from(cs.get_steering_angle_deg());
                        } else {
                            self.spas_angle = target.clamp(
                                self.spas_angle - SPAS_ASSIST_RATE,
                                self.spas_angle + SPAS_ASSIST_RATE,
                            );
                        }
                        self.spas_assist_sending = true;
                    } else {
                        let target = f64::from(self.spas_steer_test)
                            .clamp(-STEER_ANGLE_TEST_MAX, STEER_ANGLE_TEST_MAX);
                        self.spas_angle = target.clamp(
                            self.spas_angle - SPAS_STEER_RATE,
                            self.spas_angle + SPAS_STEER_RATE,
                        );
                    }
                    if ctx.candidate == "KIA_EV4" {
                        self.spas_angle = self.spas_angle.clamp(-ctx.angle_max, ctx.angle_max);
                    }
                    ret.extend(create_spas_steer(writer, ctx.bus, mode, self.spas_angle)?);
                    return Ok(ret);
                }
                if haz_mode == 3
                    && self.hazard_shot_sent
                    && !self.aprk_acked
                    && self.blinker_kick_mode == 1
                    && frame - self.hazard_shot_frame < HAZARD_SHOT_HOLD_FRAMES
                {
                    return Ok(ret);
                }
                if !self.aprk_acked && self.blinker_kick_mode == 2 && frame.rem_euclid(4) != 0 {
                    return Ok(ret);
                }
                if let Some(burst) = spas2_burst_on(spas2_only) {
                    let k = frame - self.aprk_frame;
                    if k < 0 || k.rem_euclid(burst + SPAS2_BURST_OFF) >= burst {
                        return Ok(ret);
                    }
                }
                let side = (frame.div_euclid(HAZARD_ALT_FRAMES)).rem_euclid(2);
                let left = (pulse && self.blinker_side == 3)
                    || self.blinker_test == 1
                    || (alternate && side == 0);
                let right = (pulse && self.blinker_side == 4)
                    || self.blinker_test == 2
                    || (alternate && side == 1);
                let haz = hazard && (haz_mode == 3 || hazard_request(haz_mode, frame));
                ret.extend(create_spas_messages(
                    writer,
                    ctx.bus,
                    left,
                    right,
                    ctx.spas2_template,
                    haz,
                    spas2_only == 0,
                    raw,
                )?);
                self.spas2_sent = frame;
                if haz_mode == 3 && haz {
                    self.hazard_shot_sent = true;
                    self.hazard_shot_frame = frame;
                }
            }
            AprkState::Failed => {}
        }
        Ok(ret)
    }

    fn give_back(
        &mut self,
        writer: &mut CanWriter,
        bus: CanBus,
        want: bool,
        allow_mode3: bool,
    ) -> Result<Vec<Frame>, Error> {
        let mut ret = Vec::new();
        if self.spas_assist_sending {
            if allow_mode3 {
                ret.extend(create_spas_steer(writer, bus, 3, 0.0)?);
            } else {
                ret.push(writer.frame("SPAS1", bus.ecan, &Values::new(), None)?);
            }
            self.spas_assist_sending = false;
        }
        for &aprk_bus in &self.aprk_buses {
            ret.push(Frame {
                address: APRK_ADDR,
                bus: aprk_bus,
                data: APRK_DEFAULT_SESSION.to_vec(),
            });
        }
        self.aprk_state = if want {
            AprkState::Failed
        } else {
            AprkState::Idle
        };
        self.aprk_buses.clear();
        Ok(ret)
    }

    fn restart_pulse(&mut self, frame: i64) {
        let length = self.blinker_pulse_end - self.blinker_pulse_start;
        self.blinker_pulse_start = frame;
        self.blinker_pulse_end = frame + length;
    }

    fn kick_pulse(
        &mut self,
        frame: i64,
        cs: car_state::Reader<'_>,
        md: Option<&ModelSample>,
        steer_threshold: f64,
    ) -> Result<bool, Error> {
        let drive = cs.get_gear_shifter()? == GearShifter::Drive
            && !cs.get_cruise_cancel_state()
            && cs.get_blinker_lever() == 0
            && !cs.get_trailer_connected();
        let lamp = cs.get_left_blinker() || cs.get_right_blinker();
        let tunnel = cs.get_navi_tunnel() || cs.get_navi_roundabout();
        let lc_state = md.and_then(|m| m.lc_state);
        let changing = matches!(
            lc_state,
            Some(LaneChangeState::LaneChangeStarting | LaneChangeState::LaneChangeFinishing)
        );
        // Changing the manual indicator switch must never cancel a TBT, model or remote pulse.
        let crossing_enabled = self.driver_crossing_signal
            && self.blinker_control
            && cs.get_can_valid()
            && !cs.get_can_timeout();
        // Stop sending on a real lever action so a later SPAS frame cannot
        // re-tag the driver's signal. Discard pre-gap history on invalid CAN.
        if self.driver_crossing_signal && !crossing_enabled {
            self.lane_crossing = LaneCrossing::default();
        }
        if self.driver_crossing_pulse
            && (!crossing_enabled || !drive || tunnel || frame >= self.blinker_pulse_end)
        {
            self.driver_crossing_pulse = false;
            self.blinker_pulse_end = self.blinker_pulse_end.min(frame);
        }
        let mut side = if crossing_enabled {
            self.lane_crossing.update(
                md,
                frame as f64 * 0.01,
                drive && !lamp && !tunnel && !changing,
                f64::from(cs.get_steering_torque()),
                steer_threshold,
            )
        } else {
            0
        };
        for (i, line) in [cs.get_left_lane_line(), cs.get_right_lane_line()]
            .into_iter()
            .enumerate()
        {
            if line.div_euclid(10) == 2 {
                self.yellow_until[i] = frame + YELLOW_HOLD_FRAMES;
            }
        }
        if self.city_request != 0 || frame < self.blinker_pulse_end {
            side = 0;
        }
        if side != 0 && frame < self.yellow_until[usize::from(side - 3)] {
            side = 0;
        }
        let mut model = false;
        if let (Some(md), Some(state)) = (md, lc_state) {
            let prev = self.lane_change_prev;
            let bit = md.lc_dir_bit;
            model = state == LaneChangeState::LaneChangeStarting
                && prev != Some(state)
                && bit != 0
                && self.blinker_control
                && self.blinker_kick_model
                && drive
                && !lamp
                && !tunnel
                && !cs.get_cruise_cancel_state()
                && (md.iso_mask & bit) != 0;
            self.lane_change_prev = Some(state);
            if model {
                side = bit + 2;
            } else if self.model_flashes != 0
                && prev == Some(LaneChangeState::LaneChangeFinishing)
                && Some(state) != prev
            {
                self.model_pulse = false;
            } else if state == LaneChangeState::Off
                && self.model_pulse
                && frame < self.blinker_pulse_end
            {
                self.blinker_pulse_end = frame;
                self.model_pulse = false;
            } else if self.model_pulse
                && self.model_flashes == 0
                && changing
                && frame < self.blinker_pulse_end
                && frame - self.blinker_pulse_start < MODEL_HOLD_MAX_FRAMES
                && self.model_hold.active(self.blinker_side, md.lanes)
            {
                self.blinker_pulse_end = self.blinker_pulse_end.max(frame + MODEL_HOLD_GAP_FRAMES);
            }
        }
        let tbt_turn_bit = md
            .filter(|m| !m.auto_turn_lane_change)
            .map_or(0, |m| m.auto_turn_bit);
        if tbt_turn_bit == 0 {
            self.tbt_turn_timed_out = false;
        }
        let tbt_opposite = match tbt_turn_bit {
            1 => cs.get_right_blinker(),
            2 => cs.get_left_blinker(),
            _ => false,
        };
        let tbt_turn_ok = tbt_turn_bit != 0
            && !changing
            && self.blinker_control
            && self.blinker_kick_model
            && drive
            && !tunnel
            && !tbt_opposite
            && md.is_some_and(|m| (m.iso_mask & tbt_turn_bit) != 0);
        if self.tbt_turn_pulse {
            if !tbt_turn_ok || tbt_turn_bit + 2 != self.blinker_side {
                self.blinker_pulse_end = self.blinker_pulse_end.min(frame);
                self.tbt_turn_pulse = false;
            } else if frame - self.blinker_pulse_start >= TBT_TURN_HOLD_MAX_FRAMES {
                self.blinker_pulse_end = self.blinker_pulse_end.min(frame);
                self.tbt_turn_pulse = false;
                self.tbt_turn_timed_out = true;
            } else if frame < self.blinker_pulse_end {
                self.blinker_pulse_end = self.blinker_pulse_end.max(frame + MODEL_HOLD_GAP_FRAMES);
            }
        }
        let mut tbt_turn_start = false;
        if tbt_turn_ok
            && !self.tbt_turn_pulse
            && !self.tbt_turn_timed_out
            && !model
            && !self.model_pulse
            && !self.remote_pulse
            && (!lamp
                || self.blinker_side == tbt_turn_bit + 2
                || md.is_some_and(|m| (m.iso_mask & tbt_turn_bit) != 0))
        {
            side = tbt_turn_bit + 2;
            tbt_turn_start = true;
        }
        let remote = std::mem::take(&mut self.remote_blinker);
        if remote != 0 {
            side = remote;
        }
        if side != 0 {
            let length = if remote != 0 {
                REMOTE_FLASHES * MODEL_FLASH_FRAMES
            } else if tbt_turn_start {
                BLINKER_PULSE_FRAMES
            } else if self.model_flashes != 0 && model {
                self.model_flashes * MODEL_FLASH_FRAMES
            } else {
                BLINKER_PULSE_FRAMES
            };
            self.blinker_side = side;
            self.blinker_pulse_start = frame;
            self.blinker_pulse_end = frame + length;
            self.model_pulse = model;
            self.tbt_turn_pulse = tbt_turn_start && remote == 0;
            self.driver_crossing_pulse = !model && !tbt_turn_start && remote == 0;
            self.model_hold.reset();
            self.remote_pulse = remote != 0;
        }
        if !drive && !self.remote_pulse {
            self.blinker_pulse_end = self.blinker_pulse_end.min(frame);
            self.model_pulse = false;
            self.tbt_turn_pulse = false;
        }
        if frame >= self.blinker_pulse_end {
            self.driver_crossing_pulse = false;
            self.remote_pulse = false;
            self.tbt_turn_pulse = false;
        }
        Ok(frame < self.blinker_pulse_end)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::Builder;
    use std::path::Path;

    #[test]
    fn driver_crossing_is_opt_in_and_never_labels_a_remote_or_tbt_pulse() {
        let mut msg = Builder::new_default();
        let mut cs = msg.init_root::<car_state::Builder>();
        cs.set_gear_shifter(GearShifter::Drive);
        cs.set_steering_torque(300.);
        cs.set_can_valid(true);
        let cs = cs.into_reader();
        for enabled in [false, true] {
            let mut aprk = AprkBlinkers {
                blinker_control: true,
                blinker_kick_model: true,
                driver_crossing_signal: enabled,
                ..Default::default()
            };
            for i in 0..=7 {
                let d = f64::from(i) * 0.1;
                let md = ModelSample {
                    frame_id: i,
                    lanes: Some([-1.55 + d, 1.55 + d]),
                    probs: Some([0.95; 2]),
                    ..Default::default()
                };
                aprk.kick_pulse(i64::from(i) * 5, cs, Some(&md), 250.)
                    .unwrap();
            }
            assert_eq!(aprk.driver_crossing_pulse(), enabled);
            aprk.driver_crossing_signal = false;
            assert!(!aprk.kick_pulse(36, cs, None, 250.).unwrap());
            assert!(!aprk.driver_crossing_pulse());
            let turn = ModelSample {
                auto_turn_bit: 2,
                iso_mask: 2,
                ..Default::default()
            };
            assert!(aprk.kick_pulse(37, cs, Some(&turn), 250.).unwrap());
            assert!(!aprk.driver_crossing_pulse());
            aprk.set_remote_blinker(3);
            assert!(aprk.kick_pulse(38, cs, None, 250.).unwrap());
            assert!(!aprk.driver_crossing_pulse());
        }
    }

    #[test]
    fn steering_only_pulse_stops_on_invalid_can_timeout_or_lever() {
        for (valid, timeout, lever) in [(false, false, 0), (true, true, 0), (true, false, 1)] {
            let mut msg = Builder::new_default();
            let mut cs = msg.init_root::<car_state::Builder>();
            cs.set_gear_shifter(GearShifter::Drive);
            cs.set_can_valid(valid);
            cs.set_can_timeout(timeout);
            cs.set_blinker_lever(lever);
            let mut aprk = AprkBlinkers {
                blinker_control: true,
                driver_crossing_signal: true,
                driver_crossing_pulse: true,
                blinker_pulse_end: 100,
                ..Default::default()
            };
            aprk.lane_crossing.torque.push((0.4, 300.));
            assert!(!aprk.kick_pulse(50, cs.into_reader(), None, 250.).unwrap());
            assert!(!aprk.driver_crossing_pulse());
            if !valid || timeout {
                assert!(aprk.lane_crossing.torque.is_empty());
            }
        }
    }

    fn test_bus() -> CanBus {
        CanBus {
            ecan: 0,
            acan: 1,
            cam: 2,
        }
    }

    fn test_writer() -> CanWriter {
        let dbc = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        CanWriter::new(&dbc).expect("hyundai_canfd_generated.dbc")
    }

    #[test]
    fn ev4_park_dtc_clear_emits_schedule_once_per_lat_active_cycle() {
        let bus = test_bus();
        let mut clear = Ev4ParkDtcClear::new("KIA_EV4", f::HDA2 | f::CAMERA_SCC);
        let mut emitted = Vec::new();
        for frame in 0..40 {
            emitted.extend(
                clear
                    .step(frame, bus, false, false, true, true)
                    .unwrap()
                    .into_iter()
                    .map(|m| (frame, m.bus, m.address, m.data)),
            );
        }
        assert_eq!(emitted.len(), 8);
        assert_eq!(
            emitted[0],
            (5, 0, 0x7c4, vec![0x04, 0x14, 0xff, 0xff, 0xff, 0, 0, 0])
        );
        assert_eq!(
            emitted[1],
            (5, 2, 0x730, vec![0x04, 0x14, 0xff, 0xff, 0xff, 0, 0, 0])
        );
        assert_eq!(emitted[2].0, 11);
        assert_eq!(emitted[4].0, 16);
        assert_eq!(
            emitted[6],
            (21, 0, 0x7c4, vec![0x02, 0x10, 0x01, 0, 0, 0, 0, 0])
        );
        assert_eq!(
            emitted[7],
            (21, 2, 0x730, vec![0x02, 0x10, 0x01, 0, 0, 0, 0, 0])
        );
        // Stays silent until lat_active sets dirty again.
        assert!(clear.step(50, bus, false, false, true, true).unwrap().is_empty());
        assert!(clear.step(51, bus, true, true, false, false).unwrap().is_empty());
        let mut second = Vec::new();
        for frame in 60..90 {
            second.extend(clear.step(frame, bus, false, false, true, true).unwrap());
        }
        assert_eq!(second.len(), 8);
    }

    #[test]
    fn ev4_park_dtc_clear_disabled_on_other_models_or_without_camera_scc() {
        let bus = test_bus();
        let mut other = Ev4ParkDtcClear::new("HYUNDAI_IONIQ_5", f::HDA2 | f::CAMERA_SCC);
        let mut no_cam = Ev4ParkDtcClear::new("KIA_EV4", f::HDA2);
        for frame in 0..30 {
            assert!(other.step(frame, bus, false, false, true, true).unwrap().is_empty());
            assert!(no_cam.step(frame, bus, false, false, true, true).unwrap().is_empty());
        }
    }

    #[test]
    fn steering_signal_requires_both_settings_and_resets_stale_intent() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let mut aprk = AprkBlinkers::default();
        params.put_bool("CanfdBlinkerKick", true).unwrap();
        aprk.refresh(0, "KIA_K8_HEV_PE", &params).unwrap();
        assert!(!aprk.driver_crossing_signal);
        params.put_bool("ManualLaneChangeIndicator", true).unwrap();
        aprk.refresh(25, "KIA_K8_HEV_PE", &params).unwrap();
        assert!(aprk.driver_crossing_signal);
        aprk.lane_crossing.torque.push((0.4, 300.));
        params.put_bool("CanfdBlinkerKick", false).unwrap();
        aprk.refresh(75, "KIA_K8_HEV_PE", &params).unwrap();
        assert!(!aprk.driver_crossing_signal);
        assert!(aprk.lane_crossing.torque.is_empty());
    }

    #[test]
    fn aprk_tbt_turn_handshake_and_spas_output_match_python() {
        let mut writer = test_writer();
        let bus = test_bus();
        let mut aprk = AprkBlinkers::default();
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        params.put_bool("CanfdBlinkerKick", true).unwrap();
        params.put("CanfdBlinkerKickMode", b"1").unwrap();
        params.put("CanfdBlinkerKickModelMode", b"3").unwrap();
        aprk.refresh(0, "KIA_EV4", &params).unwrap();
        assert!(aprk.should_run(0));

        let mut cc_msg = Builder::new_default();
        cc_msg.init_root::<car_control::Builder<'_>>().set_lat_active(true);
        let mut cs_msg = Builder::new_default();
        {
            let mut cs = cs_msg.init_root::<car_state::Builder<'_>>();
            cs.set_gear_shifter(GearShifter::Drive);
            cs.set_can_valid(true);
        }
        let mut md_msg = Builder::new_default();
        {
            let md = md_msg.init_root::<model_data_v2::Builder<'_>>();
            let mut meta = md.init_meta();
            meta.set_auto_turn_signal(LaneChangeDirection::Right);
            meta.set_auto_turn_signal_lane_change(false);
            meta.set_indicator_isolation_mask(2);
        }

        let rx = AprkRxState::default();
        // Frame 0: sends 0x7b1 extended session on both ECAN(0) and ACAN(1).
        let f0 = aprk
            .update(
                &mut writer,
                UpdateContext {
                    frame: 0,
                    candidate: "KIA_EV4",
                    flags: f::CANFD | f::HDA2 | f::CAMERA_SCC,
                    bus,
                    steer_threshold: 250.0,
                    angle_max: 175.0,
                    rx: &rx,
                    has_adrv_1ea: true,
                    spas2_template: None,
                    cc: cc_msg.get_root_as_reader().unwrap(),
                    cs: cs_msg.get_root_as_reader().unwrap(),
                    model: Some(md_msg.get_root_as_reader().unwrap()),
                    kick_output_ready: false,
                    panda_controls_allowed: None,
                },
            )
            .unwrap();
        assert_eq!(f0.len(), 2);
        assert_eq!((f0[0].bus, f0[0].address, f0[0].data.as_slice()), (0, 0x7b1, &APRK_EXT_SESSION[..]));
        assert_eq!((f0[1].bus, f0[1].address, f0[1].data.as_slice()), (1, 0x7b1, &APRK_EXT_SESSION[..]));

        // After 40 frames with no reply, transitions to Active piggyback; frame 41 sends SPAS1 + SPAS2.
        let mut spas_frames = Vec::new();
        for frame in 1..=45 {
            let out = aprk
                .update(
                    &mut writer,
                    UpdateContext {
                        frame,
                        candidate: "KIA_EV4",
                        flags: f::CANFD | f::HDA2 | f::CAMERA_SCC,
                        bus,
                        steer_threshold: 250.0,
                        angle_max: 175.0,
                        rx: &rx,
                        has_adrv_1ea: true,
                        spas2_template: None,
                        cc: cc_msg.get_root_as_reader().unwrap(),
                        cs: cs_msg.get_root_as_reader().unwrap(),
                        model: Some(md_msg.get_root_as_reader().unwrap()),
                        kick_output_ready: false,
                        panda_controls_allowed: None,
                    },
                )
                .unwrap();
            if frame == 41 {
                spas_frames = out;
            }
        }
        assert_eq!(spas_frames.len(), 2);
        assert_eq!((spas_frames[0].bus, spas_frames[0].address), (0, 0x165));
        assert_eq!((spas_frames[1].bus, spas_frames[1].address), (0, 0x16a));
        // BLINKER_CONTROL=4 (right) at bit 133 (byte 16 bits 5..7 -> 4 << 5 = 0x80).
        assert_eq!(spas_frames[1].data[16], 0x80);

        // When turn cue clears, restores default session 0x7b1 (10 01) on ECAN and ACAN.
        let mut md_off = Builder::new_default();
        md_off.init_root::<model_data_v2::Builder<'_>>().init_meta();
        let end = aprk
            .update(
                &mut writer,
                UpdateContext {
                    frame: 46,
                    candidate: "KIA_EV4",
                    flags: f::CANFD | f::HDA2 | f::CAMERA_SCC,
                    bus,
                    steer_threshold: 250.0,
                    angle_max: 175.0,
                    rx: &rx,
                    has_adrv_1ea: true,
                    spas2_template: None,
                    cc: cc_msg.get_root_as_reader().unwrap(),
                    cs: cs_msg.get_root_as_reader().unwrap(),
                    model: Some(md_off.get_root_as_reader().unwrap()),
                    kick_output_ready: false,
                    panda_controls_allowed: None,
                },
            )
            .unwrap();
        assert_eq!(end.len(), 2);
        assert_eq!((end[0].bus, end[0].address, end[0].data.as_slice()), (0, 0x7b1, &APRK_DEFAULT_SESSION[..]));
        assert_eq!((end[1].bus, end[1].address, end[1].data.as_slice()), (1, 0x7b1, &APRK_DEFAULT_SESSION[..]));
    }

    #[test]
    fn spas_steer_assist_handoff_yields_lkas_and_sends_mode3_on_exit() {
        let mut writer = test_writer();
        let bus = test_bus();
        let mut aprk = AprkBlinkers::default();
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        params.put("SpasSteerAssist", b"15").unwrap();
        aprk.refresh(0, "HYUNDAI_IONIQ_5_PE", &params).unwrap();

        let make_cc = |target_deg: f32| {
            let mut msg = Builder::new_default();
            {
                let mut cc = msg.init_root::<car_control::Builder<'_>>();
                cc.set_enabled(true);
                cc.set_lat_active(true);
                cc.init_actuators().set_steering_angle_deg(target_deg);
            }
            msg
        };
        let make_cs = |actual_deg: f32, v_kph: f32| {
            let mut msg = Builder::new_default();
            {
                let mut cs = msg.init_root::<car_state::Builder<'_>>();
                cs.set_gear_shifter(GearShifter::Drive);
                cs.set_can_valid(true);
                cs.set_steering_angle_deg(actual_deg);
                cs.set_v_ego_raw(v_kph / 3.6);
            }
            msg
        };

        let flags = f::CANFD | f::HDA2 | f::CAMERA_SCC | f::ANGLE_CONTROL;
        let cc_hi = make_cc(170.0);
        let cs_near = make_cs(155.0, 10.0);
        let rx = AprkRxState::default();

        // Frame 0: enters spas_assist_active, not yet Active so LKAS does not yield yet.
        let owns = aprk
            .update_spas_assist(
                0,
                flags,
                cc_hi.get_root_as_reader().unwrap(),
                cs_near.get_root_as_reader().unwrap(),
                Some(3),
                Some(true),
            )
            .unwrap();
        assert!(aprk.spas_assist_active());
        assert!(!owns);
        assert!(aprk.should_run(flags));

        // Drive APRK handshake through Ask (40 frames) into piggyback Active.
        for frame in 0..=40 {
            let _ = aprk
                .update_spas_assist(
                    frame,
                    flags,
                    cc_hi.get_root_as_reader().unwrap(),
                    cs_near.get_root_as_reader().unwrap(),
                    Some(3),
                    Some(true),
                )
                .unwrap();
            let _ = aprk
                .update(
                    &mut writer,
                    UpdateContext {
                        frame,
                        candidate: "HYUNDAI_IONIQ_5_PE",
                        flags,
                        bus,
                        steer_threshold: 250.0,
                        angle_max: 175.0,
                        rx: &rx,
                        has_adrv_1ea: true,
                        spas2_template: None,
                        cc: cc_hi.get_root_as_reader().unwrap(),
                        cs: cs_near.get_root_as_reader().unwrap(),
                        model: None,
                        kick_output_ready: false,
                        panda_controls_allowed: Some(true),
                    },
                )
                .unwrap();
        }
        // Frame 41: Active inside echo wait window -> LKAS yields and SPAS1 mode 4 is sent.
        let owns = aprk
            .update_spas_assist(
                41,
                flags,
                cc_hi.get_root_as_reader().unwrap(),
                cs_near.get_root_as_reader().unwrap(),
                Some(4),
                Some(true),
            )
            .unwrap();
        assert!(owns);
        let f41 = aprk
            .update(
                &mut writer,
                UpdateContext {
                    frame: 41,
                    candidate: "HYUNDAI_IONIQ_5_PE",
                    flags,
                    bus,
                    steer_threshold: 250.0,
                    angle_max: 175.0,
                    rx: &rx,
                    has_adrv_1ea: true,
                    spas2_template: None,
                    cc: cc_hi.get_root_as_reader().unwrap(),
                    cs: cs_near.get_root_as_reader().unwrap(),
                    model: None,
                    kick_output_ready: false,
                    panda_controls_allowed: Some(true),
                },
            )
            .unwrap();
        assert!(aprk.spas_assist_sending());
        assert!(f41.iter().any(|f| f.address == 0x165 && f.bus == bus.ecan));

        // Frame 56 (age 16 > SPAS_ASSIST_ECHO_WAIT_FRAMES=15) with MDPS mode=3 -> rejected + cooldown.
        let owns_reject = aprk
            .update_spas_assist(
                56,
                flags,
                cc_hi.get_root_as_reader().unwrap(),
                cs_near.get_root_as_reader().unwrap(),
                Some(3),
                Some(true),
            )
            .unwrap();
        assert!(!owns_reject);
        assert!(!aprk.spas_assist_active());
        assert!(aprk.should_run(flags));
        let exit_frames = aprk
            .update(
                &mut writer,
                UpdateContext {
                    frame: 56,
                    candidate: "HYUNDAI_IONIQ_5_PE",
                    flags,
                    bus,
                    steer_threshold: 250.0,
                    angle_max: 175.0,
                    rx: &rx,
                    has_adrv_1ea: true,
                    spas2_template: None,
                    cc: cc_hi.get_root_as_reader().unwrap(),
                    cs: cs_near.get_root_as_reader().unwrap(),
                    model: None,
                    kick_output_ready: false,
                    panda_controls_allowed: Some(true),
                },
            )
            .unwrap();
        assert!(!aprk.spas_assist_sending());
        // Emits SPAS1 mode 3 exit frame followed by 0x7b1 default session on ECAN + ACAN.
        assert_eq!(exit_frames.len(), 3);
        assert_eq!(exit_frames[0].address, 0x165);
        assert_eq!(exit_frames[0].data[3], 0x4b);
        assert_eq!(exit_frames[1].address, 0x7b1);
        assert_eq!(exit_frames[2].address, 0x7b1);
        // Cooldown blocks re-entry until frame 156.
        let _ = aprk
            .update_spas_assist(
                100,
                flags,
                cc_hi.get_root_as_reader().unwrap(),
                cs_near.get_root_as_reader().unwrap(),
                Some(4),
                Some(true),
            )
            .unwrap();
        assert!(!aprk.spas_assist_active());
        let _ = aprk
            .update_spas_assist(
                156,
                flags,
                cc_hi.get_root_as_reader().unwrap(),
                cs_near.get_root_as_reader().unwrap(),
                Some(4),
                Some(true),
            )
            .unwrap();
        assert!(aprk.spas_assist_active());
    }

    #[test]
    fn spas_steer_assist_blocks_braking_or_disengaged_and_exits_neutral() {
        let mut writer = test_writer();
        let bus = test_bus();
        let mut aprk = AprkBlinkers::default();
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        params.put("SpasSteerAssist", b"10").unwrap();
        aprk.refresh(0, "KIA_EV4", &params).unwrap();

        let make_cc = |enabled: bool, lat_active: bool, target_deg: f32| {
            let mut msg = Builder::new_default();
            {
                let mut cc = msg.init_root::<car_control::Builder<'_>>();
                cc.set_enabled(enabled);
                cc.set_lat_active(lat_active);
                cc.init_actuators().set_steering_angle_deg(target_deg);
            }
            msg
        };
        let make_cs = |actual_deg: f32, v_kph: f32, brake: bool| {
            let mut msg = Builder::new_default();
            {
                let mut cs = msg.init_root::<car_state::Builder<'_>>();
                cs.set_gear_shifter(GearShifter::Drive);
                cs.set_can_valid(true);
                cs.set_steering_angle_deg(actual_deg);
                cs.set_v_ego_raw(v_kph / 3.6);
                cs.set_brake_pressed(brake);
                let mut wheels = cs.init_wheel_speeds();
                wheels.set_fl(v_kph / 3.6);
                wheels.set_fr(v_kph / 3.6);
                wheels.set_rl(v_kph / 3.6);
                wheels.set_rr(v_kph / 3.6);
            }
            msg
        };

        let flags = f::CANFD | f::HDA2 | f::CAMERA_SCC | f::ANGLE_CONTROL;
        let rx = AprkRxState::default();

        // v=9.7 kph, brk=1, en=0, lat=1 (AlwaysLateral): must NOT activate SPAS assist.
        let cc_always = make_cc(false, true, 175.0);
        let cs_braking = make_cs(160.0, 9.7, true);
        let owns = aprk
            .update_spas_assist(
                0,
                flags,
                cc_always.get_root_as_reader().unwrap(),
                cs_braking.get_root_as_reader().unwrap(),
                Some(3),
                Some(false),
            )
            .unwrap();
        assert!(!owns);
        assert!(!aprk.spas_assist_active());

        // Enter SPAS assist properly while engaged and not braking.
        let cc_on = make_cc(true, true, 175.0);
        let cs_ok = make_cs(160.0, 9.7, false);
        for frame in 0..=41 {
            let _ = aprk
                .update_spas_assist(
                    frame,
                    flags,
                    cc_on.get_root_as_reader().unwrap(),
                    cs_ok.get_root_as_reader().unwrap(),
                    Some(4),
                    Some(true),
                )
                .unwrap();
            let _ = aprk
                .update(
                    &mut writer,
                    UpdateContext {
                        frame,
                        candidate: "KIA_EV4",
                        flags,
                        bus,
                        steer_threshold: 250.0,
                        angle_max: 175.0,
                        rx: &rx,
                        has_adrv_1ea: true,
                        spas2_template: None,
                        cc: cc_on.get_root_as_reader().unwrap(),
                        cs: cs_ok.get_root_as_reader().unwrap(),
                        model: None,
                        kick_output_ready: false,
                        panda_controls_allowed: Some(true),
                    },
                )
                .unwrap();
        }
        assert!(aprk.spas_assist_sending());

        // v=0.8 kph, brk=1, en=0, lat=0: must deactivate and emit neutral zeroed 0x165.
        let cc_off = make_cc(false, false, 175.0);
        let cs_slow_brk = make_cs(160.0, 0.8, true);
        let owns = aprk
            .update_spas_assist(
                42,
                flags,
                cc_off.get_root_as_reader().unwrap(),
                cs_slow_brk.get_root_as_reader().unwrap(),
                Some(4),
                Some(false),
            )
            .unwrap();
        assert!(!owns);
        assert!(!aprk.spas_assist_active());
        let exit = aprk
            .update(
                &mut writer,
                UpdateContext {
                    frame: 42,
                    candidate: "KIA_EV4",
                    flags,
                    bus,
                    steer_threshold: 250.0,
                    angle_max: 175.0,
                    rx: &rx,
                    has_adrv_1ea: true,
                    spas2_template: None,
                    cc: cc_off.get_root_as_reader().unwrap(),
                    cs: cs_slow_brk.get_root_as_reader().unwrap(),
                    model: None,
                    kick_output_ready: false,
                    panda_controls_allowed: Some(false),
                },
            )
            .unwrap();
        assert!(!aprk.spas_assist_sending());
        let spas1 = exit.iter().find(|f| f.address == 0x165).unwrap();
        assert!(spas1.data[3..].iter().all(|&b| b == 0));
    }

    #[test]
    fn remote_blinker_press_blinks_in_park_without_kick_and_consumes_once() {
        let mut writer = test_writer();
        let bus = test_bus();
        let flags = f::CANFD | f::HDA2 | f::CAMERA_SCC;
        let rx = AprkRxState::default();

        let mut cc_msg = Builder::new_default();
        cc_msg.init_root::<car_control::Builder<'_>>();
        let mut cs_msg = Builder::new_default();
        {
            let mut cs = cs_msg.init_root::<car_state::Builder<'_>>();
            cs.set_gear_shifter(GearShifter::Park);
            cs.set_can_valid(true);
        }

        for (code, expected_byte16) in [(3u8, 3u8 << 5), (4u8, 4u8 << 5)] {
            let mut aprk = AprkBlinkers::default();
            aprk.set_remote_blinker(code);
            assert_eq!(aprk.remote_blinker(), code);
            assert!(aprk.should_run(flags));

            let mut spas2_frames = Vec::new();
            let mut last_uds = Vec::new();
            for frame in 0..=260 {
                let out = aprk
                    .update(
                        &mut writer,
                        UpdateContext {
                            frame,
                            candidate: "KIA_EV4",
                            flags,
                            bus,
                            steer_threshold: 250.0,
                            angle_max: 175.0,
                            rx: &rx,
                            has_adrv_1ea: true,
                            spas2_template: None,
                            cc: cc_msg.get_root_as_reader().unwrap(),
                            cs: cs_msg.get_root_as_reader().unwrap(),
                            model: None,
                            kick_output_ready: false,
                            panda_controls_allowed: None,
                        },
                    )
                    .unwrap();
                if frame == 0 {
                    // Consumed once on the first kick_pulse tick.
                    assert_eq!(aprk.remote_blinker(), 0);
                    assert_eq!(out.len(), 2);
                    assert_eq!(
                        (out[0].bus, out[0].address, out[0].data.as_slice()),
                        (0, 0x7b1, &APRK_EXT_SESSION[..])
                    );
                }
                for msg in out {
                    if msg.address == 0x16a {
                        spas2_frames.push(msg);
                    } else if msg.address == 0x7b1 {
                        last_uds.push((msg.bus, msg.data));
                    }
                }
            }
            let expected_len = (REMOTE_FLASHES * MODEL_FLASH_FRAMES) as usize;
            assert!(
                (expected_len - 5..=expected_len).contains(&spas2_frames.len()),
                "code={code} sent={}",
                spas2_frames.len()
            );
            assert!(spas2_frames.iter().all(|m| m.data[16] == expected_byte16));
            let tail = &last_uds[last_uds.len() - 2..];
            assert_eq!(tail[0], (0, APRK_DEFAULT_SESSION.to_vec()));
            assert_eq!(tail[1], (1, APRK_DEFAULT_SESSION.to_vec()));
            assert_eq!(aprk.remote_blinker(), 0);
            assert!(!aprk.should_run(flags));
        }
    }
}
