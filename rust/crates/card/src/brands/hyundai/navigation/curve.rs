//! Stock-navigation ADASISv2 curve & junction decoder (Hyundai/Kia/Genesis CAN-FD).
//!
//! Ported from `joongyu01/carrot-wip-dev` (`opendbc/car/hyundai/carstate.py`):
//! decodes PROSHORT (`0x094`/`0x4BA`/`0x4B7`), ramp PROSHORT (`0x098`/`0x4B0`),
//! STUB (`0x09A`/`0x4BF`), and HDA road class (`0x364`/`0x4A3`) into curve preview
//! and junction outputs on `CarState`.

use super::{
    super::{parameters::setting_int, wire::Values, Error},
    profile::Segment,
};
use openpilot_params::Params;

pub const MAX_CURVES: usize = 128;
pub const CURVE_MAX_STORED_SPEED: f64 = 150.0;
pub const CURVE_MAX_DISTANCE: f64 = 8190.0;
pub const CURVE_RADIUS_SCALE: f64 = 3.8;
pub const CURVE_DISTANCE_FACTOR: f64 = 2.0;
pub const CURVE_SHORT_SPOT_MAX_DISTANCE: f64 = 10.0;
pub const CURVE_SHORT_SPOT_MAX_SPEED: f64 = 60.0;
pub const CURVE_TARGET_LAT_ACCEL: f64 = 1.9;
/// Matches `carstate.py` `VEHICLE_NAVI_CURVE_LOOKUP_BP` / `VEHICLE_NAVI_CURVE_LOOKUP_VALS`.
pub const CURVE_LOOKUP_BP: [f64; 13] = [
    0.0,
    1.0 / 800.0,
    1.0 / 670.0,
    1.0 / 560.0,
    1.0 / 440.0,
    1.0 / 360.0,
    1.0 / 265.0,
    1.0 / 190.0,
    1.0 / 135.0,
    1.0 / 85.0,
    1.0 / 55.0,
    1.0 / 30.0,
    1.0 / 25.0,
];
pub const CURVE_LOOKUP_VALS: [f64; 13] = [
    300.0, 150.0, 120.0, 110.0, 100.0, 90.0, 80.0, 70.0, 60.0, 50.0, 40.0, 15.0, 5.0,
];
pub const STUB_EXIT_BRANCH_TYPE: u32 = 0x49;
pub const STUB_MERGE_BRANCH_TYPE: u32 = 0x01;
pub const JUNCTION_MAX_DISTANCE: f64 = 2500.0;
pub const MAX_JUNCTIONS: usize = 16;
pub const HDA_TIMEOUT_NS: i128 = 2_000_000_000;
pub const ROUTE_TIMEOUT_NS: i128 = 600_000_000_000;
pub const RAMP_HOLD_NS: u64 = 6_000_000_000;
pub const RAMP_TBT_JUNCTION_TOLERANCE: f64 = 200.0;
pub const RAMP_TBT_HOLD_POSITION_TOLERANCE: f64 = 60.0;
pub const RAMP_TBT_MAX_DISTANCE: f64 = 500.0;
pub const RAMP_PROMOTE_TBT_NEAR_M: f64 = 60.0;
pub const RAMP_PROMOTE_WINDOW_M: f64 = 200.0;
pub const RAMP_ENTRY_NEAR_M: f64 = 25.0;
pub const RAMP_TBT_ONLY_MAX_DISTANCE: f64 = 300.0;
pub const RAMP_TBT_ONLY_START_BEFORE_M: f64 = 100.0;
pub const RAMP_TBT_ONLY_START_AFTER_M: f64 = 250.0;
pub const RAMP_TBT_ONLY_PASSED_EXIT_M: f64 = 300.0;
pub const RAMP_ENTRY_YAW_RAD_S: f64 = 0.018;
pub const RAMP_PROMOTED_TIMEOUT_NS: u64 = 12_000_000_000;
const MS_TO_KPH: f64 = 3.6;

pub type TbtAnchorKey = (i8, u8, u32, bool);
pub type TbtAnchor = (TbtAnchorKey, f64);

#[derive(Clone, Copy, Debug)]
pub struct RampContext {
    pub is_ev4: bool,
    pub blinkers: [bool; 2],
    pub yaw_rate: f64,
    pub tbt_turn_info: i8,
    pub tbt_turn_distance: f64,
    pub tbt_pending: bool,
    pub tbt_anchor: Option<TbtAnchor>,
}

impl Default for RampContext {
    fn default() -> Self {
        Self {
            is_ev4: false,
            blinkers: [false, false],
            yaw_rate: 0.0,
            tbt_turn_info: -1,
            tbt_turn_distance: 0.0,
            tbt_pending: false,
            tbt_anchor: None,
        }
    }
}

/// Mirror of EV4 `0x2A3` CarPlay pending/anchor state used to match held TBT
/// exits across frozen distance updates without modifying `ev4::Guidance`.
#[derive(Clone, Debug, Default)]
pub(crate) struct TbtTracker {
    pub(crate) anchor: Option<TbtAnchorKey>,
    pub(crate) odometer: f64,
    pub(crate) carplay_key: Option<(u8, u32)>,
    pub(crate) stamp: u64,
    pub(crate) confirm_after: u64,
    pub(crate) fork_distance_pending: bool,
}

impl TbtTracker {
    pub(crate) fn reset(&mut self) {
        self.anchor = None;
        self.carplay_key = None;
        self.fork_distance_pending = false;
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CurveConfig {
    pub speed_factor: f64,
    pub lower_limit: f64,
    pub decel_rate: f64,
    pub control_end: f64,
    pub ramp_control: bool,
}

impl Default for CurveConfig {
    fn default() -> Self {
        Self {
            speed_factor: 1.0,
            lower_limit: 30.0,
            decel_rate: 1.2,
            control_end: 3.0,
            ramp_control: true,
        }
    }
}

impl CurveConfig {
    pub fn read(params: &Params) -> Result<Self, Error> {
        let raw_factor = setting_int(params, "VehicleNaviCurveSpeedFactor")?;
        let factor = if raw_factor <= 0 { 100 } else { raw_factor };
        let raw_lower = setting_int(params, "AutoCurveSpeedLowerLimit")?;
        let lower = if raw_lower <= 0 { 30 } else { raw_lower };
        let raw_decel = setting_int(params, "AutoNaviSpeedDecelRate")?;
        let decel = if raw_decel <= 0 { 120 } else { raw_decel };
        let raw_end = match params.get("VehicleNaviCurveCtrlEnd")? {
            Some(bytes) if !bytes.is_empty() => setting_int(params, "VehicleNaviCurveCtrlEnd")?,
            _ => 3,
        };
        let ramp_control = match params.get("VehicleNaviRampCurveControl")? {
            Some(bytes) if !bytes.is_empty() => params.get_bool("VehicleNaviRampCurveControl")?,
            _ => true,
        };
        Ok(Self {
            speed_factor: (f64::from(factor) * 0.01).clamp(0.5, 2.0),
            lower_limit: f64::from(lower).max(5.0),
            decel_rate: (f64::from(decel) * 0.01).max(0.01),
            control_end: f64::from(raw_end).max(0.0),
            ramp_control,
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct DecodedCurve {
    pub offset: f64,
    pub path_index: u8,
    pub span: f64,
    pub curvature: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct CurvePoint {
    pub target: f64,
    pub span: f64,
    pub curvature: f64,
    pub speed: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JunctionSource {
    Taper,
    Stub,
}

#[derive(Clone, Copy, Debug)]
pub struct DecodedJunction {
    pub offset: f64,
    pub path_index: u8,
    pub kind: u8,
    pub length: f64,
    pub lane: u8,
    pub side: u8,
    pub source: JunctionSource,
}

#[derive(Clone, Copy, Debug)]
pub struct Junction {
    pub start: f64,
    pub end: f64,
    pub kind: u8,
    pub side: u8,
    pub lane: u8,
    pub source: JunctionSource,
}

#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct CurveOutput {
    pub distance: f64,
    pub speed: f64,
    pub curvature: f64,
    pub route_active: bool,
    pub route_state: u8,
    pub target_speed: f64,
    pub is_ramp: bool,
    pub road_allowed: bool,
    pub junction_type: u8,
    pub junction_side: u8,
    pub junction_distance: f64,
    pub junction_lane: u8,
    pub frw_info: u8,
}

#[derive(Debug)]
pub struct CurveState {
    pub config: CurveConfig,
    pub curves: Vec<CurvePoint>,
    pub ramp_curves: Vec<CurvePoint>,
    pub promoted_curves: Vec<CurvePoint>,
    pub junctions: Vec<Junction>,
    pub passed_exit: Option<(u8, f64)>,
    pub ramp_hold_side: u8,
    pub ramp_hold_until_ns: u64,
    pub ramp_hold_tbt_position: Option<f64>,
    pub ramp_hold_tbt_anchor: Option<TbtAnchor>,
    pub ramp_handoff: Option<(u64, f64)>,
    pub promoted_at: Option<(u64, f64)>,
    pub tbt_exit_near_odom: Option<f64>,
    pub total_distance: f64,
    pub route_state: u8,
    pub route_active: bool,
    pub path_index: Option<u8>,
    pub segment_timestamp: u64,
    pub proshort_timestamp: u64,
    pub proshort_4b7_timestamp: u64,
    pub ramp_timestamp: u64,
    pub ramp_4b0_timestamp: u64,
    pub stub_timestamp: u64,
    /// Curve-only route reset. The source shares one reset timestamp with the
    /// camera/bump events; here a route 3 / path 0|63 segment only drops curve
    /// input, so stock camera/bump control is unchanged when curves are off.
    pub route_reset_timestamp: u64,
    pub(crate) tbt_tracker: TbtTracker,
}

impl Default for CurveState {
    fn default() -> Self {
        Self {
            config: CurveConfig::default(),
            curves: Vec::new(),
            ramp_curves: Vec::new(),
            promoted_curves: Vec::new(),
            junctions: Vec::new(),
            passed_exit: None,
            ramp_hold_side: 0,
            ramp_hold_until_ns: 0,
            ramp_hold_tbt_position: None,
            ramp_hold_tbt_anchor: None,
            ramp_handoff: None,
            promoted_at: None,
            tbt_exit_near_odom: None,
            total_distance: 0.0,
            route_state: 3,
            route_active: false,
            path_index: None,
            segment_timestamp: 0,
            proshort_timestamp: 0,
            proshort_4b7_timestamp: 0,
            ramp_timestamp: 0,
            ramp_4b0_timestamp: 0,
            stub_timestamp: 0,
            route_reset_timestamp: 0,
            tbt_tracker: TbtTracker::default(),
        }
    }
}

fn value_i64(values: &Values, key: &str, default: i64) -> i64 {
    values.get(key).map_or(default, |v| v.trunc() as i64)
}

/// Decode Hyundai CAN-FD PROSHORT ptype=1 10-bit radius code: R ~= 3.8 * |v0 - 511| m.
pub fn decode_curvature(raw: i64) -> Option<f64> {
    if !(0..1023).contains(&raw) || raw == 511 {
        return None;
    }
    let coded = raw - 511;
    let radius = (coded.abs() as f64) * CURVE_RADIUS_SCALE;
    Some(if coded > 0 {
        1.0 / radius
    } else {
        -1.0 / radius
    })
}

pub fn reference_speed(curvature: f64) -> f64 {
    let abs_curv = curvature.abs();
    if abs_curv < 1e-7 {
        return 250.0;
    }
    if abs_curv >= CURVE_LOOKUP_BP[CURVE_LOOKUP_BP.len() - 1] {
        return CURVE_LOOKUP_VALS[CURVE_LOOKUP_VALS.len() - 1];
    }
    for i in 1..CURVE_LOOKUP_BP.len() {
        if abs_curv <= CURVE_LOOKUP_BP[i] {
            let t =
                (abs_curv - CURVE_LOOKUP_BP[i - 1]) / (CURVE_LOOKUP_BP[i] - CURVE_LOOKUP_BP[i - 1]);
            let speed =
                CURVE_LOOKUP_VALS[i - 1] + t * (CURVE_LOOKUP_VALS[i] - CURVE_LOOKUP_VALS[i - 1]);
            return speed.clamp(5.0, 250.0);
        }
    }
    CURVE_LOOKUP_VALS[CURVE_LOOKUP_VALS.len() - 1].clamp(5.0, 250.0)
}

pub fn decode_curve(values: &Values) -> Option<DecodedCurve> {
    if value_i64(values, "PROSHORT_PROFILE_TYPE", 0) != 1 {
        return None;
    }
    let offset = value_i64(values, "PROSHORT_OFFSET", 8191);
    let path_index = value_i64(values, "PROSHORT_PATH_INDEX", 63);
    let distance = value_i64(values, "PROSHORT_DISTANCE", 1023);
    let raw_curvature = value_i64(values, "PROSHORT_VALUE_0", 1023);
    if !(0..=(CURVE_MAX_DISTANCE as i64)).contains(&offset) || matches!(path_index, 0 | 63) {
        return None;
    }
    let curvature = decode_curvature(raw_curvature)?;
    let span = if (0..1023).contains(&distance) {
        (distance as f64) * CURVE_DISTANCE_FACTOR
    } else {
        0.0
    };
    Some(DecodedCurve {
        offset: offset as f64,
        path_index: u8::try_from(path_index).ok()?,
        span,
        curvature,
    })
}

pub fn decode_junction_zone(values: &Values) -> Option<DecodedJunction> {
    if value_i64(values, "PROSHORT_PROFILE_TYPE", 31) != 16 {
        return None;
    }
    let v0 = value_i64(values, "PROSHORT_VALUE_0", 1023);
    if !matches!(v0, 1 | 2) {
        return None;
    }
    let offset = value_i64(values, "PROSHORT_OFFSET", 8191);
    if !(0..=(JUNCTION_MAX_DISTANCE as i64)).contains(&offset) {
        return None;
    }
    let distance = value_i64(values, "PROSHORT_DISTANCE", 0);
    let v1 = value_i64(values, "PROSHORT_VALUE_1", 0);
    let path_index = u8::try_from(value_i64(values, "PROSHORT_PATH_INDEX", 63)).ok()?;
    let length = if (0..1023).contains(&distance) {
        distance.max(0) as f64
    } else {
        0.0
    };
    let lane = if (0..1023).contains(&v1) && (v1 >> 1) <= 255 {
        u8::try_from(v1 >> 1).unwrap_or(0)
    } else {
        0
    };
    Some(DecodedJunction {
        offset: offset as f64,
        path_index,
        kind: u8::try_from(v0).ok()?,
        length,
        lane,
        side: 0,
        source: JunctionSource::Taper,
    })
}

pub fn decode_stub(values: &Values) -> Option<DecodedJunction> {
    let offset = value_i64(values, "STUB_OFFSET", 8191);
    if !(0..=(JUNCTION_MAX_DISTANCE as i64)).contains(&offset) {
        return None;
    }
    let btype = u32::try_from(value_i64(values, "STUB_BRANCH_TYPE", 0xff)).ok()?;
    let kind = match btype {
        STUB_EXIT_BRANCH_TYPE => 1,
        STUB_MERGE_BRANCH_TYPE => 2,
        _ => return None,
    };
    let path_index = u8::try_from(value_i64(values, "STUB_PATH_INDEX", 63)).ok()?;
    if matches!(path_index, 0 | 63) {
        return None;
    }
    let turn_angle = values.get("STUB_TURN_ANGLE").copied().unwrap_or(0.0);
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
}

impl CurveState {
    pub fn clear(&mut self) {
        self.curves.clear();
        self.ramp_curves.clear();
        self.junctions.clear();
        self.passed_exit = None;
        self.ramp_hold_side = 0;
        self.ramp_hold_until_ns = 0;
        self.ramp_hold_tbt_position = None;
        self.ramp_hold_tbt_anchor = None;
        self.ramp_handoff = None;
        self.tbt_exit_near_odom = None;
    }

    fn ramp_handoff_active(&self, timestamp: u64, total_distance: f64) -> bool {
        self.ramp_handoff.is_some_and(|(ts, dist)| {
            let dt = i128::from(timestamp) - i128::from(ts);
            let dd = total_distance - dist;
            (0..=i128::from(RAMP_HOLD_NS)).contains(&dt)
                && (0.0..=RAMP_PROMOTE_WINDOW_M).contains(&dd)
        })
    }

    fn ramp_curves_for_taken_exit(&self, timestamp: u64, total_distance: f64) -> Vec<CurvePoint> {
        // Promote the armed ramp profile only when the car is demonstrably taking that exit:
        // the ramp preview is armed for a side (TBT exit or matching blinker) and the TBT exit
        // itself was counted down to the diverge point, or an EV4 entry handoff is active.
        let armed = matches!(self.ramp_hold_side, 1 | 2)
            && (timestamp == 0 || timestamp <= self.ramp_hold_until_ns);
        let near_armed_exit = armed
            && self.tbt_exit_near_odom.is_some_and(|near| {
                let dd = total_distance - near;
                (0.0..=RAMP_PROMOTE_WINDOW_M).contains(&dd)
            });
        if !(near_armed_exit || self.ramp_handoff_active(timestamp, total_distance)) {
            return Vec::new();
        }
        self.ramp_curves
            .iter()
            .copied()
            .filter(|c| c.target + c.span >= total_distance)
            .collect()
    }

    pub fn apply_segment(&mut self, segment: &Segment, timestamp: u64) {
        self.apply_segment_at(segment, timestamp, self.total_distance);
    }

    pub fn apply_segment_at(&mut self, segment: &Segment, timestamp: u64, total_distance: f64) {
        self.total_distance = total_distance;
        self.segment_timestamp = timestamp;
        let mut route = segment.route;
        let path_index = segment.path;
        if matches!(path_index, 0 | 63) && matches!(route, 0 | 1) {
            route = 3;
        }
        match route {
            1 => {
                if self.route_state != 1 || self.path_index != Some(path_index) {
                    self.clear();
                }
                self.route_state = 1;
                self.route_active = true;
                self.path_index = Some(path_index);
            }
            0 => {
                if self.route_state != 0 || self.path_index != Some(path_index) {
                    self.clear();
                }
                self.route_state = 0;
                self.route_active = false;
                self.path_index = Some(path_index);
            }
            2 => {
                let promoted = self.ramp_curves_for_taken_exit(timestamp, total_distance);
                self.route_reset_timestamp = timestamp;
                self.route_state = 2;
                self.route_active = false;
                self.path_index = None;
                self.clear();
                if !promoted.is_empty() {
                    self.promoted_curves = promoted;
                    self.promoted_at = Some((timestamp, total_distance));
                }
            }
            _ => {
                self.route_reset_timestamp = timestamp;
                self.route_state = 3;
                self.route_active = false;
                self.path_index = None;
                self.clear();
                self.promoted_curves.clear();
                self.promoted_at = None;
            }
        }
    }

    pub fn expire_route(&mut self, last_update: u64) {
        let age = i128::from(last_update) - i128::from(self.segment_timestamp);
        if matches!(self.route_state, 0 | 1) && !(0..=ROUTE_TIMEOUT_NS).contains(&age) {
            self.route_state = 3;
            self.route_active = false;
            self.path_index = None;
            self.clear();
        }
    }

    fn add_curve(
        target_list: &mut Vec<CurvePoint>,
        total_distance: f64,
        curve: DecodedCurve,
        is_ramp: bool,
    ) {
        let target = total_distance + curve.offset;
        let speed = reference_speed(curve.curvature);
        if speed >= CURVE_MAX_STORED_SPEED {
            return;
        }
        let short_spot = !is_ramp && curve.span > 0.0 && curve.span < CURVE_SHORT_SPOT_MAX_DISTANCE;
        if short_spot && speed <= CURVE_SHORT_SPOT_MAX_SPEED {
            return;
        }
        if let Some(nearest) = target_list
            .iter_mut()
            .min_by(|a, b| {
                (a.target - target)
                    .abs()
                    .total_cmp(&(b.target - target).abs())
            })
            .filter(|item| (item.target - target).abs() <= 2.0)
        {
            nearest.target = target;
            nearest.span = curve.span;
            nearest.curvature = curve.curvature;
            nearest.speed = speed;
        } else {
            target_list.push(CurvePoint {
                target,
                span: curve.span,
                curvature: curve.curvature,
                speed,
            });
        }
        target_list.sort_by(|a, b| a.target.total_cmp(&b.target));
        while target_list.len() > MAX_CURVES {
            if let Some((drop_idx, _)) = target_list.iter().enumerate().max_by(|(_, a), (_, b)| {
                a.speed
                    .total_cmp(&b.speed)
                    .then_with(|| a.target.total_cmp(&b.target))
            }) {
                target_list.remove(drop_idx);
            }
        }
    }

    pub fn add_junction(&mut self, total_distance: f64, mut junction: DecodedJunction) {
        let target = total_distance + junction.offset;
        let min_len: f64 = if junction.source == JunctionSource::Stub {
            30.0
        } else {
            0.0
        };
        let end = target + min_len.max(junction.length);
        let kind = junction.kind;
        if junction.source == JunctionSource::Stub {
            if let Some(nearest_taper) = self
                .junctions
                .iter_mut()
                .filter(|j| {
                    j.kind == kind
                        && j.source == JunctionSource::Taper
                        && (j.start - target).abs() <= 350.0
                })
                .min_by(|a, b| {
                    (a.start - target)
                        .abs()
                        .total_cmp(&(b.start - target).abs())
                })
            {
                if matches!(junction.side, 1 | 2) {
                    nearest_taper.side = junction.side;
                }
                return;
            }
            if let Some(existing) = self.junctions.iter_mut().find(|j| {
                j.kind == kind
                    && j.source == JunctionSource::Stub
                    && (j.start - target).abs() <= 50.0
            }) {
                existing.start = target;
                existing.end = end;
                if junction.side != 0 {
                    existing.side = junction.side;
                }
                return;
            }
        } else {
            let mut nearby_stubs: Vec<(f64, u8)> = self
                .junctions
                .iter()
                .filter(|j| {
                    j.kind == kind
                        && j.source == JunctionSource::Stub
                        && (j.start - target).abs() <= 350.0
                })
                .map(|j| ((j.start - target).abs(), j.side))
                .collect();
            nearby_stubs.sort_by(|a, b| a.0.total_cmp(&b.0));
            let inherited_side = nearby_stubs
                .iter()
                .find_map(|&(_, s)| matches!(s, 1 | 2).then_some(s))
                .unwrap_or(0);
            if !nearby_stubs.is_empty() {
                self.junctions.retain(|j| {
                    !(j.kind == kind
                        && j.source == JunctionSource::Stub
                        && (j.start - target).abs() <= 350.0)
                });
            }
            if let Some(existing) = self.junctions.iter_mut().find(|j| {
                j.kind == kind
                    && j.source == JunctionSource::Taper
                    && (j.start - target).abs() <= 50.0
            }) {
                existing.start = target;
                existing.end = existing.end.max(end);
                if junction.lane != 0 {
                    existing.lane = junction.lane;
                }
                if inherited_side != 0 {
                    existing.side = inherited_side;
                }
                return;
            }
            if inherited_side != 0 {
                junction.side = inherited_side;
            }
        }
        self.junctions.push(Junction {
            start: target,
            end,
            kind,
            side: junction.side,
            lane: junction.lane,
            source: junction.source,
        });
        self.junctions.sort_by(|a, b| a.start.total_cmp(&b.start));
        self.junctions.truncate(MAX_JUNCTIONS);
    }

    pub fn consume_proshort(
        &mut self,
        values: &Values,
        timestamp: u64,
        route_reset_timestamp: u64,
        total_distance: f64,
        is_alt_4b7: bool,
    ) {
        let last_ts = if is_alt_4b7 {
            &mut self.proshort_4b7_timestamp
        } else {
            &mut self.proshort_timestamp
        };
        if timestamp <= *last_ts {
            return;
        }
        *last_ts = timestamp;
        if timestamp <= route_reset_timestamp {
            return;
        }
        match value_i64(values, "PROSHORT_PROFILE_TYPE", 0) {
            1 => {
                if let Some(curve) = decode_curve(values) {
                    let path_matches = self.path_index.is_none_or(|path| path == curve.path_index);
                    if path_matches {
                        Self::add_curve(&mut self.curves, total_distance, curve, false);
                    }
                }
            }
            16 => {
                if let Some(junction) = decode_junction_zone(values) {
                    let path_matches = self
                        .path_index
                        .is_none_or(|path| path == junction.path_index);
                    if path_matches {
                        self.add_junction(total_distance, junction);
                    }
                }
            }
            _ => {}
        }
    }

    pub fn consume_ramp(
        &mut self,
        values: &Values,
        timestamp: u64,
        route_reset_timestamp: u64,
        total_distance: f64,
        is_alt_4b0: bool,
    ) {
        let last_ts = if is_alt_4b0 {
            &mut self.ramp_4b0_timestamp
        } else {
            &mut self.ramp_timestamp
        };
        if timestamp <= *last_ts {
            return;
        }
        *last_ts = timestamp;
        if timestamp <= route_reset_timestamp {
            return;
        }
        if let Some(curve) = decode_curve(values) {
            if curve.path_index == 9 && self.path_index == Some(8) {
                Self::add_curve(&mut self.ramp_curves, total_distance, curve, true);
            }
        }
    }

    pub fn consume_stub(
        &mut self,
        values: &Values,
        timestamp: u64,
        route_reset_timestamp: u64,
        total_distance: f64,
    ) {
        if timestamp <= self.stub_timestamp {
            return;
        }
        self.stub_timestamp = timestamp;
        if timestamp <= route_reset_timestamp {
            return;
        }
        if let Some(stub) = decode_stub(values) {
            let path_matches = self.path_index.is_none_or(|path| path == stub.path_index);
            if path_matches {
                self.add_junction(total_distance, stub);
            }
        }
    }

    fn emit_curve(
        &self,
        total_distance: f64,
        candidates_raw: &[(CurvePoint, bool)],
        out: &mut CurveOutput,
    ) {
        let best = candidates_raw
            .iter()
            .copied()
            .filter(|(c, _)| c.speed < 250.0)
            .map(|(c, is_ramp)| {
                let distance = (c.target - total_distance).max(0.0);
                let target_speed = self
                    .config
                    .lower_limit
                    .max(c.speed * self.config.speed_factor);
                let safe_speed = target_speed / MS_TO_KPH;
                let decel_distance = (distance - safe_speed * self.config.control_end).max(0.0);
                let preview_speed = (safe_speed * safe_speed
                    + 2.0 * self.config.decel_rate * decel_distance)
                    .sqrt()
                    * MS_TO_KPH;
                (preview_speed, distance, target_speed, c, is_ramp)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));

        if let Some((_, distance, target_speed, curve, is_ramp)) = best {
            out.distance = distance;
            out.speed = curve.speed;
            out.target_speed = target_speed;
            out.curvature = curve.curvature;
            out.is_ramp = is_ramp;
        }
    }

    pub fn update_outputs(
        &mut self,
        total_distance: f64,
        hda: Option<&Values>,
        hda_timestamp: u64,
        last_update: u64,
        blinkers: [bool; 2],
    ) -> CurveOutput {
        self.update_outputs_with_context(
            total_distance,
            hda,
            hda_timestamp,
            last_update,
            RampContext {
                blinkers,
                ..RampContext::default()
            },
        )
    }

    pub fn update_outputs_with_context(
        &mut self,
        total_distance: f64,
        hda: Option<&Values>,
        hda_timestamp: u64,
        last_update: u64,
        ctx: RampContext,
    ) -> CurveOutput {
        self.total_distance = total_distance;
        let (link_class, frw_info, hda_fresh) = match hda {
            Some(values)
                if hda_timestamp > 0
                    && (0..=HDA_TIMEOUT_NS)
                        .contains(&(i128::from(last_update) - i128::from(hda_timestamp))) =>
            {
                (
                    u8::try_from(value_i64(values, "LinkClass", 0)).unwrap_or(0),
                    u8::try_from(value_i64(values, "Frwinfo", 0)).unwrap_or(0),
                    true,
                )
            }
            _ => (0, 0, false),
        };

        self.curves.retain(|c| c.target + c.span >= total_distance);
        self.ramp_curves
            .retain(|c| c.target + c.span >= total_distance);
        self.promoted_curves
            .retain(|c| c.target + c.span >= total_distance);

        let road_allowed = hda_fresh && matches!(link_class, 1 | 2 | 3);
        let mut out = CurveOutput {
            route_active: self.route_active,
            route_state: self.route_state,
            road_allowed,
            frw_info: if road_allowed { frw_info } else { 0 },
            ..CurveOutput::default()
        };

        let promoted_expired = self.promoted_at.is_some_and(|(ts, dist)| {
            i128::from(last_update) - i128::from(ts) > i128::from(RAMP_PROMOTED_TIMEOUT_NS)
                || total_distance - dist > RAMP_PROMOTE_WINDOW_M
        });
        if !road_allowed || !self.config.ramp_control || promoted_expired {
            self.promoted_curves.clear();
            self.promoted_at = None;
        }

        if !road_allowed || !matches!(self.route_state, 0 | 1) {
            self.ramp_hold_side = 0;
            self.ramp_hold_until_ns = 0;
            self.ramp_handoff = None;
            if road_allowed && self.route_state == 2 && !self.promoted_curves.is_empty() {
                // Between the exit's horizon reset and the new path's 0x099/0x094,
                // the promoted ramp profile is all we know.
                let promoted: Vec<(CurvePoint, bool)> =
                    self.promoted_curves.iter().map(|&c| (c, true)).collect();
                self.emit_curve(total_distance, &promoted, &mut out);
            }
        } else {
            let mut candidates_raw: Vec<(CurvePoint, bool)> =
                self.curves.iter().map(|&c| (c, false)).collect();
            candidates_raw.extend(self.promoted_curves.iter().map(|&c| (c, true)));

            let [left_blinker, right_blinker] = ctx.blinkers;
            let both_blinkers = left_blinker && right_blinker;
            let single_blinker = left_blinker != right_blinker;
            let blinker_side: u8 = if left_blinker {
                1
            } else if right_blinker {
                2
            } else {
                0
            };

            let expected_exit = self
                .junctions
                .iter()
                .filter(|j| {
                    j.kind == 1 && j.end >= total_distance && j.start - total_distance <= 600.0
                })
                .find(|j| matches!(j.side, 1 | 2))
                .copied();
            let expected_exit_side = expected_exit.map_or(0, |j| j.side);

            let tbt_turn_info = ctx.tbt_turn_info;
            let tbt_turn_dist = ctx.tbt_turn_distance;
            let tbt_exit_side: u8 = match tbt_turn_info {
                3 => 1,
                4 => 2,
                _ => 0,
            };
            let tbt_has_guidance = tbt_turn_info > 0;

            // FrwInfo alone cannot identify the exit associated with a short TBT prompt.
            let mut tbt_matches_exit = expected_exit.is_some_and(|exit| {
                tbt_exit_side == exit.side
                    && (0.0..=RAMP_TBT_MAX_DISTANCE).contains(&tbt_turn_dist)
                    && (tbt_turn_dist - (exit.start - total_distance).max(0.0)).abs()
                        <= RAMP_TBT_JUNCTION_TOLERANCE
            });
            if !tbt_matches_exit && expected_exit.is_none() && matches!(tbt_exit_side, 1 | 2) {
                // No lane zone/stub for this exit: accept the TBT exit when the MPP
                // ramp profile starts at its diverge.
                let tbt_point = total_distance + tbt_turn_dist;
                let ramp_starts_at_tbt = self.ramp_curves.iter().any(|c| {
                    (tbt_point - RAMP_TBT_ONLY_START_BEFORE_M
                        ..=tbt_point + RAMP_TBT_ONLY_START_AFTER_M)
                        .contains(&c.target)
                });
                // The junction list is pruned after this runs, so an exit ending in
                // this very frame is still in it.
                let other_side_exit_just_passed = self
                    .junctions
                    .iter()
                    .filter(|j| j.kind == 1 && matches!(j.side, 1 | 2) && j.end < total_distance)
                    .map(|j| (j.side, j.end))
                    .chain(self.passed_exit)
                    .any(|(side, end)| {
                        side != tbt_exit_side
                            && total_distance - end <= RAMP_TBT_ONLY_PASSED_EXIT_M
                    });
                tbt_matches_exit = self.route_state == 0
                    && matches!(frw_info, 1..=4)
                    && (0.0..=RAMP_TBT_ONLY_MAX_DISTANCE).contains(&tbt_turn_dist)
                    && ramp_starts_at_tbt
                    && !other_side_exit_just_passed;
            }
            // Suppress highway lane-change blinker false triggers when active 0x2A3 TBT is
            // guiding straight (9) or elsewhere.
            let tbt_suppresses_blinker = ctx.tbt_pending || (tbt_has_guidance && !tbt_matches_exit);

            let in_ramp_zone = matches!(frw_info, 1..=4);
            // On a highway mainline a matching blinker can also be a lane change. Wait
            // for a ramp link before using the blinker alone to admit a ramp profile.
            let on_ramp = matches!(link_class, 2 | 3);
            let blinker_matches_exit = on_ramp
                && !tbt_suppresses_blinker
                && single_blinker
                && matches!(expected_exit_side, 1 | 2)
                && blinker_side == expected_exit_side;

            // Compare odometer-relative turn points so the countdown alone cannot
            // invalidate the hold.
            let tbt_position = total_distance + tbt_turn_dist;
            let same_held_tbt_exit = self.ramp_hold_tbt_position.is_some_and(|hold_pos| {
                tbt_exit_side == self.ramp_hold_side
                    && ((tbt_position - hold_pos).abs() <= RAMP_TBT_HOLD_POSITION_TOLERANCE
                        || (ctx.tbt_anchor.is_some()
                            && ctx.tbt_anchor == self.ramp_hold_tbt_anchor))
            });

            let manual_hold_left_ramp = !on_ramp && self.ramp_hold_tbt_position.is_none();
            if !self.config.ramp_control || both_blinkers || manual_hold_left_ramp {
                self.ramp_hold_side = 0;
                self.ramp_hold_until_ns = 0;
                self.ramp_handoff = None;
            } else if matches!(self.ramp_hold_side, 1 | 2)
                && ((single_blinker && blinker_side != self.ramp_hold_side && !same_held_tbt_exit)
                    || (matches!(expected_exit_side, 1 | 2)
                        && expected_exit_side != self.ramp_hold_side))
            {
                self.ramp_hold_side = 0;
                self.ramp_hold_until_ns = 0;
                self.ramp_handoff = None;
            }

            let direct_arm = self.config.ramp_control
                && !both_blinkers
                && in_ramp_zone
                && (tbt_matches_exit || blinker_matches_exit);
            let ramp_armed = if direct_arm {
                if !same_held_tbt_exit {
                    self.ramp_handoff = None;
                    self.tbt_exit_near_odom = None;
                }
                self.ramp_hold_tbt_position = tbt_matches_exit.then_some(tbt_position);
                self.ramp_hold_tbt_anchor = if tbt_matches_exit {
                    ctx.tbt_anchor
                } else {
                    None
                };
                self.ramp_hold_side = if tbt_matches_exit {
                    tbt_exit_side
                } else {
                    blinker_side
                };
                self.ramp_hold_until_ns = if last_update > 0 {
                    last_update.saturating_add(RAMP_HOLD_NS)
                } else {
                    0
                };
                true
            } else {
                let hold_active = self.config.ramp_control
                    && matches!(self.ramp_hold_side, 1 | 2)
                    && last_update > 0
                    && last_update <= self.ramp_hold_until_ns;
                if !hold_active && !self.ramp_handoff_active(last_update, total_distance) {
                    self.ramp_hold_side = 0;
                    self.ramp_hold_until_ns = 0;
                    self.ramp_handoff = None;
                }
                hold_active
            };

            // Some loop connectors still report LinkClass 1. A near countdown to the
            // same armed exit, followed by yaw toward it as the fork warning clears,
            // bridges the time until the next horizon arrives.
            let turning_toward_exit = ctx.yaw_rate * if tbt_exit_side == 1 { 1.0 } else { -1.0 }
                >= RAMP_ENTRY_YAW_RAD_S;
            if ramp_armed
                && same_held_tbt_exit
                && (0.0..=RAMP_PROMOTE_TBT_NEAR_M).contains(&tbt_turn_dist)
            {
                self.tbt_exit_near_odom = Some(total_distance);
            }
            if ctx.is_ev4
                && ramp_armed
                && same_held_tbt_exit
                && (0.0..=RAMP_ENTRY_NEAR_M).contains(&tbt_turn_dist)
                && (on_ramp || (!in_ramp_zone && turning_toward_exit))
                && self.ramp_handoff.is_none()
            {
                self.ramp_handoff = Some((last_update, total_distance));
            }
            if ramp_armed || self.ramp_handoff_active(last_update, total_distance) {
                candidates_raw.extend(self.ramp_curves.iter().map(|&c| (c, true)));
            }
            self.emit_curve(total_distance, &candidates_raw, &mut out);
        }

        if let Some(last_passed) = self
            .junctions
            .iter()
            .filter(|j| j.end < total_distance && j.kind == 1 && matches!(j.side, 1 | 2))
            .max_by(|a, b| a.end.total_cmp(&b.end))
        {
            self.passed_exit = Some((last_passed.side, last_passed.end));
        }
        self.junctions.retain(|j| j.end >= total_distance);

        if road_allowed && matches!(self.route_state, 0 | 1) {
            if let Some(best) = self
                .junctions
                .iter()
                .filter(|j| j.start - total_distance <= 600.0)
                .min_by(|a, b| {
                    let da = (a.start - total_distance).max(0.0);
                    let db = (b.start - total_distance).max(0.0);
                    let pa = u8::from(a.source != JunctionSource::Taper);
                    let pb = u8::from(b.source != JunctionSource::Taper);
                    da.total_cmp(&db).then(pa.cmp(&pb))
                })
            {
                out.junction_type = best.kind;
                out.junction_side = best.side;
                out.junction_distance = (best.start - total_distance).max(0.0);
                out.junction_lane = best.lane;
                return out;
            }
        }
        if hda_fresh && matches!(link_class, 1..=3) && matches!(frw_info, 1..=4) {
            out.junction_type = 1;
            out.junction_side = 0;
            out.junction_distance = 500.0;
            out.junction_lane = 0;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map(pairs: &[(&str, f64)]) -> Values {
        pairs.iter().map(|&(k, v)| (k.into(), v)).collect()
    }

    #[test]
    fn decodes_signed_curvature_and_reference_speed() {
        assert!(decode_curvature(511).is_none());
        assert!(decode_curvature(1023).is_none());
        let left = decode_curvature(511 + 50).unwrap();
        let right = decode_curvature(511 - 50).unwrap();
        assert!((left - 1.0 / 190.0).abs() < 1e-9);
        assert!((right + 1.0 / 190.0).abs() < 1e-9);
        let spd = reference_speed(left);
        assert!((spd - 70.0).abs() < 1e-9);
        assert!((reference_speed(1.0 / 800.0) - 150.0).abs() < 1e-9);
        assert!((reference_speed(1.0 / 25.0) - 5.0).abs() < 1e-9);
        assert!((reference_speed(1.0 / 10.0) - 5.0).abs() < 1e-9);
        assert!((reference_speed(0.0) - 250.0).abs() < 1e-9);
        let mid = reference_speed(0.5 * (1.0 / 190.0 + 1.0 / 135.0));
        assert!((mid - 65.0).abs() < 1e-9);
    }

    #[test]
    fn ignores_short_sharp_main_road_discontinuity_but_keeps_ramp_sample() {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            100,
        );
        let reset_ts = state.route_reset_timestamp;
        // Main road short spot (dist=4 => span=8m < 10m, sharp curve v0=521 => R=44m => ~33kph)
        let short = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 200.0),
            ("PROSHORT_PATH_INDEX", 8.0),
            ("PROSHORT_DISTANCE", 4.0),
            ("PROSHORT_VALUE_0", 521.0),
        ]);
        state.consume_proshort(&short, 200, reset_ts, 0.0, false);
        assert!(state.curves.is_empty());

        // Same sharpness on ramp (path=9) is kept.
        let ramp = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 200.0),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 521.0),
        ]);
        state.consume_ramp(&ramp, 200, reset_ts, 0.0, false);
        assert_eq!(state.ramp_curves.len(), 1);
    }

    #[test]
    fn ramp_curve_arms_only_with_matching_single_blinker_and_exit_side() {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            100,
        );
        let reset_ts = state.route_reset_timestamp;
        let stub = map(&[
            ("STUB_OFFSET", 250.0),
            ("STUB_PATH_INDEX", 8.0),
            ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ("STUB_TURN_ANGLE", 30.0), // positive => right (side=2)
        ]);
        state.consume_stub(&stub, 200, reset_ts, 0.0);
        let ramp = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 260.0),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 531.0),
        ]);
        state.consume_ramp(&ramp, 200, reset_ts, 0.0, false);
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);

        // No blinker -> ramp not armed
        let out_none = state.update_outputs(0.0, Some(&hda), 300, 400, [false, false]);
        assert!(!out_none.is_ramp);
        assert_eq!(out_none.speed, 0.0);
        assert_eq!(out_none.junction_type, 1);
        assert_eq!(out_none.junction_side, 2);

        // Hazards -> ramp not armed
        let out_haz = state.update_outputs(0.0, Some(&hda), 300, 400, [true, true]);
        assert!(!out_haz.is_ramp);

        // Wrong side (left) -> ramp not armed
        let out_left = state.update_outputs(0.0, Some(&hda), 300, 400, [true, false]);
        assert!(!out_left.is_ramp);

        // A matching right blinker on the mainline can be a lane change -> not armed
        let out_right = state.update_outputs(0.0, Some(&hda), 300, 400, [false, true]);
        assert!(!out_right.is_ramp);

        // Matching right blinker on the ramp itself -> ramp armed!
        let on_ramp = map(&[("LinkClass", 2.0), ("Frwinfo", 2.0)]);
        let out_right = state.update_outputs(0.0, Some(&on_ramp), 300, 400, [false, true]);
        assert!(out_right.is_ramp);
        assert!(out_right.speed > 0.0);
    }

    #[test]
    fn hda_frwinfo_fallback_emits_diverge_when_no_junction_buffered() {
        let mut state = CurveState::default();
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 1.0)]);
        let out = state.update_outputs(0.0, Some(&hda), 300, 400, [false, false]);
        assert_eq!(out.junction_type, 1);
        assert_eq!(out.junction_side, 0);
        assert_eq!(out.junction_distance, 500.0);
    }

    #[test]
    fn allows_jc_link_class_3_and_keeps_route_live_for_600_seconds() {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            1_000_000_000,
        );
        state.expire_route(301_000_000_000);
        assert_eq!(state.route_state, 1);
        assert!(state.route_active);

        let jc_hda = map(&[("LinkClass", 3.0), ("Frwinfo", 2.0)]);
        let out = state.update_outputs(
            0.0,
            Some(&jc_hda),
            301_000_000_000,
            301_000_000_000,
            [false, false],
        );
        assert!(out.road_allowed);
        assert_eq!(out.frw_info, 2);

        state.expire_route(601_000_000_001);
        assert_eq!(state.route_state, 3);
        assert!(!state.route_active);
    }

    #[test]
    fn skips_ultra_gentle_curves_above_max_stored_speed() {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            100,
        );
        let reset_ts = state.route_reset_timestamp;
        // coded=220 => R = 836 m > 800 m => reference speed > 150 kph -> skipped
        let gentle = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 200.0),
            ("PROSHORT_PATH_INDEX", 8.0),
            ("PROSHORT_DISTANCE", 20.0),
            ("PROSHORT_VALUE_0", 511.0 + 220.0),
        ]);
        state.consume_proshort(&gentle, 200, reset_ts, 0.0, false);
        assert!(state.curves.is_empty());
    }

    #[test]
    fn tbt_matched_ramp_arms_and_holds_6s_across_blinker_off_handoff() {
        let mut state = CurveState::default();
        state.apply_segment_at(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            100,
            0.0,
        );
        let reset_ts = state.route_reset_timestamp;
        let stub = map(&[
            ("STUB_OFFSET", 250.0),
            ("STUB_PATH_INDEX", 8.0),
            ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ("STUB_TURN_ANGLE", 30.0), // right (side=2)
        ]);
        state.consume_stub(&stub, 200, reset_ts, 0.0);
        let ramp = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 260.0),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 531.0),
        ]);
        state.consume_ramp(&ramp, 200, reset_ts, 0.0, false);

        let hda_fork = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let hda_ramp = map(&[("LinkClass", 2.0), ("Frwinfo", 2.0)]);
        let hda_clear = map(&[("LinkClass", 1.0), ("Frwinfo", 0.0)]);

        // EV4 mainline blinker alone must not arm (lane-change guard).
        let t0 = 10_000_000_000u64;
        let out_ev4_blinker = state.update_outputs_with_context(
            0.0,
            Some(&hda_fork),
            t0,
            t0,
            RampContext {
                is_ev4: true,
                blinkers: [false, true],
                ..RampContext::default()
            },
        );
        assert!(!out_ev4_blinker.is_ramp);
        assert_eq!(out_ev4_blinker.speed, 0.0);

        // Straight TBT (9) suppresses blinker even on a ramp link.
        let out_suppressed = state.update_outputs_with_context(
            0.0,
            Some(&hda_ramp),
            t0,
            t0,
            RampContext {
                is_ev4: true,
                blinkers: [false, true],
                tbt_turn_info: 9,
                tbt_turn_distance: 240.0,
                ..RampContext::default()
            },
        );
        assert!(!out_suppressed.is_ramp);

        // Matching right TBT (turn_info=4 within 500 m and <=200 m of junction start 250 m)
        // arms the ramp without any blinker.
        let out_tbt = state.update_outputs_with_context(
            0.0,
            Some(&hda_fork),
            t0,
            t0,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 4,
                tbt_turn_distance: 240.0,
                ..RampContext::default()
            },
        );
        assert!(out_tbt.is_ramp);
        assert!(out_tbt.speed > 0.0);

        // 6 s hold survives Frwinfo drop + blinker-off + TBT clear, then expires after 6 s.
        let t_hold = t0 + RAMP_HOLD_NS;
        let out_held = state.update_outputs_with_context(
            40.0,
            Some(&hda_clear),
            t_hold,
            t_hold,
            RampContext {
                is_ev4: true,
                ..RampContext::default()
            },
        );
        assert!(out_held.is_ramp);
        assert!(out_held.speed > 0.0);

        let t_expired = t_hold + 1;
        let out_expired = state.update_outputs_with_context(
            41.0,
            Some(&hda_clear),
            t_expired,
            t_expired,
            RampContext {
                is_ev4: true,
                ..RampContext::default()
            },
        );
        assert!(!out_expired.is_ramp);
        assert_eq!(out_expired.speed, 0.0);

        // Other models follow the same rule: no mainline blinker arming, the ramp link arms it,
        // and the 6 s hold survives the blinker going off.
        let mut legacy = CurveState::default();
        legacy.apply_segment_at(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            100,
            0.0,
        );
        let lreset = legacy.route_reset_timestamp;
        legacy.consume_stub(&stub, 200, lreset, 0.0);
        legacy.consume_ramp(&ramp, 200, lreset, 0.0, false);

        let lt0 = 20_000_000_000u64;
        let out_main = legacy.update_outputs(0.0, Some(&hda_fork), lt0, lt0, [false, true]);
        assert!(!out_main.is_ramp);
        let lt0 = lt0 + 50_000_000;
        let ramp_fork = map(&[("LinkClass", 2.0), ("Frwinfo", 2.0)]);
        let ramp_clear = map(&[("LinkClass", 2.0), ("Frwinfo", 0.0)]);
        let out_arm = legacy.update_outputs(0.0, Some(&ramp_fork), lt0, lt0, [false, true]);
        assert!(out_arm.is_ramp);
        let lt_hold = lt0 + 5_000_000_000;
        let out_handoff =
            legacy.update_outputs(30.0, Some(&ramp_clear), lt_hold, lt_hold, [false, false]);
        assert!(out_handoff.is_ramp);
        let lt_exp = lt0 + RAMP_HOLD_NS + 1;
        let out_exp = legacy.update_outputs(40.0, Some(&ramp_clear), lt_exp, lt_exp, [false, false]);
        assert!(!out_exp.is_ramp);
    }

    #[test]
    fn tbt_only_ramp_arming_and_passed_exit_veto() {
        let hda_fork = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let ramp_at = |offset: f64| {
            map(&[
                ("PROSHORT_PROFILE_TYPE", 1.0),
                ("PROSHORT_OFFSET", offset),
                ("PROSHORT_PATH_INDEX", 9.0),
                ("PROSHORT_DISTANCE", 5.0),
                ("PROSHORT_VALUE_0", 531.0),
            ])
        };

        // Route state 0 (CarPlay / unrouted MPP) with no 0x094/0x09A junction:
        // arms when tbt <= 300 m and ramp curve starts in [tbt - 100, tbt + 250].
        let mut state = CurveState::default();
        state.apply_segment_at(
            &Segment {
                offset: 100,
                route: 0,
                path: 8,
                road: 1,
            },
            100,
            0.0,
        );
        let reset_ts = state.route_reset_timestamp;
        state.consume_ramp(&ramp_at(450.0), 200, reset_ts, 0.0, false);

        let t0 = 1_000_000_000u64;
        // > 300 m -> must not arm.
        let out_far = state.update_outputs_with_context(
            100.0,
            Some(&hda_fork),
            t0,
            t0,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 4,
                tbt_turn_distance: 310.0,
                ..RampContext::default()
            },
        );
        assert!(!out_far.is_ramp);

        // 250 m -> tbt_point = 350 m, ramp target = 450 m in [250, 600] -> arms!
        let out_arm = state.update_outputs_with_context(
            100.0,
            Some(&hda_fork),
            t0 + 10_000_000,
            t0 + 10_000_000,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 4,
                tbt_turn_distance: 250.0,
                ..RampContext::default()
            },
        );
        assert!(out_arm.is_ramp);
        assert!(out_arm.speed > 0.0);

        // Active stock route (route == 1) without a junction must not TBT-only arm.
        let mut routed = CurveState::default();
        routed.apply_segment_at(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            100,
            0.0,
        );
        let rreset = routed.route_reset_timestamp;
        routed.consume_ramp(&ramp_at(450.0), 200, rreset, 0.0, false);
        let out_routed = routed.update_outputs_with_context(
            100.0,
            Some(&hda_fork),
            t0,
            t0,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 4,
                tbt_turn_distance: 250.0,
                ..RampContext::default()
            },
        );
        assert!(!out_routed.is_ramp);

        // 000003a2 s11 scenario: a right exit that ended 41 m back must veto TBT-only arming
        // for an upcoming left JC fork, both on the ending frame and via passed_exit.
        let mut veto = CurveState::default();
        veto.apply_segment_at(
            &Segment {
                offset: 100,
                route: 0,
                path: 8,
                road: 1,
            },
            100,
            0.0,
        );
        let vreset = veto.route_reset_timestamp;
        let right_stub = map(&[
            ("STUB_OFFSET", 130.0), // start = 130 m, end = 160 m
            ("STUB_PATH_INDEX", 8.0),
            ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ("STUB_TURN_ANGLE", 30.0), // right (side = 2)
        ]);
        veto.consume_stub(&right_stub, 200, vreset, 0.0);
        veto.consume_ramp(&ramp_at(280.0), 200, vreset, 0.0, false);

        // Frame 1 (201 m, 41 m past right exit end=160 m): still in junctions list before prune.
        let out_veto_same_frame = veto.update_outputs_with_context(
            201.0,
            Some(&hda_fork),
            t0,
            t0,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 3, // left fork (side = 1)
                tbt_turn_distance: 80.0,
                ..RampContext::default()
            },
        );
        assert!(!out_veto_same_frame.is_ramp);
        assert!(veto.junctions.is_empty());
        assert_eq!(veto.passed_exit, Some((2, 160.0)));

        // Frame 2 (205 m): veto persists via passed_exit within 300 m.
        let out_veto_persisted = veto.update_outputs_with_context(
            205.0,
            Some(&hda_fork),
            t0 + 10_000_000,
            t0 + 10_000_000,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 3,
                tbt_turn_distance: 76.0,
                ..RampContext::default()
            },
        );
        assert!(!out_veto_persisted.is_ramp);

        // Once > 300 m past the right exit (461 - 160 = 301 m), left TBT-only arms.
        veto.consume_ramp(&ramp_at(80.0), 300, vreset, 461.0, false);
        let out_cleared = veto.update_outputs_with_context(
            461.0,
            Some(&hda_fork),
            t0 + 20_000_000,
            t0 + 20_000_000,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 3,
                tbt_turn_distance: 80.0,
                ..RampContext::default()
            },
        );
        assert!(out_cleared.is_ramp);
    }

    #[test]
    fn route_2_horizon_reset_promotes_ramp_curves_and_expires_after_12s() {
        let hda_fork = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let hda_clear = map(&[("LinkClass", 1.0), ("Frwinfo", 0.0)]);
        let stub = map(&[
            ("STUB_OFFSET", 200.0),
            ("STUB_PATH_INDEX", 8.0),
            ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ("STUB_TURN_ANGLE", 30.0), // right (side = 2)
        ]);
        let jc_loop = |offset: f64| {
            map(&[
                ("PROSHORT_PROFILE_TYPE", 1.0),
                ("PROSHORT_OFFSET", offset),
                ("PROSHORT_PATH_INDEX", 9.0),
                ("PROSHORT_DISTANCE", 5.0),
                ("PROSHORT_VALUE_0", 528.0), // R = 64.6 m (~43 km/h)
            ])
        };

        // 0000039c scenario: TBT-armed exit counts down within 60 m before route==2 reset.
        let mut state = CurveState::default();
        state.apply_segment_at(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            100,
            0.0,
        );
        let reset_ts = state.route_reset_timestamp;
        state.consume_stub(&stub, 200, reset_ts, 0.0);
        state.consume_ramp(&jc_loop(360.0), 200, reset_ts, 0.0, false);

        // Initial arm at 200 m.
        let t0 = 10_000_000_000u64;
        let out_arm = state.update_outputs_with_context(
            0.0,
            Some(&hda_fork),
            t0,
            t0,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 4,
                tbt_turn_distance: 200.0,
                ..RampContext::default()
            },
        );
        assert!(out_arm.is_ramp);
        assert!(state.tbt_exit_near_odom.is_none());

        // Countdown reaches 45 m (<= 60 m) for the same held exit -> records near odom.
        let t_near = 15_000_000_000u64;
        let out_near = state.update_outputs_with_context(
            155.0,
            Some(&hda_fork),
            t_near,
            t_near,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 4,
                tbt_turn_distance: 45.0,
                ..RampContext::default()
            },
        );
        assert!(out_near.is_ramp);
        assert_eq!(state.tbt_exit_near_odom, Some(155.0));

        // route == 2 horizon reset at 190 m (35 m after near odom <= 200 m) promotes ramp curve.
        let t_reset = 16_000_000_000u64;
        state.apply_segment_at(
            &Segment {
                offset: 0,
                route: 2,
                path: 0,
                road: 1,
            },
            t_reset,
            190.0,
        );
        assert_eq!(state.route_state, 2);
        assert!(state.ramp_curves.is_empty());
        assert_eq!(state.promoted_curves.len(), 1);

        let out_reset = state.update_outputs_with_context(
            190.0,
            Some(&hda_clear),
            t_reset,
            t_reset,
            RampContext {
                is_ev4: true,
                ..RampContext::default()
            },
        );
        assert_eq!(out_reset.route_state, 2);
        assert!(out_reset.is_ramp);
        assert!((out_reset.distance - 170.0).abs() < 1e-6);

        // New path route == 1 arrives: promoted curve survives until 12 s timeout.
        let t_new_path = 17_000_000_000u64;
        state.apply_segment_at(
            &Segment {
                offset: 0,
                route: 1,
                path: 8,
                road: 1,
            },
            t_new_path,
            200.0,
        );
        let out_new_path = state.update_outputs_with_context(
            200.0,
            Some(&hda_clear),
            t_new_path,
            t_new_path,
            RampContext {
                is_ev4: true,
                ..RampContext::default()
            },
        );
        assert_eq!(out_new_path.route_state, 1);
        assert!(out_new_path.is_ramp);
        assert!((out_new_path.distance - 160.0).abs() < 1e-6);

        // At exact 12 s boundary -> still active; 1 ns past 12 s -> expired & cleared.
        let t_limit = t_reset + RAMP_PROMOTED_TIMEOUT_NS;
        let out_at_limit = state.update_outputs_with_context(
            220.0,
            Some(&hda_clear),
            t_limit,
            t_limit,
            RampContext {
                is_ev4: true,
                ..RampContext::default()
            },
        );
        assert!(out_at_limit.is_ramp);

        let t_expired = t_limit + 1;
        let out_expired = state.update_outputs_with_context(
            220.0,
            Some(&hda_clear),
            t_expired,
            t_expired,
            RampContext {
                is_ev4: true,
                ..RampContext::default()
            },
        );
        assert!(!out_expired.is_ramp);
        assert_eq!(out_expired.speed, 0.0);
        assert!(state.promoted_curves.is_empty());

        // Yaw-based EV4 entry handoff (<= 25 m, Frwinfo=0, right yaw <= -0.018 rad/s)
        // bridges past the 6 s hold and promotes across route==2; expires after >200 m travel.
        let mut yaw_state = CurveState::default();
        yaw_state.apply_segment_at(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            100,
            0.0,
        );
        let yreset = yaw_state.route_reset_timestamp;
        yaw_state.consume_stub(&stub, 200, yreset, 0.0);
        yaw_state.consume_ramp(&jc_loop(500.0), 200, yreset, 0.0, false);

        let _ = yaw_state.update_outputs_with_context(
            0.0,
            Some(&hda_fork),
            t0,
            t0,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 4,
                tbt_turn_distance: 200.0,
                ..RampContext::default()
            },
        );
        let _ = yaw_state.update_outputs_with_context(
            180.0,
            Some(&hda_clear),
            t_near,
            t_near,
            RampContext {
                is_ev4: true,
                yaw_rate: -0.025, // right turn >= 0.018 rad/s
                tbt_turn_info: 4,
                tbt_turn_distance: 20.0,
                ..RampContext::default()
            },
        );
        assert_eq!(yaw_state.ramp_handoff, Some((t_near, 180.0)));

        // Past the 6 s direct hold (t=17s > 16s), handoff still promotes on route==2.
        let t_handoff_reset = 17_000_000_000u64;
        yaw_state.apply_segment_at(
            &Segment {
                offset: 0,
                route: 2,
                path: 0,
                road: 1,
            },
            t_handoff_reset,
            200.0,
        );
        assert_eq!(yaw_state.promoted_curves.len(), 1);
        let out_handoff = yaw_state.update_outputs_with_context(
            200.0,
            Some(&hda_clear),
            t_handoff_reset,
            t_handoff_reset,
            RampContext {
                is_ev4: true,
                ..RampContext::default()
            },
        );
        assert!(out_handoff.is_ramp);
        // Traveling > 200 m since promotion (401 - 200 = 201 m) clears promoted curves
        // even though target (500 m) is still ahead.
        let out_dist_exp = yaw_state.update_outputs_with_context(
            401.0,
            Some(&hda_clear),
            t_handoff_reset + 1_000_000_000,
            t_handoff_reset + 1_000_000_000,
            RampContext {
                is_ev4: true,
                ..RampContext::default()
            },
        );
        assert!(!out_dist_exp.is_ramp);
        assert!(yaw_state.promoted_curves.is_empty());

        // Unconfirmed exit (never counted down within 60 m, no handoff) must NOT promote.
        let mut unconfirmed = CurveState::default();
        unconfirmed.apply_segment_at(
            &Segment {
                offset: 100,
                route: 1,
                path: 8,
                road: 1,
            },
            100,
            0.0,
        );
        let ureset = unconfirmed.route_reset_timestamp;
        unconfirmed.consume_stub(&stub, 200, ureset, 0.0);
        unconfirmed.consume_ramp(&jc_loop(360.0), 200, ureset, 0.0, false);
        let _ = unconfirmed.update_outputs_with_context(
            0.0,
            Some(&hda_fork),
            t0,
            t0,
            RampContext {
                is_ev4: true,
                tbt_turn_info: 4,
                tbt_turn_distance: 200.0,
                ..RampContext::default()
            },
        );
        unconfirmed.apply_segment_at(
            &Segment {
                offset: 0,
                route: 2,
                path: 0,
                road: 1,
            },
            t0 + 1_000_000_000,
            10.0,
        );
        assert!(unconfirmed.promoted_curves.is_empty());
    }
}
