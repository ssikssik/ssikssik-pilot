use super::{CarState, CarrotServ, VehicleNaviExitPoint, VehicleNaviGuidance};
use std::path::PathBuf;

pub const ATC_ADAPTIVE_KEEP_RATIO: f64 = 0.8;
pub const ATC_ADAPTIVE_MIN_KPH: f64 = 50.0;
pub const ATC_ADAPTIVE_MAIN_LIMIT_RATIO: f64 = 0.6;
pub const ATC_APPROACH_LATCH_DIST_M: f64 = 400.0;
pub const ATC_SLIGHT_TURN_MIN_KPH: f64 = 40.0;
pub const ATC_SLIGHT_TURN_ARTERIAL_LIMIT_KPH: f64 = 70.0;
pub const ATC_SLIGHT_TURN_ARTERIAL_MIN_KPH: f64 = 55.0;
pub const ATC_POST_EXIT_ARM_DIST_M: f64 = 50.0;
pub const ATC_POST_EXIT_ARM_MAX_AGE_S: f64 = 1.5;
pub const ATC_POST_EXIT_HOLD_DIST_M: f64 = 160.0;
pub const ATC_POST_EXIT_HOLD_SEC: f64 = 7.5;
pub const ATC_POST_EXIT_SPEED_MARGIN_KPH: f64 = 10.0;
pub const ATC_EXIT_TAPER_TBT_MAX_GAP_M: f64 = 200.0;
pub const RAMP_CONNECTOR_CONFIRM_SEC: f64 = 4.0;
pub const RAMP_CONNECTOR_HOLD_SEC: f64 = 11.0;
pub const RAMP_CONNECTOR_HOLD_M: f64 = 230.0;
pub const RAMP_CONNECTOR_NEXT_MAX_M: f64 = 1000.0;
pub const RAMP_PROFILE_SKEW_SEC: f64 = 0.20;
pub const ATC_TURN_SHARP_DEG: f64 = 70.0;
pub const ATC_TURN_MODERATE_DEG: f64 = 30.0;
pub const ATC_TURN_SHALLOW_DEG: f64 = 15.0;
pub const ATC_TURN_MODERATE_KPH: f64 = 40.0;
pub const ATC_TURN_STATUS_MAX_AGE_S: f64 = 2.0;
pub const ATC_TURN_STATUS_MAX_DIST_ERR_M: f64 = 60.0;
pub const ATC_TURN_STATUS_READ_INTERVAL_S: f64 = 0.2;
/// Inferred fork guidance ends here; the driver finishes the split.
const INFERRED_FORK_END_M: f64 = 80.;
const CITY_CURVE_MAX_ALIGNMENT_M: f64 = 15.;
const CITY_CURVE_LOOKAHEAD_M: f64 = 225.;
pub const MAP_RAMP_STATUS_MAX_AGE_S: f64 = 2.0;
pub const MAP_RAMP_READ_INTERVAL_S: f64 = 0.2;
pub const MAP_RAMP_HOLD_M: f64 = 150.0;
pub const MAP_RAMP_PASSED_M: f64 = 10.0;
pub const RAMP_TAPER_LEAD_SEC: f64 = 2.0;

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

pub const fn is_slight_turn_display_type(display_type: u8) -> bool {
    matches!(display_type, 0x47 | 0x42 | 0x51 | 0x2C | 0x0D)
}

pub const fn is_off_ramp_display_type(display_type: u8) -> bool {
    matches!(display_type, 0xA4 | 0x11 | 0x51 | 0x93 | 0x95)
}

pub const fn is_cancel_display_type(display_type: u8) -> bool {
    matches!(display_type, 0x00 | 0x02 | 0x03 | 0x08 | 0x09)
}

#[derive(Clone, Debug, PartialEq)]
pub struct VehicleNaviTbtHold {
    pub(super) zero_at: Option<(f64, f64)>, // (time, remaining distance) at the first explicit zero
    pub turn_info: i64,
    pub display_type: u8,
    pub dist_m: f64,
    pub distance_unconfirmed: bool,
    pub expires: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AtcApproach {
    pub turn_info: i64,
    pub dist: f64,
    pub speed_kph: f64,
    pub main_limit: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AtcTurnAngle {
    pub turn_info: i64,
    pub dist: f64,
    pub angle: Option<f64>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AtcRampFork {
    pub turn_info: i64,
    pub dist: f64,
    pub speed: Option<f64>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AtcKeepMainline {
    pub turn_info: i64,
    pub dist: f64,
    pub latched: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AtcPostExitArm {
    pub speed: f64,
    pub dist_m: f64,
    pub mono: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AtcPostExitHold {
    pub speed: f64,
    pub remaining_m: f64,
    pub expires: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RampPostExitArm {
    pub speed: f64,
    pub j_dist: f64,
    pub mono: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RampPostExitHold {
    pub speed: f64,
    pub remaining_m: f64,
    pub expires: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RampConnector {
    pub speed: f64,
    pub dist: f64,
    pub mono: f64,
    pub start: Option<f64>,
    pub remaining: f64,
    pub apex: Option<(f64, f64)>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TurnStatus {
    pub nav_type: String,
    pub modifier: String,
    pub distance: f64,
    pub angle: f64,
    pub curve: Option<[f64; 2]>,
    pub mono: f64,
}

#[derive(Clone, Debug, Default)]
pub struct TurnStatusReader {
    pub last_read: Option<f64>,
    pub cached: Option<TurnStatus>,
    pub path_override: Option<PathBuf>,
    pub status_override: Option<Option<TurnStatus>>,
    city_cue: Option<(i8, u8, f64)>,
    // Same-tick observations only. Codes follow CarrotMan.atcCityCurveStatus.
    pub city_status: u8,
    pub city_reason: u8,
    cached_reason: u8,
    pub city_radius_m: f32,
    city_since: f64,
    city_approach: f64,
    city_had_limit: bool,
}

impl TurnStatusReader {
    pub fn read_status(&self) -> Option<TurnStatus> {
        self.read_probe().0
    }

    fn read_probe(&self) -> (Option<TurnStatus>, u8) {
        if let Some(override_val) = &self.status_override {
            return (override_val.clone(), 0);
        }
        let path = self.path_override.clone().unwrap_or_else(|| {
            std::env::var_os("CARROT_NAVI_TURN_STATUS")
                .filter(|v| !v.is_empty())
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("/dev/shm/carrot_navi_turn.json"))
        });
        match std::fs::read(path) {
            Ok(bytes) => parse_turn_probe(&bytes),
            Err(_) => (None, 1),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RampStatus {
    pub mono: f64,
    pub curves: Vec<(f64, f64)>,
}

#[derive(Clone, Debug, Default)]
pub struct MapRampState {
    pub odo: f64,
    pub time: Option<f64>,
    pub read: Option<f64>,
    pub status: Option<RampStatus>,
    pub apexes: Vec<(f64, f64)>,
    pub fresh_odo: Option<f64>,
    pub curves: Vec<(f64, f64)>,
    pub path_override: Option<PathBuf>,
    pub status_override: Option<Option<RampStatus>>,
}

impl MapRampState {
    pub fn read_status(&self) -> Option<RampStatus> {
        if let Some(override_val) = &self.status_override {
            return override_val.clone();
        }
        let path = self.path_override.clone().unwrap_or_else(|| {
            std::env::var_os("CARROT_NAVI_RAMP_STATUS")
                .filter(|v| !v.is_empty())
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("/dev/shm/carrot_navi_ramp.json"))
        });
        let bytes = std::fs::read(path).ok()?;
        parse_ramp_status(&bytes)
    }
}

fn json_f64(value: &serde_json::Value) -> Option<f64> {
    let v = match value {
        serde_json::Value::Number(n) => n.as_f64(),
        serde_json::Value::String(s) => s.trim().parse::<f64>().ok(),
        _ => None,
    }?;
    v.is_finite().then_some(v)
}

pub fn parse_turn_status(bytes: &[u8]) -> Option<TurnStatus> {
    parse_turn_probe(bytes).0
}

// One read and parse for the angle, optional radius and diagnostic detail.
// Never derive a measurement from a reason code.
fn parse_turn_probe(bytes: &[u8]) -> (Option<TurnStatus>, u8) {
    let Ok(serde_json::Value::Object(obj)) = serde_json::from_slice(bytes) else {
        return (None, 3);
    };
    if obj.is_empty() {
        return (None, 2);
    }
    let reason = match obj.get("curveReason") {
        None => 0,
        Some(v) => match v.as_u64() {
            Some(n @ 10..=27) => n as u8,
            _ => 3,
        },
    };
    let status = parse_turn_value(&obj);
    let invalid = (status.is_none() && !(obj.len() == 1 && reason != 0))
        || (obj.contains_key("curve") && status.as_ref().is_none_or(|s| s.curve.is_none()));
    (status, if invalid { 3 } else { reason })
}

fn parse_turn_value(obj: &serde_json::Map<String, serde_json::Value>) -> Option<TurnStatus> {
    let nav_type = obj.get("type")?.as_str()?.to_owned();
    let modifier = obj.get("modifier")?.as_str()?.to_owned();
    let distance = json_f64(obj.get("distance")?)?;
    let angle = json_f64(obj.get("angle")?)?;
    let mono = json_f64(obj.get("mono")?)?;
    // Old producers and malformed geometry retain the ordinary angle fallback.
    let curve = obj.get("curve").and_then(|value| {
        if !["distance", "angle", "mono"]
            .iter()
            .all(|&key| obj[key].is_number())
        {
            return None;
        }
        let [entry, radius] = value.as_array()?.as_slice() else {
            return None;
        };
        Some([entry.as_f64()?, radius.as_f64()?])
    });
    Some(TurnStatus {
        nav_type,
        modifier,
        distance,
        angle,
        curve,
        mono,
    })
}

pub fn parse_ramp_status(bytes: &[u8]) -> Option<RampStatus> {
    let value: serde_json::Value = serde_json::from_slice(bytes).ok()?;
    let obj = value.as_object()?;
    if obj.is_empty() {
        return None;
    }
    let mono = json_f64(obj.get("mono")?)?;
    let arr = obj.get("curves")?.as_array()?;
    let mut curves = Vec::with_capacity(arr.len());
    for entry in arr {
        let pair = entry.as_array()?;
        if pair.len() != 2 {
            return None;
        }
        let d = json_f64(&pair[0])?;
        let r = json_f64(&pair[1])?;
        curves.push((d, r));
    }
    Some(RampStatus { mono, curves })
}

fn interp(x: f64, bp: &[f64], values: &[f64]) -> f64 {
    if x <= bp[0] {
        return values[0];
    }
    for i in 1..bp.len() {
        if x < bp[i] {
            return values[i - 1]
                + (x - bp[i - 1]) / (bp[i] - bp[i - 1]) * (values[i] - values[i - 1]);
        }
    }
    values[values.len() - 1]
}

/// `+1`/`-1` for a stock-navi city turn to the right/left, `0` otherwise.
pub fn turn_side(maneuver_type: &str, maneuver_modifier: &str) -> i8 {
    if !maneuver_type.trim().eq_ignore_ascii_case("turn") {
        return 0;
    }
    let mmod = maneuver_modifier.trim().to_ascii_lowercase();
    if mmod.contains("uturn") {
        return 0;
    }
    if mmod.contains("right") {
        1
    } else if mmod.contains("left") {
        -1
    } else {
        0
    }
}

pub fn curve_speed_for_radius(radius_m: f64) -> f64 {
    interp(
        1.0 / radius_m.max(1.0),
        &CURVE_LOOKUP_BP,
        &CURVE_LOOKUP_VALS,
    )
}

pub(super) fn stock_road_limit(car: &CarState) -> f64 {
    if car.vehicle_navi_road_limit == -1. {
        car.speed_limit
    } else {
        car.vehicle_navi_road_limit
    }
}

/// Use the configured speed at R=25 m and scale v² with the measured radius.
fn atc_city_curve_speed(radius: f64, configured: f64, road_speed: f64, approach_kph: f64) -> f64 {
    let scaled = configured * (radius / 25.).sqrt();
    let ceiling = 40_f64
        .min(1.6 * configured)
        .min(3.6 * (2.5 * radius).sqrt());
    let limit = if road_speed > 0. {
        road_speed.min(configured.max(approach_kph))
    } else {
        configured
    };
    limit.min(10_f64.min(configured).max(scaled.min(ceiling)))
}

/// ATC target for a city turn whose junction angle is `angle_deg` (`None` = unknown).
pub fn atc_city_turn_speed(
    angle_deg: Option<f64>,
    turn_speed: f64,
    road_speed: f64,
    approach_kph: f64,
) -> f64 {
    let Some(angle) = angle_deg else {
        return turn_speed;
    };
    if angle >= ATC_TURN_SHARP_DEG {
        return turn_speed;
    }
    let mut target = if angle >= ATC_TURN_MODERATE_DEG {
        interp(
            angle,
            &[ATC_TURN_MODERATE_DEG, ATC_TURN_SHARP_DEG],
            &[ATC_TURN_MODERATE_KPH, turn_speed],
        )
    } else {
        let near = ATC_TURN_MODERATE_KPH.max(ATC_ADAPTIVE_KEEP_RATIO * approach_kph);
        interp(
            angle,
            &[ATC_TURN_SHALLOW_DEG, ATC_TURN_MODERATE_DEG],
            &[near, ATC_TURN_MODERATE_KPH],
        )
    };
    if road_speed > 0.0 {
        target = target.min(road_speed);
    }
    turn_speed.max(target)
}

fn stock_roundabout_guidance(display_type: u8, lang: &str) -> Option<(&'static str, &'static str)> {
    match display_type {
        0x43 => Some((
            "right",
            match lang {
                "ko" => "회전교차로 출구",
                "zh" => "环岛出口",
                _ => "Roundabout exit",
            },
        )),
        0x60 | 0x61 | 0x68 | 0x69 | 0x6B => Some((
            "",
            match lang {
                "ko" => "회전교차로 진입",
                "zh" => "进入环岛",
                _ => "Enter roundabout",
            },
        )),
        _ => None,
    }
}

fn roundabout_guidance(display_type: u8, lang: &str) -> Option<(&'static str, &'static str)> {
    if let Some(entry) = stock_roundabout_guidance(display_type, lang) {
        return Some(entry);
    }
    match display_type {
        0x44 => Some((
            "right",
            match lang {
                "ko" => "회전교차로 우측 연결로",
                "zh" => "环岛右侧连接道",
                _ => "Roundabout right bypass",
            },
        )),
        0x45 => Some((
            "left",
            match lang {
                "ko" => "회전교차로 좌측 방향 출구",
                "zh" => "环岛左侧出口",
                _ => "Roundabout exit to the left",
            },
        )),
        0x66 => Some((
            "",
            match lang {
                "ko" => "회전교차로 통과",
                "zh" => "通过环岛",
                _ => "Continue through roundabout",
            },
        )),
        _ => None,
    }
}

pub fn vehicle_navi_tbt_label(lang: &str, display_type: u8, turn_info: i64) -> &'static str {
    let pick = |ko, en, zh| match lang {
        "ko" => ko,
        "zh" => zh,
        _ => en,
    };
    if turn_info == 11 {
        return pick("분기점", "Fork", "分岔");
    }
    if matches!(display_type, 0x47 | 0x0D) && turn_info == 1 {
        return pick("좌측 방향", "Slight left", "向左前方");
    }
    if is_off_ramp_display_type(display_type)
        || (display_type == 0x2C && matches!(turn_info, 2 | 4))
    {
        return pick("우측 출구", "Right exit", "右侧出口");
    }
    if display_type == 0xA1 {
        return pick("고속도로 진입", "Highway entry", "进入高速");
    }
    match turn_info {
        1 => pick("좌회전", "Left turn", "左转"),
        2 => pick("우회전", "Right turn", "右转"),
        3 => pick("좌측 분기", "Left fork", "左侧分岔"),
        4 => pick("우측 분기", "Right fork", "右侧分岔"),
        6 => pick("톨게이트", "Tollgate", "收费站"),
        7 => pick("유턴", "U-turn", "掉头"),
        8 => pick("목적지", "Destination", "目的地"),
        _ => "",
    }
}

pub fn vehicle_navi_tbt_maneuver(display_type: u8, turn_info: i64) -> (&'static str, &'static str) {
    if turn_info == 11 {
        return ("fork", "");
    }
    if matches!(display_type, 0x47 | 0x0D) && turn_info == 1 {
        return ("turn", "slight left");
    }
    if is_off_ramp_display_type(display_type)
        || (display_type == 0x2C && matches!(turn_info, 2 | 4))
    {
        return ("off ramp", "right");
    }
    if display_type == 0xA1 {
        return ("on ramp", "right");
    }
    match turn_info {
        1 => ("turn", "left"),
        2 => ("turn", "right"),
        3 => ("fork", "left"),
        4 => ("fork", "right"),
        6 => ("notification", "straight"),
        7 => ("turn", "uturn"),
        8 => ("arrive", "straight"),
        _ => ("invalid", ""),
    }
}

impl CarrotServ {
    /// Inferred geometry is only an ATC input. Never promote it to an explicit turn
    /// icon, a target lane, a speed limit or a request to operate a lamp.
    fn selected_fork(&self, car: &CarState, now: f64) -> Option<(i64, f64)> {
        let turn_info = match car.vehicle_navi_adasis_fork_side {
            1 => 3,
            2 => 4,
            _ => return None,
        };
        let distance = car.vehicle_navi_adasis_fork_distance;
        (matches!(self.settings.auto_turn_control, 1..=3)
            && car.can_valid
            && !car.can_timeout
            && car.gear_drive
            && car.v_ego.is_finite()
            && car.v_ego >= 15. / 3.6
            && car.vehicle_navi_curve_road_allowed
            && car.vehicle_navi_curve_route_active
            && car.vehicle_navi_curve_route_state == 1
            && !car.vehicle_navi_turn_distance_unconfirmed
            && car.vehicle_navi_turn_display_type == 0
            && car
                .engaged_at
                .is_some_and(|at| at > 0. && (0. ..0.35).contains(&(now - at)))
            && distance > INFERRED_FORK_END_M
            && distance <= 2000.)
            .then_some((turn_info, distance))
    }

    pub(super) fn stock_turn_continuation_only(&self, car: Option<&CarState>, now: f64) -> bool {
        let (Some(hold), Some(car)) = (self.vehicle_navi_tbt_hold.as_ref(), car) else {
            return false;
        };
        if !self.vehicle_navi_tbt_active
            || self.nav.turn_info != hold.turn_info
            || car.vehicle_navi_turn_source != 1
        {
            return false;
        }
        // A retained near turn and a live far instruction are different maneuvers.
        // Zero alone is common at a stop line. Measure time and forward travel
        // strictly from the first zero sample, excluding the approach to the line.
        (car.vehicle_navi_turn_info > 0 && car.vehicle_navi_turn_distance > 45.)
            || hold
                .zero_at
                .is_some_and(|(t, d)| now - t >= 1. && d - hold.dist_m >= 8.)
    }

    pub fn apply_vehicle_navi_tbt(&mut self, car: Option<&CarState>, delta_dist: f64, now: f64) {
        self.vehicle_navi_tbt_distance_unconfirmed = false;
        self.vehicle_navi_guidance = None;
        let Some(car) = car.filter(|_| {
            self.settings.vehicle_navi_route_drive
                && !self.speed.external_active
                && !self.mapbox_nav_active
                && self.nav.turn_info < 0
                && self.nav.goal_distance <= 0.0
        }) else {
            self.vehicle_navi_tbt_hold = None;
            self.vehicle_navi_tbt_display_type = 0;
            if self.vehicle_navi_tbt_active {
                if !self.speed.external_active && self.nav.turn_info < 0 {
                    self.nav.main_text.clear();
                    self.main_text_python_json = None;
                }
                self.vehicle_navi_tbt_active = false;
            }
            return;
        };

        let mut turn_info = i64::from(car.vehicle_navi_turn_info);
        let mut turn_dist = car.vehicle_navi_turn_distance;
        let display_type = car.vehicle_navi_turn_display_type;
        let horizon_turn = car.vehicle_navi_turn_source == 2;
        let sharp_right =
            turn_info == 12 && display_type == 0x44 && (0.0..=100.0).contains(&turn_dist);
        let notice_dist = car.vehicle_navi_turn_notice_distance;
        let left_notice =
            turn_info == -1 && display_type == 0x45 && (0.0..1000.0).contains(&notice_dist);
        let projected_notice = (sharp_right || left_notice)
            && car.vehicle_navi_turn_source == 1
            && car.can_valid
            && !car.car_state_invalid
            && !car.can_timeout
            && car.vehicle_navi_available
            && !car.navi_roundabout
            && !car.navi_motorway
            && !car.vehicle_navi_mainline
            && !car.vehicle_navi_controlled_access_road
            && !car.vehicle_navi_curve_road_allowed;
        if horizon_turn {
            // ADASIS owns its bounded intersection hold and route-reset lifecycle.
            // Never extend an old explicit TBT across this source transition.
            self.vehicle_navi_tbt_hold = None;
            if turn_info == -1 {
                if let Some(fork) = self.selected_fork(car, now) {
                    (turn_info, turn_dist) = fork;
                }
            }
        }

        let prev_hold = if let Some(mut hold) = self.vehicle_navi_tbt_hold.take() {
            let stock_roundabout_near = turn_info == 10
                && stock_roundabout_guidance(display_type, &self.settings.language).is_some()
                && turn_dist <= 60.0;
            let advanced_same_route = !is_cancel_display_type(display_type)
                && (turn_info != hold.turn_info || turn_dist > 45.0_f64.max(hold.dist_m + 40.0));
            // Hand off a spent, interrupted turn. Keep an uninterrupted turn
            // through the intersection and never acquire a hold for a notice.
            let notice_ready = projected_notice
                && (sharp_right && (hold.dist_m <= 0. || turn_dist <= 60.)
                    || left_notice
                        && notice_dist > 0.
                        && hold.dist_m < 0.
                        && !self.settings.vehicle_navi_allow_without_long
                        && self.stock_turn_resume.interrupted(hold.turn_info)
                        && !car.vehicle_navi_turn_distance_unconfirmed);
            if advanced_same_route && !stock_roundabout_near && !notice_ready {
                hold.zero_at = None;
                hold.dist_m -= delta_dist.max(0.0);
                if hold.dist_m > -35.0 && now < hold.expires {
                    self.nav.turn_info = hold.turn_info;
                    self.nav.x_turn_distance = hold.dist_m;
                    self.vehicle_navi_tbt_distance_unconfirmed = hold.distance_unconfirmed;
                    self.vehicle_navi_tbt_display_type = hold.display_type;
                    self.nav.main_text = vehicle_navi_tbt_label(
                        &self.settings.language,
                        hold.display_type,
                        hold.turn_info,
                    )
                    .to_owned();
                    self.main_text_python_json = None;
                    self.vehicle_navi_tbt_active = true;
                    self.vehicle_navi_tbt_hold = Some(hold);
                    return;
                }
            }
            Some(hold)
        } else {
            None
        };

        let active_explicit = (matches!(turn_info, 1..=8 | 11) && turn_dist >= 0.0)
            || (horizon_turn && matches!(turn_info, 1 | 2) && -35.0 < turn_dist && turn_dist < 0.0);
        if active_explicit {
            self.nav.turn_info = turn_info;
            self.nav.x_turn_distance = turn_dist;
            self.vehicle_navi_tbt_display_type = display_type;
            self.nav.main_text =
                vehicle_navi_tbt_label(&self.settings.language, display_type, turn_info).to_owned();
            self.main_text_python_json = None;
            self.vehicle_navi_tbt_active = true;
            self.vehicle_navi_tbt_distance_unconfirmed = car.vehicle_navi_turn_distance_unconfirmed;
            if !horizon_turn && matches!(turn_info, 1 | 2) && turn_dist <= 35.0 {
                if let Some(mut hold) = prev_hold.filter(|h| {
                    turn_dist <= 0.0 && h.turn_info == turn_info && h.display_type == display_type
                }) {
                    // Do not re-arm dist_m=0 / expires=+8s while CAN stays stuck at 0 m.
                    // Keep counting down from 0 m so switching to a new maneuver releases immediately.
                    hold.dist_m = hold.dist_m.min(0.0) - delta_dist.max(0.0);
                    hold.zero_at.get_or_insert((now, hold.dist_m));
                    hold.distance_unconfirmed = self.vehicle_navi_tbt_distance_unconfirmed;
                    self.vehicle_navi_tbt_hold = Some(hold);
                } else {
                    self.vehicle_navi_tbt_hold = Some(VehicleNaviTbtHold {
                        turn_info,
                        display_type,
                        dist_m: turn_dist,
                        distance_unconfirmed: self.vehicle_navi_tbt_distance_unconfirmed,
                        expires: now + 8.0,
                        zero_at: (turn_dist == 0.).then_some((now, 0.)),
                    });
                }
            }
        } else {
            if self.vehicle_navi_tbt_active {
                self.nav.main_text.clear();
                self.main_text_python_json = None;
                self.vehicle_navi_tbt_active = false;
            }
            self.vehicle_navi_tbt_display_type = 0;
            if turn_info == 9 && turn_dist >= 0.0 {
                self.vehicle_navi_guidance = Some(VehicleNaviGuidance {
                    nav_type: "continue",
                    modifier: "straight",
                    distance: turn_dist,
                    label: String::new(),
                });
            } else if turn_info == 10 && turn_dist >= 0.0 {
                if let Some((modifier, label)) =
                    roundabout_guidance(display_type, &self.settings.language)
                {
                    self.vehicle_navi_guidance = Some(VehicleNaviGuidance {
                        nav_type: "roundabout",
                        modifier,
                        distance: turn_dist,
                        label: label.to_owned(),
                    });
                }
            } else if projected_notice {
                // A notification also leaves the K model's single-maneuver input neutral.
                self.vehicle_navi_guidance = Some(VehicleNaviGuidance {
                    nav_type: "notification",
                    modifier: if left_notice {
                        "slight left"
                    } else {
                        "sharp right"
                    },
                    distance: if left_notice { notice_dist } else { turn_dist },
                    label: match (left_notice, self.settings.language.as_str()) {
                        (true, "ko") => "10시 방향 좌회전",
                        (true, "zh") => "10点钟方向左转",
                        (true, _) => "Turn left at 10 o'clock",
                        (false, "ko") => "4시 방향 우회전",
                        (false, "zh") => "4点钟方向右转",
                        (false, _) => "Sharp right",
                    }
                    .into(),
                });
            }
        }
    }

    pub(super) fn atc_approach_speed(
        &mut self,
        turn_info: i64,
        dist_to_turn: f64,
        v_ego_kph: f64,
        latch: bool,
    ) -> (f64, f64) {
        let road = self.nav.road_limit;
        if !latch {
            return (v_ego_kph, road);
        }
        let reset = self.atc_approach.as_ref().is_none_or(|prev| {
            prev.turn_info != turn_info || dist_to_turn <= 0.0 || dist_to_turn > prev.dist + 50.0
        });
        if reset {
            self.atc_approach = Some(AtcApproach {
                turn_info,
                dist: dist_to_turn,
                speed_kph: v_ego_kph,
                main_limit: road,
            });
        } else if let Some(prev) = self.atc_approach.as_mut() {
            prev.dist = dist_to_turn;
            if dist_to_turn > ATC_APPROACH_LATCH_DIST_M {
                prev.speed_kph = v_ego_kph;
                prev.main_limit = prev.main_limit.max(road);
            } else {
                prev.speed_kph = prev.speed_kph.max(v_ego_kph);
                prev.main_limit = prev.main_limit.max(road);
            }
        }
        let state = self.atc_approach.as_ref().unwrap();
        (state.speed_kph, state.main_limit)
    }

    fn read_atc_turn_status(&mut self, now: f64) {
        let should_read = self.turn_status_reader.last_read.is_none_or(|last| {
            now - last >= ATC_TURN_STATUS_READ_INTERVAL_S || now < last
        });
        if should_read {
            let reader = &mut self.turn_status_reader;
            (reader.cached, reader.cached_reason) = reader.read_probe();
            self.turn_status_reader.last_read = Some(now);
        }
    }

    pub(super) fn observe_gentle_turn(&mut self, now: f64) {
        let display_type = self.vehicle_navi_tbt_display_type;
        let cue = (self.vehicle_navi_tbt_active
            && ((matches!(self.nav.turn_info, 1 | 2)
                && is_slight_turn_display_type(display_type))
                || (self.nav.turn_info == 1
                    && display_type == super::gentle_turn::PLAIN_LEFT_DISPLAY_TYPE)))
        .then_some((self.nav.turn_info, display_type));
        self.gentle_turn_kph = self
            .gentle_turn
            .update(now, cue, self.nav.x_turn_distance);
    }

    pub(super) fn observe_city_cue(&mut self, car: Option<&CarState>, now: f64) {
        // A same-side replacement must not inherit the previous file or its read cache.
        let cue = car
            .filter(|c| {
                !c.car_state_invalid
                    && c.can_valid
                    && !c.can_timeout
                    && c.vehicle_navi_available
                    && c.vehicle_navi_turn_source == 1
                    && !c.vehicle_navi_turn_distance_unconfirmed
                    && matches!(self.settings.auto_turn_control, 2 | 3)
                    && self.settings.auto_turn_speed > 0.
                    && self.settings.deceleration > 0.
                    && !c.navi_roundabout
                    && !c.navi_motorway
                    && !c.navi_tunnel
                    && !c.vehicle_navi_mainline
                    && !c.vehicle_navi_controlled_access_road
                    && !c.vehicle_navi_curve_road_allowed
            })
            .and_then(|c| {
                let info = c.vehicle_navi_turn_info;
                // A held turn can lag the live TBT, even on the same side.
                let distance = if self.vehicle_navi_tbt_active
                    && i64::from(info) == self.nav.turn_info
                    && matches!(info, 1 | 2)
                    && c.vehicle_navi_turn_display_type == self.vehicle_navi_tbt_display_type
                    && c.vehicle_navi_turn_distance == self.nav.x_turn_distance
                    && self.nav.x_turn_distance > 0.
                    && self.nav.x_turn_distance <= CITY_CURVE_LOOKAHEAD_M
                {
                    self.nav.x_turn_distance
                } else {
                    self.vehicle_navi_guidance
                        .as_ref()
                        .filter(|g| {
                            g.nav_type == "notification"
                                && (info == 12 || c.vehicle_navi_turn_notice_speed_valid)
                                && g.distance > 0.
                                && g.distance <= 100.
                        })?
                        .distance
                };
                Some((info, c.vehicle_navi_turn_display_type, distance))
            });
        let reader = &mut self.turn_status_reader;
        if cue.is_none()
            || cue.zip(reader.city_cue).is_some_and(|(cur, prev)| {
                cur.0 != prev.0 || cur.1 != prev.1 || cur.2 > prev.2 + CITY_CURVE_MAX_ALIGNMENT_M
            })
        {
            reader.city_since = now;
            reader.city_approach = 0.;
            reader.city_had_limit = false;
        }
        if let Some(c) = car.filter(|_| cue.is_some()) {
            reader.city_approach = reader.city_approach.max(c.v_ego * 3.6);
            reader.city_had_limit |= stock_road_limit(c) > 0.;
        }
        reader.city_cue = cue;
        reader.city_status = 0;
        reader.city_reason = 0;
        reader.city_radius_m = 0.;
    }

    /// Speed and braking lead for the live maneuver only. Never latch a radius.
    pub(super) fn atc_city_curve(
        &mut self,
        car: &CarState,
        maneuver: (&str, &str),
        turn: (i64, f64),
    ) -> Option<(f64, f64)> {
        let (info, distance) = turn;
        let configured = self.settings.auto_turn_speed;
        if !self.settings.vehicle_navi_route_drive
            || self.speed.external_active
            || self.mapbox_nav_active
            || !matches!(self.settings.auto_turn_control, 2 | 3)
            || configured <= 0.
            || self.settings.deceleration <= 0.
            || !(distance > 0. && distance <= CITY_CURVE_LOOKAHEAD_M)
            || !matches!(maneuver.0, "turn" | "notification")
            || i64::from(car.vehicle_navi_turn_info) != info
            || self.turn_status_reader.city_cue
                != Some((
                    car.vehicle_navi_turn_info,
                    car.vehicle_navi_turn_display_type,
                    distance,
                ))
        {
            return None;
        }
        let now = self.speed.tick_now;
        self.read_atc_turn_status(now);
        let reader = &mut self.turn_status_reader;
        reader.city_status = 1;
        let Some(status) = reader.cached.as_ref() else {
            reader.city_reason = if reader.cached_reason == 0 {
                2
            } else {
                reader.cached_reason
            };
            return None;
        };
        if (status.nav_type.as_str(), status.modifier.as_str()) != maneuver {
            reader.city_status = 2;
            return None;
        }
        reader.city_status = 3;
        let Some([entry, radius]) = status.curve else {
            reader.city_reason = if reader.cached_reason == 0 {
                4
            } else {
                reader.cached_reason
            };
            return None;
        };
        reader.city_status = 4;
        let measured = status.distance;
        if status.mono < reader.city_since
            || !(0. ..=1.5).contains(&(now - status.mono))
            || !(measured > 0. && measured <= CITY_CURVE_LOOKAHEAD_M)
            || !(status.angle > 0. && status.angle < 180.)
            || !(5. ..=150.).contains(&radius)
            || !entry.is_finite()
            || entry < 0.
            || (entry - measured).abs() > CITY_CURVE_MAX_ALIGNMENT_M
        {
            return None;
        }
        // Distance corrections can straddle a probe. Only a tighter target gets the wider window.
        let alignment = if radius < 25. {
            -15. ..=20.
        } else {
            -3. ..=CITY_CURVE_MAX_ALIGNMENT_M
        };
        if !alignment.contains(&(measured - distance)) {
            reader.city_status = 5;
            return None;
        }
        reader.city_status = 6;
        reader.city_radius_m = radius as f32;
        let mut road = stock_road_limit(car);
        if road <= 0. {
            // Some city approaches never carry a limit. Bound relief to +5 km/h and 30 km/h.
            // A lost sign cannot grant relief, and a retained lower limit still wins.
            let fallback = if reader.city_had_limit {
                configured
            } else {
                30_f64.min(configured + 5.)
            };
            road = self.nav.road_limit.min(fallback);
        }
        let target = atc_city_curve_speed(radius, configured, road, reader.city_approach);
        // Include the 2 s response once at the configured speed. Changing the radius must
        // not move the completion point, even with a 0 or 1 s end setting.
        let lead = (self.settings.auto_turn_end + 2.) * configured / 3.6;
        Some((target, lead + (measured.max(distance) - entry).max(0.)))
    }

    pub(super) fn atc_city_turn_angle(
        &mut self,
        turn_info: i64,
        dist_to_turn: f64,
        now: f64,
    ) -> Option<f64> {
        self.read_atc_turn_status(now);
        let reset = self
            .atc_turn_angle
            .as_ref()
            .is_none_or(|prev| prev.turn_info != turn_info || dist_to_turn > prev.dist + 50.0);
        if reset {
            self.atc_turn_angle = Some(AtcTurnAngle {
                turn_info,
                dist: dist_to_turn,
                angle: None,
            });
        }
        let prev = self.atc_turn_angle.as_mut().unwrap();
        prev.dist = dist_to_turn;
        let expected_side = if turn_info == 2 { 1 } else { -1 };
        let angle = self.turn_status_reader.cached.as_ref().and_then(|status| {
            let age = now - status.mono;
            let fresh = (0.0..=ATC_TURN_STATUS_MAX_AGE_S).contains(&age)
                && turn_side(&status.nav_type, &status.modifier) == expected_side
                && (status.distance - dist_to_turn).abs() <= ATC_TURN_STATUS_MAX_DIST_ERR_M
                && status.angle.is_finite();
            fresh.then_some(status.angle)
        });
        if let Some(a) = angle {
            prev.angle = Some(prev.angle.map_or(a, |cur| cur.max(a)));
        }
        prev.angle
    }

    pub fn update_map_ramp_curves(
        &mut self,
        car: Option<&CarState>,
        v_ego: f64,
        now: f64,
    ) -> &[(f64, f64)] {
        let v_ego = if v_ego.is_finite() {
            v_ego.max(0.0)
        } else {
            0.0
        };
        if let Some(prev_time) = self.map_ramp.time {
            self.map_ramp.odo += v_ego * (now - prev_time).clamp(0.0, 1.0);
        }
        self.map_ramp.time = Some(now);
        let should_read = self
            .map_ramp
            .read
            .is_none_or(|last| now - last >= MAP_RAMP_READ_INTERVAL_S || now < last);
        if should_read {
            self.map_ramp.status = self.map_ramp.read_status();
            self.map_ramp.read = Some(now);
        }
        if let Some(status) = self.map_ramp.status.as_ref() {
            let age = now - status.mono;
            if (0.0..=MAP_RAMP_STATUS_MAX_AGE_S).contains(&age) {
                let odo = self.map_ramp.odo;
                self.map_ramp.apexes = status
                    .curves
                    .iter()
                    .filter(|(d, r)| d.is_finite() && r.is_finite())
                    .map(|&(d, r)| (odo + d - v_ego * age, r))
                    .collect();
                self.map_ramp.fresh_odo = Some(odo);
            }
        }
        if self
            .map_ramp
            .fresh_odo
            .is_none_or(|fresh| self.map_ramp.odo - fresh > MAP_RAMP_HOLD_M)
            || self.speed.fork_cancel.paused
        {
            self.map_ramp.apexes.clear();
        }
        let min_odo = self.map_ramp.odo - MAP_RAMP_PASSED_M;
        self.map_ramp.apexes.retain(|&(odo, _)| odo >= min_odo);
        let ramp_tbt_active = self.vehicle_navi_tbt_active
            || self.atc_post_exit_hold.is_some()
            || self.atc_post_exit_arm.is_some();
        let enabled = car.is_some_and(|c| {
            self.settings.vehicle_ramp_curve_control
                && !self.speed.external_active
                && ramp_tbt_active
                && c.vehicle_navi_curve_road_allowed
                && !Self::vehicle_curve_available(c)
        });
        let odo = self.map_ramp.odo;
        self.map_ramp.curves = if enabled {
            self.map_ramp
                .apexes
                .iter()
                .map(|&(apex_odo, r)| {
                    (
                        (apex_odo - odo).max(0.0),
                        self.settings.curve_lower_limit.max(
                            curve_speed_for_radius(r) * self.settings.vehicle_curve_speed_factor,
                        ),
                    )
                })
                .collect()
        } else {
            Vec::new()
        };
        &self.map_ramp.curves
    }

    pub fn map_ramp_curve_speed(&self) -> f64 {
        self.map_ramp
            .curves
            .iter()
            .map(|&(dist, target)| {
                super::speed::current_speed(
                    dist,
                    (target, self.settings.vehicle_curve_control_end),
                    self.settings.deceleration,
                )
            })
            .reduce(f64::min)
            .unwrap_or(250.0)
    }

    pub(super) fn atc_ramp_fork_speed(
        &mut self,
        car: Option<&CarState>,
        turn_info: i64,
        dist_to_turn: f64,
        approach_kph: f64,
        highway: bool,
    ) -> Option<f64> {
        let reset = self.atc_ramp_fork.as_ref().is_none_or(|prev| {
            prev.turn_info != turn_info || dist_to_turn <= 0.0 || dist_to_turn > prev.dist + 50.0
        });
        if reset {
            self.atc_ramp_fork = Some(AtcRampFork {
                turn_info,
                dist: dist_to_turn,
                speed: None,
            });
        }
        if let Some(prev) = self.atc_ramp_fork.as_mut() {
            prev.dist = dist_to_turn;
        }
        let mut computed = None;
        let used_stock = car.is_some_and(|car| {
            let curve_dist = car.vehicle_navi_curve_distance.max(0.0);
            let curve_speed = car.vehicle_navi_curve_speed;
            let is_ramp_curve = car.vehicle_navi_curve_is_ramp;
            let route_active_curve = car.vehicle_navi_curve_route_active;
            let upcoming_path8_curve = (!highway || route_active_curve)
                && !is_ramp_curve
                && curve_speed > 0.0
                && curve_dist > dist_to_turn;
            if self.vehicle_navi_tbt_active
                && dist_to_turn > 0.0
                && (is_ramp_curve || upcoming_path8_curve)
                && self.vehicle_curve_enabled(car)
            {
                let target = self
                    .settings
                    .curve_lower_limit
                    .max(curve_speed * self.settings.vehicle_curve_speed_factor);
                let at_fork = super::speed::current_speed(
                    (curve_dist - dist_to_turn).max(0.0),
                    (target, self.settings.vehicle_curve_control_end),
                    self.settings.deceleration,
                );
                computed = Some(approach_kph.max(target).min(at_fork));
                true
            } else {
                false
            }
        });
        if !used_stock
            && self.vehicle_navi_tbt_active
            && dist_to_turn > 0.0
            && !self.map_ramp.curves.is_empty()
        {
            let min_target = self
                .map_ramp
                .curves
                .iter()
                .map(|&(_, target)| target)
                .fold(f64::INFINITY, f64::min);
            let at_fork = self
                .map_ramp
                .curves
                .iter()
                .map(|&(dist, target)| {
                    super::speed::current_speed(
                        (dist - dist_to_turn).max(0.0),
                        (target, self.settings.vehicle_curve_control_end),
                        self.settings.deceleration,
                    )
                })
                .fold(f64::INFINITY, f64::min);
            computed = Some(approach_kph.max(min_target).min(at_fork));
        }
        if let Some(speed) = computed {
            if let Some(prev) = self.atc_ramp_fork.as_mut() {
                prev.speed = Some(speed);
            }
        }
        self.atc_ramp_fork.as_ref().and_then(|prev| prev.speed)
    }

    pub(super) fn atc_confirmed_exit_taper(
        &self,
        car: &CarState,
        turn_info: i64,
        tbt_distance: f64,
    ) -> bool {
        if !car.can_valid
            || car.car_state_invalid
            || !matches!(turn_info, 3 | 4)
            || !car.vehicle_navi_curve_is_ramp
            || !self.vehicle_curve_enabled(car)
            || car.vehicle_navi_junction_type != 1
            || i64::from(car.vehicle_navi_junction_side) != turn_info - 2
        {
            return false;
        }
        let taper_dist = car.vehicle_navi_junction_distance;
        if !(0.0..=ATC_EXIT_TAPER_TBT_MAX_GAP_M).contains(&(tbt_distance - taper_dist))
            || !(0.0 <= taper_dist && taper_dist < car.vehicle_navi_curve_distance)
        {
            return false;
        }
        let lane = car.vehicle_navi_current_lane;
        let count = car.vehicle_navi_lane_count;
        let exit_lane = car.vehicle_navi_junction_lane;
        if !(1 <= lane && lane <= count && count < 15) {
            return false;
        }
        if turn_info == 3 {
            lane <= 2 && exit_lane == 1
        } else {
            (exit_lane == count || exit_lane == count + 1)
                && i16::from(exit_lane) - i16::from(lane) <= 1
        }
    }

    pub(super) fn atc_keep_left_mainline(
        &mut self,
        car: Option<&CarState>,
        turn_info: i64,
        dist_to_turn: f64,
        on_mainline: bool,
    ) -> bool {
        let reset = self.atc_keep_mainline.as_ref().is_none_or(|latch| {
            latch.turn_info != turn_info || dist_to_turn <= 0.0 || dist_to_turn > latch.dist + 50.0
        });
        if reset {
            self.atc_keep_mainline = Some(AtcKeepMainline {
                turn_info,
                dist: dist_to_turn,
                latched: false,
            });
        }
        let latch = self.atc_keep_mainline.as_mut().unwrap();
        latch.dist = dist_to_turn;
        let Some(car) = car.filter(|c| c.can_valid && !c.car_state_invalid) else {
            latch.latched = false;
            return false;
        };
        if turn_info != 3 || !on_mainline {
            latch.latched = false;
            return false;
        }
        let jtype = car.vehicle_navi_junction_type;
        let jside = car.vehicle_navi_junction_side;
        if jtype == 1 && jside == 1 {
            latch.latched = false;
        } else if !latch.latched
            && jtype == 1
            && jside == 2
            && !car.vehicle_navi_curve_is_ramp
            && (0.0..=ATC_EXIT_TAPER_TBT_MAX_GAP_M)
                .contains(&(dist_to_turn - car.vehicle_navi_junction_distance))
        {
            latch.latched = true;
        }
        latch.latched
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update_atc_post_exit_hold(
        &mut self,
        car: Option<&CarState>,
        v_ego_kph: f64,
        delta_dist: f64,
        atc_mode: i64,
        controlled_access: bool,
        atc_desired: f64,
        atc_speed: f64,
        now: f64,
    ) -> f64 {
        let Some(car) = car else {
            self.atc_post_exit_arm = None;
            self.atc_post_exit_hold = None;
            return 250.0;
        };
        if self.speed.external_active
            || !matches!(atc_mode, 2 | 3)
            || self.speed.fork_cancel.paused
        {
            self.atc_post_exit_arm = None;
            self.atc_post_exit_hold = None;
            return 250.0;
        }

        let raw_disp = car.vehicle_navi_turn_display_type;
        let disp_type = self.vehicle_navi_tbt_display_type;
        let gas_pressed = car.gas_pressed;
        let cruise_canceled = car.cruise_cancel_state;
        let is_off_ramp = self.vehicle_navi_tbt_active
            && controlled_access
            && matches!(self.nav.turn_info, 3 | 4 | 11)
            && (is_off_ramp_display_type(disp_type)
                || (disp_type == 0x2C && self.nav.turn_info == 4));
        if is_off_ramp
            && (0.0..=ATC_POST_EXIT_ARM_DIST_M).contains(&self.nav.x_turn_distance)
            && atc_desired < 250.0
            && atc_speed > 0.0
        {
            let lower_limit = self.settings.curve_lower_limit;
            let hold_speed = lower_limit.max(
                atc_speed.min(v_ego_kph.max(atc_speed - ATC_POST_EXIT_SPEED_MARGIN_KPH)),
            );
            self.atc_post_exit_arm = Some(AtcPostExitArm {
                speed: hold_speed,
                dist_m: self.nav.x_turn_distance,
                mono: now,
            });
            self.atc_post_exit_hold = None;
            return 250.0;
        }

        if let Some(arm) = self.atc_post_exit_arm.take() {
            let arm_fresh = (0.0..=ATC_POST_EXIT_ARM_MAX_AGE_S).contains(&(now - arm.mono));
            if arm_fresh
                && !gas_pressed
                && !cruise_canceled
                && !is_cancel_display_type(raw_disp)
                && !(is_off_ramp && self.nav.x_turn_distance > ATC_POST_EXIT_ARM_DIST_M)
            {
                self.atc_post_exit_hold = Some(AtcPostExitHold {
                    speed: arm.speed,
                    remaining_m: ATC_POST_EXIT_HOLD_DIST_M,
                    expires: now + ATC_POST_EXIT_HOLD_SEC,
                });
            }
        }

        let Some(mut hold) = self.atc_post_exit_hold.take() else {
            return 250.0;
        };
        if gas_pressed
            || cruise_canceled
            || is_cancel_display_type(raw_disp)
            || now >= hold.expires
        {
            return 250.0;
        }
        hold.remaining_m -= delta_dist.max(0.0);
        if hold.remaining_m <= 0.0 {
            return 250.0;
        }
        let speed = hold.speed;
        self.atc_post_exit_hold = Some(hold);
        speed
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update_ramp_post_exit_hold(
        &mut self,
        car: Option<&CarState>,
        v_ego_kph: f64,
        delta_dist: f64,
        road_allowed: bool,
        ramp_speed: f64,
        is_ramp: bool,
        now: f64,
    ) -> f64 {
        let Some(car) = car else {
            self.ramp_post_exit_arm = None;
            self.ramp_post_exit_hold = None;
            return 250.0;
        };
        if self.speed.external_active
            || self.vehicle_navi_tbt_active
            || !self.settings.vehicle_ramp_curve_control
            || !road_allowed
            || !car.can_valid
        {
            self.ramp_post_exit_arm = None;
            self.ramp_post_exit_hold = None;
            return 250.0;
        }

        let gas_pressed = car.gas_pressed;
        let cruise_canceled = car.cruise_cancel_state;
        let j_type = car.vehicle_navi_junction_type;
        let j_dist = car.vehicle_navi_junction_distance;

        if is_ramp
            && ramp_speed > 0.0
            && ramp_speed < 250.0
            && j_type == 1
            && (0.0..=ATC_POST_EXIT_ARM_DIST_M).contains(&j_dist)
            && !gas_pressed
            && !cruise_canceled
        {
            let lower_limit = self.settings.curve_lower_limit;
            let hold_speed = lower_limit.max(
                ramp_speed.min(v_ego_kph.max(ramp_speed - ATC_POST_EXIT_SPEED_MARGIN_KPH)),
            );
            self.ramp_post_exit_arm = Some(RampPostExitArm {
                speed: hold_speed,
                j_dist,
                mono: now,
            });
            self.ramp_post_exit_hold = None;
            return 250.0;
        }

        if let Some(arm) = self.ramp_post_exit_arm.take() {
            let arm_fresh = (0.0..=ATC_POST_EXIT_ARM_MAX_AGE_S).contains(&(now - arm.mono));
            let still_before_exit = j_type == 1
                && j_dist > 0.0
                && j_dist <= ATC_POST_EXIT_ARM_DIST_M
                && j_dist <= arm.j_dist + 5.0;
            if arm_fresh
                && !gas_pressed
                && !cruise_canceled
                && !is_ramp
                && !still_before_exit
            {
                self.ramp_post_exit_hold = Some(RampPostExitHold {
                    speed: arm.speed,
                    remaining_m: ATC_POST_EXIT_HOLD_DIST_M,
                    expires: now + ATC_POST_EXIT_HOLD_SEC,
                });
            }
        }

        let Some(mut hold) = self.ramp_post_exit_hold.take() else {
            return 250.0;
        };
        if gas_pressed || cruise_canceled || is_ramp || now >= hold.expires {
            return 250.0;
        }
        hold.remaining_m -= delta_dist.max(0.0);
        if hold.remaining_m <= 0.0 {
            return 250.0;
        }
        let speed = hold.speed;
        self.ramp_post_exit_hold = Some(hold);
        speed
    }

    pub fn ramp_connector_speed(
        &mut self,
        car: Option<&CarState>,
        v_ego_kph: f64,
        raw_delta: f64,
        controlled_access: bool,
        atc_speed: f64,
        now: f64,
    ) -> f64 {
        let mut prev = self.ramp_connector.take();
        let Some(car) = car else {
            return 250.0;
        };
        let cluster_kph = car.v_ego_cluster * 3.6;
        if !controlled_access
            || !car.can_valid
            || car.car_state_invalid
            || !car.vehicle_navi_curve_road_allowed
            || !self.vehicle_navi_tbt_active
            || self.speed.external_active
            || self.mapbox_nav_active
            || !matches!(self.settings.auto_turn_control, 2 | 3)
            || self.speed.fork_cancel.paused
            || self.vehicle_navi_tbt_distance_unconfirmed
            || !self.settings.vehicle_curve_mpp_control
            || !self.settings.vehicle_ramp_curve_control
            || car.vehicle_navi_curve_route_active
            || !matches!(car.vehicle_navi_curve_route_state, 0 | 2)
            || self.nav.turn_info != 4
            || car.vehicle_navi_turn_display_type != 0x42
            || car.vehicle_navi_turn_source != 1
            || car.vehicle_navi_isolated_right_fork
            || car.gas_pressed
            || car.brake_pressed
            || car.cruise_cancel_state
            || (car.steering_pressed && car.steering_torque > 0.0)
            || !(ATC_ADAPTIVE_MIN_KPH <= v_ego_kph && v_ego_kph < 250.0)
            || !(0.0 <= cluster_kph && cluster_kph < 250.0)
            || !(0.0 <= raw_delta && raw_delta < RAMP_CONNECTOR_HOLD_M)
            || !(0.0 <= self.nav.x_turn_distance
                && self.nav.x_turn_distance <= RAMP_CONNECTOR_NEXT_MAX_M)
        {
            return 250.0;
        }

        let dist = self.nav.x_turn_distance;
        let floor = v_ego_kph.max(cluster_kph).round_ties_even();
        let mut apex = if self.settings.turn_apex_enabled {
            prev.as_ref()
                .filter(|p| p.start.is_none())
                .and_then(|p| p.apex)
        } else {
            None
        };
        let mut single_exit = false;
        if self.settings.turn_apex_enabled
            && (dist <= 20.0 || apex.is_some())
            && car.vehicle_navi_turn_next_distance == 0.0
        {
            let mut exit_count = 0usize;
            let mut only_exit: Option<VehicleNaviExitPoint> = None;
            for p in &car.vehicle_navi_exit_points {
                if (0.0..=ATC_EXIT_TAPER_TBT_MAX_GAP_M).contains(&p.distance) {
                    exit_count += 1;
                    only_exit = Some(*p);
                }
            }
            single_exit = exit_count == 1
                && only_exit
                    .is_some_and(|e| e.side == 2 && e.distance <= ATC_POST_EXIT_ARM_DIST_M);
        }
        if let Some((apex_time, _)) = apex {
            let prev_mono = prev.as_ref().map_or(f64::INFINITY, |p| p.mono);
            if !(single_exit
                && prev_mono <= now
                && now <= apex_time + RAMP_PROFILE_SKEW_SEC
                && raw_delta <= 5.0)
            {
                if let Some(p) = prev.as_mut() {
                    p.apex = None;
                }
                apex = None;
            }
        }
        if dist > 0.0
            && dist <= ATC_POST_EXIT_ARM_DIST_M
            && car.vehicle_navi_junction_type == 1
            && matches!(car.vehicle_navi_junction_side, 0 | 2)
            && car.vehicle_navi_curve_route_state == 0
            && car.vehicle_navi_curve_is_ramp
            && (0.0..=ATC_POST_EXIT_ARM_DIST_M).contains(&car.vehicle_navi_curve_distance)
            && self.vehicle_curve_enabled(car)
            && atc_speed > 0.0
            && atc_speed < 250.0
        {
            let speed = v_ego_kph.max(atc_speed);
            let mut next_conn = RampConnector {
                speed,
                dist,
                mono: now,
                start: None,
                remaining: 0.0,
                apex: None,
            };
            if single_exit && dist <= 20.0 && car.vehicle_navi_curve_distance <= 5.0 {
                if let Some((apex_time, apex_speed)) = apex {
                    if prev.as_ref().is_some_and(|p| dist <= p.dist) && atc_speed > apex_speed {
                        next_conn.apex = Some((apex_time, apex_speed));
                        self.ramp_connector = Some(next_conn);
                        return apex_speed.max(floor);
                    }
                }
                next_conn.apex = Some((now, speed));
            }
            self.ramp_connector = Some(next_conn);
            return 250.0;
        }

        let Some(mut prev) = prev else {
            return 250.0;
        };
        if !(0.0..=ATC_POST_EXIT_ARM_MAX_AGE_S).contains(&(now - prev.mono)) {
            return 250.0;
        }
        if prev.start.is_none() {
            if dist <= ATC_POST_EXIT_ARM_DIST_M {
                self.ramp_connector = Some(prev); // A 0 m sample must not renew the arm.
                return 250.0;
            }
            if dist - prev.dist < ATC_EXIT_TAPER_TBT_MAX_GAP_M
                || car.vehicle_navi_curve_route_state != 0
            {
                return 250.0;
            }
            let speed = apex.map_or(prev.speed, |(_, s)| s);
            prev.speed = speed.max(floor);
            prev.start = Some(now);
            prev.remaining = RAMP_CONNECTOR_HOLD_M;
        } else if dist <= ATC_POST_EXIT_ARM_DIST_M || dist > prev.dist + ATC_POST_EXIT_ARM_DIST_M {
            return 250.0;
        }

        let elapsed = now - prev.start.unwrap_or(now);
        prev.remaining -= raw_delta;
        if elapsed >= RAMP_CONNECTOR_HOLD_SEC || prev.remaining <= 0.0 {
            return 250.0;
        }
        if elapsed >= RAMP_CONNECTOR_CONFIRM_SEC
            && (car.vehicle_navi_mainline
                || car.vehicle_navi_curve_route_state != 0
                || (car.vehicle_navi_controlled_access_road && car.vehicle_navi_junction_type != 2))
        {
            return 250.0;
        }
        prev.dist = dist;
        prev.mono = now;
        let speed = prev.speed;
        self.ramp_connector = Some(prev);
        speed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::serv::{settings::Settings, CarState, CarrotServ, TickInput};

    fn test_serv() -> CarrotServ {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({
            "bump_speed": 25., "bump_time": 5., "bump_end_distance": 0.,
            "control_end": 6., "rear_hold_distance": 100., "control_mode": 2,
            "vehicle_can_control": 1, "school_control": false, "camera_control_mode": 1,
            "safety_factor": 1.0, "deceleration": 1.5, "countdown_mode": 0,
            "turn_speed_mode": 0, "map_turn_factor": 1.0, "auto_turn_speed": 30.,
            "auto_turn_map_change": 0, "auto_turn_control": 2, "auto_turn_end": 5.,
            "curve_lower_limit": 20., "is_metric": true, "road_limit_offset": -1.,
            "curve_factor": 1.0, "language": "en"
        }))
        .unwrap();
        settings.vehicle_navi_route_drive = true;
        settings.atc_lane_count = false;
        settings.atc_turn_point_shift = true;
        let mut s = CarrotServ::new(settings);
        s.turn_status_reader.status_override = Some(None);
        s.map_ramp.status_override = Some(None);
        s
    }

    #[test]
    fn tbt_priority_matrix_and_adasis_source_two() {
        for owner in ["off", "external", "mapbox", "turn_set", "destination", "none_car", "stock"] {
            let mut s = test_serv();
            s.settings.language = "ko".into();
            s.settings.vehicle_navi_route_drive = owner != "off";
            s.speed.external_active = owner == "external";
            s.mapbox_nav_active = owner == "mapbox";
            s.nav.turn_info = if owner == "turn_set" { 4 } else { -1 };
            s.nav.goal_distance = if owner == "destination" { 1000. } else { 0. };
            let car = CarState {
                vehicle_navi_turn_info: 1,
                vehicle_navi_turn_distance: -10.,
                vehicle_navi_turn_source: 2,
                ..CarState::default()
            };
            s.apply_vehicle_navi_tbt((owner != "none_car").then_some(&car), 0., 100.);
            assert_eq!(s.vehicle_navi_tbt_active, owner == "stock", "owner={owner}");
            assert!(s.vehicle_navi_tbt_hold.is_none());
            if owner == "stock" {
                assert_eq!(s.nav.turn_info, 1);
                assert_eq!(s.nav.x_turn_distance, -10.);
                assert_eq!(s.nav.main_text, "좌회전");
                // ADASIS <= -35 m is inactive.
                let mut far_past = car.clone();
                far_past.vehicle_navi_turn_distance = -35.;
                s.nav.turn_info = -1;
                s.apply_vehicle_navi_tbt(Some(&far_past), 1., 101.);
                assert!(!s.vehicle_navi_tbt_active);
            }
        }
        // ADASIS clears any prior explicit city-turn hold immediately.
        let mut s = test_serv();
        let explicit = CarState {
            vehicle_navi_turn_info: 2,
            vehicle_navi_turn_distance: 15.,
            vehicle_navi_turn_display_type: 0x43,
            vehicle_navi_turn_source: 1,
            ..CarState::default()
        };
        s.apply_vehicle_navi_tbt(Some(&explicit), 0., 10.);
        assert!(s.vehicle_navi_tbt_hold.is_some());
        s.nav.turn_info = -1;
        let adasis_inactive = CarState {
            vehicle_navi_turn_info: -1,
            vehicle_navi_turn_source: 2,
            ..CarState::default()
        };
        s.apply_vehicle_navi_tbt(Some(&adasis_inactive), 1., 10.1);
        assert!(!s.vehicle_navi_tbt_active);
        assert!(s.vehicle_navi_tbt_hold.is_none());
    }

    #[test]
    fn close_city_turn_hold_cancel_stuck_zero_and_roundabout_preemption() {
        // Bounded close city-turn hold (-35 m / 8 s) when CAN advances to next far maneuver.
        let mut s = test_serv();
        let near = CarState {
            vehicle_navi_turn_info: 2,
            vehicle_navi_turn_distance: 10.,
            vehicle_navi_turn_display_type: 0x43,
            vehicle_navi_turn_source: 1,
            ..CarState::default()
        };
        s.apply_vehicle_navi_tbt(Some(&near), 0., 100.);
        assert!(s.vehicle_navi_tbt_active && s.vehicle_navi_tbt_hold.is_some());

        let next_far = CarState {
            vehicle_navi_turn_info: 1,
            vehicle_navi_turn_distance: 300.,
            vehicle_navi_turn_display_type: 0x46,
            vehicle_navi_turn_source: 1,
            ..CarState::default()
        };
        s.nav.turn_info = -1;
        s.apply_vehicle_navi_tbt(Some(&next_far), 20., 101.);
        assert!(s.vehicle_navi_tbt_active);
        assert_eq!(s.nav.turn_info, 2);
        assert_eq!(s.nav.x_turn_distance, -10.);

        // Cancel icons clear the hold immediately.
        for cancel_code in [0x00u8, 0x02, 0x03, 0x08, 0x09] {
            let mut sc = test_serv();
            sc.apply_vehicle_navi_tbt(Some(&near), 0., 100.);
            sc.nav.turn_info = -1;
            let cancel = CarState {
                vehicle_navi_turn_info: -1,
                vehicle_navi_turn_display_type: cancel_code,
                ..CarState::default()
            };
            sc.apply_vehicle_navi_tbt(Some(&cancel), 1., 100.5);
            assert!(!sc.vehicle_navi_tbt_active, "cancel 0x{cancel_code:02X}");
            assert!(sc.vehicle_navi_tbt_hold.is_none());
        }

        // Stuck-0m non-rearm: decrements prev_hold without refreshing expires, so switching releases immediately.
        let mut sz = test_serv();
        let zero = CarState {
            vehicle_navi_turn_info: 2,
            vehicle_navi_turn_distance: 0.,
            vehicle_navi_turn_display_type: 0x43,
            vehicle_navi_turn_source: 1,
            ..CarState::default()
        };
        sz.apply_vehicle_navi_tbt(Some(&zero), 0., 100.);
        for step in 1..=8 {
            sz.nav.turn_info = -1;
            sz.apply_vehicle_navi_tbt(Some(&zero), 5., 100. + step as f64 * 0.5);
        }
        assert!(sz.vehicle_navi_tbt_hold.as_ref().unwrap().dist_m <= -35.);
        assert_eq!(sz.vehicle_navi_tbt_hold.as_ref().unwrap().expires, 108.);
        sz.nav.turn_info = -1;
        sz.apply_vehicle_navi_tbt(Some(&next_far), 1., 104.5);
        assert_eq!(sz.nav.turn_info, 1);
        assert_eq!(sz.nav.x_turn_distance, 300.);

        // Stock roundabout <= 60 m preempts hold; > 60 m or non-stock 0x44 does not.
        for (disp, dist, preempts) in [(0x60u8, 60., true), (0x43, 12., true), (0x60, 61., false), (0x44, 12., false)] {
            let mut sr = test_serv();
            sr.apply_vehicle_navi_tbt(Some(&near), 0., 100.);
            sr.nav.turn_info = -1;
            let rb = CarState {
                vehicle_navi_turn_info: 10,
                vehicle_navi_turn_distance: dist,
                vehicle_navi_turn_display_type: disp,
                ..CarState::default()
            };
            sr.apply_vehicle_navi_tbt(Some(&rb), 2., 100.5);
            assert_eq!(!sr.vehicle_navi_tbt_active, preempts, "disp=0x{disp:02X} dist={dist}");
            assert_eq!(sr.vehicle_navi_guidance.is_some(), preempts);
        }
    }

    #[test]
    fn tbt_guidance_straight_roundabout_and_fork_11_labels_and_maneuvers() {
        let mut s = test_serv();
        s.settings.language = "ko".into();
        let straight = CarState {
            vehicle_navi_turn_info: 9,
            vehicle_navi_turn_distance: 250.,
            ..CarState::default()
        };
        s.apply_vehicle_navi_tbt(Some(&straight), 0., 10.);
        assert!(!s.vehicle_navi_tbt_active);
        let g = s.vehicle_navi_guidance.as_ref().unwrap();
        assert_eq!((g.nav_type, g.modifier, g.distance, g.label.as_str()), ("continue", "straight", 250., ""));

        let rb = CarState {
            vehicle_navi_turn_info: 10,
            vehicle_navi_turn_distance: 18.,
            vehicle_navi_turn_display_type: 0x45,
            ..CarState::default()
        };
        s.apply_vehicle_navi_tbt(Some(&rb), 0., 11.);
        let g = s.vehicle_navi_guidance.as_ref().unwrap();
        assert_eq!((g.nav_type, g.modifier, g.distance, g.label.as_str()), ("roundabout", "left", 18., "회전교차로 좌측 방향 출구"));

        let fork11 = CarState {
            vehicle_navi_turn_info: 11,
            vehicle_navi_turn_distance: 120.,
            vehicle_navi_turn_display_type: 0x95,
            ..CarState::default()
        };
        s.apply_vehicle_navi_tbt(Some(&fork11), 0., 12.);
        assert!(s.vehicle_navi_tbt_active);
        assert_eq!(s.nav.turn_info, 11);
        assert_eq!(s.nav.main_text, "분기점");
        assert_eq!(vehicle_navi_tbt_maneuver(0x95, 11), ("fork", ""));
        assert_eq!(vehicle_navi_tbt_label("zh", 0xA1, 4), "进入高速");
        assert_eq!(vehicle_navi_tbt_maneuver(0xA1, 4), ("on ramp", "right"));
        assert_eq!(vehicle_navi_tbt_maneuver(0x47, 1), ("turn", "slight left"));
        assert_eq!(vehicle_navi_tbt_maneuver(0x2C, 2), ("off ramp", "right"));
        assert_eq!(vehicle_navi_tbt_maneuver(0x2C, 1), ("turn", "left"));
    }

    #[test]
    fn measured_city_speed_bounds_and_fallback_on_bad_geometry() {
        for setting in [15., 20., 25.] {
            let speeds = [6., 12., 20., 25., 30., 45., 80., 150.]
                .map(|r| atc_city_curve_speed(r, setting, 60., 55.));
            assert!(speeds.is_sorted() && speeds[0] >= 10. && speeds[0] < setting);
            assert!(
                speeds[3] == setting
                    && speeds[7] > setting
                    && speeds[7] <= (1.6 * setting).min(40.)
            );
        }
        assert_eq!(atc_city_curve_speed(75., 25., 30., 55.), 30.);
        assert_eq!(atc_city_curve_speed(75., 25., 50., 28.), 28.);
        assert_eq!(atc_city_curve_speed(75., 25., 0., 55.), 25.);
        assert_eq!(atc_city_curve_speed(10., 60., 80., 60.), 18.);
        assert_eq!(atc_city_curve_speed(75., 0., 50., 55.), 0.);
        for invalid in [
            "null",
            "[]",
            "[60]",
            "[60,true]",
            "[60,10,12]",
            "[\"60\",10]",
        ] {
            let status = format!(
                r#"{{"type":"turn","modifier":"right","angle":90,"mono":99,"distance":60,"curve":{invalid}}}"#
            );
            let parsed = parse_turn_status(status.as_bytes()).unwrap();
            assert!(parsed.curve.is_none());
            assert_eq!(parsed.angle, 90.);
        }
    }

    #[test]
    fn turn_side_and_atc_city_turn_speed_match_python_table() {
        assert_eq!(turn_side("turn", "right"), 1);
        assert_eq!(turn_side("Turn", "slight left"), -1);
        assert_eq!(turn_side("turn", "uturn"), 0);
        assert_eq!(turn_side("fork", "right"), 0);
        for (angle, road, approach, expected) in [
            (None, 60., 60., 25.),
            (Some(90.), 60., 60., 25.),
            (Some(70.), 60., 60., 25.),
            (Some(50.), 60., 60., 32.5),
            (Some(30.), 60., 60., 40.),
            (Some(22.5), 60., 60., 44.),
            (Some(10.), 60., 60., 48.),
            (Some(10.), 30., 60., 30.),
            (Some(10.), 60., 40., 40.),
        ] {
            let got = atc_city_turn_speed(angle, 25., road, approach);
            assert!((got - expected).abs() < 1e-6, "angle={angle:?} got={got} expected={expected}");
        }
    }

    #[test]
    fn post_exit_off_ramp_hold_bridges_gore_and_cancels_cleanly() {
        let mut s = test_serv();
        let mut car = CarState {
            vehicle_navi_turn_display_type: 0x93,
            ..CarState::default()
        };
        s.vehicle_navi_tbt_active = true;
        s.vehicle_navi_tbt_display_type = 0x93;
        s.nav.turn_info = 4;
        s.nav.x_turn_distance = 2.0;
        assert_eq!(s.update_atc_post_exit_hold(Some(&car), 75.4, 2.0, 2, true, 80.0, 80.0, 100.0), 250.0);
        assert!((s.atc_post_exit_arm.as_ref().unwrap().speed - 75.4).abs() < 1e-6);

        s.vehicle_navi_tbt_active = false;
        s.vehicle_navi_tbt_display_type = 0;
        s.nav.turn_info = -1;
        s.nav.x_turn_distance = 0.0;
        car.vehicle_navi_turn_display_type = 0x41;
        assert!((s.update_atc_post_exit_hold(Some(&car), 75.8, 21.0, 2, true, 250.0, 0.0, 101.0) - 75.4).abs() < 1e-6);
        assert!((s.update_atc_post_exit_hold(Some(&car), 75.5, 100.0, 2, true, 250.0, 0.0, 105.0) - 75.4).abs() < 1e-6);
        assert_eq!(s.update_atc_post_exit_hold(Some(&car), 75.5, 50.0, 2, true, 250.0, 0.0, 106.0), 250.0);
        assert!(s.atc_post_exit_hold.is_none());

        // Slow lead bounds arm speed to atc_speed - 10; gas releases active hold.
        s.vehicle_navi_tbt_active = true;
        s.vehicle_navi_tbt_display_type = 0x93;
        s.nav.turn_info = 4;
        s.nav.x_turn_distance = 15.0;
        car.vehicle_navi_turn_display_type = 0x93;
        s.update_atc_post_exit_hold(Some(&car), 55.0, 1.5, 2, true, 80.0, 80.0, 200.0);
        assert!((s.atc_post_exit_arm.as_ref().unwrap().speed - 70.0).abs() < 1e-6);
        s.vehicle_navi_tbt_active = false;
        s.vehicle_navi_tbt_display_type = 0;
        s.nav.turn_info = -1;
        car.vehicle_navi_turn_display_type = 0x41;
        assert!((s.update_atc_post_exit_hold(Some(&car), 60.0, 10.0, 2, true, 250.0, 0.0, 201.0) - 70.0).abs() < 1e-6);
        car.gas_pressed = true;
        assert_eq!(s.update_atc_post_exit_hold(Some(&car), 65.0, 10.0, 2, true, 250.0, 0.0, 201.5), 250.0);
        assert!(s.atc_post_exit_hold.is_none());

        // Mainline fork 0x42 does not arm off-ramp hold.
        car.gas_pressed = false;
        car.vehicle_navi_turn_display_type = 0x42;
        s.vehicle_navi_tbt_active = true;
        s.vehicle_navi_tbt_display_type = 0x42;
        s.nav.turn_info = 4;
        s.nav.x_turn_distance = 10.0;
        s.update_atc_post_exit_hold(Some(&car), 85.0, 2.0, 2, true, 80.0, 80.0, 400.0);
        assert!(s.atc_post_exit_arm.is_none());
    }

    fn ramp_setup() -> (CarrotServ, CarState) {
        let mut s = test_serv();
        s.settings.vehicle_curve_control = true;
        s.settings.vehicle_ramp_curve_control = true;
        s.settings.vehicle_curve_mpp_control = true;
        s.settings.vehicle_curve_speed_factor = 1.2;
        s.settings.vehicle_curve_control_end = 5.0;
        s.settings.auto_turn_highway_speed = 80.0;
        let car = CarState {
            v_ego: 20.,
            v_ego_cluster: 76. / 3.6,
            can_valid: true,
            vehicle_navi_controlled_access_road: true,
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_mainline: true,
            vehicle_navi_turn_info: 4,
            vehicle_navi_turn_display_type: 0x42,
            vehicle_navi_turn_source: 1,
            vehicle_navi_junction_type: 1,
            vehicle_navi_curve_is_ramp: true,
            vehicle_navi_curve_speed: 63.87,
            vehicle_navi_curve_curvature: 0.004,
            ..CarState::default()
        };
        (s, car)
    }

    fn step_ramp(s: &mut CarrotServ, car: &mut CarState, now: &mut f64, odo: &mut f64, dist: f64, dt: f64, delta: f64) -> crate::serv::Decision {
        *now += dt;
        *odo += delta;
        car.vehicle_navi_turn_distance = dist;
        s.tick(TickInput {
            now: *now,
            car: Some(car.clone()),
            selfdrive_alive: true,
            distance_traveled: *odo,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        })
    }

    #[test]
    fn ramp_connector_holds_outgoing_limit_and_ev4_apex_skew_matrix() {
        // Basic distance-reset hold and path-8 takeover.
        let (mut s, mut car) = ramp_setup();
        let (mut now, mut odo) = (100., 0.);
        assert_eq!(step_ramp(&mut s, &mut car, &mut now, &mut odo, 9., 0.05, 1.).desired_speed.trunc() as i64, 76);
        car.vehicle_navi_curve_speed = 71.4;
        let d = step_ramp(&mut s, &mut car, &mut now, &mut odo, 656., 0.05, 1.);
        assert_eq!((d.source.as_str(), d.desired_speed.trunc() as i64), ("hda_ramp", 76));
        // Sharper path-8 curve takes precedence.
        car.vehicle_navi_mainline = false;
        car.vehicle_navi_junction_type = 2;
        car.vehicle_navi_curve_is_ramp = false;
        car.vehicle_navi_curve_speed = 44.2;
        car.vehicle_navi_curve_curvature = 0.01;
        car.vehicle_navi_curve_distance = 57.;
        let d = step_ramp(&mut s, &mut car, &mut now, &mut odo, 430., 0.05, 1.);
        assert_eq!((d.source.as_str(), d.desired_speed.trunc() as i64), ("hda_curve", 53));

        // EV4 0.20 s apex skew deferral for 0, 1, 2 early frames.
        for early_frames in [0, 1, 2] {
            let (mut s, mut car) = ramp_setup();
            s.settings.turn_apex_enabled = true;
            car.vehicle_navi_exit_points = vec![
                VehicleNaviExitPoint { side: 2, distance: 21. },
                VehicleNaviExitPoint { side: 2, distance: 1369. },
            ];
            let (mut now, mut odo) = (100., 0.);
            assert_eq!(step_ramp(&mut s, &mut car, &mut now, &mut odo, 9., 0.05, 1.).desired_speed.trunc() as i64, 76);
            car.vehicle_navi_curve_speed = 71.36;
            car.vehicle_navi_curve_distance = 2.28;
            for _ in 0..early_frames {
                let d = step_ramp(&mut s, &mut car, &mut now, &mut odo, 9., 0.05, 1.);
                assert_eq!(d.desired_speed.trunc() as i64, 76, "early_frames={early_frames}");
            }
            let d = step_ramp(&mut s, &mut car, &mut now, &mut odo, 655., 0.05, 1.);
            assert_eq!((d.source.as_str(), d.desired_speed.trunc() as i64), ("hda_ramp", 76));
        }

        // Skew guards: non-EV4, second nearby exit, stale >0.20s, clock rollback, odometer jump, rollback delta < 0.
        for guard in ["other_car", "second_exit", "stale", "clock", "odometer", "rollback"] {
            let (mut s, mut car) = ramp_setup();
            s.settings.turn_apex_enabled = guard != "other_car";
            car.vehicle_navi_exit_points = vec![
                VehicleNaviExitPoint { side: 2, distance: 21. },
                VehicleNaviExitPoint { side: 2, distance: if guard == "second_exit" { 150. } else { 1369. } },
            ];
            let (mut now, mut odo) = (100., 0.);
            assert_eq!(step_ramp(&mut s, &mut car, &mut now, &mut odo, 9., 0.05, 1.).desired_speed.trunc() as i64, 76);
            car.vehicle_navi_curve_speed = 71.36;
            car.vehicle_navi_curve_distance = 2.0;
            let dt = match guard { "clock" => -0.1, "stale" => 0.3, _ => 0.05 };
            let delta = match guard { "odometer" => 10., "rollback" => -1., _ => 1. };
            let d = step_ramp(&mut s, &mut car, &mut now, &mut odo, 9., dt, delta);
            assert_eq!(d.desired_speed.trunc() as i64, 85, "guard={guard}");
            if guard == "rollback" {
                assert!(s.ramp_connector.is_none());
            }
        }

        // Non-arming guards: isolated right fork, unconfirmed distance, gas/brake/cancel/car_state_invalid.
        for case in 0..6 {
            let (mut s, mut car) = ramp_setup();
            match case {
                0 => car.vehicle_navi_isolated_right_fork = true,
                1 => car.vehicle_navi_turn_distance_unconfirmed = true,
                2 => car.gas_pressed = true,
                3 => car.brake_pressed = true,
                4 => car.cruise_cancel_state = true,
                _ => car.car_state_invalid = true,
            }
            let (mut now, mut odo) = (100., 0.);
            step_ramp(&mut s, &mut car, &mut now, &mut odo, 14., 0.05, 1.);
            assert!(s.ramp_connector.is_none(), "case={case}");
        }
    }

    #[test]
    fn map_ramp_curves_and_status_file_parsing_work_offline() {
        let dir = tempfile::tempdir().unwrap();
        let ramp_path = dir.path().join("ramp.json");
        let turn_path = dir.path().join("turn.json");
        std::fs::write(&ramp_path, r#"{"mono": 100.0, "curves": [[300.0, 60.0]]}"#).unwrap();
        std::fs::write(&turn_path, r#"{"type": "turn", "modifier": "right", "distance": 180.0, "angle": 12.0, "mono": 100.0}"#).unwrap();

        let mut s = test_serv();
        s.settings.vehicle_ramp_curve_control = true;
        s.settings.vehicle_curve_speed_factor = 1.0;
        s.settings.vehicle_curve_control_end = 3.0;
        s.settings.deceleration = 1.0;
        s.settings.curve_lower_limit = 30.0;
        s.vehicle_navi_tbt_active = true;
        s.map_ramp.status_override = None;
        s.map_ramp.path_override = Some(ramp_path.clone());
        s.turn_status_reader.status_override = None;
        s.turn_status_reader.path_override = Some(turn_path);

        let parsed = s.turn_status_reader.read_status().unwrap();
        assert_eq!((parsed.nav_type.as_str(), parsed.modifier.as_str(), parsed.angle), ("turn", "right", 12.0));

        let mut car = CarState {
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_route_state: 3,
            ..CarState::default()
        };
        let curves = s.update_map_ramp_curves(Some(&car), 25., 100.).to_vec();
        assert_eq!(curves.len(), 1);
        assert!((curves[0].0 - 300.).abs() < 1e-6);
        assert!((curves[0].1 - curve_speed_for_radius(60.)).abs() < 1e-6);
        assert!(s.map_ramp_curve_speed() < 250.);

        // Quiet map holds via odometer up to 150 m, then clears.
        std::fs::write(&ramp_path, "{}").unwrap();
        for t in [101., 102., 103., 104.] {
            s.update_map_ramp_curves(Some(&car), 25., t);
        }
        assert!((s.map_ramp.curves[0].0 - 200.).abs() < 1e-6);
        // Persists across gore during post_exit_hold.
        s.vehicle_navi_tbt_active = false;
        s.atc_post_exit_hold = Some(AtcPostExitHold { speed: 75., remaining_m: 100., expires: 120. });
        assert_eq!(s.update_map_ramp_curves(Some(&car), 25., 105.).len(), 1);
        // Clears past 150 m hold distance.
        for t in 106..=112 {
            s.update_map_ramp_curves(Some(&car), 25., t as f64);
        }
        assert!(s.map_ramp.curves.is_empty());

        // Disabled when stock curve data exists.
        std::fs::write(&ramp_path, r#"{"mono": 120.0, "curves": [[300.0, 60.0]]}"#).unwrap();
        s.vehicle_navi_tbt_active = true;
        car.vehicle_navi_curve_route_state = 0;
        car.vehicle_navi_curve_speed = 70.;
        car.vehicle_navi_curve_curvature = 0.005;
        assert!(s.update_map_ramp_curves(Some(&car), 25., 120.).is_empty());
    }

    #[test]
    fn non_tbt_ramp_post_exit_hold_bridges_gore_and_guards_false_positives() {
        let mut s = test_serv();
        s.settings.vehicle_ramp_curve_control = true;
        s.speed.external_active = false;
        s.vehicle_navi_tbt_active = false;
        let mut car = CarState {
            can_valid: true,
            gas_pressed: false,
            cruise_cancel_state: false,
            vehicle_navi_junction_type: 1,
            vehicle_navi_junction_distance: 0.0,
            ..CarState::default()
        };

        // Armed at exit gore (0 m) under 58 km/h ramp decel (v_ego=64 km/h).
        assert_eq!(
            s.update_ramp_post_exit_hold(Some(&car), 64.0, 1.5, true, 58.0, true, 100.0),
            250.0
        );
        assert!((s.ramp_post_exit_arm.as_ref().unwrap().speed - 58.0).abs() < 1e-6);

        // Gore crossed: ramp flag drops as next distant junction (158 m) appears -> holds 58 km/h.
        car.vehicle_navi_junction_distance = 158.0;
        assert!(
            (s.update_ramp_post_exit_hold(Some(&car), 62.4, 20.0, true, 79.0, false, 100.5) - 58.0)
                .abs()
                < 1e-6
        );
        assert!(
            (s.update_ramp_post_exit_hold(Some(&car), 60.0, 100.0, true, 75.0, false, 104.0) - 58.0)
                .abs()
                < 1e-6
        );
        // Distance exhaustion (> 160 m total) releases hold cleanly.
        assert_eq!(
            s.update_ramp_post_exit_hold(Some(&car), 58.0, 50.0, true, 70.0, false, 106.0),
            250.0
        );
        assert!(s.ramp_post_exit_hold.is_none());

        // Early blinker cancel before gore (40 m -> 35 m) must NOT trigger hold.
        car.vehicle_navi_junction_distance = 40.0;
        s.update_ramp_post_exit_hold(Some(&car), 70.0, 1.0, true, 60.0, true, 200.0);
        assert!(s.ramp_post_exit_arm.is_some());
        car.vehicle_navi_junction_distance = 35.0;
        assert_eq!(
            s.update_ramp_post_exit_hold(Some(&car), 70.0, 5.0, true, 250.0, false, 200.5),
            250.0
        );
        assert!(s.ramp_post_exit_hold.is_none());

        // Gas override releases active hold immediately.
        car.vehicle_navi_junction_distance = 5.0;
        s.update_ramp_post_exit_hold(Some(&car), 52.0, 1.0, true, 60.0, true, 300.0);
        assert!((s.ramp_post_exit_arm.as_ref().unwrap().speed - 52.0).abs() < 1e-6);
        car.vehicle_navi_junction_distance = 200.0;
        assert!(
            (s.update_ramp_post_exit_hold(Some(&car), 55.0, 10.0, true, 250.0, false, 300.5) - 52.0)
                .abs()
                < 1e-6
        );
        car.gas_pressed = true;
        assert_eq!(
            s.update_ramp_post_exit_hold(Some(&car), 58.0, 10.0, true, 250.0, false, 301.0),
            250.0
        );
        assert!(s.ramp_post_exit_hold.is_none());
        car.gas_pressed = false;

        // Leaving controlled-access roads (road_allowed=false) or TBT-active vehicles stay untouched.
        car.vehicle_navi_junction_distance = 0.0;
        s.update_ramp_post_exit_hold(Some(&car), 60.0, 1.0, true, 55.0, true, 400.0);
        car.vehicle_navi_junction_distance = 200.0;
        assert_eq!(
            s.update_ramp_post_exit_hold(Some(&car), 60.0, 10.0, false, 250.0, false, 400.5),
            250.0
        );
        assert!(s.ramp_post_exit_hold.is_none());

        s.vehicle_navi_tbt_active = true;
        car.vehicle_navi_junction_distance = 0.0;
        assert_eq!(
            s.update_ramp_post_exit_hold(Some(&car), 60.0, 1.0, true, 55.0, true, 500.0),
            250.0
        );
        assert!(s.ramp_post_exit_arm.is_none());
    }

    #[test]
    fn non_tbt_ramp_post_exit_hold_tick_integration() {
        let mut s = test_serv();
        s.settings.vehicle_navi_route_drive = false;
        s.settings.vehicle_curve_control = true;
        s.settings.vehicle_ramp_curve_control = true;
        s.settings.vehicle_curve_mpp_control = true;
        s.settings.vehicle_curve_speed_factor = 1.0;
        s.settings.vehicle_curve_control_end = 3.0;
        let mut car = CarState {
            v_ego: 64.0 / 3.6,
            v_ego_cluster: 64.0 / 3.6,
            can_valid: true,
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_route_state: 0,
            vehicle_navi_junction_type: 1,
            vehicle_navi_junction_distance: 0.0,
            vehicle_navi_curve_is_ramp: true,
            vehicle_navi_curve_speed: 58.0,
            vehicle_navi_curve_distance: 0.0,
            vehicle_navi_curve_curvature: 0.005,
            ..CarState::default()
        };
        let mut now = 100.0;
        let mut odo = 0.0;
        let armed = step_ramp(&mut s, &mut car, &mut now, &mut odo, 0.0, 0.05, 1.5);
        assert_eq!(armed.source, "hda_ramp");
        assert!((armed.desired_speed - 58.0).abs() < 1e-6);
        assert!(s.ramp_post_exit_arm.is_some());

        // Cross exit gore: ramp flag drops, next curve is 79 km/h, hold bridges at 58 km/h with hda_ramp.
        car.vehicle_navi_curve_is_ramp = false;
        car.vehicle_navi_curve_speed = 79.0;
        car.vehicle_navi_junction_distance = 158.0;
        let held = step_ramp(&mut s, &mut car, &mut now, &mut odo, 0.0, 0.5, 20.0);
        assert_eq!(held.source, "hda_ramp");
        assert!((held.desired_speed - 58.0).abs() < 1e-6);
        assert_eq!(s.nav.active_carrot, 6);
    }
}
