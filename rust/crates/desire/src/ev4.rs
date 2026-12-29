//! Stock EV4 highway lane preparation and lead-based passing requests.
//! Drivingd submits these through the ordinary lane-change state machine.
use crate::{
    lever::LaneCrossing,
    side::SideState,
    types::{Config, Input, State, DT, MIN_SPEED},
};
use serde::{Deserialize, Serialize};
mod bus_lane;
mod keep_right;
pub(crate) mod lane;
mod mainline_exit;
mod merge;
mod ramp;
pub(crate) mod rear;
pub mod route;
mod traffic;
pub(crate) mod turn_signal;

const SOLID_HOLD_S: f64 = 1.0;

fn default_pre_lane_distance() -> i32 {
    2000
}

fn default_city_pre_lane_distance() -> i32 {
    500
}

const fn default_true() -> bool {
    true
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub keep_right_time: i32,
    pub prefer_second: bool,
    pub sensor_lane_fallback: bool,
    pub lane_clear_s: f64,
    pub pre_lane: bool,
    #[serde(default = "default_pre_lane_distance")]
    pub pre_lane_distance: i32,
    #[serde(default = "default_city_pre_lane_distance")]
    pub city_pre_lane_distance: i32,
    pub separate: bool,
    pub stock_pre_lane: bool,
    pub kick_model: bool,
    // Older offline profiles only specify kick_model (mode 2 in the EV4 fixture).
    pub city_signal: Option<bool>,
    pub pass: bool,
    pub return_after_pass: bool,
    pub min_speed: i32,
    pub drop: i32,
    pub max_drop: i32,
    pub fast_diff: i32,
    pub slow_time: i32,
    pub cooldown: i32,
    pub junction_assist: bool,
    #[serde(default = "default_true")]
    pub centerline_return_guard: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            keep_right_time: 0,
            prefer_second: false,
            sensor_lane_fallback: false,
            lane_clear_s: 0.8,
            pre_lane: false,
            pre_lane_distance: default_pre_lane_distance(),
            city_pre_lane_distance: default_city_pre_lane_distance(),
            separate: false,
            stock_pre_lane: false,
            kick_model: false,
            city_signal: None,
            pass: false,
            return_after_pass: false,
            min_speed: 0,
            drop: 0,
            max_drop: 0,
            fast_diff: 0,
            slow_time: 0,
            cooldown: 0,
            junction_assist: false,
            centerline_return_guard: true,
        }
    }
}
fn default_track_id() -> i32 {
    -1
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Track {
    pub distance: f64,
    pub relative: f64,
    pub path: f64,
    pub y: f64,
    #[serde(default)]
    pub radar: bool,
    #[serde(default = "default_track_id")]
    pub radar_track_id: i32,
    #[serde(default)]
    pub cut_in: bool,
}

impl Default for Track {
    fn default() -> Self {
        Self {
            distance: 0.0,
            relative: 0.0,
            path: 0.0,
            y: 0.0,
            radar: false,
            radar_track_id: default_track_id(),
            cut_in: false,
        }
    }
}

impl Track {
    pub(crate) fn radar_id(&self) -> Option<i32> {
        (self.radar && self.radar_track_id >= 0).then_some(self.radar_track_id)
    }
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Exit {
    pub source: u8,
    pub side: u8,
    pub distance: f64,
    pub length: f64,
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Road {
    #[serde(default)]
    pub md_mono_time: u64,
    #[serde(default)]
    pub guidance: route::Guidance,
    #[serde(default)]
    pub lat_enabled: bool,
    #[serde(default)]
    pub city_signal_valid: bool,
    #[serde(default)]
    pub city_signal_sent: u64,
    #[serde(default)]
    pub turn_source: u8,
    #[serde(default)]
    pub mainline: bool,
    #[serde(default)]
    pub second_lane_road: bool,
    #[serde(default)]
    pub turn_unconfirmed: bool,
    pub controlled: bool,
    pub prohibited: bool,
    pub junction: bool,
    pub merge_from_left: bool,
    pub is_exit: bool,
    pub junction_side: u8,
    pub junction_distance: f64,
    pub exits: Vec<Exit>,
    pub gps: Option<[f64; 2]>,
    pub heading: Option<f64>,
    pub bus_zone: bool,
    pub stock: bool,
    pub lane: u8,
    pub count: u8,
    pub radar_lane_extent: [f64; 2],
    pub rear_lateral: [f64; 2],
    #[serde(rename = "blind", skip_serializing_if = "no_blind_warning")]
    pub legacy_blind: [bool; 2],
    pub vision_blind: [bool; 2],
    pub oem_blind: [bool; 2],
    pub rear_available: bool,
    #[serde(default)]
    pub rear_display_active: bool,
    pub rear_object_clear: u8,
    #[serde(default)]
    pub rear_gap_check_required: bool,
    #[serde(default)]
    pub rear_gap_blocked: u8,
    #[serde(default)]
    pub rear_diagnostic: u8,
    #[serde(skip)]
    pub rear_observation_ns: u64,
    pub rear_block: [bool; 2],
    pub rear: [f64; 2],
    pub front: [f64; 2],
    pub cruise: bool,
    pub set_speed: f64,
    pub speed_cap: Option<f64>,
    #[serde(default)]
    pub pedal: bool,
    #[serde(default)]
    pub relative: f64,
    #[serde(default)]
    pub lead_path: f64,
    #[serde(default)]
    pub mainline_clear: bool,
    pub lead: bool,
    pub radar: bool,
    pub id: i64,
    pub distance: f64,
    pub speed: f64,
    pub accel: f64,
    pub radar_valid: bool,
    pub tracks: [Vec<Track>; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub return_lead: Option<Track>,
    pub vision: Vec<[f64; 3]>,
    #[serde(default)]
    pub turn_display_type: u8,
    #[serde(default)]
    pub curve_route_state: u8,
    #[serde(default)]
    pub isolated_right_fork: bool,
    #[serde(default)]
    pub road_limit_speed: i32,
    #[serde(default)]
    pub controlled_access_or_motorway: bool,
}

pub(crate) fn can_now(i: &Input) -> f64 {
    if i.indicator.boot != 0.0 {
        i.indicator.boot
    } else {
        i.indicator.now
    }
}

pub(crate) fn fresh_line(i: &Input) -> bool {
    i.car.lane_line_info_mono_time > 0
        && (0.0..0.35).contains(&(can_now(i) - i.car.lane_line_info_mono_time as f64 * 1e-9))
}
fn no_blind_warning(flags: &[bool; 2]) -> bool {
    *flags == [false; 2]
}

fn pulse_duration(config: &Config) -> f64 {
    ((config.delay_tenths * 0.1 + 0.5) / DT).floor().max(10.) * DT
}

fn window_for(lanes: u8, base_distance: f64) -> f64 {
    let base = base_distance.max(2000.);
    (base + 500. * f64::from(lanes.saturating_sub(1))).min(base.max(3500.))
}

fn pre_lane_distance_m(cfg: &Settings, enabled: bool) -> f64 {
    if enabled {
        f64::from(cfg.pre_lane_distance.clamp(0, 3500))
    } else {
        0.
    }
}

fn too_slow_to_pass(speed: f64, cruise: f64, configured_drop: i32) -> bool {
    configured_drop > 0 && speed <= cruise * (1. - f64::from(configured_drop) * 0.01) + 1e-6
}

// EV4 also validates speed inputs when the optional cutoff is disabled.
fn ev4_pass_speed_ok(speed: f64, cruise: f64, configured_drop: i32) -> bool {
    speed.is_finite()
        && cruise.is_finite()
        && cruise > 0.
        && !too_slow_to_pass(speed, cruise, configured_drop)
}

impl Road {
    pub(crate) fn object_gap_ready(&self, direction: u8) -> bool {
        !self.rear_gap_check_required || (self.rear_available
            && matches!(direction, 1 | 2) && self.rear_object_clear <= 3
            && self.rear_object_clear & direction != 0)
    }

    pub(crate) fn far_clear(&self, direction: u8) -> bool {
        self.rear_display_active
            && self.rear_available
            && matches!(direction, 1 | 2)
            && self.rear_object_clear <= 3
            && self.rear_object_clear & direction != 0
    }

    fn estimated_lane(&self, sensor: (u8, u8, u8)) -> Option<u8> {
        let (lane, count, confidence) = sensor;
        (self.lane == 0 && self.count == 0 && (75..=100).contains(&confidence)
            && (2..15).contains(&count) && count == self.guidance.mapped
            && (1..=count).contains(&lane)).then_some(lane)
    }

    fn second_lane_valid(&self, purpose: Move, (lane, count): (u8, u8)) -> bool {
        if !self.second_lane_road || lane == 0 || lane > count || count >= 15 {
            return false;
        }
        match count {
            // Also admit lane 2 here to confirm arrival. Keep the post-pass policy unchanged.
            2 => purpose == Move::KeepRight && self.guidance.mapped == 2,
            3.. => self.guidance.mapped == 0 || self.guidance.mapped == count,
            _ => false,
        }
    }
    pub(crate) fn known(&self) -> bool {
        self.lane > 0 && self.lane <= self.count && self.count < 15
    }
    pub(crate) fn earlier_exit(&self, d: f64, side: u8) -> bool {
        let tapers: Vec<_> = self
            .exits
            .iter()
            .filter(|p| p.source == 2 && p.distance + p.length > -60.)
            .collect();
        let stubs: Vec<_> = self
            .exits
            .iter()
            .filter(|p| {
                p.source == 1
                    && (p.side == 0 || p.side == side)
                    && p.distance > -60.
                    && p.distance <= d + 250.
            })
            .collect();
        if let Some(route) = stubs.iter().min_by_key(|p| ordered((p.distance - d).abs())) {
            return stubs.iter().any(|s| {
                let earlier = s.distance < route.distance - 100.
                    || (s.distance == route.distance
                        && route.distance < d - 250.
                        && tapers.iter().any(|t| {
                            t.distance > route.distance + 30.
                                && (t.distance + t.length - d).abs() < 300.
                        }));
                let start = tapers
                    .iter()
                    .filter(|t| (s.distance - 450.0..=s.distance + 20.).contains(&t.distance))
                    .map(|p| p.distance)
                    .max_by(f64::total_cmp)
                    .unwrap_or(s.distance - 450.);
                earlier && start <= 30. && s.distance >= -30.
            });
        }
        if let Some(route) = tapers
            .iter()
            .min_by_key(|t| ordered((t.distance + t.length - d).abs()))
            .filter(|t| (t.distance + t.length - d).abs() <= 400.)
        {
            return tapers.iter().any(|t| {
                t.distance + t.length < route.distance + route.length - 100.
                    && t.distance <= 30.
                    && (t.distance + t.length + 150.).min(route.distance - 10.) >= 0.
            });
        }
        self.is_exit
            && (self.junction_side == 0 || self.junction_side == side)
            && (0. ..=250.).contains(&self.junction_distance)
            && d - self.junction_distance > 100.
    }
}
// Distances used as keys here are absolute and therefore nonnegative.
fn ordered(value: f64) -> u64 {
    value.to_bits()
}
fn rear_gap_clear(distance: f64, display_active: bool, receded_out: bool, far_clear: bool) -> bool {
    if !distance.is_finite() || distance < 0. {
        return false;
    }
    if distance == 0. {
        return display_active;
    }
    if distance < 20. {
        return false;
    }
    if distance < 24.85 {
        return true;
    }
    display_active && (receded_out || far_clear)
}

/// Ev4LaneDecision.returnWaitReason. Keep admission and diagnostics on the same checks.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum ReturnGate {
    Clear = 0,
    Minimum = 1,
    Dwell = 2,
    Route = 3,
    Hold = 4,
    Lane = 5,
    Line = 6,
    Blindspot = 7,
    Rear = 8,
    Front = 9,
    Changed = 10,
    Repass = 11,
    Last = 12,
    Invalid = 13,
    Side = 14,
    Queued = 15,
}

#[derive(Default)]
pub struct Policy {
    pub(crate) rear_gap_blocked: u8,
    rear_gaps: [openpilot_can::rear_opening::SignedRearGap; 2],
    pub(crate) pass_diagnostic: u8,
    diagnostic_clear: f64,
    traffic: traffic::Traffic,
    pass: u8,
    fast_triggered: bool,
    pub(crate) fork_cancel: turn_signal::ForkCancel,
    pub(crate) city: turn_signal::CitySignal,
    pub(crate) unverified_lamp: u8,
    auto_hold: f64,
    pub(crate) watch: bool,
    pub(crate) receding: bool,
    veto_until: [f64; 2],
    held_stalk: u8,
    last_stalk: u8,
    pub(crate) lamp_conflict: u8,
    queued_track: Option<i64>,
    pass_start: Option<(u8, u8)>,
    cooldown_after_loss: Option<Move>,
    pub(crate) return_pending: bool,
    pub(crate) return_progress: (u8, f32, f32),
    wait: f64,
    clear: f64,
    slow: f64,
    fast: f64,
    track: i64,
    pub(crate) cooldown: f64,
    solid_until: [f64; 2],
    oem_until: [f64; 2],
    echo_side: u8,
    mainline_exit: Option<mainline_exit::MainlineExit>,
    short_exit_dashes: Option<mainline_exit::ShortExitDashes>,
    dashed_observed: [bool; 2],
    pub(crate) ramp_open_count: u8,
    prepared_ramp: Option<ramp::Preparation>,
    pub(crate) city_pre_lane_start: i16,
    approach: [rear::Approach; 2],
    position: lane::Position,
    position_synced: bool,
    keep_right: keep_right::KeepRight,
    merge: merge::Merge,
    pub prepare_direction: u8,
    blue_until: f64,
    last_now: Option<f64>,
    started_lane: Option<(u8, u8)>,
    crossing: LaneCrossing,
    remaining: f64,
    closest: f64,
    retry_after: f64,
    prepare_side: u8,
    last_busy: f64,
    dashed_frames: [u8; 2],
    city_dashed_now: Option<f64>,
    city_dashed_since: [Option<f64>; 2],
}
#[derive(PartialEq, Eq)]
enum Move {
    Navigation,
    Opening,
    RampOpening(ramp::Opening),
    Dashed,
    Overtake,
    KeepRight,
}

#[derive(Default, Clone, Copy)]
pub struct Request {
    pub side: u8,
    pub passing: bool,
}
impl Road {
    fn vision_matches_lead(&self, i: &Input, x: f64, y: f64) -> bool {
        if !(self.lead
            && self.radar
            && self.lead_path.abs() < 1.
            && (self.distance - (x - 1.52)).abs() <= 3.)
        {
            return false;
        }
        let boundary = |k: usize| -> Option<f64> {
            let xs = &i.model.lane_line_x[k];
            let ys = &i.model.lane_lines[k];
            let j = xs.partition_point(|&v| v < x);
            if i.model.lane_line_probs[k] < 0.7
                || j == 0
                || j >= xs.len()
                || j >= ys.len()
                || xs[j] <= xs[j - 1]
            {
                return None;
            }
            Some(ys[j - 1] + (ys[j] - ys[j - 1]) * (x - xs[j - 1]) / (xs[j] - xs[j - 1]))
        };
        let (Some(l), Some(r)) = (boundary(1), boundary(2)) else {
            return false;
        };
        (2.5..=4.5).contains(&(r - l)) && l + 0.5 < y && y < r - 0.5
    }
    pub fn return_would_repass(&self, ego: f64) -> bool {
        // Ordinary 3 s lane-change projection, 5 s after completion, then
        // the existing pass lookahead. No change to cooldown or left requests.
        self.return_lead.is_some_and(|lead| {
            lead.radar_id().is_some()
                && lead.distance > 25.
                && lead.distance <= 180.
                && (-5.2..=-2.).contains(&lead.path)
                && lead.relative < -0.5
                && ego + lead.relative >= 15. / 3.6
                && lead.distance + lead.relative * (3. + 5. + 8.) <= (ego * 2.5).max(25.)
        })
    }

    fn pass_in_range(&self, ego: f64) -> bool {
        self.lead
            && self.relative.is_finite()
            && self.relative <= 0.5
            && self.distance > 0.
            && self.distance <= (ego * 2.5).max(25.) + (-self.relative).max(0.) * 8.
    }
}
impl Policy {
    pub(crate) fn update_rear_gaps(&mut self, i: &Input) {
        let road = i.ev4.as_ref();
        self.rear_gap_blocked = road.map_or(0, |r| r.rear_gap_blocked.min(3));
        for (s, gap) in self.rear_gaps.iter_mut().enumerate() {
            let blocked = if let Some(r) = road.filter(|r| {
                r.radar_valid && r.md_mono_time != 0
                    && (0.0..=0.2).contains(&(i.indicator.now - r.md_mono_time as f64 * 1e-9))
            }) {
                let objects = r.tracks[s].iter()
                    .filter(|t| t.radar && !t.cut_in && t.path.abs() <= 5.2)
                    .map(|t| (i64::from(t.radar_track_id), t.distance, t.path.abs(), t.relative));
                gap.update(r.md_mono_time, objects)
            } else {
                gap.invalidate()
            };
            if blocked {
                self.rear_gap_blocked |= 1 << s;
            }
        }
    }

    // Only an actual lane request can start the OEM hold. A distant
    // "prepare" cue by itself must not mask an ordinary driver blinker.
    pub(crate) fn update_oem_hold(&mut self, i: &Input, requested: u8) {
        let Some(road) = &i.ev4 else { return };
        let now = i.indicator.now;
        for (s, until) in self.oem_until.iter_mut().enumerate() {
            if road.oem_blind[s] && (requested == s as u8 + 1 || now < *until) {
                *until = until.max(now + 0.3);
            }
        }
    }

    // The first flash after an OEM veto may be our own lamp returning on CAN.
    // A real stalk press takes precedence even before the lamp goes dark.
    pub(crate) fn mask_bsd_echo(
        &mut self,
        i: &Input,
        driver: u8,
        changed: bool,
        physical: u8,
        press: u8,
    ) -> bool {
        let car = &i.car;
        if press != 0 {
            self.last_stalk = press;
        }
        if driver != self.echo_side {
            self.echo_side = 0;
        }
        if !matches!(driver, 1 | 2) {
            return false;
        }
        let confirmed = car.can_valid
            && (physical == driver
                || car.blinker_lever != 0 && self.last_stalk == driver
                || car.turn_signal_driver_valid && car.turn_signal_driver_direction == driver);
        let s = usize::from(driver - 1);
        if confirmed {
            self.echo_side = 0;
        } else if changed && i.indicator.now < self.oem_until[s].max(self.veto_until[s]) {
            self.echo_side = driver;
        }
        self.echo_side != 0
    }

    pub(crate) fn verify_lamp(&mut self, i: &Input, driver: u8, physical: u8, press: u8) {
        let car = &i.car;
        let lever = car.blinker_lever != 0;
        if !lever {
            self.held_stalk = 0;
        }
        if physical != 0 {
            self.held_stalk = physical;
        }
        if press != 0 {
            self.last_stalk = press;
        }
        let reported = if car.turn_signal_driver_valid {
            car.turn_signal_driver_direction
        } else {
            0
        };
        let contrary = [physical, reported, self.held_stalk]
            .into_iter()
            .find(|&side| matches!(side, 1 | 2) && side != driver);
        let both = car.left_blinker && car.right_blinker;
        if driver != self.unverified_lamp && !both {
            self.unverified_lamp = 0;
        }
        if let Some(opposite) = contrary {
            if matches!(driver, 1 | 2) {
                self.unverified_lamp = driver;
            } else if both {
                self.unverified_lamp = 3 - opposite;
            }
        } else if matches!(driver, 1 | 2)
            && (physical == driver
                || reported == driver
                || lever && (self.last_stalk == 0 || self.last_stalk == driver))
        {
            self.unverified_lamp = 0;
        } else if matches!(self.lamp_conflict, 1 | 2) {
            self.unverified_lamp = self.lamp_conflict;
        }
    }
    pub(crate) fn inside_lane(i: &Input) -> bool {
        let lines = &i.model.lane_lines;
        lines[1].first().is_some_and(|x| x.is_finite() && *x < -1.)
            && lines[2].first().is_some_and(|x| x.is_finite() && *x > 1.)
    }

    pub(crate) fn lane_risk(&self, i: &Input, side: &SideState, direction: u8) -> bool {
        let Some(r) = &i.ev4 else {
            return true;
        };
        let s = usize::from(direction - 1);
        let blind = [i.car.left_blindspot, i.car.right_blindspot][s] || r.oem_blind[s];
        i.indicator.now < self.veto_until[s]
            || blind && !self.receding
            || r.vision_blind[s]
            || side.rear.approaching()
            || (r.rear_available && r.rear_block[s])
            || (i.indicator.assistant_valid || i.indicator.navigation_valid)
                && r.radar_valid
                && r.tracks[s].iter().any(|t| {
                    let d = t.distance;
                    let v = t.relative;
                    !t.cut_in
                        && t.path.abs() <= 5.2
                        && d.is_finite()
                        && v.is_finite()
                        && if d < 0. {
                            v > 0. && (d >= -25. || d + v * 3. >= -15.)
                        } else {
                            d + v.min(0.) * 3. < 5.
                        }
                })
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn guard(
        &mut self,
        i: &Input,
        sides: [&SideState; 2],
        state: State,
        direction: u8,
        crossed: bool,
        driver: bool,
        veto_overtake: u8,
        observe: bool,
    ) -> bool {
        if let Some(r) = &i.ev4 {
            self.traffic.update(i, r, observe);
        } else {
            self.traffic = traffic::Traffic::default();
        }
        self.auto_hold = (self.auto_hold - DT).max(0.);
        let executing = matches!(state, State::Starting | State::Finishing);
        let queued = self.pass != 0 || self.return_pending || self.keep_right.waiting();
        let moving = if executing {
            direction
        } else if self.pass == 1 || self.keep_right.left() {
            1
        } else if queued {
            2
        } else {
            0
        };
        let opposed = i.car.steering_pressed
            && (moving == 1 && i.car.steering_torque < 0.
                || moving == 2 && i.car.steering_torque > 0.);
        self.watch &=
            state == State::Starting && !i.car.steering_pressed && !crossed && Self::inside_lane(i);
        let mut veto = false;
        if self.watch && i.car.can_valid && matches!(direction, 1 | 2) {
            let s = usize::from(direction - 1);
            self.receding &= sides[s].rear.receding;
            if self.lane_risk(i, sides[s], direction) {
                veto = true;
                self.veto_until[s] = i.indicator.now + 2.;
            }
        }
        let vetoed_side = if veto_overtake != 0 {
            veto_overtake
        } else if veto {
            direction
        } else {
            0
        };
        if vetoed_side != 0
            || opposed
            || driver && ((self.pass != 0 || self.keep_right.active) || !executing && queued)
        {
            let side = if vetoed_side != 0 {
                vetoed_side
            } else {
                moving
            };
            self.traffic.record(if !driver && (vetoed_side != 0 || opposed) {
                side
            } else {
                0
            });
            self.auto_hold = 60.;
            self.return_pending = false;
            self.wait = 0.;
        }
        if driver || self.auto_hold == 0. {
            self.traffic.record(0);
        }
        // A change of traffic is evidence for a new candidate, never
        // permission to resume the old request or skip current checks.
        if !executing
            && !driver
            && !i.car.steering_pressed
            && self.auto_hold > 0.
            && self.auto_hold <= 50.
        {
            if let Some(side) = i
                .ev4
                .as_ref()
                .filter(|r| !r.pedal && r.cruise)
                .and_then(|r| self.traffic.changed_after_cancel(i, r))
            {
                self.cancel();
                if side == 2 {
                    self.keep_right.cooldown = 0.;
                }
                self.auto_hold = 0.;
                self.traffic.record(0);
            }
        }
        veto
    }
    fn reset_candidate(&mut self) {
        self.slow = 0.;
        self.fast = 0.;
        self.clear = 0.;
        self.track = -1;
    }
    // Once steering has started, an input dropout must revoke the request
    // without letting a new attempt bypass the normal post-move cooldown.
    // The marker cannot request a move or arm the return leg.
    fn interrupt(&mut self, state: State) {
        self.prepared_ramp = None;
        if matches!(state, State::Starting | State::Finishing) {
            if self.keep_right.timed_active() {
                self.cooldown_after_loss = Some(Move::KeepRight);
            } else if self.pass != 0 {
                self.cooldown_after_loss = Some(Move::Overtake);
            }
        }
        self.cancel();
    }
    pub fn cancel(&mut self) {
        self.keep_right.reset();
        self.pass_start = None;
        self.queued_track = None;
        self.pass = 0;
        self.fast_triggered = false;
        self.return_pending = false;
        self.wait = 0.;
        self.reset_candidate();
    }
    pub fn lane_position(&self) -> (u8, u8, u8) {
        (
            self.position.lane,
            self.position.count,
            self.position.confidence,
        )
    }
    pub(crate) fn sensor_lane_position(&self) -> (u8, u8, u8) {
        if self.position.sensor {
            (
                self.position.lane,
                self.position.count,
                self.position.confidence,
            )
        } else {
            (self.position.lane, self.position.count, 0)
        }
    }
    pub(crate) fn sync_position(&mut self, i: &Input, sides: [&SideState; 2], ev4: bool) {
        if let Some(r) = &i.ev4 {
            self.position.update_for(i, r, sides, ev4);
            self.position_synced = true;
        }
    }
    pub(crate) fn pass_direction(&self) -> u8 {
        self.pass
    }
    pub(crate) fn fast_triggered(&self) -> bool {
        self.pass == 1 && self.fast_triggered
    }
    pub(crate) fn keep_right_active(&self) -> bool {
        self.keep_right.active
    }
    pub(crate) fn merge_active(&self) -> bool {
        self.merge.active()
    }
    pub(crate) fn veto_auto_overtake(&mut self, i: &Input, cfg: &Settings, ev4: bool) -> u8 {
        let side = self.pass;
        let opposed = i.car.steering_pressed
            && (side == 1 && i.car.steering_torque < 0.
                || side == 2 && i.car.steering_torque > 0.);
        if !opposed {
            return 0;
        }
        self.pass = 0;
        self.fast_triggered = false;
        self.return_pending = false;
        self.wait = 0.;
        self.clear = 0.;
        self.pass_start = None;
        self.queued_track = None;
        if !ev4 {
            self.cooldown = f64::from(cfg.cooldown);
        }
        side
    }
    pub(crate) fn cancel_by_countersteer(&mut self, cfg: &Settings) {
        self.merge.finish();
        if self.keep_right.active {
            self.keep_right.finish(cfg.keep_right_time, true);
        }
        if self.pass != 0 {
            self.pass = 0;
            self.fast_triggered = false;
            self.return_pending = false;
            self.wait = 0.;
            self.clear = 0.;
            self.pass_start = None;
            self.queued_track = None;
            self.cooldown = f64::from(cfg.cooldown);
        }
    }
    pub(crate) fn completed_lane_non_ev4(&mut self, direction: u8) {
        self.position.completed(direction);
    }
    pub fn crossed_lane(&mut self, direction: u8, cfg: &Settings) {
        self.position.completed(direction);
        if direction == 2 && cfg.pass {
            self.cooldown = self.cooldown.max(f64::from(cfg.cooldown));
            self.return_pending = false;
        }
    }
    pub(crate) fn previous_crossed(&self, r: &Road, direction: u8) -> bool {
        self.started_lane.is_none_or(|(previous, start)| {
            previous != direction
                || start > 0
                    && r.known()
                    && self.crossing.since >= 0.
                    && if direction == 1 {
                        r.lane < start
                    } else {
                        r.lane > start
                    }
        })
    }
    pub fn prepare_requested(
        &self,
        i: &Input,
        side: &SideState,
        direction: u8,
        fresh_request: bool,
    ) -> bool {
        let Some(r) = &i.ev4 else { return false };
        let needed = if r.known() {
            r.lane != if direction == 1 { 1 } else { r.count }
        } else {
            self.last_busy > self.retry_after - 10.
                && self.started_lane.is_none()
                && (side.lane_exist_count.counter > 0 || side.lane_change_available_geom)
        };
        let retry = needed
            && self.previous_crossed(r, direction)
            && i.indicator.now - self.last_busy >= 3.0
            && i.indicator.now >= self.retry_after
            && i.indicator.now >= self.oem_until[usize::from(direction - 1)]
            && fresh_line(i)
            && side.lane_change_available
            && (matches!(side.lane_line_info_raw, 10 | 15 | 20 | 25)
                || direction == 2 && side.lane_line_info_raw == 35);
        fresh_request && self.prepare_side != direction || retry
    }
    pub fn preparing(&mut self, i: &Input, direction: u8) {
        if self.prepare_side != direction {
            self.started_lane = None;
        }
        self.prepare_side = direction;
        self.remaining = i.navigation.x_dist_to_turn;
        self.closest = self.remaining;
    }
    pub fn note_busy(&mut self, now: f64) {
        self.last_busy = now;
    }
    pub(crate) fn confirming_dashes(&self, side: usize) -> bool {
        self.dashed_frames[side] > 0 && !self.dashed_ready(side as u8 + 1)
    }
    pub fn dashed_ready(&self, direction: u8) -> bool {
        matches!(direction, 1 | 2) && self.dashed_frames[usize::from(direction - 1)] > 4
    }
    pub fn admitted(&mut self, request: Request, i: &Input) {
        if request.passing && self.keep_right.active {
            self.keep_right.admitted();
        }
        if request.passing && self.pass == 1 {
            self.pass_start = i
                .ev4
                .as_ref()
                .filter(|r| i.car.can_valid && r.known())
                .map(|r| (r.lane, r.count));
            self.queued_track = None;
        }
        if !request.passing {
            self.preparing(i, request.side);
            if let Some(r) = &i.ev4 {
                self.started_lane = Some((request.side, if r.known() { r.lane } else { 0 }));
            }
            self.crossing = LaneCrossing::default();
        }
    }
    pub fn finished(&mut self, completed: bool, crossed: bool, i: &Input, cfg: &Settings) {
        self.finish_ramp_preparation(i, completed, crossed);
        self.merge.finish();
        match self.cooldown_after_loss.take() {
            Some(Move::KeepRight) => self.keep_right.start_cooldown(cfg.keep_right_time, false),
            Some(Move::Overtake) => self.cooldown = self.cooldown.max(f64::from(cfg.cooldown)),
            _ => {}
        }
        if self.keep_right.active {
            self.keep_right.finish(cfg.keep_right_time, false);
        }
        if self.pass != 0 {
            // A finished desire does not imply the car left its original lane.
            let moved_left = i.ev4.as_ref().is_some_and(|r| {
                i.car.can_valid && r.known() && self.pass_start == Some((r.lane + 1, r.count))
            });
            self.return_pending = completed
                && self.pass == 1
                && cfg.return_after_pass
                && !i.car.steering_pressed
                && (crossed || moved_left);
            self.pass_start = None;
            self.pass = 0;
            self.fast_triggered = false;
            self.queued_track = None;
            self.wait = 0.;
            self.reset_candidate();
            self.cooldown = f64::from(cfg.cooldown);
        }
    }
    pub fn driver_cancel(&mut self, now: f64, preparing: bool) {
        self.prepared_ramp = None;
        self.cancel();
        if preparing {
            self.retry_after = now + 10.;
        }
    }
    pub fn update(
        &mut self,
        i: &Input,
        config: &Config,
        sides: [&SideState; 2],
        state: State,
        busy: bool,
        turning: bool,
    ) -> Request {
        let cfg = &config.ev4;
        self.pass_diagnostic = 1;
        self.return_progress = (0, 0., 0.);
        // Any early return interrupts the diagnostic window, even if the real policy is queued.
        let previous_diagnostic = std::mem::take(&mut self.diagnostic_clear);
        self.prepare_direction = 0;
        let Some(r) = &i.ev4 else {
            self.interrupt(state);
            return Request::default();
        };
        let now = i.indicator.now;
        let d = i.navigation.x_dist_to_turn;
        self.cooldown = (self.cooldown - DT).max(0.);
        self.keep_right.tick();
        let continuous = self
            .last_now
            .is_some_and(|t| (0.0..=0.15).contains(&(now - t)));
        if self.last_now.is_some() && !continuous {
            self.interrupt(state);
            self.short_exit_dashes = None;
            self.ramp_open_count = 0;
        }
        if self.last_now == Some(now) {
            self.prepared_ramp = None;
        }
        self.last_now = Some(now);
        let lines = [i.car.left_lane_line, i.car.right_lane_line];
        for s in 0..2 {
            if lines[s] % 10 == 1 {
                self.solid_until[s] = now + SOLID_HOLD_S;
            }
            if cfg.pass || (s == 1 || cfg.prefer_second) && cfg.keep_right_time > 0 {
                self.approach[s].update(now, r.rear[s]);
            } else {
                self.approach[s] = rear::Approach::default();
            }
        }
        if !std::mem::take(&mut self.position_synced) {
            self.position.update(i, r, sides);
        }
        let restricted = bus_lane::status(r);
        if lines[0] / 10 == 3 && restricted != Some(false) {
            self.blue_until = now + 10.;
        }
        let kind = i.navigation.atc_type.as_str();
        let fork = match kind.trim_end_matches(" prepare") {
            "fork left" | "atc left" => 1,
            "fork right" | "atc right" => 2,
            _ => 0,
        };
        let pre = !(i.indicator.navigation_valid && self.fork_cancel.confirm_left)
            && if cfg.separate && r.stock {
                cfg.stock_pre_lane
            } else {
                cfg.pre_lane
            };
        let pre_dist = pre_lane_distance_m(cfg, pre);
        let route_prep_limit = pre_dist.max(2000.);
        let hold_route = self.hold_route_lane(i, state, true, self.sensor_lane_position());
        for s in 0..2 {
            let active = fork == s as u8 + 1
                && (if kind.ends_with(" prepare") {
                    pre && pre_dist > 0. && r.controlled && d > 0. && d <= pre_dist
                } else {
                    s == 1 || pre
                });
            let ev4_right_dusk_interior = s == 1
                && i.car.can_valid
                && r.known()
                && r.lane < r.count
                && r.controlled
                && r.guidance.opening_mono_time == 0;
            let line_ok = matches!(lines[s], 10 | 15 | 30 | 35)
                || (ev4_right_dusk_interior && matches!(lines[s], 20 | 25));
            let observed = active
                && (!hold_route || (s == 1 && r.guidance.opening_mono_time > 0))
                && i.indicator.valid
                && state == State::PreLaneChange
                && !busy
                && config.need_torque == 0
                && i.lateral_active
                && i.car.can_valid
                && i.indicator.assistant_valid
                && i.indicator.navigation_valid
                && !r.prohibited
                && i.car.drive
                && !i.car.vehicle_sensors_invalid
                && !i.car.trailer_connected
                && !i.car.cruise_cancel_state
                && !i.car.steer_fault_temporary
                && !i.car.steer_fault_permanent
                && i.car.v_ego >= MIN_SPEED
                && fresh_line(i)
                && line_ok
                && ![i.car.left_blindspot, i.car.right_blindspot][s]
                && self.clear_side(i, r, sides[s], s, Move::Dashed, true);
            self.dashed_observed[s] = observed;
            self.dashed_frames[s] = if !hold_route && observed {
                if continuous {
                    self.dashed_frames[s].saturating_add(1)
                } else {
                    1
                }
            } else {
                0
            };
        }
        let known = i.car.can_valid && r.known();
        let (lane, count) = if known {
            (r.lane, r.count)
        } else if self.position.confidence >= 65
            && self.position.count >= 2
            && (1..=self.position.count).contains(&self.position.lane)
        {
            (self.position.lane, self.position.count)
        } else {
            (0, 0)
        };
        let remaining = if fork == 1 {
            lane.saturating_sub(1)
        } else {
            count.saturating_sub(lane)
        };
        let has_position = count > 0;
        let lanes_needed = if has_position { remaining } else { 1 };
        // Only suppress a move into the exit lane. Interior preparation can proceed.
        let outer = !known
            || match fork {
                1 => r.lane <= 2 || matches!(lines[0], 15 | 25),
                2 => r.lane.saturating_add(1) >= r.count || matches!(lines[1], 15 | 25),
                _ => false,
            };
        let earlier = kind.starts_with("fork ") && outer && r.earlier_exit(d, fork);
        let preparing = i.lateral_active
            && !earlier
            && i.indicator.valid
            && i.indicator.assistant_valid
            && i.indicator.navigation_valid
            && !hold_route
            && r.controlled
            && pre
            && pre_dist > 0.
            && fork != 0
            && lanes_needed > 0
            && d > 0.
            && d <= pre_dist
            && (known || {
                let side = sides[usize::from(fork - 1)];
                side.lane_exist_count.counter > 0 || side.lane_change_available_geom
            });
        self.prepare_direction = if preparing { fork } else { 0 };
        if self.prepare_side != 0 {
            if self.started_lane.is_some() {
                self.crossing
                    .update(&i.model.lane_lines, self.prepare_side == 1);
            }
            self.remaining -= i.car.v_ego.max(0.) * DT;
            if fork != 0 {
                self.closest = self.closest.min(d);
            }
            if self.remaining < -100. && (fork == 0 || d > self.closest + 100.) {
                self.started_lane = None;
                self.prepare_side = 0;
            }
        }
        self.track_ramp(i, r, state);
        let route_blocks = !(matches!(
            kind,
            "" | "none" | "straight" | "none prepare" | "straight prepare"
        ) || kind.ends_with(" prepare") && d > route_prep_limit);
        let merge = self
            .merge
            .update(i, r, sides, config, busy, turning, state, route_blocks);
        if self.keep_right.active
            && (busy || i.car.steering_pressed && i.car.steering_torque > 0.)
        {
            self.keep_right.finish(cfg.keep_right_time, true);
        }
        if busy
            || !i.indicator.valid
            || !i.lateral_active
            || !i.car.can_valid
            || i.car.trailer_connected
            || !i.car.drive
            || !i.car.v_ego.is_finite()
            || i.car.v_ego < MIN_SPEED
            || i.car.steer_fault_temporary
            || i.car.steer_fault_permanent
            || i.car.cruise_cancel_state
            || i.car.vehicle_sensors_invalid
            || !i.indicator.assistant_valid
            || !i.indicator.navigation_valid
        {
            self.prepare_direction = 0;
            self.interrupt(state);
            return Request::default();
        }
        let executing = matches!(state, State::Starting | State::Finishing);
        if executing {
            // Keep the route cue through finishing without arming a second pass.
            return Request {
                side: self.prepare_direction,
                passing: false,
            };
        }
        if merge {
            self.keep_right.reset();
            return Request {
                side: 1,
                passing: true,
            };
        }
        if self.prepare_direction != 0 {
            self.cancel();
            // Publish navigation intent while the adjacent lane is occupied. The
            // FSM checks the live gap again before entering Starting.
            return Request {
                side: fork,
                passing: false,
            };
        }
        let junction_blocks = cfg.junction_assist
            && r.junction
            && (!r.mainline_clear || self.return_pending || self.pass == 2);
        if !r.cruise {
            self.cancel();
            return Request::default();
        }
        let hold = self.auto_hold > 0. || r.pedal || i.car.steering_pressed || turning;
        if hold || r.prohibited || junction_blocks || route_blocks {
            if self.return_pending || self.pass == 2 {
                let reason = if hold {
                    ReturnGate::Hold
                } else {
                    ReturnGate::Route
                };
                self.return_progress = (reason as u8, self.wait as f32, 0.);
            }
            self.keep_right.reset();
            self.pass = 0;
            self.fast_triggered = false;
            self.reset_candidate();
            return Request::default();
        }
        // Keep estimated lanes local to passing and second-lane preference.
        let position = r.estimated_lane(self.sensor_lane_position())
            .filter(|_| cfg.sensor_lane_fallback && i.car.can_valid)
            .map_or((r.lane, r.count), |lane| (lane, r.guidance.mapped));
        let (lane, count) = position;
        let known = lane > 0 && lane <= count && count < 15;
        if self.return_pending || self.pass == 2 {
            if !cfg.return_after_pass
                || (cfg.prefer_second
                    && cfg.keep_right_time > 0
                    && lane >= 2
                    && r.second_lane_valid(Move::Overtake, position))
            {
                self.cancel();
                return Request::default();
            }
            let gate = if known && lane == count {
                ReturnGate::Last
            } else {
                self.clear_side_gate(i, r, sides[1], 1, Move::Overtake, true)
            };
            let clear = gate == ReturnGate::Clear;
            if self.pass == 2 {
                let reason = if clear { ReturnGate::Queued } else { gate };
                self.return_progress = (reason as u8, 0., 0.);
                if !clear {
                    self.pass = 0;
                    self.return_pending = true;
                    self.wait = 0.;
                    self.clear = 0.;
                }
            } else {
                self.wait += DT;
                self.clear = if clear { self.clear + DT } else { 0. };
                let ready = self.wait >= 5. && self.clear >= 3.;
                let reason = if !clear {
                    gate
                } else if ready {
                    ReturnGate::Queued
                } else if self.wait < 5. {
                    ReturnGate::Minimum
                } else {
                    ReturnGate::Dwell
                };
                self.return_progress = (reason as u8, self.wait as f32, self.clear as f32);
                if ready {
                    self.pass = 2;
                    self.return_pending = false;
                    self.wait = 0.;
                    self.clear = 0.;
                }
            }
            return Request {
                side: if clear { self.pass } else { 0 },
                passing: clear && self.pass != 0,
            };
        }
        let exit_reserved = fork == 2
            && d > 0.
            && d <= window_for(remaining.saturating_add(1), route_prep_limit) + i.car.v_ego * 10.;
        if self.pass == 0 && !self.return_pending && config.need_torque == 0 {
            let left = cfg.prefer_second && lane > 2;
            let s = usize::from(!left);
            let gap = cfg.keep_right_time > 0
                && (!cfg.prefer_second
                    || (!hold_route
                        && !exit_reserved
                        && fresh_line(i)
                        && matches!(lines[s], 10 | 15)
                        && (!left || now >= self.blue_until)))
                && self.clear_side(i, r, sides[s], s, Move::KeepRight, true);
            if self.keep_right.update(i, r, position, config, sides, state, gap) {
                return Request {
                    side: if left { 1 } else { 2 },
                    passing: true,
                };
            }
        } else {
            self.keep_right.reset();
        }
        if !cfg.pass {
            self.reset_candidate();
            return Request::default();
        }
        if cfg.sensor_lane_fallback
            && (!known || !matches!(lines[0], 10 | 15 | 20 | 25 | 30 | 35)
                || (!r.controlled && !matches!(lines[0], 10 | 15))
                || (lines[0] / 10 == 3 && restricted != Some(false)))
        {
            self.pass = 0;
            self.fast_triggered = false;
            self.reset_candidate();
            return Request::default();
        }
        let entering = !known || lane <= 2;
        let bus = (entering && restricted == Some(true))
            || (restricted != Some(false) && (now < self.blue_until || (entering && r.bus_zone)));
        let allowed = !exit_reserved
            && !bus
            && (!known || lane > 1)
            && self.clear_side(i, r, sides[0], 0, Move::Overtake, true);
        if self.pass == 1 {
            if !allowed
                || !ev4_pass_speed_ok(i.car.v_ego, r.set_speed, cfg.max_drop)
                || !r.pass_in_range(i.car.v_ego)
                || self.queued_track.is_some_and(|id| !r.radar || id != r.id)
            {
                self.pass = 0;
                self.fast_triggered = false;
                self.cooldown = 0.;
                self.reset_candidate();
            }
            return Request {
                side: self.pass,
                passing: self.pass != 0,
            };
        }
        // A solid divider invalidates the candidate itself, including time spent following the lead.
        if self.cooldown > 0.
            || state != State::Off
            || exit_reserved
            || !matches!(lines[0] % 10, 0 | 5)
            || (!r.controlled && (!matches!(lines[0], 10 | 15) || !known))
            || lines[0] / 10 == 3 && restricted != Some(false)
            || bus
            || (known && lane == 1)
        {
            self.reset_candidate();
            return Request::default();
        }
        let target = r.speed_cap.map_or(r.set_speed, |cap| cap.min(r.set_speed));
        let candidate = r.pass_in_range(i.car.v_ego)
            && r.set_speed >= f64::from(cfg.min_speed) / 3.6
            && ev4_pass_speed_ok(i.car.v_ego, r.set_speed, cfg.max_drop);
        let slow = candidate
            && (target >= r.set_speed || r.speed < target)
            && i.car.v_ego <= target * (1. - f64::from(cfg.drop) / 100.).clamp(0.5, 0.98) + 1e-6;
        let fast = candidate
            && r.controlled
            && r.speed.is_finite()
            && r.accel.is_finite()
            && cfg.fast_diff > 0
            && r.radar
            && r.id >= 0
            && (25. ..=130.).contains(&r.distance)
            && r.speed >= 30. / 3.6
            && r.accel >= -1.5
            && target - r.speed >= f64::from(cfg.fast_diff) / 3.6 - 1e-6
            && i.car.v_ego >= r.speed - 5. / 3.6;
        self.slow = if slow { self.slow + DT } else { 0. };
        self.fast = if fast {
            if r.id == self.track {
                self.fast + DT
            } else {
                DT
            }
        } else {
            0.
        };
        self.track = if fast { r.id } else { -1 };
        self.clear = if allowed && (slow || fast) {
            self.clear + DT
        } else {
            0.
        };
        let slow_ready = self.slow + 1e-6 >= f64::from(cfg.slow_time);
        let fast_ready = self.fast + 1e-6 >= 0.8;
        // Only record a hypothetical left pass. No changes to request, cooldown or steering.
        let live_ready = self.clear + 1e-6 >= cfg.lane_clear_s && (fast_ready || slow_ready);
        self.pass_diagnostic = if live_ready {
            6
        } else if !(slow || fast) {
            2
        } else if allowed {
            4
        } else if r.rear_diagnostic == 5 && r.rear_object_clear == 0
            && !r.rear_display_active && r.rear[0] == 0.
            && self.side_traffic_clear(i, r, sides[0], 0, Move::Overtake, true)
        {
            self.diagnostic_clear = if continuous { previous_diagnostic + DT } else { DT };
            if self.diagnostic_clear + 1e-6 >= 0.8 && (fast_ready || slow_ready) { 5 } else { 4 }
        } else {
            3
        };
        if live_ready {
            self.fast_triggered = fast_ready && !slow_ready;
            self.queued_track = (!slow_ready).then_some(self.track);
            self.cooldown = f64::from(cfg.cooldown);
            self.pass = 1;
            self.reset_candidate();
        }
        Request {
            side: self.pass,
            passing: self.pass != 0,
        }
    }

    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn update_non_ev4(
        &mut self,
        i: &Input,
        config: &Config,
        sides: [&SideState; 2],
        state: State,
        driver_enabled: bool,
        driver: u8,
        stalk_press: u8,
        cmd_busy: bool,
        turning: bool,
        crossed: bool,
    ) -> Request {
        self.update_non_ev4_with_direction(
            i,
            config,
            sides,
            state,
            0,
            driver_enabled,
            driver,
            stalk_press,
            cmd_busy,
            turning,
            crossed,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn update_non_ev4_with_direction(
        &mut self,
        i: &Input,
        config: &Config,
        sides: [&SideState; 2],
        state: State,
        lane_change_direction: u8,
        driver_enabled: bool,
        driver: u8,
        stalk_press: u8,
        cmd_busy: bool,
        turning: bool,
        crossed: bool,
    ) -> Request {
        let cfg = &config.ev4;
        self.cooldown = (self.cooldown - DT).max(0.);
        self.keep_right.tick();
        if !cfg.pass && cfg.keep_right_time <= 0 && !cfg.junction_assist {
            self.cancel();
            self.approach = Default::default();
            self.blue_until = 0.;
            return Request::default();
        }
        let Some(r) = &i.ev4 else {
            self.cancel();
            self.approach = Default::default();
            self.blue_until = 0.;
            return Request::default();
        };
        let now = i.indicator.now;
        let executing = matches!(state, State::Starting | State::Finishing);
        let below_speed = i.car.v_ego < MIN_SPEED;
        let trailer = i.car.trailer_connected;
        let lines = [i.car.left_lane_line, i.car.right_lane_line];
        let kind = i.navigation.atc_type.as_str();
        let d = i.navigation.x_dist_to_turn;
        let route_prep_limit = pre_lane_distance_m(cfg, cfg.pre_lane).max(2000.);
        let route_blocks = !(matches!(
            kind,
            "" | "none" | "straight" | "none prepare" | "straight prepare"
        ) || kind.ends_with(" prepare") && d > route_prep_limit);
        if !std::mem::take(&mut self.position_synced) {
            self.position.update_for(i, r, sides, false);
        }
        if cfg.pass {
            self.approach[0].update(now, r.rear[0]);
            self.approach[1].update(now, r.rear[1]);
        } else {
            self.approach = Default::default();
        }

        let mut request = Request::default();

        if !cfg.pass {
            self.pass = 0;
            self.fast_triggered = false;
            self.pass_start = None;
            self.queued_track = None;
            self.return_pending = false;
            self.wait = 0.;
            self.blue_until = 0.;
            self.reset_candidate();
        } else {
            let restricted = r.controlled.then(|| bus_lane::status(r)).flatten();
            let left_blue = lines[0] / 10 == 3;
            if crossed && !left_blue {
                self.blue_until = 0.;
            } else if left_blue && restricted != Some(false) {
                self.blue_until = now + 10.;
            }
            let entering = !r.known() || r.lane <= 2;
            let bus_blocked = (entering && restricted == Some(true))
                || (restricted != Some(false)
                    && (left_blue || now < self.blue_until || (entering && r.bus_zone)));
            let same_side_pass_echo =
                executing && self.pass != 0 && stalk_press == 0 && driver == self.pass;
            let pass_driver_cancel = (driver_enabled && !same_side_pass_echo) || stalk_press != 0;
            let pass_hard_abort = pass_driver_cancel || !i.lateral_active || trailer || !r.cruise;
            if pass_hard_abort {
                self.pass = 0;
                self.fast_triggered = false;
                self.pass_start = None;
                self.queued_track = None;
                self.return_pending = false;
                self.wait = 0.;
                self.reset_candidate();
            } else if !executing {
                let junction_blocks = cfg.junction_assist && r.junction;
                let pass_soft_block =
                    below_speed || cmd_busy || turning || junction_blocks || route_blocks;
                let base_atc = kind.trim_end_matches(" prepare");
                let right_exit = matches!(base_atc, "fork right" | "atc right" | "fork");
                let known = i.car.can_valid && r.known();
                let (lane, count) = if known {
                    (r.lane, r.count)
                } else if self.position.confidence >= 65
                    && self.position.count >= 2
                    && (1..=self.position.count).contains(&self.position.lane)
                {
                    (self.position.lane, self.position.count)
                } else {
                    (0, 0)
                };
                let remaining = count.saturating_sub(lane);
                let exit_reserved = i.indicator.navigation_valid
                    && r.controlled
                    && right_exit
                    && d > 0.
                    && d <= window_for(remaining.saturating_add(1), route_prep_limit)
                        + i.car.v_ego.max(0.) * 10.;

                if self.return_pending || self.pass == 2 {
                    if !cfg.return_after_pass {
                        self.pass = 0;
                        self.return_pending = false;
                        self.wait = 0.;
                        self.clear = 0.;
                    } else if pass_soft_block {
                        if self.pass == 2 {
                            self.pass = 0;
                            self.return_pending = true;
                            self.wait = 0.;
                        }
                        self.reset_candidate();
                    } else {
                        let clear = self.clear_side(i, r, sides[1], 1, Move::Overtake, false);
                        if self.pass == 2 {
                            if !clear {
                                self.pass = 0;
                                self.return_pending = true;
                                self.wait = 0.;
                                self.clear = 0.;
                            }
                        } else if state == State::Off {
                            self.wait += DT;
                            self.clear = if clear { self.clear + DT } else { 0. };
                            if self.wait >= 5. && self.clear >= 3. {
                                self.pass = 2;
                                self.return_pending = false;
                                self.wait = 0.;
                                self.clear = 0.;
                            }
                        }
                        if clear && self.pass == 2 {
                            request = Request {
                                side: 2,
                                passing: true,
                            };
                        }
                    }
                } else if self.pass == 1 {
                    let allowed = !pass_soft_block
                        && !exit_reserved
                        && !bus_blocked
                        && self.clear_side(i, r, sides[0], 0, Move::Overtake, false);
                    if !allowed {
                        self.pass = 0;
                        self.fast_triggered = false;
                        self.cooldown = 0.;
                        self.reset_candidate();
                    } else {
                        request = Request {
                            side: 1,
                            passing: true,
                        };
                    }
                } else if pass_soft_block || exit_reserved || bus_blocked {
                    self.reset_candidate();
                } else if state == State::Off && self.cooldown <= 0. {
                    let target = r.speed_cap.map_or(r.set_speed, |cap| cap.min(r.set_speed));
                    let candidate = r.lead
                        && r.set_speed >= f64::from(cfg.min_speed) / 3.6
                        && !too_slow_to_pass(i.car.v_ego, r.set_speed, cfg.max_drop);
                    let slow = candidate
                        && (target >= r.set_speed || r.speed < target)
                        && i.car.v_ego
                            <= target * (1. - f64::from(cfg.drop) / 100.).clamp(0.5, 0.98) + 1e-6;
                    let fast = candidate
                        && r.controlled
                        && r.distance.is_finite()
                        && r.speed.is_finite()
                        && r.accel.is_finite()
                        && cfg.fast_diff > 0
                        && r.radar
                        && r.id >= 0
                        && (25. ..=130.).contains(&r.distance)
                        && r.speed >= 30. / 3.6
                        && r.accel >= -1.5
                        && target - r.speed >= f64::from(cfg.fast_diff) / 3.6 - 1e-6
                        && i.car.v_ego >= r.speed - 5. / 3.6;
                    self.slow = if slow { self.slow + DT } else { 0. };
                    self.fast = if fast {
                        if r.id == self.track {
                            self.fast + DT
                        } else {
                            DT
                        }
                    } else {
                        0.
                    };
                    self.track = if fast { r.id } else { -1 };
                    let left_safe = self.clear_side(i, r, sides[0], 0, Move::Overtake, false);
                    self.clear = if left_safe && (slow || fast) {
                        self.clear + DT
                    } else {
                        0.
                    };
                    let slow_ready = self.slow + 1e-6 >= f64::from(cfg.slow_time);
                    let fast_ready = self.fast + 1e-6 >= 0.8;
                    if self.clear + 1e-6 >= 0.3 && (fast_ready || slow_ready) {
                        self.fast_triggered = fast_ready && !slow_ready;
                        self.queued_track = None;
                        self.cooldown = f64::from(cfg.cooldown);
                        self.pass = 1;
                        self.reset_candidate();
                        request = Request {
                            side: 1,
                            passing: true,
                        };
                    }
                }
            }
        }

        let same_side_merge_echo =
            executing && self.merge.active() && stalk_press == 0 && driver == 1;
        let merge_driver_cancel = (driver_enabled && !same_side_merge_echo) || stalk_press != 0;
        let waiting_atc_left_pre =
            state == State::PreLaneChange && lane_change_direction == 1 && !driver_enabled;
        let merge_soft_busy = below_speed || cmd_busy || request.side != 0;
        let merge = self.merge.update_for(
            i,
            r,
            sides,
            config,
            false,
            merge_driver_cancel,
            merge_soft_busy,
            waiting_atc_left_pre,
            turning,
            state,
            route_blocks,
        );
        if merge && request.side == 0 {
            request = Request {
                side: 1,
                passing: true,
            };
        }

        if cfg.keep_right_time <= 0 {
            self.keep_right.reset();
        } else {
            let same_side_kr_echo =
                executing && self.keep_right.active && stalk_press == 0 && driver == 2;
            let kr_driver_cancel = (driver_enabled && !same_side_kr_echo) || stalk_press != 0;
            let kr_countersteer =
                self.keep_right.active && i.car.steering_pressed && i.car.steering_torque > 0.;
            if kr_driver_cancel || kr_countersteer {
                self.keep_right.finish(cfg.keep_right_time, true);
            } else if !i.lateral_active
                || trailer
                || !r.cruise
                || !r.controlled
                || config.need_torque != 0
            {
                self.keep_right.reset();
            } else if below_speed
                || i.car.v_ego < 60. / 3.6
                || cmd_busy
                || turning
                || r.junction
                || route_blocks
            {
                if executing && self.keep_right.active {
                    self.keep_right.clear_gap();
                } else {
                    self.keep_right.reset();
                }
            } else if executing {
                if !self.keep_right.active {
                    self.keep_right.clear_gap();
                }
            } else if self.pass != 0 || self.return_pending || request.side != 0 {
                self.keep_right.clear_gap();
            } else {
                let gap = self.clear_side(i, r, sides[1], 1, Move::KeepRight, false);
                if self.keep_right.update(i, r, (r.lane, r.count), config, sides, state, gap) {
                    request = Request {
                        side: 2,
                        passing: true,
                    };
                }
            }
        }

        request
    }
    pub(crate) fn update_city_dashed(&mut self, i: &Input, ev4_enabled: bool) {
        let now = i.indicator.now;
        let continuous = self
            .city_dashed_now
            .is_some_and(|t| (0.0..=0.15).contains(&(now - t)));
        self.city_dashed_now = Some(now);
        let lines = [i.car.left_lane_line, i.car.right_lane_line];
        let ev4_right_interior = ev4_enabled
            && i.car.can_valid
            && i.ev4.as_ref().is_some_and(|r| r.known() && r.lane < r.count);
        for s in 0..2 {
            let city_dashed = if s == 1 && ev4_right_interior {
                matches!(lines[s], 10 | 15 | 20 | 25)
            } else {
                matches!(lines[s], 10 | 15)
            };
            self.city_dashed_since[s] = if fresh_line(i) && city_dashed {
                Some(
                    self.city_dashed_since[s]
                        .filter(|_| continuous)
                        .unwrap_or(now),
                )
            } else {
                None
            };
        }
    }
    pub fn city_line_ready(&self, now: f64, direction: u8) -> bool {
        matches!(direction, 1 | 2)
            && self.city_dashed_since[usize::from(direction - 1)]
                .is_some_and(|t| now - t >= 0.3)
    }
    pub(crate) fn oem_until(&self, s: usize) -> f64 {
        self.oem_until[s]
    }
    pub(crate) fn solid_until(&self, s: usize) -> f64 {
        self.solid_until[s]
    }
    pub(crate) fn right_ramp_opening(m: &crate::types::Model) -> bool {
        Self::ramp_shape(m, 0.8)
    }
    fn ramp_shape(m: &crate::types::Model, max_std: f64) -> bool {
        let std = m.road_edge_stds[1];
        let p2 = m.lane_line_probs[2];
        let p3 = m.lane_line_probs[3];
        if !(0.0..max_std).contains(&std)
            || !(0.2..=1.0).contains(&p2)
            || !(0.0..0.2).contains(&p3)
        {
            return false;
        }
        let edge = &m.road_edges[1];
        let line = &m.lane_lines[2];
        if edge.len() < 17 || line.len() < 17 {
            return false;
        }
        let near = edge[7] - line[7];
        let split = edge[14] - line[14];
        let far = edge[16] - line[16];
        near > 1.6
            && near < 2.5
            && split > 2.5
            && split < far
            && (2.75..5.0).contains(&far)
            && far - near >= 0.8
    }
    /// Recheck active fork requests as well as the advance preparation phase.
    pub fn atc_clear(&self, i: &Input, side: &SideState, direction: u8, opening: bool) -> bool {
        self.atc_clear_for(i, side, direction, opening, None)
    }
    pub(crate) fn atc_clear_for(
        &self,
        i: &Input,
        side: &SideState,
        direction: u8,
        opening: bool,
        ramp: Option<ramp::Opening>,
    ) -> bool {
        let Some(r) = &i.ev4 else { return false };
        let s = usize::from(direction - 1);
        let ramp = ramp.filter(|_| s == 1 && side.lane_line_info_raw == 12);
        let outer = !r.known()
            || matches!(side.lane_line_info_raw, 15 | 25)
            || if s == 0 {
                r.lane <= 2
            } else {
                r.lane.saturating_add(1) >= r.count
            };
        i.car.can_valid
            && i.indicator.now >= self.retry_after
            && (!r.controlled
                || self.previous_crossed(r, direction)
                || ramp == Some(ramp::Opening::AfterPreparation))
            && i.indicator.navigation_valid
            && i.indicator.assistant_valid
            && !r.prohibited
            && !(outer
                && i.navigation.atc_type.starts_with("fork")
                && r.earlier_exit(i.navigation.x_dist_to_turn, direction))
            && self.clear_side(
                i,
                r,
                side,
                s,
                if let Some(kind) = ramp {
                    Move::RampOpening(kind)
                } else if opening
                    && s == 1
                    && (r.controlled || side.lane_line_info_raw == 12)
                    && fresh_line(i)
                    && !matches!(side.lane_line_info_raw, 10 | 15 | 20 | 25 | 30 | 35)
                {
                    Move::Opening
                } else {
                    Move::Navigation
                },
                true,
            )
    }
    fn clear_side(
        &self,
        i: &Input,
        r: &Road,
        side: &SideState,
        s: usize,
        purpose: Move,
        ev4_strict: bool,
    ) -> bool {
        self.clear_side_gate(i, r, side, s, purpose, ev4_strict) == ReturnGate::Clear
    }

    fn clear_side_gate(
        &self,
        i: &Input,
        r: &Road,
        side: &SideState,
        s: usize,
        purpose: Move,
        ev4_strict: bool,
    ) -> ReturnGate {
        let passing = matches!(purpose, Move::Overtake | Move::KeepRight);
        if self.rear_gap_blocked & (1 << s) != 0
            || ev4_strict && passing && !r.object_gap_ready(1 << s)
        {
            return ReturnGate::Rear;
        }
        let far_clear = r.far_clear(1 << s);
        // The HDA-off fallback applies only to zero slots and the observed side.
        // saturated (>=24.85 m) slots clear only on a confirmed receding track or ECAN far clearance while active.
        if ev4_strict
            && passing
            && !(r.rear[s] == 0. && r.rear_object_clear <= 3 && r.rear_object_clear & (1 << s) != 0)
            && !rear_gap_clear(r.rear[s], r.rear_display_active, side.rear.receded_out, far_clear)
        {
            return ReturnGate::Rear;
        }
        self.side_traffic_clear_gate(i, r, side, s, purpose, ev4_strict)
    }
    fn side_traffic_clear(
        &self,
        i: &Input,
        r: &Road,
        side: &SideState,
        s: usize,
        purpose: Move,
        ev4_strict: bool,
    ) -> bool {
        self.side_traffic_clear_gate(i, r, side, s, purpose, ev4_strict) == ReturnGate::Clear
    }

    fn side_traffic_clear_gate(
        &self,
        i: &Input,
        r: &Road,
        side: &SideState,
        s: usize,
        purpose: Move,
        ev4_strict: bool,
    ) -> ReturnGate {
        let passing = matches!(purpose, Move::Overtake | Move::KeepRight);
        let now = i.indicator.now;
        let check_approach = ev4_strict || purpose == Move::Overtake;
        if ev4_strict && passing && s == 1 {
            if self.traffic.changed {
                return ReturnGate::Changed;
            }
            if r.known() && r.lane == r.count {
                return ReturnGate::Last;
            }
            if r.return_would_repass(i.car.v_ego) {
                return ReturnGate::Repass;
            }
        }
        if side.bsd_hold_counter > 0
            || r.legacy_blind[s]
            || r.vision_blind[s]
            || (passing || !side.rear.receding) && [i.car.left_blindspot, i.car.right_blindspot][s]
            || (ev4_strict && r.oem_blind[s])
            || !passing && now < self.oem_until[s]
        {
            return ReturnGate::Blindspot;
        }
        if side.side_object_detected {
            return ReturnGate::Side;
        }
        if i.car.steering_pressed {
            return ReturnGate::Hold;
        }
        if (ev4_strict && !r.rear_available) || !r.radar_valid {
            return ReturnGate::Invalid;
        }
        if (r.rear_available && r.rear_block[s])
            || side.rear.far_blocked()
            || side.rear.ttc_blocked()
            || passing
                && ((r.rear[s] > 0. && r.rear[s] < 20.)
                    || (check_approach && now < self.approach[s].until)
                    || (r.rear[s] >= 24.85 && !side.rear.receded_out && !r.far_clear(1 << s)))
        {
            return ReturnGate::Rear;
        }
        if r.front[s] > 0. && r.front[s] < if passing { 15. } else { 7. } {
            return ReturnGate::Front;
        }
        if passing && r.prohibited {
            return ReturnGate::Route;
        }
        let line = side.lane_line_info_raw;
        if ev4_strict {
            if (!matches!(line, 10 | 15 | 20 | 25 | 30 | 35)
                && !matches!(purpose, Move::Opening | Move::RampOpening(_)))
                || (!passing
                    && ((purpose != Move::Dashed
                        && now < self.solid_until[s]
                        && purpose != Move::RampOpening(ramp::Opening::AfterPreparation)
                        && !(purpose == Move::Navigation && self.exit_ready(i, s)))
                        || s == 0 && line / 10 == 3))
            {
                return ReturnGate::Line;
            }
        } else if !matches!(side.lane_line_info_mod, 0 | 5) {
            return ReturnGate::Line;
        }
        if (!side.lane_change_available && !matches!(purpose, Move::RampOpening(_)))
            || (purpose == Move::Opening && !side.lane_change_available_geom)
            || passing && !side.lane_available
        {
            return ReturnGate::Lane;
        }
        // ATC uses target_front_clearance and the executing lane veto.
        // The longer passing/return headways belong to voluntary overtakes.
        if !passing {
            let clear = r.tracks[s].iter().filter(|t| !t.cut_in).all(|t| {
                t.distance.is_finite()
                    && t.relative.is_finite()
                    && t.path.is_finite()
                    && (t.distance < 0. || t.distance + t.relative.min(0.) * 3. >= 5.)
            });
            return if clear {
                ReturnGate::Clear
            } else {
                ReturnGate::Front
            };
        }
        let ego = i.car.v_ego.max(0.);
        let return_gap = |d: f64, v: f64| d + v.min(0.) * 10. >= (ego * 2.75).max(25.);
        let min_gap = 25_f64.max(ego * 1.2);
        let front = |d: f64, v: f64| {
            d >= min_gap && d + 3. * v >= min_gap && !(v < -0.5 && d < 65. && d / (-v) < 5.)
        };
        for t in &r.tracks[s] {
            if !t.distance.is_finite() || !t.relative.is_finite() || !t.path.is_finite() {
                return ReturnGate::Invalid;
            }
            if t.path.abs() > 5.2 {
                continue;
            }
            if (-15. ..=5.).contains(&t.distance)
                || (-25. ..-15.).contains(&t.distance) && t.relative > -1.
                || ev4_strict && t.distance < -25. && t.distance + t.relative * 3. >= -15.
            {
                return ReturnGate::Side;
            }
            if t.distance > 5.
                && (ev4_strict
                    && s == 0
                    && t.distance + (t.relative * 3.).min(self.traffic.left_margin(t)) < ego * 1.7
                    || ev4_strict && s == 1 && !self.traffic.right_gap(t, ego)
                    || !front(t.distance, t.relative))
            {
                return ReturnGate::Front;
            }
        }
        let (a, b) = if s == 0 { (0, 1) } else { (2, 3) };
        if !(i.model.lane_line_probs[a] >= 0.5 && i.model.lane_line_probs[b] >= 0.5) {
            return ReturnGate::Line;
        }
        let (lo, hi) = if let (Some(&a), Some(&b)) =
            (i.model.lane_lines[a].first(), i.model.lane_lines[b].first())
        {
            if a.is_finite() && b.is_finite() && a < b {
                if s == 0 {
                    let hi = (b + 0.5).min(-1.);
                    ((a - 0.8).min(hi - 2.5), hi)
                } else {
                    let lo = (a - 0.5).max(1.);
                    (lo, (b + 0.8).max(lo + 2.5))
                }
            } else if ev4_strict {
                return ReturnGate::Line;
            } else if s == 0 {
                (-5.5, -1.2)
            } else {
                (1.2, 5.5)
            }
        } else if ev4_strict {
            return ReturnGate::Line;
        } else if s == 0 {
            (-5.5, -1.2)
        } else {
            (1.2, 5.5)
        };
        let clear = r.vision.iter().all(|&[d, y, v]| {
            d.is_finite()
                && y.is_finite()
                && v.is_finite()
                && (!(lo..=hi).contains(&y)
                    || d > min_gap
                        && front(d, v - ego)
                        && (!ev4_strict
                            || s == 0
                            || return_gap(d, v - ego)
                            || r.vision_matches_lead(i, d, y)))
        });
        if clear {
            ReturnGate::Clear
        } else {
            ReturnGate::Front
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn oem_echo_requires_a_real_request_and_ends_on_dark_or_physical_input() {
        let (mut i, _, _) = scene();
        i.car.can_valid = true;
        i.indicator.now = 1.;
        let mut p = Policy::default();
        i.ev4.as_mut().unwrap().oem_blind[1] = true;
        p.update_oem_hold(&i, 0);
        assert!(!p.mask_bsd_echo(&i, 2, true, 0, 0));
        p.update_oem_hold(&i, 2);
        assert!(!p.mask_bsd_echo(&i, 1, true, 0, 0));
        assert!(p.mask_bsd_echo(&i, 2, true, 0, 0));
        i.indicator.now = 1.4;
        assert!(p.mask_bsd_echo(&i, 2, false, 0, 0));
        assert!(!p.mask_bsd_echo(&i, 0, true, 0, 0));
        assert!(!p.mask_bsd_echo(&i, 2, true, 0, 0));
        p.update_oem_hold(&i, 2);
        assert!(p.mask_bsd_echo(&i, 2, true, 0, 0));
        assert!(!p.mask_bsd_echo(&i, 2, false, 2, 2));
        i.car.turn_signal_driver_valid = true;
        i.car.turn_signal_driver_direction = 2;
        assert!(!p.mask_bsd_echo(&i, 2, true, 0, 0));
    }

    #[test]
    fn receding_evidence_is_not_a_blanket_bsd_release() {
        let (mut i, _, sides) = scene();
        let mut p = Policy::default();
        let r = i.ev4.as_mut().unwrap();
        r.oem_blind[0] = true;
        assert!(p.lane_risk(&i, &sides[0], 1));
        p.receding = true;
        assert!(!p.lane_risk(&i, &sides[0], 1));
        assert!(!p.atc_clear(&i, &sides[0], 1, false));
        i.ev4.as_mut().unwrap().vision_blind[0] = true;
        assert!(p.lane_risk(&i, &sides[0], 1));
        i.ev4.as_mut().unwrap().rear_block[1] = true;
        assert!(p.lane_risk(&i, &sides[1], 2));
    }

    fn exit_observation(
        p: &mut Policy,
        i: &mut Input,
        side: &mut SideState,
        ms: u64,
        expanded: bool,
    ) {
        let r = i.ev4.as_mut().unwrap();
        r.mainline = true;
        r.controlled = true;
        r.stock = true;
        r.lane = 3;
        r.count = if expanded { 4 } else { 3 };
        i.indicator.now = ms as f64 * 0.001 + 0.01;
        i.car.lane_line_info_mono_time = ms * 1_000_000;
        i.car.can_valid = true;
        i.lateral_active = true;
        i.navigation.atc_type = "fork right".into();
        i.navigation.x_dist_to_turn = 80.;
        i.navigation.x_turn_info = 4;
        side.update_line(if expanded { 15 } else { 11 });
        p.dashed_frames[1] = if expanded { 6 } else { 0 };
        p.solid_until[1] = 2.2;
        p.observe_exit(i, Some(side), 2, true);
    }

    #[test]
    fn mainline_exit_requires_fresh_dashes_and_preserves_obstacle_checks() {
        let (mut i, _, mut sides) = scene();
        let mut p = Policy::default();
        for t in [1000, 1100, 1200, 1250] {
            exit_observation(&mut p, &mut i, &mut sides[1], t, false);
        }
        for t in [1300, 1350, 1400, 1450, 1450, 1450] {
            exit_observation(&mut p, &mut i, &mut sides[1], t, true);
            assert!(!p.atc_clear(&i, &sides[1], 2, false));
        }
        exit_observation(&mut p, &mut i, &mut sides[1], 1510, true);
        assert!(p.atc_clear(&i, &sides[1], 2, false));
        i.ev4.as_mut().unwrap().oem_blind[1] = true;
        assert!(!p.atc_clear(&i, &sides[1], 2, false));
        i.ev4.as_mut().unwrap().oem_blind[1] = false;
        i.ev4.as_mut().unwrap().rear_block[1] = true;
        assert!(!p.atc_clear(&i, &sides[1], 2, false));
        i.ev4.as_mut().unwrap().rear_block[1] = false;
        exit_observation(&mut p, &mut i, &mut sides[1], 1710, true);
        assert!(!p.atc_clear(&i, &sides[1], 2, false));
    }

    #[test]
    fn no_exit_credit_across_lost_cue_and_conflicting_junction() {
        for reason in ["wrong_side", "lost", "stale", "countersteer", "hold"] {
            let (mut i, _, mut sides) = scene();
            let mut p = Policy::default();
            for t in [1000, 1100, 1200, 1250] {
                exit_observation(&mut p, &mut i, &mut sides[1], t, false);
            }
            for t in [1300, 1350, 1400, 1450] {
                exit_observation(&mut p, &mut i, &mut sides[1], t, true);
            }
            match reason {
                "wrong_side" => {
                    let r = i.ev4.as_mut().unwrap();
                    r.is_exit = true;
                    r.junction_side = 1;
                    r.junction_distance = 80.;
                }
                "lost" => i.indicator.navigation_valid = false,
                "stale" => i.indicator.now += 0.3,
                "countersteer" => {
                    i.car.steering_pressed = true;
                    i.car.steering_torque = 1.;
                }
                _ => (),
            }
            p.observe_exit(&i, Some(&sides[1]), 2, reason != "hold");
            i.indicator.navigation_valid = true;
            i.car.steering_pressed = false;
            exit_observation(&mut p, &mut i, &mut sides[1], 1510, true);
            assert!(!p.atc_clear(&i, &sides[1], 2, false), "{reason}");
        }
    }

    #[test]
    fn ev4_pass_uses_configured_drop_and_still_requires_valid_speeds() {
        assert!(ev4_pass_speed_ok(8., 30., 0));
        for (drop, cutoff) in [(30, 21.), (40, 18.), (50, 15.), (70, 9.)] {
            assert!(!ev4_pass_speed_ok(cutoff, 30., drop));
            assert!(ev4_pass_speed_ok(cutoff + 0.001, 30., drop));
        }
        for value in [f64::NAN, f64::INFINITY, 0., -1.] {
            assert!(!ev4_pass_speed_ok(25., value, 0));
        }
        for speed in [f64::NAN, f64::INFINITY] {
            assert!(!ev4_pass_speed_ok(speed, 30., 0));
        }
    }

    #[test]
    fn ev4_rechecks_configured_drop_while_pass_is_pending() {
        for drop in [0, 50, 70] {
            let (mut input, mut cfg, sides) = scene();
            cfg.ev4.max_drop = drop;
            input.car.v_ego = 16.;
            let road = input.ev4.as_mut().unwrap();
            road.set_speed = 30.;
            road.speed = 15.;
            road.relative = -1.;
            road.distance = 35.;
            let mut policy = Policy::default();
            let mut step = |input: &mut Input, state| {
                input.indicator.now += DT;
                policy
                    .update(input, &cfg, [&sides[0], &sides[1]], state, false, false)
                    .side
            };
            for _ in 0..15 {
                assert_eq!(step(&mut input, State::Off), 0);
            }
            assert_eq!(step(&mut input, State::Off), 1);
            assert_eq!(step(&mut input, State::PreLaneChange), 1);
            input.car.v_ego = 15.;
            input.ev4.as_mut().unwrap().relative = 0.;
            assert_eq!(step(&mut input, State::PreLaneChange), u8::from(drop != 50));
        }
    }

    fn scene() -> (Input, Config, [SideState; 2]) {
        let mut input = Input::default();
        input.indicator.valid = true;
        input.indicator.assistant_valid = true;
        input.indicator.navigation_valid = true;
        input.car.left_lane_line = 10;
        input.car.right_lane_line = 10;
        input.car.v_ego = 29.;
        input.ev4 = Some(Road {
            controlled: true,
            lane: 2,
            count: 4,
            cruise: true,
            set_speed: 31.,
            lead: true,
            radar: true,
            id: 33,
            distance: 40.,
            speed: 27.,
            rear_available: true,
            rear_display_active: true,
            rear_object_clear: 0,
            rear_gap_check_required: false,
            rear: [23.; 2],
            radar_valid: true,
            ..Default::default()
        });
        let sides = ["left", "right"].map(|name| {
            let mut side = SideState::new(name);
            side.lane_available = true;
            side.lane_change_available = true;
            side.update_line(10);
            side
        });
        let settings = Settings {
            pre_lane: true,
            pass: true,
            min_speed: 50,
            drop: 10,
            max_drop: 40,
            slow_time: 5,
            fast_diff: 7,
            cooldown: 10,
            ..Default::default()
        };
        (
            input,
            Config {
                ev4: settings,
                ..Default::default()
            },
            sides,
        )
    }

    #[test]
    fn preparation_rejects_missing_inputs_and_admits_only_consecutive_dashes() {
        let (mut i, cfg, sides) = scene();
        let mut p = Policy::default();
        i.navigation.atc_type = "fork right prepare".into();
        i.navigation.x_dist_to_turn = 700.;
        let step = |p: &mut Policy, i: &mut Input| {
            // Use the same nanosecond clock for both messages, as in desire_replay.
            i.car.lane_line_info_mono_time += 50_000_000;
            i.indicator.now = i.car.lane_line_info_mono_time as f64 * 1e-9;
            p.update(
                i,
                &cfg,
                [&sides[0], &sides[1]],
                State::PreLaneChange,
                false,
                false,
            )
            .side
        };
        i.indicator.valid = false;
        assert_eq!(step(&mut p, &mut i), 0);
        i.indicator.valid = true;
        for _ in 0..4 {
            assert_eq!(step(&mut p, &mut i), 2);
            assert!(!p.dashed_ready(2));
        }
        // A solid line interrupts the streak. Dusk code 25 is allowed here.
        i.car.right_lane_line = 11;
        step(&mut p, &mut i);
        assert!(!p.dashed_ready(2));
        i.car.right_lane_line = 10;
        for k in 1..=5 {
            step(&mut p, &mut i);
            assert_eq!(p.dashed_ready(2), k == 5);
        }
        i.car.lane_line_info_mono_time += 200_000_000;
        step(&mut p, &mut i);
        assert!(!p.dashed_ready(2));
    }

    #[test]
    fn pass_rechecks_speed_cap_range_and_track() {
        let (mut i, cfg, sides) = scene();
        let advance = |p: &mut Policy, i: &mut Input, state| {
            i.indicator.now += DT;
            p.update(i, &cfg, [&sides[0], &sides[1]], state, false, false)
                .side
        };
        let mut p = Policy::default();
        i.ev4.as_mut().unwrap().speed_cap = Some(27.);
        for _ in 0..20 {
            assert_eq!(advance(&mut p, &mut i, State::Off), 0);
        }
        let road = i.ev4.as_mut().unwrap();
        road.speed_cap = None;
        road.relative = 1.;
        assert!(!road.pass_in_range(29.));
        road.relative = -1.;
        road.distance = 81.;
        assert!(!road.pass_in_range(29.));
        road.distance = 80.;
        assert!(road.pass_in_range(29.));
        for _ in 0..15 {
            assert_eq!(advance(&mut p, &mut i, State::Off), 0);
        }
        i.ev4.as_mut().unwrap().id += 1;
        for _ in 0..15 {
            assert_eq!(advance(&mut p, &mut i, State::Off), 0);
        }
        assert_eq!(advance(&mut p, &mut i, State::Off), 1);
        i.ev4.as_mut().unwrap().id += 1;
        assert_eq!(advance(&mut p, &mut i, State::PreLaneChange), 0);
    }

    #[test]
    fn return_needs_evidence_and_no_steering_input() {
        let (mut i, mut cfg, _) = scene();
        cfg.ev4.return_after_pass = true;
        for (completed, crossed, lane, count, pressed, pending) in [
            (true, false, 2, 4, false, false),
            (true, true, 2, 4, false, true),
            (true, false, 1, 4, false, true),
            (true, false, 1, 3, false, false),
            (true, true, 1, 4, true, false),
            (false, true, 1, 4, false, false),
        ] {
            let mut policy = Policy {
                pass: 1,
                ..Default::default()
            };
            let road = i.ev4.as_mut().unwrap();
            road.lane = 2;
            road.count = 4;
            policy.admitted(
                Request {
                    side: 1,
                    passing: true,
                },
                &i,
            );
            let road = i.ev4.as_mut().unwrap();
            road.lane = lane;
            road.count = count;
            i.car.steering_pressed = pressed;
            policy.finished(completed, crossed, &i, &cfg.ev4);
            assert_eq!(policy.return_pending, pending);
        }
    }

    #[test]
    fn route_gap_and_return_gap_are_distinct_and_closing_traffic_vetoes_both() {
        let (mut i, _, sides) = scene();
        let p = Policy::default();
        i.ev4.as_mut().unwrap().tracks[1].push(Track {
            distance: 16.,
            relative: 2.,
            path: -3.,
            y: -3.,
            ..Track::default()
        });
        assert!(p.atc_clear(&i, &sides[1], 2, false));
        assert!(!p.clear_side(
            &i,
            i.ev4.as_ref().unwrap(),
            &sides[1],
            1,
            Move::Overtake,
            true
        ));
        i.ev4.as_mut().unwrap().tracks[1][0].relative = -4.;
        assert!(!p.atc_clear(&i, &sides[1], 2, false));
        assert!(p.lane_risk(&i, &sides[1], 2));
        i.ev4.as_mut().unwrap().tracks[1][0] = Track {
            distance: -30.,
            relative: 6.,
            path: -3.,
            y: -3.,
            ..Track::default()
        };
        assert!(p.lane_risk(&i, &sides[1], 2));
        assert!(!p.clear_side(
            &i,
            i.ev4.as_ref().unwrap(),
            &sides[1],
            1,
            Move::Overtake,
            true
        ));
    }

    #[test]
    fn conflicting_lamp_requires_same_side_confirmation() {
        let (i, _, _) = scene();
        let mut p = Policy {
            lamp_conflict: 2,
            ..Default::default()
        };
        p.verify_lamp(&i, 2, 0, 0);
        assert_eq!(p.unverified_lamp, 2);
        p.lamp_conflict = 0;
        p.verify_lamp(&i, 2, 1, 1);
        assert_eq!(p.unverified_lamp, 2);
        p.verify_lamp(&i, 2, 2, 2);
        assert_eq!(p.unverified_lamp, 0);
    }

    #[test]
    fn startup_diagnostic_has_no_request_or_timer_credit() {
        let (mut i, cfg, sides) = scene();
        let mut policy = Policy::default();
        let mut baseline = Policy::default();
        for (code, frames, diagnostic) in [(5, 32, 5), (2, 1, 3), (5, 15, 4), (5, 1, 5), (6, 16, 6)] {
            for frame in 1..=frames {
                i.indicator.now += DT;
                let r = i.ev4.as_mut().unwrap();
                r.rear_display_active = false;
                r.rear[0] = 0.;
                r.rear_object_clear = u8::from(code == 6);
                r.rear_diagnostic = code;
                let run = |p: &mut Policy, i: &Input| {
                    p.update(i, &cfg, [&sides[0], &sides[1]], State::Off, false, false)
                };
                let observed = run(&mut policy, &i);
                i.ev4.as_mut().unwrap().rear_diagnostic = 0;
                let normal = run(&mut baseline, &i);
                assert_eq!((normal.side, normal.passing), (observed.side, observed.passing));
                assert_eq!(policy.cooldown, baseline.cooldown);
                assert_eq!(policy.clear, baseline.clear);
                assert_eq!(observed.side, u8::from(code == 6 && frame == 16));
            }
            assert_eq!(policy.pass_diagnostic, diagnostic);
        }
    }

    #[test]
    fn confirmed_right_lead_vetoes_only_ev4_automatic_right_moves() {
        let (mut i, _, sides) = scene();
        let p = Policy::default();
        let candidate = Track {
            radar: true,
            radar_track_id: 34,
            distance: 137.1,
            relative: -18.5 / 3.6,
            path: -2.97,
            y: 8.35,
            ..Default::default()
        };
        for (lead, veto) in [
            (candidate, true),
            (
                Track {
                    relative: -1.1,
                    ..candidate
                },
                false,
            ),
            (
                Track {
                    relative: f64::NAN,
                    ..candidate
                },
                false,
            ),
            (
                Track {
                    radar: false,
                    ..candidate
                },
                false,
            ),
            (
                Track {
                    radar_track_id: -1,
                    ..candidate
                },
                false,
            ),
            (
                Track {
                    path: 3.,
                    ..candidate
                },
                false,
            ),
            (
                Track {
                    distance: 181.,
                    ..candidate
                },
                false,
            ),
        ] {
            i.ev4.as_mut().unwrap().return_lead = Some(lead);
            let r = i.ev4.as_ref().unwrap();
            for strict in [false, true] {
                for kind in [Move::Overtake, Move::KeepRight] {
                    assert_eq!(
                        p.clear_side(&i, r, &sides[1], 1, kind, strict),
                        !strict || !veto
                    );
                }
            }
            assert!(p.clear_side(&i, r, &sides[0], 0, Move::Overtake, true));
            assert!(p.clear_side(&i, r, &sides[1], 1, Move::Dashed, true));
        }
    }

    #[test]
    fn generic_signed_rear_inputs_preserve_other_side_and_block_on_stale() {
        let (mut i, _, _) = scene();
        let mut policy = Policy::default();
        for n in 0..=40 {
            let road = i.ev4.as_mut().unwrap();
            road.rear_gap_blocked = 1;
            road.md_mono_time = (100 + n) * 50_000_000;
            i.indicator.now = road.md_mono_time as f64 * 1e-9 + 0.01;
            road.tracks[1] = vec![Track {
                distance: -28. - n as f64 * 0.1,
                relative: -2.,
                path: -3.5,
                radar: true,
                radar_track_id: 3,
                ..Default::default()
            }];
            policy.update_rear_gaps(&i);
            assert_eq!(policy.rear_gap_blocked, if n == 40 { 1 } else { 3 });
        }
        i.indicator.now += 0.25;
        policy.update_rear_gaps(&i);
        assert_eq!(policy.rear_gap_blocked, 3);
    }

    #[test]
    fn require_observed_side_for_all_assisted_entries() {
        let (mut i, _, _) = scene();
        let r = i.ev4.as_mut().unwrap();
        r.rear_gap_check_required = true;
        for mask in 0..=4 {
            r.rear_object_clear = mask;
            for side in [1, 2] {
                r.rear_available = true;
                assert_eq!(r.object_gap_ready(side), mask == side || mask == 3);
                r.rear_available = false;
                assert!(!r.object_gap_ready(side));
            }
        }
    }

    #[test]
    fn hda_off_requires_the_observed_side_until_start() {
        let (mut i, cfg, sides) = scene();
        let mut p = Policy::default();
        for (mask, steps) in [(2, 24), (1, 12), (0, 1), (1, 16)] {
            let r = i.ev4.as_mut().unwrap();
            r.rear_display_active = false;
            r.rear_object_clear = mask;
            r.rear[0] = 0.;
            for n in 1..=steps {
                i.indicator.now += DT;
                let req = p.update(&i, &cfg, [&sides[0], &sides[1]], State::Off, false, false);
                assert_eq!(req.side, if n == 16 && mask == 1 { 1 } else { 0 });
            }
        }
        i.ev4.as_mut().unwrap().rear_object_clear = 0;
        i.indicator.now += DT;
        assert_eq!(p.update(&i, &cfg, [&sides[0], &sides[1]], State::PreLaneChange, false, false).side, 0);
        let r = i.ev4.as_mut().unwrap();
        r.rear_display_active = false;
        r.rear[1] = 0.;
        r.rear_object_clear = 1;
        let r = i.ev4.as_ref().unwrap();
        assert!(!p.clear_side(&i, r, &sides[1], 1, Move::KeepRight, true));
        i.ev4.as_mut().unwrap().rear_object_clear = 2;
        let r = i.ev4.as_ref().unwrap();
        assert!(p.clear_side(&i, r, &sides[1], 1, Move::KeepRight, true));
    }

    #[test]
    fn ev4_pass_needs_a_continuous_measured_gap() {
        let (mut i, cfg, mut sides) = scene();
        let mut policy = Policy::default();
        let step = |p: &mut Policy, i: &mut Input, sides: &[SideState; 2], state| {
            i.indicator.now += DT;
            p.update(i, &cfg, [&sides[0], &sides[1]], state, false, false).side
        };
        // Inactive display slots block empty 0.0 m; active slots clear empty 0.0 m.
        for (active, d) in [(false, 0.), (true, 19.9), (true, 25.), (true, f64::NAN)] {
            let r = i.ev4.as_mut().unwrap();
            r.rear_display_active = active;
            r.rear[0] = d;
            for _ in 0..24 {
                assert_eq!(step(&mut policy, &mut i, &sides, State::Off), 0);
            }
        }
        let r = i.ev4.as_mut().unwrap();
        r.rear_display_active = true;
        r.rear[0] = 0.;
        for _ in 0..15 {
            assert_eq!(step(&mut policy, &mut i, &sides, State::Off), 0);
        }
        assert_eq!(step(&mut policy, &mut i, &sides, State::Off), 1);
        i.ev4.as_mut().unwrap().rear_display_active = false;
        assert_eq!(step(&mut policy, &mut i, &sides, State::PreLaneChange), 0);
        // Saturated 24.9 m clears only when confirmed receding or ECAN far-clear while display is active.
        assert!(!rear_gap_clear(24.9, true, false, false));
        assert!(!rear_gap_clear(24.9, false, true, false));
        assert!(!rear_gap_clear(24.9, false, false, true));
        assert!(rear_gap_clear(24.9, true, true, false));
        assert!(rear_gap_clear(24.9, true, false, true));
        sides[0].rear.receded_out = false;
        i.ev4.as_mut().unwrap().rear_display_active = true;
        i.ev4.as_mut().unwrap().rear[0] = 24.9;
        assert_eq!(step(&mut policy, &mut i, &sides, State::Off), 0);
        // Navigation ATC does not require voluntary 21-scan object_gap_ready under HDA-off.
        let r = i.ev4.as_mut().unwrap();
        r.rear_display_active = false;
        r.rear_gap_check_required = true;
        r.rear_object_clear = 0;
        r.rear[1] = 0.;
        let r = i.ev4.as_ref().unwrap();
        assert!(policy.clear_side(&i, r, &sides[1], 1, Move::Navigation, true));
        assert!(!policy.clear_side(&i, r, &sides[1], 1, Move::KeepRight, true));
        assert!(!policy.clear_side(&i, r, &sides[0], 0, Move::Overtake, true));
    }

    #[test]
    fn a_queued_pass_rechecks_the_side_and_sensor_freshness() {
        let (mut input, cfg, sides) = scene();
        let mut policy = Policy::default();
        let advance = |policy: &mut Policy, input: &mut Input, state| {
            input.indicator.now += DT;
            policy
                .update(input, &cfg, [&sides[0], &sides[1]], state, false, false)
                .side
        };
        input.car.left_lane_line = 21;
        for _ in 0..30 {
            assert_eq!(advance(&mut policy, &mut input, State::Off), 0);
        }
        input.car.left_lane_line = 10;
        for _ in 0..15 {
            assert_eq!(advance(&mut policy, &mut input, State::Off), 0);
        }
        assert_eq!(advance(&mut policy, &mut input, State::Off), 1);
        input.ev4.as_mut().unwrap().rear_block[0] = true;
        assert_eq!(advance(&mut policy, &mut input, State::PreLaneChange), 0);
        input.ev4.as_mut().unwrap().rear_block[0] = false;
        input.indicator.assistant_valid = false;
        for _ in 0..40 {
            assert_eq!(advance(&mut policy, &mut input, State::Off), 0);
        }
    }

    #[test]
    fn missing_lane_uses_geometry_and_never_confirms_a_second_move() {
        let (mut i, cfg, mut sides) = scene();
        i.navigation.atc_type = "fork right prepare".into();
        i.navigation.x_dist_to_turn = 800.;
        i.ev4.as_mut().unwrap().count = 0;
        sides[1].lane_change_available_geom = true;
        let mut policy = Policy::default();
        let request = policy.update(&i, &cfg, [&sides[0], &sides[1]], State::Off, false, false);
        assert_eq!(request.side, 2);
        assert!(policy.atc_clear(&i, &sides[1], 2, false));
        policy.admitted(request, &i);
        policy.crossing.since = 1.;
        assert!(!policy.prepare_requested(&i, &sides[1], 2, true));
        assert!(!policy.atc_clear(&i, &sides[1], 2, false));
        sides[1].lane_change_available_geom = false;
        assert_eq!(
            policy
                .update(&i, &cfg, [&sides[0], &sides[1]], State::Off, false, false)
                .side,
            0
        );
    }

    #[test]
    fn a_merge_needs_clearance_and_never_arms_with_torque_required() {
        let (mut i, mut cfg, mut sides) = scene();
        let mut policy = Policy::default();
        cfg.ev4.junction_assist = true;
        cfg.ev4.pass = false;
        i.ev4.as_mut().unwrap().merge_from_left = true;
        i.ev4.as_mut().unwrap().junction_distance = 40.;
        sides[1].lane_change_available_geom = false;
        let step = |policy: &mut Policy, i: &mut Input, cfg: &Config| {
            i.indicator.now += DT;
            policy
                .update(i, cfg, [&sides[0], &sides[1]], State::Off, false, false)
                .side
        };
        cfg.need_torque = 1;
        for _ in 0..30 {
            assert_eq!(step(&mut policy, &mut i, &cfg), 0);
        }
        cfg.need_torque = 0;
        i.car.left_blindspot = true;
        for _ in 0..30 {
            assert_eq!(step(&mut policy, &mut i, &cfg), 0);
        }
        i.car.left_blindspot = false;
        for _ in 0..15 {
            assert_eq!(step(&mut policy, &mut i, &cfg), 0);
        }
        assert_eq!(step(&mut policy, &mut i, &cfg), 1);
    }

    #[test]
    fn queued_pass_rejects_lost_lane_or_unknown_marking() {
        for missing_lane in [false, true] {
            let (mut input, mut cfg, sides) = scene();
            cfg.ev4.sensor_lane_fallback = true;
            let mut policy = Policy::default();
            let step = |p: &mut Policy, i: &mut Input, state| {
                i.indicator.now += DT;
                p.update(i, &cfg, [&sides[0], &sides[1]], state, false, false).side
            };
            input.car.left_lane_line = 10;
            let road = input.ev4.as_mut().unwrap();
            road.lane = 2;
            road.count = 3;
            assert!((0..40).any(|_| step(&mut policy, &mut input, State::Off) == 1));
            if missing_lane {
                input.ev4.as_mut().unwrap().lane = 0;
            } else {
                input.car.left_lane_line = 0;
            }
            assert_eq!(step(&mut policy, &mut input, State::PreLaneChange), 0);
        }
    }

    #[test]
    fn estimated_lane_requires_missing_stock_and_matching_map() {
        let mut r = Road::default();
        r.guidance.mapped = 3;
        assert_eq!(r.estimated_lane((2, 3, 75)), Some(2));
        for invalid in [(2, 3, 74), (2, 4, 90), (0, 3, 80), (4, 3, 90)] {
            assert_eq!(r.estimated_lane(invalid), None);
        }
        r.count = 3;
        assert_eq!(r.estimated_lane((2, 3, 90)), None);
    }

    #[test]
    fn second_lane_rechecks_queued_move_before_start() {
        check_queued_second_lane(3, 4, 0);
        check_queued_second_lane(1, 2, 1);
    }

    fn check_queued_second_lane(lane: u8, count: u8, side: usize) {
        for block in [
            "road",
            "map",
            "position",
            "rear",
            "bsd",
            "junction",
            "exit",
            "stale",
            "solid",
            "blue",
            "radar",
            "driver",
            "disabled",
            "fork",
            "unconfirmed",
            "front",
            "change",
            "torque",
        ] {
            let (mut i, mut cfg, sides) = scene();
            cfg.ev4.pass = false;
            cfg.ev4.prefer_second = true;
            cfg.ev4.keep_right_time = 1;
            let r = i.ev4.as_mut().unwrap();
            r.second_lane_road = true;
            r.rear = [0.; 2];
            r.lane = lane;
            r.count = count;
            if count == 2 {
                r.guidance.mapped = 2;
            }
            let mut policy = Policy::default();
            let mut armed = false;
            for _ in 0..100 {
                i.indicator.now += DT;
                i.car.lane_line_info_mono_time = ((i.indicator.now - 0.01) * 1e9) as u64;
                if policy
                    .update(&i, &cfg, [&sides[0], &sides[1]], State::Off, false, false)
                    .side
                    == side as u8 + 1
                {
                    armed = true;
                    break;
                }
            }
            assert!(armed, "lane {lane}/{count}, {block}");
            let r = i.ev4.as_mut().unwrap();
            let line = if side == 0 {
                &mut i.car.left_lane_line
            } else {
                &mut i.car.right_lane_line
            };
            match block {
                "road" => r.second_lane_road = false,
                "map" => r.guidance.mapped = 3,
                "position" => r.lane = 2,
                "rear" => r.rear_block[side] = true,
                "bsd" => r.oem_blind[side] = true,
                "front" => r.front[side] = 5.,
                "change" => {
                    r.lane = 1;
                    r.count = 3;
                    r.guidance.mapped = 3;
                }
                "fork" => {
                    r.guidance.turn = 4;
                    r.guidance.distance = 2000.;
                }
                "unconfirmed" => r.turn_unconfirmed = true,
                "torque" => cfg.need_torque = 1,
                "junction" => r.junction = true,
                "exit" => {
                    i.navigation.atc_type = "fork right prepare".into();
                    i.navigation.x_dist_to_turn = 900.;
                }
                "stale" => i.car.lane_line_info_mono_time = 0,
                "solid" => *line = 11,
                "blue" => *line = 30,
                "radar" => r.radar_valid = false,
                "driver" => i.car.steering_pressed = true,
                "disabled" => cfg.ev4.prefer_second = false,
                _ => unreachable!(),
            }
            i.indicator.now += DT;
            let req = policy.update(
                &i,
                &cfg,
                [&sides[0], &sides[1]],
                State::PreLaneChange,
                false,
                false,
            );
            assert!(
                !req.passing && !policy.keep_right.active,
                "lane {lane}/{count}, {block}"
            );
        }
    }

    #[test]
    fn keep_right_requires_dwell_and_continuous_clearance() {
        let (mut i, mut cfg, sides) = scene();
        cfg.ev4.pass = false;
        cfg.ev4.keep_right_time = 1;
        i.ev4.as_mut().unwrap().rear[1] = 0.; // No preceding closing track in the keep-right fixture.
        i.ev4.as_mut().unwrap().lane = 1;
        let mut policy = Policy::default();
        let step = |policy: &mut Policy, i: &mut Input| {
            i.indicator.now += DT;
            policy
                .update(i, &cfg, [&sides[0], &sides[1]], State::Off, false, false)
                .side
        };
        for _ in 0..60 {
            assert_eq!(step(&mut policy, &mut i), 0);
        }
        i.ev4.as_mut().unwrap().rear[1] = 12.;
        assert_eq!(step(&mut policy, &mut i), 0);
        i.ev4.as_mut().unwrap().rear[1] = 0.;
        for _ in 0..59 {
            assert_eq!(step(&mut policy, &mut i), 0);
        }
        assert!((0..3).any(|_| step(&mut policy, &mut i) == 2));
        i.ev4.as_mut().unwrap().rear_block[1] = true;
        assert_eq!(step(&mut policy, &mut i), 0);
    }

    #[test]
    fn an_earlier_same_side_fork_blocks_only_the_outer_lane_move() {
        let (mut input, cfg, sides) = scene();
        input.navigation.atc_type = "fork right prepare".into();
        input.navigation.x_dist_to_turn = 528.;
        let r = input.ev4.as_mut().unwrap();
        r.lane = 3;
        r.exits = [129., 520.]
            .map(|distance| Exit {
                source: 1,
                side: 2,
                distance,
                length: 0.,
            })
            .to_vec();
        let mut policy = Policy::default();
        let request = |p: &mut Policy, i: &Input| {
            let dir = p
                .update(i, &cfg, [&sides[0], &sides[1]], State::Off, false, false)
                .side;
            if dir != 0 && p.atc_clear(i, &sides[(dir - 1) as usize], dir, false) {
                dir
            } else {
                0
            }
        };
        assert_eq!(request(&mut policy, &input), 0);
        input.ev4.as_mut().unwrap().lane = 2;
        assert_eq!(request(&mut policy, &input), 2);
        input.ev4.as_mut().unwrap().rear_available = false;
        assert_eq!(request(&mut policy, &input), 0);
    }

    #[test]
    fn opening_respects_lane_line_check_and_keeps_solid_hold_and_mainline_exit() {
        let (mut i, _, mut sides) = scene();
        let mut p = Policy::default();
        i.indicator.now = 10.0;
        i.car.lane_line_info_mono_time = 9_950_000_000;
        sides[1].update_line(14);
        sides[1].lane_change_available_geom = false;
        sides[1].lane_change_available = false;
        assert!(!p.atc_clear(&i, &sides[1], 2, true));
        sides[1].lane_change_available = true;
        assert!(!p.atc_clear(&i, &sides[1], 2, true));
        sides[1].lane_change_available_geom = true;
        assert!(p.atc_clear(&i, &sides[1], 2, true));
        // EV4 retains its 1 s solid-line hold even at a lane opening.
        p.solid_until[1] = 11.0;
        assert!(!p.atc_clear(&i, &sides[1], 2, true));
        // MainlineExit release on confirmed dashes stays active even when opening is true.
        let mut p = Policy::default();
        for t in [1000, 1100, 1200, 1250] {
            exit_observation(&mut p, &mut i, &mut sides[1], t, false);
        }
        for t in [1300, 1350, 1400, 1450, 1510] {
            exit_observation(&mut p, &mut i, &mut sides[1], t, true);
        }
        assert!(p.atc_clear(&i, &sides[1], 2, true));

        // EV4 LaneLineCheck=0 allows non-highway right-side line == 12 opening,
        // while keeping LaneLineCheck>=1 (lane_change_available_geom == false)
        // and non-12 non-highway lines (e.g. 14) blocked.
        let (mut city_in, _, mut city_sides) = scene();
        city_in.ev4.as_mut().unwrap().controlled = false;
        city_in.indicator.now = 10.0;
        city_in.car.lane_line_info_mono_time = 9_950_000_000;
        let mut p = Policy::default();
        city_sides[1].update_line(12);
        city_sides[1].lane_change_available = true;
        city_sides[1].lane_change_available_geom = true;
        assert!(p.atc_clear(&city_in, &city_sides[1], 2, true));
        // Solid hold still blocks even line == 12 opening on EV4.
        p.solid_until[1] = 11.0;
        assert!(!p.atc_clear(&city_in, &city_sides[1], 2, true));
        p.solid_until[1] = 0.0;
        // LaneLineCheck >= 1 sets lane_change_available_geom = false -> blocked.
        city_sides[1].lane_change_available_geom = false;
        assert!(!p.atc_clear(&city_in, &city_sides[1], 2, true));
        // Non-highway line == 14 stays blocked even with opening=true.
        city_sides[1].update_line(14);
        city_sides[1].lane_change_available_geom = true;
        assert!(!p.atc_clear(&city_in, &city_sides[1], 2, true));
    }

    #[test]
    fn return_wait_reports_first_live_gate_and_consecutive_clearance() {
        let (mut i, mut cfg, mut sides) = scene();
        cfg.ev4.return_after_pass = true;
        i.ev4.as_mut().unwrap().lane = 1;
        let mut p = Policy {
            return_pending: true,
            ..Default::default()
        };
        let step = |p: &mut Policy, i: &mut Input, sides: &[SideState; 2]| {
            i.indicator.now += DT;
            p.update(i, &cfg, [&sides[0], &sides[1]], State::Off, false, false);
            p.return_progress
        };
        assert_eq!(step(&mut p, &mut i, &sides), (1, 0.05, 0.05));
        p.wait = 8.;
        p.clear = 2.95;
        i.car.right_blindspot = true;
        assert_eq!(step(&mut p, &mut i, &sides), (7, 8.05, 0.));
        i.car.right_blindspot = false;
        assert_eq!(step(&mut p, &mut i, &sides), (2, 8.1, 0.05));
        sides[1].update_line(11);
        assert_eq!(step(&mut p, &mut i, &sides), (6, 8.15, 0.));
        sides[1].update_line(10);
        i.ev4.as_mut().unwrap().rear_block[1] = true;
        assert_eq!(step(&mut p, &mut i, &sides).0, 8);
        i.ev4.as_mut().unwrap().rear_block[1] = false;
        p.traffic.changed = true;
        assert!(
            p.clear_side_gate(
                &i,
                i.ev4.as_ref().unwrap(),
                &sides[1],
                1,
                Move::Overtake,
                true
            ) == ReturnGate::Changed
        );
        p.traffic.changed = false;
        i.ev4.as_mut().unwrap().return_lead = Some(Track {
            radar: true,
            radar_track_id: 34,
            distance: 137.,
            relative: -6.,
            path: -3.,
            ..Default::default()
        });
        assert_eq!(step(&mut p, &mut i, &sides).0, 11);
        i.ev4.as_mut().unwrap().cruise = false;
        assert_eq!(step(&mut p, &mut i, &sides), (0, 0., 0.));
    }

    #[test]
    fn aborted_return_resets_wait_and_clear_timers() {
        let (mut i, mut cfg, sides) = scene();
        cfg.ev4.return_after_pass = true;
        i.ev4.as_mut().unwrap().lane = 1;
        let mut policy = Policy {
            return_pending: true,
            ..Default::default()
        };
        let step = |policy: &mut Policy, i: &mut Input, state| {
            i.indicator.now += DT;
            policy
                .update(i, &cfg, [&sides[0], &sides[1]], state, false, false)
                .side
        };
        // Initial return requires full 5 s minimum wait (>= 100 frames) and 3 s clear.
        for _ in 0..99 {
            assert_eq!(step(&mut policy, &mut i, State::Off), 0);
        }
        assert!((0..3).any(|_| step(&mut policy, &mut i, State::Off) == 2));
        assert_eq!(policy.pass, 2);
        assert!(!policy.return_pending);
        assert_eq!(policy.wait, 0.);
        assert_eq!(policy.clear, 0.);

        // Blocking the right lane while queued aborts back to return_pending with zeroed timers.
        i.ev4.as_mut().unwrap().tracks[1].push(Track {
            distance: 70.,
            relative: -2.2,
            path: -3.5,
            y: -3.5,
            ..Track::default()
        });
        assert_eq!(step(&mut policy, &mut i, State::PreLaneChange), 0);
        assert_eq!(policy.pass, 0);
        assert!(policy.return_pending);
        assert_eq!(policy.return_progress, (9, 0., 0.));
        assert_eq!(policy.wait, 0.);
        assert_eq!(policy.clear, 0.);

        // Clearing immediately still requires a fresh 5 s wait (not just 3 s clear).
        i.ev4.as_mut().unwrap().tracks[1] = vec![Track {
            distance: 85.,
            relative: 1.5,
            path: -3.5,
            y: -3.5,
            ..Track::default()
        }];
        for _ in 0..99 {
            assert_eq!(step(&mut policy, &mut i, State::Off), 0);
            assert_eq!(policy.pass, 0);
        }
        assert!((0..3).any(|_| step(&mut policy, &mut i, State::Off) == 2));
        assert_eq!(policy.pass, 2);
        assert_eq!(policy.wait, 0.);
        assert_eq!(policy.clear, 0.);

        // Abort again, keep blocked for > 5 s so wait saturates, then require fresh 3 s clear.
        i.ev4.as_mut().unwrap().rear_block[1] = true;
        assert_eq!(step(&mut policy, &mut i, State::PreLaneChange), 0);
        for _ in 0..105 {
            assert_eq!(step(&mut policy, &mut i, State::Off), 0);
        }
        i.ev4.as_mut().unwrap().rear_block[1] = false;
        for _ in 0..59 {
            assert_eq!(step(&mut policy, &mut i, State::Off), 0);
        }
        assert!((0..3).any(|_| step(&mut policy, &mut i, State::Off) == 2));
    }

    #[test]
    fn interrupted_automatic_move_keeps_only_the_cooldown_until_finish() {
        for pass in [0, 1, 2] {
            for state in [State::PreLaneChange, State::Starting, State::Finishing] {
                let (mut i, mut cfg, sides) = scene();
                cfg.ev4.keep_right_time = 20;
                cfg.ev4.cooldown = 45;
                cfg.ev4.return_after_pass = true;
                let mut policy = Policy::default();
                policy.pass = pass;
                policy.keep_right.active = pass == 0;
                if state != State::PreLaneChange {
                    policy.admitted(
                        Request {
                            side: if pass == 1 { 1 } else { 2 },
                            passing: true,
                        },
                        &i,
                    );
                }
                i.car.can_valid = false;
                for _ in 0..2 {
                    let r = policy.update(&i, &cfg, [&sides[0], &sides[1]], state, false, false);
                    assert_eq!(r.side, 0);
                    assert!(
                        !policy.keep_right.active && !policy.return_pending && policy.pass == 0
                    );
                    i.indicator.now += DT;
                }
                i.car.can_valid = true;
                policy.finished(true, true, &i, &cfg.ev4);
                assert!(!policy.return_pending);
                let started = state != State::PreLaneChange;
                assert_eq!(
                    policy.keep_right.cooldown(),
                    if pass == 0 && started { 30. } else { 0. }
                );
                assert_eq!(policy.cooldown, if pass != 0 && started { 45. } else { 0. });
                policy.keep_right.tick();
                let remaining = policy.keep_right.cooldown();
                policy.finished(true, true, &i, &cfg.ev4);
                assert_eq!(policy.keep_right.cooldown(), remaining);
            }
        }
    }

    #[test]
    fn countersteer_cancel_on_keep_right_preserves_long_cooldown_queued_and_executing() {
        for executing in [false, true] {
            let (mut i, mut cfg, sides) = scene();
            cfg.ev4.pass = false;
            cfg.ev4.keep_right_time = 90;
            i.ev4.as_mut().unwrap().lane = 1;
            let mut policy = Policy::default();
            let step = |policy: &mut Policy, i: &mut Input, state| {
                i.indicator.now += DT;
                policy.guard(i, [&sides[0], &sides[1]], state, 2, false, false, 0, true);
                policy.update(i, &cfg, [&sides[0], &sides[1]], state, false, false)
            };
            // Dwell 90 s + 3 s clear to arm keep_right.
            let mut armed = false;
            for _ in 0..1900 {
                if step(&mut policy, &mut i, State::Off).side == 2 {
                    armed = true;
                    break;
                }
            }
            assert!(armed);
            assert!(policy.keep_right.active);

            let state = if executing {
                State::Starting
            } else {
                State::PreLaneChange
            };
            i.car.steering_pressed = true;
            i.car.steering_torque = 2.0;
            let req = step(&mut policy, &mut i, state);
            assert_eq!(req.side, 0);
            policy.driver_cancel(i.indicator.now, false);
            if executing {
                policy.finished(false, false, &i, &cfg.ev4);
            }
            assert!(!policy.keep_right.active);
            assert_eq!(policy.auto_hold, 60.);
            assert_eq!(policy.keep_right.cooldown(), 90.);

            // After 60 s auto_hold expires, the remaining 30 s of the 90 s cooldown still blocks dwell.
            i.car.steering_pressed = false;
            i.car.steering_torque = 0.0;
            for _ in 0..1201 {
                assert_eq!(step(&mut policy, &mut i, State::Off).side, 0);
            }
            assert_eq!(policy.auto_hold, 0.);
            assert!(policy.keep_right.cooldown() > 29.0);
            assert!(!policy.keep_right.waiting());
        }
    }

    #[test]
    fn ev4_queued_countersteer_records_cancel_and_rearms_early_on_traffic_change() {
        // Left queued pass countersteer -> 60 s hold + traffic cancel record ->
        // after 10 s minimum hold, a new closing lead > range + 8 m re-arms early.
        let (mut i, cfg, sides) = scene();
        let mut policy = Policy::default();
        let mut frame = 0u64;
        let tick_ev4 = |policy: &mut Policy, i: &mut Input, frame: &mut u64, state, veto| {
            *frame += 1;
            let ns = 1_000_000_000 + *frame * 50_000_000;
            i.indicator.now = ns as f64 * 1e-9;
            i.ev4.as_mut().unwrap().md_mono_time = ns;
            policy.guard(i, [&sides[0], &sides[1]], state, 1, false, false, veto, true);
        };
        let r = i.ev4.as_mut().unwrap();
        r.id = 10;
        r.distance = 30.;
        r.relative = -1.;
        tick_ev4(&mut policy, &mut i, &mut frame, State::Off, 0);
        policy.pass = 1;
        policy.fast_triggered = true;
        i.car.steering_pressed = true;
        i.car.steering_torque = -2.0;
        let veto = policy.veto_auto_overtake(&i, &cfg.ev4, true);
        assert_eq!(veto, 1);
        assert_eq!(policy.pass, 0);
        assert!(!policy.fast_triggered());
        tick_ev4(&mut policy, &mut i, &mut frame, State::PreLaneChange, veto);
        assert_eq!(policy.auto_hold, 60.);

        // Release steering; hold for 10 s (200 frames) with a new distant closing lead.
        i.car.steering_pressed = false;
        i.car.steering_torque = 0.;
        {
            let r = i.ev4.as_mut().unwrap();
            r.id = 11;
            r.distance = 55.;
            r.relative = -1.;
        }
        // Before 10 s (199 frames -> auto_hold > 50.), early re-arm must stay blocked.
        for step in 0..199 {
            i.ev4.as_mut().unwrap().distance = 55. - step as f64 * 0.05;
            tick_ev4(&mut policy, &mut i, &mut frame, State::Off, 0);
            assert!(policy.auto_hold > 0., "step={step}");
        }
        // Once auto_hold reaches <= 50. (201 decays from 60.0), traffic change clears auto_hold early.
        for step in 199..201 {
            i.ev4.as_mut().unwrap().distance = 55. - step as f64 * 0.05;
            tick_ev4(&mut policy, &mut i, &mut frame, State::Off, 0);
        }
        assert_eq!(policy.auto_hold, 0.);

        // Right cancel early re-arm also clears keep_right.cooldown.
        let mut p_r = Policy::default();
        let (mut ir, mut cfgr, sides_r) = scene();
        cfgr.ev4.keep_right_time = 60;
        let mut fr = 0u64;
        let tick_r = |p: &mut Policy, i: &mut Input, fr: &mut u64, state, veto| {
            *fr += 1;
            let ns = 1_000_000_000 + *fr * 50_000_000;
            i.indicator.now = ns as f64 * 1e-9;
            i.ev4.as_mut().unwrap().md_mono_time = ns;
            p.guard(
                i,
                [&sides_r[0], &sides_r[1]],
                state,
                2,
                false,
                false,
                veto,
                true,
            );
        };
        ir.ev4.as_mut().unwrap().tracks[1].push(Track {
            distance: 8.0,
            relative: -2.0,
            path: -3.0,
            y: -3.0,
            radar: true,
            radar_track_id: 20,
            cut_in: false,
        });
        tick_r(&mut p_r, &mut ir, &mut fr, State::Off, 0);
        p_r.keep_right.active = true;
        p_r.keep_right.finish(cfgr.ev4.keep_right_time, true);
        assert_eq!(p_r.keep_right.cooldown(), 60.);
        tick_r(&mut p_r, &mut ir, &mut fr, State::PreLaneChange, 2);
        assert_eq!(p_r.auto_hold, 60.);
        // Pass right car (trend < -1 at d <= 5), observe OEM BSD, then clear.
        for k in 1..=25 {
            let tr = &mut ir.ev4.as_mut().unwrap().tracks[1][0];
            tr.distance = 8.0 - k as f64 * 0.15;
            tr.relative = -3.0;
            tick_r(&mut p_r, &mut ir, &mut fr, State::Off, 0);
        }
        ir.ev4.as_mut().unwrap().tracks[1].clear();
        ir.ev4.as_mut().unwrap().oem_blind[1] = true;
        tick_r(&mut p_r, &mut ir, &mut fr, State::Off, 0);
        ir.ev4.as_mut().unwrap().oem_blind[1] = false;
        // Finish the 10 s minimum cancel hold (201 decays since cancel).
        for _ in 0..176 {
            tick_r(&mut p_r, &mut ir, &mut fr, State::Off, 0);
        }
        assert_eq!(p_r.auto_hold, 0.);
        assert_eq!(p_r.keep_right.cooldown(), 0.);
    }

    #[test]
    fn ev4_traffic_left_margin_right_gap_and_cut_in_lane_risk_wire_through_policy() {
        let (mut i, _, sides) = scene();
        let mut p = Policy::default();
        // Cut-in track does not trigger executing lane_risk (which checks adjacent tracks only).
        i.ev4.as_mut().unwrap().tracks[0].push(Track {
            distance: 2.0,
            relative: -2.0,
            path: 3.0,
            y: 3.0,
            radar: true,
            radar_track_id: 50,
            cut_in: true,
        });
        assert!(!p.lane_risk(&i, &sides[0], 1));
        i.ev4.as_mut().unwrap().tracks[0].clear();

        // Newly seen right track (< 100 m) sets traffic.changed -> blocks EV4 return/keep_right.
        i.ev4.as_mut().unwrap().tracks[1].push(Track {
            distance: 90.,
            relative: 0.,
            path: -3.0,
            y: -3.0,
            radar: true,
            radar_track_id: 60,
            cut_in: false,
        });
        i.indicator.now = 1.0;
        i.ev4.as_mut().unwrap().md_mono_time = 1_000_000_000;
        p.guard(&i, [&sides[0], &sides[1]], State::Off, 0, false, false, 0, true);
        assert!(p.traffic.changed);
        assert!(!p.clear_side(
            &i,
            i.ev4.as_ref().unwrap(),
            &sides[1],
            1,
            Move::Overtake,
            true
        ));
        // Second consistent sample clears traffic.changed -> clear_side now accepts 90 m >= 79.75 m.
        i.indicator.now = 1.05;
        i.ev4.as_mut().unwrap().md_mono_time = 1_050_000_000;
        p.guard(&i, [&sides[0], &sides[1]], State::Off, 0, false, false, 0, true);
        assert!(!p.traffic.changed);
        assert!(p.clear_side(
            &i,
            i.ev4.as_ref().unwrap(),
            &sides[1],
            1,
            Move::Overtake,
            true
        ));
    }

    #[test]
    fn non_ev4_auto_overtake_slow_fast_return_echo_and_countersteer_cooldown() {
        let (mut i, mut cfg, mut sides) = scene();
        // Non-EV4 car without OEM lane-type metadata (raw 0) or TBT rear inputs (rear_available = false)
        // and with max_drop = 0 (cutoff disabled).
        cfg.ev4.max_drop = 0;
        cfg.ev4.return_after_pass = true;
        cfg.ev4.slow_time = 3;
        cfg.ev4.cooldown = 15;
        i.car.left_lane_line = 0;
        i.car.right_lane_line = 0;
        sides[0].update_line(0);
        sides[1].update_line(0);
        let r = i.ev4.as_mut().unwrap();
        r.rear_available = false;
        r.oem_blind = [true, true]; // non-EV4 clear_side ignores oem_blind
        r.set_speed = 30.;
        i.car.v_ego = 15.; // A 50% drop is allowed with the cutoff disabled.
        r.speed = 15.;
        r.distance = 40.;
        r.radar = false; // non-EV4 slow overtake works on vision-only lead

        let mut p = Policy::default();
        let mut req = Request::default();
        for _ in 0..65 {
            i.indicator.now += DT;
            req = p.update_non_ev4(
                &i,
                &cfg,
                [&sides[0], &sides[1]],
                State::Off,
                false,
                0,
                0,
                false,
                false,
                false,
            );
            if req.side != 0 {
                break;
            }
        }
        assert_eq!(req.side, 1);
        assert!(req.passing);
        assert!(!p.fast_triggered());

        // Admit and simulate same-side left lamp echo while executing Starting/Finishing.
        p.admitted(req, &i);
        i.indicator.now += DT;
        p.update_non_ev4(
            &i,
            &cfg,
            [&sides[0], &sides[1]],
            State::Starting,
            true,
            1,
            0,
            false,
            false,
            false,
        );
        assert_eq!(p.pass_direction(), 1);
        // Completing left pass arms return_pending.
        p.completed_lane_non_ev4(1);
        p.finished(true, true, &i, &cfg.ev4);
        assert!(p.return_pending);
        assert_eq!(p.pass_direction(), 0);

        // Wait 5 s + 3 s clear for right return even with far-rear track at -30 m (non-EV4 skips d < -25 check).
        i.ev4.as_mut().unwrap().tracks[1].push(Track {
            distance: -30.,
            relative: 6.,
            path: -3.0,
            y: -3.0,
            ..Track::default()
        });
        let mut returned = false;
        for _ in 0..105 {
            i.indicator.now += DT;
            let r_req = p.update_non_ev4(
                &i,
                &cfg,
                [&sides[0], &sides[1]],
                State::Off,
                false,
                0,
                0,
                false,
                false,
                false,
            );
            if r_req.side == 2 {
                returned = true;
                break;
            }
        }
        assert!(returned);
        assert_eq!(p.pass_direction(), 2);

        // Countersteer veto on queued right return clears pass and sets cooldown = cfg.cooldown.
        i.car.steering_pressed = true;
        i.car.steering_torque = 2.0;
        let veto = p.veto_auto_overtake(&i, &cfg.ev4, false);
        assert_eq!(veto, 2);
        assert_eq!(p.pass_direction(), 0);
        assert!(!p.return_pending);
        assert_eq!(p.cooldown, 15.);

        // Fast pre-emptive non-EV4 overtake sets fast_triggered() == true.
        let mut p_fast = Policy::default();
        i.car.steering_pressed = false;
        i.car.steering_torque = 0.;
        i.car.v_ego = 29.;
        {
            let r = i.ev4.as_mut().unwrap();
            r.controlled = true;
            r.set_speed = 31.;
            r.lead = true;
            r.radar = true;
            r.id = 77;
            r.distance = 60.;
            r.speed = 20.; // 11 m/s diff >= 7 kph
            r.accel = 0.;
            r.tracks[1].clear();
        }
        let mut fast_req = Request::default();
        for _ in 0..20 {
            i.indicator.now += DT;
            fast_req = p_fast.update_non_ev4(
                &i,
                &cfg,
                [&sides[0], &sides[1]],
                State::Off,
                false,
                0,
                0,
                false,
                false,
                false,
            );
            if fast_req.side != 0 {
                break;
            }
        }
        assert_eq!(fast_req.side, 1);
        assert!(p_fast.fast_triggered());
    }

    #[test]
    fn non_ev4_keep_right_lifecycle_skips_approach_preserves_dwell_and_cancel_cooldown() {
        let (mut i, mut cfg, mut sides) = scene();
        // Keep pass=true (with lead=false) so approach[1] is NOT cleared by update_non_ev4.
        cfg.ev4.pass = true;
        cfg.ev4.keep_right_time = 2;
        i.car.left_lane_line = 0;
        i.car.right_lane_line = 0;
        sides[0].update_line(0);
        sides[1].update_line(0);
        {
            let r = i.ev4.as_mut().unwrap();
            r.controlled = true;
            r.lead = false;
            r.lane = 1;
            r.count = 3;
            r.rear_available = false;
        }
        let mut p = Policy::default();
        // Inject an active approach hold on right: Overtake return & EV4 KeepRight block,
        // while non-EV4 KeepRight skips approach[1].
        p.approach[1].until = 9999.0;
        assert!(!p.clear_side(
            &i,
            i.ev4.as_ref().unwrap(),
            &sides[1],
            1,
            Move::Overtake,
            false
        ));
        assert!(p.clear_side(
            &i,
            i.ev4.as_ref().unwrap(),
            &sides[1],
            1,
            Move::KeepRight,
            false
        ));
        assert!(!p.clear_side(
            &i,
            i.ev4.as_ref().unwrap(),
            &sides[1],
            1,
            Move::KeepRight,
            true
        ));

        let mut armed = false;
        for _ in 0..115 {
            i.indicator.now += DT;
            let req = p.update_non_ev4(
                &i,
                &cfg,
                [&sides[0], &sides[1]],
                State::Off,
                false,
                0,
                0,
                false,
                false,
                false,
            );
            if req.side == 2 {
                armed = true;
                break;
            }
        }
        assert!(armed);
        assert!(p.keep_right_active());

        // Abort during PreLaneChange (right lane blocked): preserves dwell, drops active.
        i.car.right_blindspot = true;
        i.indicator.now += DT;
        let req = p.update_non_ev4(
            &i,
            &cfg,
            [&sides[0], &sides[1]],
            State::PreLaneChange,
            false,
            0,
            0,
            false,
            false,
            false,
        );
        assert_eq!(req.side, 0);
        assert!(!p.keep_right_active());
        assert!(p.keep_right.dwell() >= 2.0);

        // Clear right lane: re-arms in ~3 s clear without re-waiting dwell.
        i.car.right_blindspot = false;
        let mut rearmed = false;
        for _ in 0..65 {
            i.indicator.now += DT;
            let req = p.update_non_ev4(
                &i,
                &cfg,
                [&sides[0], &sides[1]],
                State::Off,
                false,
                0,
                0,
                false,
                false,
                false,
            );
            if req.side == 2 {
                rearmed = true;
                break;
            }
        }
        assert!(rearmed);

        // Same-side right lamp echo during Starting does not cancel keep_right.
        i.indicator.now += DT;
        p.update_non_ev4(
            &i,
            &cfg,
            [&sides[0], &sides[1]],
            State::Starting,
            true,
            2,
            0,
            false,
            false,
            false,
        );
        assert!(p.keep_right_active());

        // Countersteer cancels keep_right with >= 60 s cooldown.
        i.car.steering_pressed = true;
        i.car.steering_torque = 2.0;
        i.indicator.now += DT;
        p.update_non_ev4(
            &i,
            &cfg,
            [&sides[0], &sides[1]],
            State::Starting,
            false,
            0,
            0,
            false,
            false,
            false,
        );
        assert!(!p.keep_right_active());
        assert_eq!(p.keep_right.cooldown(), 60.);
    }

    #[test]
    fn pre_lane_distance_extends_prepare_and_exit_reservation_when_enabled() {
        assert_eq!(Settings::default().pre_lane_distance, 2000);
        let parsed: Settings = serde_json::from_str(r#"{"pre_lane":true}"#).unwrap();
        assert_eq!(parsed.pre_lane_distance, 2000);

        let mut cfg = Settings {
            pre_lane: true,
            pre_lane_distance: 3000,
            ..Settings::default()
        };
        assert_eq!(pre_lane_distance_m(&cfg, true), 3000.);
        assert_eq!(pre_lane_distance_m(&cfg, false), 0.);
        assert_eq!(window_for(1, pre_lane_distance_m(&cfg, true)), 3000.);
        assert_eq!(window_for(2, pre_lane_distance_m(&cfg, true)), 3500.);
        assert_eq!(window_for(3, pre_lane_distance_m(&cfg, true)), 3500.);
        assert_eq!(window_for(1, 0.), 2000.);

        cfg.pre_lane_distance = 0;
        assert_eq!(pre_lane_distance_m(&cfg, true), 0.);
        assert_eq!(window_for(1, pre_lane_distance_m(&cfg, true)), 2000.);
    }

    #[test]
    fn fresh_line_uses_boottime_when_present_and_falls_back_to_monotonic() {
        let mut i = Input::default();
        i.indicator.now = 50.0;
        i.indicator.boot = 0.0;
        i.car.lane_line_info_mono_time = 49_900_000_000;
        assert!(fresh_line(&i));

        // 2000 s suspend offset: monotonic stays at 50 s while boottime is 2050 s.
        i.indicator.boot = 2050.0;
        i.car.lane_line_info_mono_time = 2_049_800_000_000;
        assert!(fresh_line(&i));
        i.car.lane_line_info_mono_time = 2_049_500_000_000;
        assert!(!fresh_line(&i));
    }

    #[test]
    fn right_ramp_opening_detects_widening_diverge() {
        let mut model = crate::types::Model::default();
        model.road_edge_stds = [0.2, 0.3];
        model.lane_line_probs = [0.0, 0.9, 0.8, 0.1];
        model.lane_lines[2] = vec![1.8; 33];
        let mut edge = vec![3.8; 33];
        edge[7] = 1.8 + 2.0; // near = 2.0 in (1.6, 2.5)
        edge[14] = 1.8 + 2.9; // split = 2.9 in (2.5, far)
        edge[16] = 1.8 + 3.4; // far = 3.4 in [2.75, 5.0), far - near = 1.4 >= 0.8
        model.road_edges[1] = edge;
        assert!(Policy::right_ramp_opening(&model));

        // Parallel shoulder fails far - near >= 0.8.
        model.road_edges[1] = vec![1.8 + 2.0; 33];
        assert!(!Policy::right_ramp_opening(&model));
    }

    #[test]
    fn non_ev4_merge_left_fires_when_junction_assist_enabled_alone() {
        let (mut i, mut cfg, mut sides) = scene();
        cfg.ev4.pass = false;
        cfg.ev4.keep_right_time = 0;
        cfg.ev4.junction_assist = true;
        sides[0].lane_change_available = true;
        sides[0].lane_line_info_mod = 5;
        sides[1].lane_exist_count.counter = 0;
        sides[1].lane_change_available_geom = false;
        {
            let r = i.ev4.as_mut().unwrap();
            r.controlled = true;
            r.cruise = true;
            r.merge_from_left = true;
            r.junction_distance = 50.0;
        }
        let mut p = Policy::default();
        let mut fired = false;
        for step in 0..25 {
            i.indicator.now = 10.0 + step as f64 * DT;
            let req = p.update_non_ev4(
                &i,
                &cfg,
                [&sides[0], &sides[1]],
                State::Off,
                false,
                0,
                0,
                false,
                false,
                false,
            );
            if req.side == 1 {
                fired = true;
                break;
            }
        }
        assert!(fired);
    }

    #[test]
    fn ev4_highway_right_dashed_ready_uses_navi_interior_lane_for_dusk_20_25() {
        let cases = [
            (4, 5, true, 0, 20, true),
            (3, 5, true, 0, 25, true),
            (1, 2, true, 0, 20, true),
            (5, 5, true, 0, 20, false),
            (5, 5, true, 0, 25, false),
            (0, 0, true, 0, 20, false),
            (4, 5, true, 123, 20, false),
            (4, 5, false, 0, 20, false),
        ];
        for (lane, count, controlled, opening, raw, expected) in cases {
            let (mut i, mut cfg, mut sides) = scene();
            cfg.ev4.pre_lane = true;
            i.navigation.atc_type = "fork right".into();
            i.navigation.x_turn_info = 4;
            i.navigation.x_dist_to_turn = 130.0;
            i.car.right_lane_line = raw;
            sides[1].lane_line_info_raw = raw;
            sides[1].lane_change_available = true;
            {
                let r = i.ev4.as_mut().unwrap();
                r.controlled = controlled;
                r.lane = lane;
                r.count = count;
                r.rear_available = true;
                r.guidance.opening_mono_time = opening;
            }
            let mut p = Policy::default();
            for step in 0..6 {
                i.indicator.now = 10.0 + step as f64 * DT;
                i.car.lane_line_info_mono_time = ((i.indicator.now - 0.01) * 1e9) as u64;
                p.update(
                    &i,
                    &cfg,
                    [&sides[0], &sides[1]],
                    State::PreLaneChange,
                    false,
                    false,
                );
            }
            assert_eq!(
                p.dashed_ready(2),
                expected,
                "lane={lane}/{count} controlled={controlled} opening={opening} raw={raw}"
            );
        }
    }

    #[test]
    fn sensor_edge_lane_suppresses_ev4_freeway_preparation() {
        let (mut i, cfg, mut sides) = scene();
        i.navigation.atc_type = "fork right prepare".into();
        i.navigation.x_turn_info = 4;
        i.navigation.x_dist_to_turn = 800.;
        i.model.road_edges[0] = vec![-8.8; 33];
        i.model.road_edges[1] = vec![1.8; 33];
        i.car.left_lane_line = 10;
        i.car.right_lane_line = 11;
        sides[0].lane_available = true;
        sides[1].lane_available = false;
        // Even if geometry briefly flags right open, confident sensor 3/3 must block preparation.
        sides[1].lane_change_available_geom = true;
        let r = i.ev4.as_mut().unwrap();
        r.lane = 0;
        r.count = 0;
        r.guidance.mapped = 3;
        let mut policy = Policy::default();
        let req = policy.update(&i, &cfg, [&sides[0], &sides[1]], State::Off, false, false);
        assert_eq!(policy.lane_position().0, 3);
        assert_eq!(policy.lane_position().1, 3);
        assert!(policy.lane_position().2 >= 65);
        assert_eq!(req.side, 0);
        assert_eq!(policy.prepare_direction, 0);
    }
}
