use crate::{
    indicator::{
        boundary::BoundaryIndicator,
        lane::{manual_boundary, MANUAL_INDICATOR_MIN_SPEED},
        observer::{ModelIndicator, ObserverInput},
    },
    lever::{
        lever_maneuver, DriverPress, LaneCrossing, LeverChoice, LeverForcedTurn, LeverRequestWait,
        LEVER_REQUEST_WAIT_S, STALK_QUEUE_GUARD_S,
    },
    side::SideState,
    types::{
        maximum, minimum, Config, IndicatorConfig, Input, InvalidModel, Maneuver, Navigation,
        State, DT, MIN_SPEED,
    },
};
use serde::Serialize;

const CITY_LANE_BOUNDARY_FRAMES: u8 = 4;

/// Output only. Never use the displayed reason for steering or lamp admission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WaitReason {
    None,
    Steering,
    Blindspot,
    Rear,
    Front,
    Side,
    Lane,
    Line,
    Dashed,
    Delay,
    Crossing,
    Route,
    Lever,
    Signal,
    DriverSignal,
    Inputs,
    Restricted,
    Clearance,
}

#[derive(Serialize)]
pub struct DesireHelper {
    #[serde(skip)]
    lane_colors: Option<[Option<&'static str>; 2]>,
    #[serde(skip)]
    yellow_seen: [Option<f64>; 2],
    #[serde(skip)]
    city_boundary_frames: [u8; 2],
    #[serde(skip)]
    city_boundary_time: Option<f64>,
    #[serde(skip)]
    pub city_no_line_frames: u8,
    #[serde(skip)]
    pub city_recovery: [u8; 2],
    #[serde(skip)]
    pub ev4_cancel_reason: u8,
    #[serde(skip)]
    pub ev4_change_end: u8,
    #[serde(skip)]
    pub ev4_manual_bsd_start: bool,
    #[serde(skip)]
    atc_crossing: crate::ev4::route::AtcCrossing,
    #[serde(skip)]
    ev4_lamp: crate::ev4::turn_signal::TurnSignal,
    #[serde(skip)]
    ev4: crate::ev4::Policy,
    // The camera/map display may withhold the count. Never feed it into ATC.
    #[serde(skip)]
    display_position: crate::ev4::lane::Position,
    #[serde(skip)]
    pub ev4_enabled: bool,
    #[serde(skip)]
    pub native_city_signal: bool,
    #[serde(skip)]
    has_rear_bsm: bool,
    #[serde(skip)]
    require_live_bsm: bool,
    pub frame: u64,
    pub lane_change_state: State,
    pub lane_change_direction: u8,
    /// Selected side for wait alerts only. Do not use for steering or lamp requests.
    #[serde(skip)]
    pub lane_change_alert_direction: u8,
    #[serde(skip)]
    pub lane_change_wait_reason: WaitReason,
    /// This frame's lane change waited on NooLaneLineGuard.
    pub noo_line_blocked: bool,
    pub lane_change_timer: f64,
    pub lane_change_ll_prob: f64,
    pub lane_change_delay: f64,
    pub maneuver_type: Maneuver,
    pub desire: u8,
    pub turn_direction: u8,
    pub enable_turn_desires: bool,
    pub turn_desire_state: bool,
    pub desire_disable_count: u32,
    pub turn_disable_count: u32,
    pub left: SideState,
    pub right: SideState,
    pub blinker_ignore: bool,
    pub driver_blinker_state: u8,
    pub carrot_blinker_state: u8,
    pub carrot_lane_change_count: u32,
    pub carrot_cmd_index_last: i64,
    pub atc_type: String,
    pub atc_active: u8,
    pub auto_lane_change_enable: bool,
    pub next_lane_change: bool,
    #[serde(skip)]
    atc_repeat_crossed: bool,
    #[serde(skip)]
    atc_pre_lane_move: bool,
    #[serde(skip)]
    atc_dashed_count: u32,
    #[serde(skip)]
    atc_dashed_time: f64,
    pub keep_pulse_timer: f64,
    pub config: Config,
    pub prev_desire_enabled: bool,
    pub desire_log: String,
    pub lane_change_available_left: bool,
    pub lane_change_available_right: bool,
    #[serde(skip)]
    stalk_counts: Option<[u8; 2]>,
    #[serde(skip)]
    queued_lane_change: u8,
    #[serde(skip)]
    double_tap_side: u8,
    #[serde(skip)]
    queued_from_double: bool,
    #[serde(skip)]
    last_press_side: u8,
    #[serde(skip)]
    last_press_frame: Option<u64>,
    /// modelV2.meta.laneChangeDouble: double one-touch queued a second lane change.
    #[serde(skip)]
    pub lane_change_double: bool,
    /// modelV2.meta.autoOvertakeDirection: left (1) for pass, right (2) for return.
    #[serde(skip)]
    pub auto_overtake_direction: u8,
    /// modelV2.meta.keepRightLaneChange: timed lane 1 to lane 2 return, latched at start.
    #[serde(skip)]
    pub keep_right_lane_change: bool,
    /// modelV2.meta.cityLaneSignalRequestMonoTime: active stock-navigation pre-signal attempt.
    #[serde(skip)]
    pub city_lane_signal_request_ns: u64,
    #[serde(skip)]
    finishing_timer: f64,
    #[serde(skip)]
    lane_change_busy_time: f64,
    #[serde(skip)]
    atc_pre_lane_cancel_time: f64,
    #[serde(skip)]
    queued_wait: f64,
    #[serde(skip)]
    lever_wait: LeverRequestWait,
    #[serde(skip)]
    driver_press: DriverPress,
    /// The lamp mask in force comes from a source that does not move the lever.
    #[serde(skip)]
    own_lamp_solo: bool,
    /// This frame's driver lamp is visible only through `driver_press`.
    #[serde(skip)]
    press_unmasked: bool,
    #[serde(skip)]
    lever_forced_turn: LeverForcedTurn,
    #[serde(skip)]
    crossing: LaneCrossing,
    /// modelV2.meta.laneChangeBlinkerHold
    #[serde(skip)]
    pub blinker_hold_direction: u8,
    /// modelV2.meta.leverTurn: the turn desire comes from a latched lever.
    #[serde(skip)]
    pub lever_turn: bool,
    /// Physical-indicator observers (carrot `boundary_indicator_supported`:
    /// any non-passive car, or a Kick car).
    #[serde(skip)]
    pub indicator_supported: bool,
    /// carrot `kick_supported`: the panda may kick the lamp itself
    /// (HyundaiSafetyFlags.CANFD_BLINKER_KICK); the lamp is then read through
    /// the verified lever while it is masked.
    #[serde(skip)]
    pub kick_supported: bool,
    #[serde(skip)]
    pub indicator_config: IndicatorConfig,
    #[serde(skip)]
    pub boundary_indicator: BoundaryIndicator,
    #[serde(skip)]
    pub model_indicator: ModelIndicator,
    #[serde(skip)]
    pub indicator_journal_time: f64,
    /// modelV2.meta.autoTurnSignal: an ATC-originated maneuver.
    #[serde(skip)]
    pub auto_turn_signal: u8,
    #[serde(skip)]
    pub auto_turn_signal_lane_change: bool,
    #[serde(skip)]
    lane_echo: crate::indicator::echo::LaneEcho,
    /// carrot 1aebc9dc4: latched at a maneuver start the ATC itself began;
    /// for its audio only, never steering or lamp admission.
    #[serde(skip)]
    pub atc_lane_change: bool,
    /// carrot bd6e53745/40d6e529a: an admitted native TBT lane permission and
    /// a fresh accepted remote tap, from the ownership journal.
    #[serde(skip)]
    tbt_lane_signal: bool,
    #[serde(skip)]
    bluetooth_lane_signal: u8,
    /// The driver blinker this frame came from the TBT permission.
    #[serde(skip)]
    tbt_lane_input: bool,
    /// Tesla automatic turn signals (carrot `tesla_auto_signals`).
    #[serde(skip)]
    pub tesla: Tesla,
    /// Voice lane-change intent (carrot `AssistantLane`).
    #[serde(skip)]
    pub assistant: crate::indicator::assistant::AssistantLane,
    /// Echo-check retention for countersteer-vetoed auto overtake/return pulses.
    #[serde(skip)]
    waiting_driver_request: bool,
    vetoed_pulse_side: u8,
    #[serde(skip)]
    vetoed_pulse_frames: u32,
    /// Centerline wrong-way return guard (yellow line on right -> return right when safe).
    #[serde(skip)]
    centerline_wrong_way_timer: f64,
    #[serde(skip)]
    pub centerline_return_active: bool,
    #[serde(skip)]
    centerline_guard_cooldown: f64,
}

/// The Tesla automatic-signal state of carrot's DesireHelper.
#[derive(Clone, Debug, Default)]
pub struct Tesla {
    pub enabled: bool,
    /// modelV2.meta.autoTurnSignalDirection / RequestId.
    pub signal_direction: u8,
    pub signal_request_id: u64,
    counter: u64,
    lane_completed: bool,
    lane_direction: u8,
    app_direction: u8,
    app_wait: f64,
    app_deadline: f64,
    atc_type: String,
    driver_counts: Option<[u8; 2]>,
    manual_direction: u8,
    manual_grace: f64,
    journey: crate::indicator::tesla_turn::TeslaTurnJourney,
}

impl Default for DesireHelper {
    fn default() -> Self {
        Self {
            frame: 0,
            lane_change_state: State::Off,
            lane_change_direction: 0,
            lane_change_alert_direction: 0,
            lane_change_wait_reason: WaitReason::None,
            noo_line_blocked: false,
            lane_change_timer: 0.0,
            lane_change_ll_prob: 1.0,
            lane_change_delay: 0.0,
            maneuver_type: Maneuver::None,
            desire: 0,
            turn_direction: 0,
            enable_turn_desires: true,
            turn_desire_state: false,
            desire_disable_count: 0,
            turn_disable_count: 0,
            left: SideState::new("left"),
            right: SideState::new("right"),
            blinker_ignore: false,
            driver_blinker_state: 0,
            carrot_blinker_state: 0,
            carrot_lane_change_count: 0,
            carrot_cmd_index_last: 0,
            atc_type: String::new(),
            atc_active: 0,
            lane_colors: None,
            yellow_seen: [None; 2],
            city_boundary_frames: [0; 2],
            city_boundary_time: None,
            city_no_line_frames: 0,
            city_recovery: [0; 2],
            ev4_cancel_reason: 0,
            ev4_change_end: 0,
            ev4_manual_bsd_start: false,
            atc_crossing: Default::default(),
            ev4_lamp: Default::default(),
            ev4: Default::default(),
            display_position: Default::default(),
            ev4_enabled: false,
            native_city_signal: false,
            has_rear_bsm: false,
            require_live_bsm: false,
            auto_lane_change_enable: false,
            next_lane_change: false,
            atc_repeat_crossed: false,
            atc_pre_lane_move: false,
            atc_dashed_count: 0,
            atc_dashed_time: 0.0,
            keep_pulse_timer: 0.0,
            config: Config::default(),
            prev_desire_enabled: false,
            desire_log: String::new(),
            lane_change_available_left: false,
            lane_change_available_right: false,
            stalk_counts: None,
            queued_lane_change: 0,
            double_tap_side: 0,
            queued_from_double: false,
            last_press_side: 0,
            last_press_frame: None,
            lane_change_double: false,
            auto_overtake_direction: 0,
            keep_right_lane_change: false,
            city_lane_signal_request_ns: 0,
            finishing_timer: 0.0,
            lane_change_busy_time: -1e9,
            atc_pre_lane_cancel_time: -1e9,
            queued_wait: 0.0,
            lever_wait: LeverRequestWait::default(),
            driver_press: DriverPress::default(),
            own_lamp_solo: false,
            press_unmasked: false,
            lever_forced_turn: LeverForcedTurn::default(),
            crossing: LaneCrossing::default(),
            blinker_hold_direction: 0,
            lever_turn: false,
            indicator_supported: false,
            kick_supported: false,
            indicator_config: IndicatorConfig::default(),
            boundary_indicator: BoundaryIndicator::new(
                None,
                manual_boundary,
                MANUAL_INDICATOR_MIN_SPEED,
            ),
            model_indicator: ModelIndicator::default(),
            indicator_journal_time: 0.,
            auto_turn_signal: 0,
            auto_turn_signal_lane_change: false,
            lane_echo: Default::default(),
            atc_lane_change: false,
            tbt_lane_signal: false,
            bluetooth_lane_signal: 0,
            tbt_lane_input: false,
            tesla: Tesla::default(),
            assistant: crate::indicator::assistant::AssistantLane::default(),
            waiting_driver_request: false,
            vetoed_pulse_side: 0,
            vetoed_pulse_frames: 0,
            centerline_wrong_way_timer: 0.0,
            centerline_return_active: false,
            centerline_guard_cooldown: 0.0,
        }
    }
}

impl DesireHelper {
    pub fn ev4_pass_diagnostic(&self) -> u8 {
        if self.ev4_enabled { self.ev4.pass_diagnostic } else { 0 }
    }
    pub fn ev4_cooldown(&self) -> f64 {
        self.ev4.cooldown
    }
    pub fn ev4_return_pending(&self) -> bool {
        self.ev4.return_pending
    }
    pub fn ev4_return_progress(&self) -> (u8, f32, f32) {
        self.ev4.return_progress
    }
    pub fn lane_crossed(&self) -> bool {
        self.crossing.since >= 0.
    }
    pub fn remote_lane(&self) -> u8 {
        self.bluetooth_lane_signal
    }
    pub fn ev4_prepare_direction(&self) -> u8 {
        self.ev4.prepare_direction
    }
    pub fn display_lane_position(&self) -> (u8, u8, bool, u8) {
        let p = &self.display_position;
        (p.lane, p.count, p.sensor, p.confidence)
    }

    pub fn ev4_lane_position(&self) -> (u8, u8, u8) {
        self.ev4.lane_position()
    }
    /// The desire fed to the driving model (identical to `desire`, matching `origin/main`).
    pub fn model_desire(&self) -> u8 {
        self.desire
    }

    /// carrot's `DesireHelper(boundary_indicator_supported=...)`; `journal`
    /// is `boundary-indicator.json` as `(time, direction, mask)`.
    pub fn new(supported: bool, journal: Option<(f64, i64, Option<i64>)>) -> Self {
        Self {
            indicator_supported: supported,
            boundary_indicator: BoundaryIndicator::new(
                journal.filter(|_| supported),
                manual_boundary,
                MANUAL_INDICATOR_MIN_SPEED,
            ),
            ..Self::default()
        }
    }

    /// carrot `DesireHelper(kick_supported=...)`: also runs the observers.
    pub fn with_kick(mut self, kick: bool) -> Self {
        self.kick_supported = kick;
        self
    }

    /// carrot `DesireHelper(tesla_auto_signals=...)`; `counter_ns` seeds the
    /// request id as `time.monotonic_ns()` does.
    /// carrot `AssistantLane(fingerprint=..., native_signal=...)`.
    pub fn with_assistant(mut self, fingerprint: &str, native_signal: bool) -> Self {
        self.assistant = crate::indicator::assistant::AssistantLane::new(
            crate::indicator::assistant::ROOT,
            fingerprint,
            native_signal,
        );
        self
    }

    pub fn with_oem_bsm(mut self, installed: bool, require_live: bool) -> Self {
        self.has_rear_bsm = installed;
        self.require_live_bsm = require_live;
        self
    }

    pub fn with_ev4(self, enabled: bool) -> Self {
        self.with_lane_support(enabled, enabled)
    }

    pub fn with_lane_support(mut self, enabled: bool, native_city_signal: bool) -> Self {
        self.ev4_enabled = enabled;
        self.native_city_signal = enabled && native_city_signal;
        self
    }

    pub fn with_tesla(mut self, enabled: bool, counter_ns: u64) -> Self {
        self.tesla.enabled = enabled;
        self.tesla.counter = counter_ns;
        self
    }

    /// carrot `_update_driver_blinker` Tesla branch: the stalk, not the lamp.
    /// `lamp` is the masked lamp, `driver_lamps` the lamp compared with the
    /// lever (the raw lamp on a Kick car, carrot 6393f9518).
    fn tesla_driver(
        &mut self,
        car: &crate::types::Car,
        lamp: u8,
        driver_lamps: u8,
        valid: bool,
    ) -> u8 {
        let t = &mut self.tesla;
        let driver = car.turn_signal_driver_direction;
        let counts = car.stalk_counts;
        let last = t.driver_counts.replace(counts);
        let (left, right) = last.map_or((false, false), |l| (counts[0] != l[0], counts[1] != l[1]));
        let press = if left != right {
            if left {
                1
            } else {
                2
            }
        } else {
            0
        };
        if driver_lamps == 3 {
            t.manual_direction = 0;
            t.manual_grace = 0.;
            lamp
        } else if !valid || !car.turn_signal_driver_valid {
            t.manual_direction = 0;
            t.manual_grace = 0.;
            0
        } else if matches!(driver, 1 | 2) || press != 0 {
            t.manual_direction = if driver != 0 { driver } else { press };
            t.manual_grace = 1.;
            t.manual_direction
        } else if driver_lamps == t.manual_direction && driver_lamps != 0 {
            t.manual_grace = 0.5;
            t.manual_direction
        } else if lamp != 3 && t.manual_grace > DT {
            t.manual_grace -= DT;
            0
        } else {
            t.manual_direction = 0;
            t.manual_grace = 0.;
            0
        }
    }

    /// carrot `_update_auto_app_request`.
    fn tesla_app_request(
        &mut self,
        input: &Input,
        remote: Option<&str>,
        driver: u8,
        stalk_press: u8,
    ) {
        let (car, nav) = (&input.car, &input.navigation);
        let new_command =
            nav.command_index != self.carrot_cmd_index_last && nav.command == "LANECHANGE";
        if new_command {
            // Consume even rejected commands: recovery must never replay an old action.
            self.carrot_cmd_index_last = nav.command_index;
        }
        let requested = match remote {
            Some("laneLeft") => 1,
            Some("laneRight") => 2,
            _ if new_command && nav.argument == "LEFT" => 1,
            _ if new_command && nav.argument == "RIGHT" => 2,
            _ => 0,
        };
        let waiting = matches!(self.lane_change_state, State::Off | State::PreLaneChange);
        let now = input.indicator.boot;
        let permitted = input.lateral_active
            && car.can_valid
            && !car.trailer_connected
            && !car.vehicle_sensors_invalid
            && car.drive
            && car.turn_signal_driver_valid
            && driver == 0
            && stalk_press == 0
            && self.tesla.manual_direction == 0
            && !(car.left_blinker && car.right_blinker)
            && (!waiting || car.v_ego >= MIN_SPEED)
            && self.desire_disable_count == 0;
        if self.tesla.app_direction != 0 && waiting {
            self.tesla.app_wait += DT;
        }
        let expired = waiting
            && self.tesla.app_direction != 0
            && (self.tesla.app_wait >= 10. || now >= self.tesla.app_deadline);
        if !permitted || expired {
            if self.tesla.app_direction != 0 && driver == 0 {
                self.lane_change_state = State::Off;
                self.lane_change_direction = 0;
            }
            self.tesla.app_direction = 0;
        }
        if requested != 0
            && permitted
            && self.tesla.app_direction == 0
            && self.lane_change_state == State::Off
            && self.tesla.signal_request_id == 0
        {
            self.tesla.app_direction = requested;
            self.tesla.app_wait = 0.;
            self.tesla.app_deadline = now + 10.;
        }
    }

    /// carrot `_update_auto_signal`.
    fn tesla_auto_signal(
        &mut self,
        input: &Input,
        atc_enabled: bool,
        atc: u8,
        driver: u8,
        previous: State,
    ) {
        let car = &input.car;
        let nav = &input.navigation;
        if self.atc_type != self.tesla.atc_type {
            self.tesla.lane_completed = false;
        }
        self.tesla.atc_type.clone_from(&self.atc_type);
        if previous == State::Finishing && self.lane_change_state != previous {
            self.tesla.lane_completed = true;
        }
        if self.lane_change_state == State::Starting && previous != self.lane_change_state {
            self.tesla.lane_completed = false;
        }
        if (self.carrot_lane_change_count > 0 || self.tesla.app_direction != 0)
            && previous == State::Off
            && self.lane_change_state == State::PreLaneChange
        {
            self.tesla.lane_completed = false;
        }
        let common = !car.cruise_cancel_state
            && car.can_valid
            && !car.trailer_connected
            && !car.vehicle_sensors_invalid
            && car.drive
            && car.turn_signal_driver_valid
            && driver == 0
            && self.tesla.manual_direction == 0
            && !(car.left_blinker && car.right_blinker)
            && self.desire_disable_count == 0;
        let stopped_hold = self.tesla.journey.direction != 0
            && input.indicator.turn_hold_allowed
            && car.standstill
            && car.v_ego.is_finite()
            && car.v_ego.abs() < 0.1
            && self.tesla.signal_request_id != 0
            && car.auto_turn_signal_ready_request_id == self.tesla.signal_request_id;
        let turn_desire = if atc_enabled {
            match self.desire {
                1 => 1,
                2 => 2,
                _ => 0,
            }
        } else {
            0
        };
        let mut direction = self
            .tesla
            .journey
            .update(crate::indicator::tesla_turn::JourneyInput {
                now: input.indicator.now,
                car,
                pose: input.indicator.turn_pose,
                nav: &self.atc_type,
                distance: Some(nav.x_dist_to_turn),
                desire: turn_desire,
                permitted: !nav.atc_blocked
                    && common
                    && (input.lateral_active || stopped_hold),
                lateral_active: input.lateral_active,
            });
        let permitted = common
            && input.lateral_active
            && (!nav.atc_blocked
                || self.tesla.app_direction != 0
                || self.carrot_lane_change_count != 0);
        if !permitted || self.lane_change_state == State::Off || self.tesla.lane_completed {
            if !permitted && self.tesla.lane_direction != 0 {
                self.tesla.lane_completed = true;
            }
            self.tesla.lane_direction = 0;
        } else if atc_enabled
            && self.tesla.lane_direction == 0
            && (self.lane_change_state == State::PreLaneChange || previous == State::PreLaneChange)
        {
            // The FSM owns the maneuver, including a bounded App wait.
            self.tesla.lane_direction = if atc == 1 { 1 } else { 2 };
        }
        if permitted && direction == 0 && !self.tesla.journey.consumed {
            if self.tesla.lane_direction != 0 {
                direction = self.tesla.lane_direction;
            } else if !self.tesla.lane_completed
                && self.atc_active != 2
                && !self.blinker_ignore
                && matches!(self.atc_type.as_str(), "atc left" | "atc right")
                && matches!(nav.x_turn_info, 1 | 2)
                && 0. < nav.x_dist_to_turn
                && nav.x_dist_to_turn <= (car.v_ego * 8. + 20.).max(40.).min(250.)
            {
                direction = if nav.x_turn_info == 1 { 1 } else { 2 };
            }
        }
        if direction != 0 && direction != self.tesla.signal_direction {
            self.tesla.counter += 1;
        }
        self.tesla.signal_direction = direction;
        self.tesla.signal_request_id = if direction != 0 {
            self.tesla.counter
        } else {
            0
        };
    }

    fn update_indicators(&mut self, input: &Input) {
        let indicator = &input.indicator;
        if self.indicator_supported && (self.frame == 1 || self.frame.is_multiple_of(20)) {
            if let Some(config) = indicator.config {
                self.indicator_config = config;
            }
        }
        let kick = self.kick_supported && self.indicator_config.kick;
        let lane_kick = kick && indicator.valid && !indicator.car_state_stale;
        self.tbt_lane_signal =
            lane_kick && self.indicator_config.auto_blinker_mode2 && indicator.tbt_lane_request;
        self.bluetooth_lane_signal = if lane_kick {
            indicator.bluetooth_lane
        } else {
            0
        };
        if self.indicator_supported {
            // Restores masks after a restart and acknowledges low-speed TBT
            // ownership. Read every frame: a lamp the comma lights itself shows
            // up ~40 ms after it is journalled, and read once a second it was
            // taken as the driver's lever (route 00000ccf, 202 s: the turn-lane
            // request below 30 km/h was cancelled 0.1 s after it began).
            if let Some((stamp, direction)) = indicator.journal {
                let now = indicator.now;
                if stamp.is_finite()
                    && self.indicator_journal_time < stamp
                    && stamp <= now
                    && now - stamp < 20.
                    && matches!(direction, 1..=3)
                {
                    self.boundary_indicator.own(now, direction as u8);
                    self.own_lamp_solo = indicator.journal_solo;
                    self.indicator_journal_time = stamp;
                }
            }
        }
        if self.indicator_supported {
            let now = indicator.now;
            // Reset parking evidence while CANCEL is latched; keep lamp
            // isolation so an OEM one-touch tail cannot become steering.
            let busy = input.car.cruise_cancel_state
                || matches!(self.lane_change_state, State::Starting | State::Finishing);
            let config = self.indicator_config;
            self.boundary_indicator.update(
                now,
                &input.car,
                &input.model,
                config.boundary,
                indicator.valid,
                busy,
            );
            if self
                .model_indicator
                .active
                .as_ref()
                .is_some_and(|a| a.source() == "manual")
                && !config.boundary
            {
                self.model_indicator.active = None;
            }
            let manual_edge = self.boundary_indicator.request_direction;
            self.model_indicator.update(
                ObserverInput {
                    now,
                    car: &input.car,
                    model: &input.model,
                    valid: indicator.valid,
                    lateral_active: input.lateral_active,
                    desire_enabled: config.model_desire,
                    path_enabled: config.model_path,
                    busy,
                    manual_edge,
                    command_curvature: indicator.curvature,
                    feedback: indicator.feedback.as_ref(),
                    manual_turn_enabled: config.manual_turn,
                    yaw_rate: indicator.yaw_rate,
                    manual_minimum: config.manual_minimum,
                },
                &mut self.boundary_indicator,
            );
        } else if self.boundary_indicator.blocked != 0 || !self.boundary_indicator.initialized {
            // Expire a voice-owned lamp mask without PE-only geometry observation.
            self.boundary_indicator.update(
                indicator.now,
                &input.car,
                &input.model,
                false,
                indicator.assistant_valid,
                false,
            );
        }
    }

    /// `indicatorPrepareDirection/Source`: display only, never actuation.
    pub fn indicator_preparation(&self) -> (u8, &'static str) {
        if self.model_indicator.active.is_some() {
            return (0, "");
        }
        let config = self.indicator_config;
        let mut preparation = self.model_indicator.candidate.filter(|(_, source)| {
            if *source == "model_path" {
                config.model_path
            } else {
                config.model_desire
            }
        });
        if config.boundary {
            if let Some(episode) = &self.boundary_indicator.episode {
                preparation = Some((episode.direction, "manual"));
            }
        }
        if config.manual_turn {
            if let Some(candidate) = self.model_indicator.manual_turn.candidate {
                preparation = Some(candidate);
            }
        }
        preparation.unwrap_or((0, ""))
    }
    /// Side of a lever press since the last update. The lamp cannot show a press while
    /// already flashing; the counters can, and never miss a press between updates.
    /// A lever press that can only be the driver's: no comma lamp is being
    /// masked, or the masked one was lit without moving the lever. Read before
    /// `stalk_press`, which consumes the count. Kick and Tesla cars have their
    /// own verified lever.
    fn driver_lever_press(&self, car: &crate::types::Car) -> u8 {
        let trusted = !self.tesla.enabled
            && !self.kick_supported
            && car.can_valid
            && self.assistant.signal_id().is_empty()
            && (self.boundary_indicator.blocked == 0 || self.own_lamp_solo);
        let Some(last) = self.stalk_counts.filter(|_| trusted) else {
            return 0;
        };
        match (
            car.stalk_counts[0] != last[0],
            car.stalk_counts[1] != last[1],
        ) {
            (true, false) => 1,
            (false, true) => 2,
            _ => 0,
        }
    }

    fn stalk_press(&mut self, car: &crate::types::Car, valid: bool) -> u8 {
        let counts = car.stalk_counts;
        let Some(last) = self.stalk_counts.replace(counts) else {
            return 0;
        };
        if self.tesla.enabled || (self.kick_supported && self.boundary_indicator.blocked != 0) {
            let (left, right) = (counts[0] != last[0], counts[1] != last[1]);
            if (car.left_blinker && car.right_blinker)
                || !valid
                || !car.turn_signal_driver_valid
                || left == right
            {
                return 0;
            }
            let direction = if left { 1 } else { 2 };
            let driver = car.turn_signal_driver_direction;
            return if driver == 0 || driver == direction {
                direction
            } else {
                0
            };
        }
        if counts[0] != last[0] {
            1
        } else if counts[1] != last[1] {
            2
        } else {
            0
        }
    }

    fn update_centerline_return_guard(
        &mut self,
        input: &Input,
        below_speed: bool,
        trailer: bool,
        driver_enabled: bool,
        stalk_press: u8,
        remote: Option<&str>,
    ) {
        self.centerline_guard_cooldown = maximum(0.0, self.centerline_guard_cooldown - DT);
        if !self.config.ev4.centerline_return_guard
            || driver_enabled
            || stalk_press != 0
            || !input.lateral_active
            || trailer
            || below_speed
            || remote.is_some()
            || self.turn_desire_state
            || !matches!(
                input.navigation.atc_type.as_str(),
                "" | "none" | "none prepare" | "straight" | "straight prepare"
            )
        {
            self.centerline_wrong_way_timer = 0.0;
            self.centerline_return_active = false;
            return;
        }
        let left_yellow = input.car.left_lane_line.div_euclid(10) == 2;
        let right_yellow = input.car.right_lane_line.div_euclid(10) == 2;
        if self.lane_change_state != State::Off {
            if !right_yellow {
                self.centerline_return_active = false;
            }
            return;
        }
        self.centerline_return_active = false;
        if right_yellow && !left_yellow {
            self.centerline_wrong_way_timer += DT;
        } else {
            self.centerline_wrong_way_timer = 0.0;
        }
        let right_clear = !self.right.side_object_detected
            && self.right.bsd_hold_counter == 0
            && !input.car.right_blindspot
            && self.right.lane_width >= 2.2;
        if self.centerline_wrong_way_timer >= 1.5
            && self.centerline_guard_cooldown <= 0.0
            && self.carrot_lane_change_count == 0
            && right_clear
        {
            self.carrot_lane_change_count = (0.2 / DT) as u32;
            self.carrot_blinker_state = 2;
            self.centerline_wrong_way_timer = 0.0;
            self.centerline_return_active = true;
            self.centerline_guard_cooldown = 10.0;
        }
    }

    fn freeway_pre_lane_direction(&self, input: &Input, enabled: bool, max_distance: f64) -> u8 {
        if !enabled || !input.lateral_active || max_distance <= 0.0 {
            return 0;
        }
        let Some(r) = &input.ev4 else {
            return 0;
        };
        if !r.controlled {
            return 0;
        }
        let atc_type = input.navigation.atc_type.as_str();
        if atc_type.ends_with(" canceled") {
            return 0;
        }
        let base = atc_type.strip_suffix(" prepare").unwrap_or(atc_type);
        let left = match base {
            "fork left" | "atc left" => true,
            "fork right" | "atc right" => false,
            _ => return 0,
        };
        let p = &self.display_position;
        let at_edge = if input.car.can_valid && r.known() {
            r.lane == if left { 1 } else { r.count }
        } else if !self.ev4_enabled
            && p.sensor
            && p.confidence >= 65
            && p.count >= 2
            && (1..=p.count).contains(&p.lane)
        {
            // EV4 handles preparation separately and calls here only to retain its veto.
            p.lane == if left { 1 } else { p.count }
        } else {
            last_lane(if left { &self.left } else { &self.right })
        };
        if at_edge {
            return 0;
        }
        let d = input.navigation.x_dist_to_turn;
        if !(d.is_finite() && d > 0.0 && d <= max_distance) {
            return 0;
        }
        if left { 1 } else { 2 }
    }

    fn effective_lane_position(&self, input: &Input) -> (u8, u8) {
        if input.car.can_valid {
            if let Some(r) = input.ev4.as_ref().filter(|r| r.known()) {
                return (r.lane, r.count);
            }
        }
        let check = |lane: u8, count: u8, confidence: u8| {
            (confidence >= 65 && count >= 2 && (1..=count).contains(&lane)).then_some((lane, count))
        };
        if !self.ev4_enabled {
            let p = &self.display_position;
            if p.sensor {
                if let Some(pos) = check(p.lane, p.count, p.confidence) {
                    return pos;
                }
            }
        }
        let (lane, count, conf) = self.ev4.sensor_lane_position();
        check(lane, count, conf).unwrap_or((0, 0))
    }

    fn effective_city_lane_position(&self, input: &Input) -> (u8, u8) {
        if input.car.can_valid {
            if let Some(r) = input.ev4.as_ref() {
                if r.known() {
                    return (r.lane, r.count);
                }
                if r.lane != 0 || r.count != 0 {
                    return (0, 0);
                }
            }
        }
        let check = |lane: u8, count: u8, confidence: u8| {
            (confidence >= 75 && count >= 2 && (1..=count).contains(&lane)).then_some((lane, count))
        };
        if !self.ev4_enabled {
            let p = &self.display_position;
            if p.sensor {
                if let Some(pos) = check(p.lane, p.count, p.confidence) {
                    return pos;
                }
            }
        }
        let (lane, count, conf) = self.ev4.sensor_lane_position();
        check(lane, count, conf).unwrap_or((0, 0))
    }

    // Only inferred city lanes need confirmation of both boundaries. A parking
    // strip can have a plausible lane width and a single dashed divider.
    fn observe_city_boundaries(&mut self, input: &Input) {
        let now = input.indicator.now;
        let continuous = self
            .city_boundary_time
            .is_some_and(|last| now > last && now - last <= 2. * DT);
        if !continuous {
            self.city_boundary_frames = [0; 2];
            self.city_no_line_frames = 0;
        }
        self.city_boundary_time = Some(now);
        // A sustained loss of every line at a crossing differs from a
        // single weak outer line during normal direct city guidance.
        let lost = input.indicator.navigation_valid
            && input.car.can_valid
            && input
                .model
                .lane_line_probs
                .iter()
                .all(|p| (0.0..0.5).contains(p));
        self.city_no_line_frames = if lost {
            (self.city_no_line_frames + 1).min(CITY_LANE_BOUNDARY_FRAMES)
        } else {
            0
        };
        // A single noisy frame or a line across the road cannot restore
        // the divider needed on this side after a crossing.
        for (side, remaining) in self.city_recovery.iter_mut().enumerate() {
            if self.city_no_line_frames == CITY_LANE_BOUNDARY_FRAMES {
                *remaining = CITY_LANE_BOUNDARY_FRAMES;
            } else if *remaining > 0 {
                let divider = input.indicator.navigation_valid
                    && input.car.can_valid
                    && (0.5..=1.).contains(&input.model.lane_line_probs[side + 1]);
                *remaining = if !divider {
                    CITY_LANE_BOUNDARY_FRAMES
                } else if continuous {
                    *remaining - 1
                } else {
                    CITY_LANE_BOUNDARY_FRAMES - 1
                };
            }
        }
        for (frames, pair) in self
            .city_boundary_frames
            .iter_mut()
            .zip(input.model.lane_line_probs.chunks_exact(2))
        {
            let visible = input.indicator.navigation_valid
                && input.car.can_valid
                && pair.iter().all(|p| (0.5..=1.).contains(p));
            *frames = if visible {
                (*frames + 1).min(CITY_LANE_BOUNDARY_FRAMES)
            } else {
                0
            };
        }
    }

    fn city_pre_lane_direction(&mut self, input: &Input, enabled: bool, max_distance: f64) -> u8 {
        const CITY_PRE_LANE_MIN_DIST_M: f64 = 40.0;
        let turn = input.navigation.atc_type.as_str();
        let (left, prepare) = match turn {
            "turn left prepare" => (true, true),
            "turn right prepare" => (false, true),
            "turn left" => (true, false),
            "turn right" => (false, false),
            _ => {
                self.ev4.city_pre_lane_start = 0;
                return 0;
            }
        };
        let direction: u8 = if left { 1 } else { 2 };
        let Some(r) = &input.ev4 else {
            return 0;
        };
        let c = &input.car;
        let stock_known = c.can_valid && r.known();
        let (eff_lane, eff_count) = self.effective_city_lane_position(input);
        let dist = input.navigation.x_dist_to_turn;
        let min_dist = if prepare { 0.0 } else { CITY_PRE_LANE_MIN_DIST_M };
        if !(enabled
            && max_distance > 0.0
            && eff_count > 0
            && !r.controlled
            && input.navigation.x_turn_info == i32::from(direction)
            && dist.is_finite()
            && dist > min_dist
            && dist <= max_distance
            && eff_lane != if left { 1 } else { eff_count })
        {
            return 0;
        }
        if self.ev4_enabled
            && !stock_known
            && !matches!(self.lane_change_state, State::Starting | State::Finishing)
            && self.city_boundary_frames[usize::from(!left)] < CITY_LANE_BOUNDARY_FRAMES
        {
            return 0;
        }
        let lane = i16::from(eff_lane);
        if (left && self.ev4.city_pre_lane_start < 0 && lane >= -self.ev4.city_pre_lane_start)
            || (!left && self.ev4.city_pre_lane_start > 0 && lane <= self.ev4.city_pre_lane_start)
        {
            return 0;
        }
        let side = if left { &self.left } else { &self.right };
        let blindspot = if left {
            c.left_blindspot
        } else {
            c.right_blindspot || r.rear_block[1]
        };
        let line_ok = if self.ev4_enabled && !left && stock_known && r.lane < r.count {
            matches!(side.lane_line_info_raw, 10 | 15 | 20 | 25)
        } else {
            matches!(side.lane_line_info_raw, 10 | 15)
        };
        if !r.rear_available
            || blindspot
            || side.bsd_hold_counter != 0
            || side.side_object_detected
            || !side.lane_available
            || !side.lane_change_available
            || !line_ok
            || !crate::ev4::fresh_line(input)
            || !target_front_clear(input, usize::from(!left))
            || r.prohibited
            || c.steering_pressed
            || c.cruise_cancel_state
            || c.steer_fault_temporary
            || c.steer_fault_permanent
            || !c.drive
        {
            return 0;
        }
        direction
    }

    fn atc_blinker(
        &mut self,
        navigation: &Navigation,
        driver: u8,
        remote: Option<&str>,
        ev4: crate::ev4::Request,
        pre_lane: u8,
    ) -> (u8, bool) {
        let kind = navigation.atc_type.as_str();
        let tesla = self.tesla.enabled;
        let app = self.tesla.app_direction;
        let mut blinker = 0;
        if tesla && app != 0 {
            blinker = app;
        } else if self.carrot_lane_change_count > 0 {
            blinker = self.carrot_blinker_state;
        } else if !tesla && matches!(remote, Some("laneLeft" | "laneRight")) {
            self.carrot_lane_change_count = 4;
            self.carrot_blinker_state = if remote == Some("laneLeft") { 1 } else { 2 };
            blinker = self.carrot_blinker_state;
        } else if !tesla
            && navigation.command_index != self.carrot_cmd_index_last
            && navigation.command == "LANECHANGE"
        {
            self.carrot_cmd_index_last = navigation.command_index;
            // carrot took every argument other than "LEFT" (empty, CANCEL, a
            // typo) as a right lane change. Only LEFT/RIGHT request one; any
            // other argument is consumed without a request.
            let direction = match navigation.argument.as_str() {
                "LEFT" => 1,
                "RIGHT" => 2,
                _ => 0,
            };
            if direction != 0 {
                self.carrot_lane_change_count = 4;
                self.carrot_blinker_state = direction;
                blinker = direction;
            }
        } else if ev4.side != 0 {
            if self.atc_active != 2 {
                blinker = ev4.side;
                if !ev4.passing {
                    self.atc_active = 1;
                }
            }
        } else if matches!(kind, "turn left" | "turn right") {
            if self.atc_active != 2 {
                blinker = if kind == "turn left" { 1 } else { 2 };
                self.atc_active = 1;
                self.blinker_ignore = false;
            }
        } else if matches!(kind, "fork left" | "fork right" | "atc left" | "atc right") {
            if self.atc_active != 2 {
                blinker = if matches!(kind, "fork left" | "atc left") {
                    1
                } else {
                    2
                };
                self.atc_active = 1;
            }
        } else if pre_lane != 0 {
            if self.atc_active != 2 {
                blinker = pre_lane;
                self.atc_active = 1;
            }
        } else {
            self.atc_active = 0;
        }
        self.ev4.lamp_conflict = 0;
        if driver != 0 && blinker != 0 && driver != blinker {
            self.ev4.lamp_conflict = driver;
            blinker = 0;
            if !self.press_unmasked {
                self.atc_active = 2;
            }
        }
        if driver != 0
            && self.vetoed_pulse_frames > 0
            && self.vetoed_pulse_side != 0
            && driver != self.vetoed_pulse_side
        {
            self.ev4.lamp_conflict = driver;
        }
        let mut enabled = matches!(blinker, 1 | 2);
        if tesla && app != 0 && !matches!(self.lane_change_state, State::Off | State::PreLaneChange)
        {
            // The FSM now owns execution: keep the side for torque cancel only.
            enabled = false;
        }
        if driver == 0 && self.atc_active != 2 {
            self.blinker_ignore = false;
        }
        if self.blinker_ignore {
            blinker = 0;
            enabled = false;
        }
        if self.atc_type != kind && !(tesla && app != 0) {
            enabled = false;
        }
        self.atc_type.clone_from(&navigation.atc_type);
        (blinker, enabled)
    }

    /// Only an observed yellow is a veto. Neither shape nor display memory is a control input.
    pub fn set_lane_colors(&mut self, colors: Option<[Option<&'static str>; 2]>) {
        self.lane_colors = colors;
    }

    fn recognised_yellow(&mut self, input: &Input) -> [bool; 2] {
        let now = input.indicator.now;
        let changing = input.car.left_blinker
            || input.car.right_blinker
            || self.lane_change_state != State::Off;
        if self.crossing.since >= 0. || self.lane_colors.is_none() {
            self.yellow_seen = [None; 2];
        }
        let colors = self.lane_colors.take().unwrap_or_default();
        std::array::from_fn(|side| {
            let seen = &mut self.yellow_seen[side];
            match colors[side] {
                Some("yellow") => *seen = Some(now),
                Some("white") => *seen = None,
                _ => (),
            }
            let live = seen.is_some_and(|t| (0.0..=5.).contains(&(now - t)));
            if !live {
                *seen = None;
            } else if changing {
                *seen = Some(now);
            }
            let raw = [input.car.left_lane_line, input.car.right_lane_line][side];
            live && self.config.line_check == 0 && raw.div_euclid(10) == 0
        })
    }

    fn sides(&mut self, input: &Input, yellow: [bool; 2]) {
        let model = &input.model;
        for (index, side) in [&mut self.left, &mut self.right].into_iter().enumerate() {
            let (outer, current) = if index == 0 { (0, 1) } else { (3, 2) };
            side.update_geometry(
                &model.lane_lines[outer],
                model.lane_line_probs[outer],
                &model.lane_lines[current],
                &model.road_edges[index],
                model.lane_line_probs[current],
            );
            let (line, blindspot) = if index == 0 {
                (input.car.left_lane_line, input.car.left_blindspot)
            } else {
                (input.car.right_lane_line, input.car.right_blindspot)
            };
            side.update_line(line);
            if let Some(r) = input.ev4.as_ref() {
                let front = r.front[index];
                side.rear.update(
                    input.car.v_ego,
                    r.rear[index],
                    r.rear_lateral[index],
                    r.vision_blind[index] || front > 0. && front < 7.,
                    self.config.bsd < 0,
                    self.ev4_enabled && r.far_clear(index as u8 + 1),
                );
            }
            side.update_obstacles(
                input.car.v_ego,
                &input.leads[index],
                blindspot,
                self.config.bsd < 0,
                &input.objects[index],
            );
            let line_allowed = if self.config.line_check >= 1 {
                matches!(side.lane_line_info_mod, 0 | 5)
            } else {
                let controlled = input.lane_observation.controlled
                    || input.ev4.as_ref().is_some_and(|r| r.controlled);
                let (nav_known, nav_lane, nav_count) = input.ev4.as_ref().map_or((false, 0, 0), |r| {
                    let known = input.car.can_valid && r.known();
                    (known, if known { r.lane } else { 0 }, if known { r.count } else { 0 })
                });
                let dusk_dashed_interior = matches!(side.lane_line_info_raw, 20 | 25)
                    && if index == 0 {
                        controlled
                            && (nav_known && nav_lane > 1
                                || !nav_known && side.lane_available && side.edge_available)
                    } else {
                        controlled || self.ev4_enabled && nav_known && nav_lane < nav_count
                    };
                side.lane_line_info_raw.div_euclid(10) != 2 || dusk_dashed_interior
            };
            side.compute_available(line_allowed && !yellow[index], self.config.bsd < 0);
            side.update_triggers();
        }
        self.lane_change_available_left = self.left.lane_change_available;
        self.lane_change_available_right = self.right.lane_change_available;
    }

    pub fn update(
        &mut self,
        input: &Input,
        mut config: impl FnMut() -> Config,
        mut command: impl FnMut(bool) -> Option<String>,
    ) -> Result<u8, InvalidModel> {
        input.validate()?;
        self.frame = self.frame.wrapping_add(1);
        self.noo_line_blocked = false;
        self.ev4_cancel_reason = 0;
        if self.frame.is_multiple_of(100) {
            self.config = config();
        } else if self.frame == 1 {
            // Overtake, keep-right, and navigation settings load at startup.
            // Generic lane and kick options load on frame 100.
            self.config.ev4 = config().ev4;
            self.config.ev4.kick_model = false;
        }
        self.update_indicators(input);
        self.ev4.update_rear_gaps(input);
        self.carrot_lane_change_count = self.carrot_lane_change_count.saturating_sub(1);
        self.vetoed_pulse_frames = self.vetoed_pulse_frames.saturating_sub(1);
        self.lane_change_delay = maximum(0.0, self.lane_change_delay - DT);
        let car = &input.car;
        let below_speed = car.v_ego < MIN_SPEED;
        let trailer = car.trailer_connected;
        let yellow = self.recognised_yellow(input);
        self.sides(input, yellow);
        self.display_position
            .estimate(input, [&self.left, &self.right], input.lane_observation);
        self.ev4
            .sync_position(input, [&self.left, &self.right], self.ev4_enabled);
        if trailer {
            self.left.lane_change_available = false;
            self.right.lane_change_available = false;
            self.lane_change_available_left = false;
            self.lane_change_available_right = false;
            self.auto_lane_change_enable = false;
            self.next_lane_change = false;
            self.desire_log = "TRAILER:MANEUVER_BLOCKED".to_owned();
        }
        self.turn_desire_state = input.model.desire_state[1] + input.model.desire_state[2] > 0.1;
        if self.maneuver_type == Maneuver::Turn
            && car.steering_angle_deg.abs() > 80.0
            && input.model.orientation_rate_z[15].abs() < input.model.orientation_rate_z[5].abs()
        {
            self.turn_disable_count = 200;
        } else {
            self.turn_disable_count = self.turn_disable_count.saturating_sub(1);
        }
        let raw_lamps = u8::from(car.left_blinker) + 2 * u8::from(car.right_blinker);
        let physical_press = self.driver_lever_press(car);
        let press_side =
            self.driver_press
                .update(physical_press, car.blinker_lever, self.lane_change_state);
        // The driver's own press is not hidden by the comma keeping its lamp
        // lit. Only for a lane change at lane-change speed: a masked lamp never
        // asks for a turn (below) and never cancels ATC for good (atc_blinker).
        let filtered = self.boundary_indicator.filter_lamp(raw_lamps);
        self.press_unmasked =
            filtered == 0 && press_side != 0 && raw_lamps == press_side && !below_speed;
        let lamp = if self.press_unmasked {
            press_side
        } else {
            filtered
        };
        // carrot 6393f9518: on a Kick car the verified lever, not the masked
        // lamp, says what the driver asked for while the lamp is owned.
        let driver_input_valid = !self.kick_supported || (input.indicator.valid && car.can_valid);
        let kick_masked = self.kick_supported && self.boundary_indicator.blocked != 0;
        let mut driver = if self.tesla.enabled || kick_masked {
            let driver_lamps = if self.kick_supported { raw_lamps } else { lamp };
            self.tesla_driver(car, lamp, driver_lamps, driver_input_valid)
        } else {
            if self.kick_supported {
                self.tesla.manual_direction = 0;
                self.tesla.manual_grace = 0.;
                self.tesla.driver_counts = Some(car.stalk_counts);
            }
            lamp
        };
        let previous_state = self.lane_change_state;
        let previous_direction = self.lane_change_direction;
        let mut normal_finish = false;
        self.ev4_change_end = 0;
        self.ev4_manual_bsd_start = false;
        let unconfirmed_side = if self.ev4_enabled {
            self.atc_crossing.observe(input)
        } else {
            0
        };
        let mut wait_reason = WaitReason::None;
        let crossing = matches!(previous_state, State::Starting | State::Finishing);
        let auto_allowed = self.has_rear_bsm
            && (!self.require_live_bsm
                || crossing
                || (car.can_valid && input.ev4.as_ref().is_some_and(|r| r.rear_available)));
        // Losing freshness blocks new starts, without interrupting an ongoing crossing.
        let blocked = !auto_allowed && matches!(previous_state, State::Off | State::PreLaneChange);
        if blocked {
            self.carrot_lane_change_count = 0;
            self.tesla.app_direction = 0;
            if input.navigation.command == "LANECHANGE" {
                self.carrot_cmd_index_last = input.navigation.command_index;
            }
        }
        let (highway_distance, city_distance) = if !blocked && self.config.ev4.pre_lane {
            (
                f64::from(self.config.ev4.pre_lane_distance.clamp(0, 3500)),
                f64::from(self.config.ev4.city_pre_lane_distance.clamp(0, 1000)),
            )
        } else {
            (0.0, 0.0)
        };
        let atc_controlled = input.ev4.as_ref().is_some_and(|r| r.controlled);
        let prep_limit = if atc_controlled {
            highway_distance
        } else {
            city_distance
        };
        let mut pre_lane_enabled = prep_limit > 0.0 && !input.navigation.atc_blocked;
        let city_signal_enabled = self
            .indicator_config
            .city_signal
            .or(self.config.ev4.city_signal)
            .unwrap_or(self.native_city_signal && self.config.ev4.kick_model);
        let city_eff_lane = self.effective_city_lane_position(input);
        let city_side = self.ev4.city.cue(
            input,
            city_signal_enabled && !blocked,
            city_distance > 0.0,
            city_distance,
            city_eff_lane,
        );
        let (disp_lane, disp_count, disp_sensor, disp_conf) = self.display_lane_position();
        let sensor_pos = if self.ev4_enabled {
            self.ev4.sensor_lane_position()
        } else if disp_sensor && disp_conf >= 65 {
            (disp_lane, disp_count, disp_conf)
        } else {
            self.ev4.sensor_lane_position()
        };
        let ev4_late = self.ev4_enabled
            && input.indicator.navigation_valid
            && matches!(previous_state, State::Off | State::PreLaneChange)
            && input
                .ev4
                .as_ref()
                .is_some_and(|r| crate::ev4::route::ev4_late_atc_move(r, input, self.next_lane_change));
        let lane_satisfied = self
            .ev4
            .hold_route_lane(input, previous_state, self.ev4_enabled, sensor_pos)
            || ev4_late;
        let prep_hold = if pre_lane_enabled
            && !lane_satisfied
            && input.indicator.navigation_valid
            && matches!(previous_state, State::Off | State::PreLaneChange)
        {
            crate::ev4::route::atc_prep_plan(
                input,
                self.ev4_enabled,
                prep_limit,
                self.config.delay_tenths * 0.1,
                sensor_pos,
            )
            .filter(|plan| plan.wait)
        } else {
            None
        };
        // A changing distance budget must not rearm an unconfirmed crossing.
        let keep_pending_prep = prep_hold.as_ref().is_some_and(|plan| plan.changes > 0)
            && self.atc_pre_lane_move
            && self.prev_desire_enabled
            && self.atc_type == input.navigation.atc_type
            && !(self.next_lane_change && self.atc_repeat_crossed);
        let lane_satisfied = lane_satisfied || prep_hold.is_some();
        let allow_tbt_lane = !(input.navigation.atc_blocked
            || lane_satisfied
            || city_side != 0
            || self.ev4.city.pending()
            || self.ev4.city.blocked_direction() != 0);
        // An admitted native TBT signal or an explicit remote tap is
        // intentional input, unlike manual/model/low-speed indication: it needs
        // the real lamp and a neutral, valid driver lever; ordinary lane, BSD,
        // torque and FSM admission still follows (carrot bd6e53745, 40d6e529a).
        self.tbt_lane_input = false;
        let requested = if self.bluetooth_lane_signal != 0 {
            self.bluetooth_lane_signal
        } else if allow_tbt_lane && self.tbt_lane_signal {
            2
        } else {
            0
        };
        if auto_allowed
            && requested != 0
            && driver_input_valid
            && raw_lamps == requested
            && driver == 0
            && self.tesla.manual_direction == 0
            && car.v_ego >= MIN_SPEED
            && (self.bluetooth_lane_signal != 0 || !car.steering_pressed)
            && car.blinker_lever == 0
            && car.turn_signal_driver_valid
            && car.turn_signal_driver_direction == 0
        {
            driver = requested;
            self.tbt_lane_input = self.tbt_lane_signal && self.bluetooth_lane_signal == 0;
        }
        let mut driver_changed = driver != self.driver_blinker_state;
        self.driver_blinker_state = driver;
        let mut driver_enabled = matches!(driver, 1 | 2) && self.config.need_torque >= 0;
        let previously_crossed = self.crossing.since >= 0.;
        let physical_stalk_press = self.stalk_press(car, driver_input_valid);
        let stalk_press = if (self.kick_supported && car.turn_signal_driver_valid)
            || (physical_press != 0 && physical_press == physical_stalk_press)
        {
            physical_stalk_press
        } else {
            self.boundary_indicator.filter_lamp(physical_stalk_press)
        };
        let signal = self.lane_echo.filter(
            car,
            input.indicator.now,
            self.indicator_config.external_lane_signal
                && !self.indicator_config.kick
                && !self.config.ev4.kick_model
                && !self.tesla.enabled,
            input.indicator.lane_feedback.as_ref(),
            crate::indicator::echo::Signal {
                driver,
                changed: driver_changed,
                enabled: driver_enabled,
                physical: physical_stalk_press,
                press: stalk_press,
                lever: car.blinker_lever,
            },
        );
        driver = signal.driver;
        driver_changed = signal.changed;
        driver_enabled = signal.enabled;
        let (physical_stalk_press, stalk_press, lever) =
            (signal.physical, signal.press, signal.lever);
        const DOUBLE_TAP_S: f64 = 0.3;
        if stalk_press != 0 {
            if stalk_press == self.last_press_side
                && lever != crate::lever::LEVER_LATCHED
                && self.last_press_frame.is_some_and(|prev| {
                    self.frame.saturating_sub(prev) as f64 * DT <= DOUBLE_TAP_S + 1e-6
                })
            {
                self.double_tap_side = stalk_press;
            }
            self.last_press_side = stalk_press;
            self.last_press_frame = Some(self.frame);
        }
        if self.ev4_enabled
            && self.ev4.mask_bsd_echo(
                input,
                driver,
                driver_changed,
                physical_stalk_press,
                stalk_press,
            )
        {
            driver = 0;
            driver_enabled = false;
            driver_changed = false;
        }
        if self.ev4_enabled {
            let masked = self.ev4.fork_cancel.mask_lamp(
                input,
                driver,
                physical_stalk_press,
                input.indicator.commanded_lamps,
            );
            if input.indicator.navigation_valid && self.ev4.fork_cancel.confirm_left {
                pre_lane_enabled = false;
            }
            if masked {
                driver = 0;
                driver_enabled = false;
                driver_changed = false;
            }
        }
        let forced_turn = self.lever_forced_turn.update(lever, car.blinker_lamp);
        if self.lever_wait.update(
            self.config.lever_wait,
            stalk_press,
            lever,
            driver,
            self.lane_change_state,
            self.config.delay_tenths * 0.1,
        ) {
            // One-touch request timed out: ignore the lamp until it goes dark.
            driver_enabled = false;
            driver_changed = false;
        }
        let mut lever_decided_turn = false;
        let mut remote = command(
            auto_allowed && input.lateral_active && car.can_valid && !below_speed && !trailer,
        );
        // Separate authenticated voice intent: never synthesize remote events,
        // steering torque or a lamp acknowledgement; all FSM gates remain.
        let now = input.indicator.now;
        let assistant_direction = {
            let voice_side = self.assistant.active.as_ref().map(|a| a.direction.as_str());
            let opposite_torque = car.steering_pressed
                && match voice_side {
                    Some("left") => car.steering_torque < 0.,
                    Some("right") => car.steering_torque > 0.,
                    _ => false,
                };
            let owned = !self.assistant.signal_id().is_empty();
            let raw_lamps = u8::from(car.left_blinker) | (u8::from(car.right_blinker) << 1);
            let expected = if owned {
                if voice_side == Some("left") {
                    1
                } else {
                    2
                }
            } else {
                0
            };
            if owned
                && raw_lamps != 0
                && raw_lamps != expected
                && !(lever != 0 || physical_stalk_press != 0)
            {
                // Unexplained opposite/hazard feedback must not re-enter as a driver request.
                self.boundary_indicator.own(now, raw_lamps);
                self.own_lamp_solo = false;
                driver = 0;
                driver_changed = false;
                driver_enabled = false;
            }
            let lever_input = lever != 0 || physical_stalk_press != 0;
            let signal_driver_busy = !self.tesla.enabled
                && ((raw_lamps != 0 && raw_lamps != expected)
                    || (lever_input && !self.assistant.own_tap(now, car)));
            let nav = &input.navigation;
            let side_state =
                |side: &SideState, blindspot: bool| crate::indicator::assistant::SideState {
                    available: side.lane_change_available && side.lane_change_available_geom,
                    blindspot: (blindspot && !side.rear.receding)
                        || side.bsd_hold_counter != 0
                        || side.side_object_detected,
                };
            let state = crate::indicator::assistant::State {
                valid: !blocked
                    && input.indicator.assistant_valid
                    && car.can_valid
                    && !car.vehicle_sensors_invalid,
                lateral_active: input.lateral_active,
                drive: car.drive,
                trailer,
                speed: car.v_ego,
                phase: match self.lane_change_state {
                    State::Off => "off",
                    State::PreLaneChange => "preLaneChange",
                    State::Starting => "laneChangeStarting",
                    State::Finishing => "laneChangeFinishing",
                },
                driver_busy: driver_enabled || stalk_press != 0 || opposite_torque,
                indicator_driver_busy: signal_driver_busy,
                driver_override: stalk_press != 0
                    || opposite_torque
                    || (owned && signal_driver_busy),
                other_request: remote.is_some()
                    || self.desire_disable_count != 0
                    || self.turn_desire_state
                    || self.turn_direction != 0
                    || !matches!(
                        nav.atc_type.as_str(),
                        "" | "none" | "none prepare" | "straight" | "straight prepare"
                    )
                    || (nav.command == "LANECHANGE"
                        && nav.command_index != self.carrot_cmd_index_last),
                left: side_state(&self.left, car.left_blindspot),
                right: side_state(&self.right, car.right_blindspot),
            };
            let (direction, cancel) = self.assistant.before(now, &state);
            if cancel {
                self.carrot_lane_change_count = 0;
                self.tesla.app_direction = 0;
                if self.lane_change_state == State::PreLaneChange {
                    self.lane_change_state = State::Off;
                    self.lane_change_direction = 0;
                }
            }
            if let Some(d) = &direction {
                remote = Some(if d == "left" { "laneLeft" } else { "laneRight" }.to_owned());
            }
            direction
        };
        if blocked {
            remote = None;
        }
        if self.tesla.enabled && !blocked {
            self.tesla_app_request(input, remote.as_deref(), driver, stalk_press);
        }
        let physical_driver = driver_enabled
            && (physical_stalk_press != 0
                || lever != 0
                || car.turn_signal_driver_valid && car.turn_signal_driver_direction == driver);
        let mut city_checked = false;
        let veto_overtake =
            self.ev4
                .veto_auto_overtake(input, &self.config.ev4, self.ev4_enabled);
        let risk_veto = self.ev4_enabled
            && self.ev4.guard(
                input,
                [&self.left, &self.right],
                previous_state,
                self.lane_change_direction,
                previously_crossed,
                physical_driver || stalk_press != 0 || remote.is_some(),
                veto_overtake,
                self.config.ev4.pass || self.config.ev4.keep_right_time > 0,
            );
        if veto_overtake != 0 || risk_veto {
            if self.carrot_lane_change_count > 0 && self.carrot_blinker_state != 0 {
                self.vetoed_pulse_side = self.carrot_blinker_state;
                self.vetoed_pulse_frames = self.carrot_lane_change_count;
                self.carrot_lane_change_count = 0;
            } else if veto_overtake != 0 {
                self.vetoed_pulse_side = veto_overtake;
                self.vetoed_pulse_frames =
                    ((self.config.delay_tenths * 0.1 + 0.5) / DT).floor().max(10.) as u32;
            }
        }
        let cmd_busy = remote.is_some()
            || self.carrot_lane_change_count > 0
            || self.desire_disable_count > 0
            || (input.navigation.command == "LANECHANGE"
                && input.navigation.command_index != self.carrot_cmd_index_last);
        // Run disabled policies to discard accumulated pass/return/merge timers.
        let mut disabled;
        let lane_config = if blocked {
            disabled = self.config.clone();
            disabled.ev4.pass = false;
            disabled.ev4.keep_right_time = 0;
            disabled.ev4.junction_assist = false;
            disabled.ev4.pre_lane = false;
            &disabled
        } else {
            &self.config
        };
        let mut ev4 = if self.ev4_enabled {
            let busy = driver_enabled || stalk_press != 0 || cmd_busy;
            self.ev4.update(
                input,
                lane_config,
                [&self.left, &self.right],
                self.lane_change_state,
                busy,
                self.turn_desire_state,
            )
        } else {
            self.ev4.update_non_ev4_with_direction(
                input,
                lane_config,
                [&self.left, &self.right],
                self.lane_change_state,
                self.lane_change_direction,
                driver_enabled,
                driver,
                stalk_press,
                cmd_busy,
                self.turn_desire_state,
                previously_crossed,
            )
        };
        if self.ev4_enabled && prep_hold.is_some() {
            self.ev4
                .delay_preparation(&mut ev4, keep_pending_prep || self.atc_active == 2);
        }
        self.ev4.update_city_dashed(input, self.ev4_enabled);
        if blocked {
            ev4 = Default::default();
            self.centerline_wrong_way_timer = 0.;
            self.centerline_return_active = false;
        } else {
            self.update_centerline_return_guard(
                input,
                below_speed,
                trailer,
                driver_enabled,
                stalk_press,
                remote.as_deref(),
            );
        }
        let mut non_ev4_freeway_pre_dir = if !self.ev4_enabled {
            self.freeway_pre_lane_direction(input, pre_lane_enabled, highway_distance)
        } else {
            0
        };
        if self.ev4_enabled {
            self.observe_city_boundaries(input);
        }
        let mut city_direction = self.city_pre_lane_direction(
            input,
            pre_lane_enabled
                && input.indicator.navigation_valid
                && input.lateral_active
                && !below_speed
                && !trailer
                && !driver_enabled,
            city_distance,
        );
        let mut pre_lane_direction = if city_direction != 0 {
            city_direction
        } else if self.ev4_enabled && self.atc_active == 2 && lane_satisfied {
            // EV4 suppresses its request on a recommended lane. Keep the
            // underlying fork cue visible to atc_blinker only for the veto.
            self.freeway_pre_lane_direction(input, pre_lane_enabled, highway_distance)
        } else {
            non_ev4_freeway_pre_dir
        };
        if lane_satisfied
            && !keep_pending_prep
            && self.atc_active != 2
            && !matches!(input.navigation.atc_type.as_str(), "turn left" | "turn right")
        {
            pre_lane_direction = 0;
            city_direction = 0;
            non_ev4_freeway_pre_dir = 0;
        }
        let pre_lane_earlier_exit = pre_lane_direction != 0
            && input
                .ev4
                .as_ref()
                .is_some_and(|r| r.earlier_exit(input.navigation.x_dist_to_turn, pre_lane_direction));
        if pre_lane_earlier_exit
            || !input.indicator.navigation_valid
            || trailer
            || driver_enabled
        {
            pre_lane_direction = 0;
            city_direction = 0;
            non_ev4_freeway_pre_dir = 0;
        }
        let (atc, atc_enabled) = if blocked
            && !matches!(
                input.navigation.atc_type.as_str(),
                "turn left" | "turn right"
            ) {
            self.atc_type.clone_from(&input.navigation.atc_type);
            self.atc_active = 0;
            (0, false)
        } else {
            self.atc_blinker(
                &input.navigation,
                driver,
                remote.as_deref(),
                ev4,
                pre_lane_direction,
            )
        };
        let lever_side = if physical_stalk_press != 0 {
            physical_stalk_press
        } else if car.turn_signal_driver_valid {
            car.turn_signal_driver_direction
        } else {
            0
        };
        if matches!(lever_side, 1 | 2) && lever_side != self.vetoed_pulse_side {
            self.vetoed_pulse_frames = 0;
        }
        self.ev4
            .verify_lamp(input, driver, physical_stalk_press, stalk_press);
        if previous_state != State::PreLaneChange {
            self.waiting_driver_request = false;
        }
        let confirmed = matches!(driver, 1 | 2) && self.ev4.unverified_lamp != driver
            && (lever_side == driver || lever != 0);
        if driver_enabled && (confirmed || self.bluetooth_lane_signal != 0) {
            self.waiting_driver_request = true;
        }
        self.ev4.city.clear_blocked_if_changed(input);
        let ev4_automatic = ev4.side != 0 && atc_enabled && !driver_enabled && atc == ev4.side;

        let mut enabled = driver_enabled || atc_enabled;
        let blinker = if driver_enabled { driver } else { atc };
        let side = match blinker {
            1 => Some(&self.left),
            2 => Some(&self.right),
            _ => None,
        };
        let (eff_lane, eff_count) = self.effective_lane_position(input);
        let stock_last_lane = eff_count > 0
            && match blinker {
                1 => eff_lane == 1,
                2 => eff_lane == eff_count,
                _ => false,
            };
        let stock_interior_lane = eff_count > 0
            && match blinker {
                1 => eff_lane > 1,
                2 => eff_lane < eff_count,
                _ => false,
            };
        // Preparation stays active during execution even after the one-shot request is consumed.
        let freeway_pre = self.ev4_enabled
            && atc_enabled
            && !driver_enabled
            && atc != 0
            && !ev4.passing
            && ev4.side == atc
            && self.ev4.prepare_direction == atc;
        let non_ev4_freeway_pre_move = !self.ev4_enabled
            && atc_enabled
            && !driver_enabled
            && self.tesla.app_direction == 0
            && self.carrot_lane_change_count == 0
            && non_ev4_freeway_pre_dir != 0
            && atc == non_ev4_freeway_pre_dir;
        let city_pre_lane_move = atc_enabled
            && !driver_enabled
            && self.tesla.app_direction == 0
            && self.carrot_lane_change_count == 0
            && city_direction != 0
            && atc == city_direction;
        let non_ev4_pre_lane_move = non_ev4_freeway_pre_move || city_pre_lane_move;
        let atc_pre_lane_move = freeway_pre || non_ev4_freeway_pre_move || city_pre_lane_move;
        self.atc_pre_lane_move = atc_pre_lane_move;
        let atc_requested = atc_enabled
            && self.tesla.app_direction == 0
            && matches!(
                self.atc_type.as_str(),
                "fork left" | "fork right" | "atc left" | "atc right"
            );
        let atc_only = atc_requested && !driver_enabled;
        let atc_manual_only = atc_only
            && matches!(self.atc_type.as_str(), "fork left" | "atc left")
            && !pre_lane_enabled;
        if self.ev4_enabled {
            let nav_request = self.carrot_lane_change_count == 0
                && atc_enabled
                && (atc == self.ev4.prepare_direction
                    || matches!(
                        self.atc_type.as_str(),
                        "fork left" | "fork right" | "atc left" | "atc right"
                    ));
            self.ev4
                .update_oem_hold(input, if nav_request { atc } else { 0 });
        }
        let vehicle_ready = car.can_valid
            && car.driving_gear
            && !car.vehicle_sensors_invalid
            && car.v_ego.is_finite()
            && car.v_ego >= 0.;
        let hold_route_lane = !driver_enabled
            && self.carrot_lane_change_count == 0
            && if self.ev4_enabled {
                self.ev4.hold_route_lane(
                    input,
                    previous_state,
                    true,
                    self.ev4.sensor_lane_position(),
                ) || ev4_late
                    || prep_hold.is_some()
            } else {
                lane_satisfied
            };
        if self.ev4_enabled {
            let tracking = atc_only
                && !self.next_lane_change
                && self.lane_change_state == State::PreLaneChange
                && self.desire_disable_count == 0;
            let short_ok = self.carrot_lane_change_count == 0
                && physical_stalk_press == 0
                && lever == 0
                && self.lane_change_delay == 0.;
            self.ev4.observe_exit_with_short(
                input,
                side.filter(|_| tracking),
                blinker,
                self.lane_change_delay == 0.,
                hold_route_lane,
                short_ok,
            );
        }
        let short_ready = self.ev4_enabled && self.ev4.short_exit_ready(input, hold_route_lane);
        let atc_auto = self.ev4_enabled
            && (atc_only || freeway_pre)
            && !hold_route_lane
            && (self.ev4.dashed_ready(blinker) || short_ready)
            && (!self.next_lane_change || self.atc_repeat_crossed);
        let right_atc_lane_change = atc_only
            && blinker == 2
            && matches!(self.atc_type.as_str(), "fork right" | "atc right");
        let city_atc_auto =
            pre_lane_enabled && atc_only && !atc_controlled && !atc_pre_lane_move;
        let city_dashed_ok = side.is_some() && self.ev4.city_line_ready(now, blinker);
        let non_ev4_left_auto = !self.ev4_enabled && atc_only && blinker == 1 && pre_lane_enabled;
        let target_idx = usize::from(blinker == 2);
        let atc_inputs_clear = (right_atc_lane_change || non_ev4_pre_lane_move || non_ev4_left_auto)
            && !hold_route_lane
            && side.is_some_and(|side| {
                self.lane_change_state == State::PreLaneChange
                    && self.config.need_torque == 0
                    && (!self.next_lane_change || self.atc_repeat_crossed)
                    && input.indicator.valid
                    && input.indicator.assistant_valid
                    && input.indicator.navigation_valid
                    && input.lateral_active
                    && car.can_valid
                    && !trailer
                    && !car.vehicle_sensors_invalid
                    && car.v_ego.is_finite()
                    && !below_speed
                    && !car.steering_pressed
                    && self.desire_disable_count == 0
                    && !car.cruise_cancel_state
                    && car.drive
                    && !car.steer_fault_temporary
                    && !car.steer_fault_permanent
                    && crate::ev4::fresh_line(input)
                    && side.lane_change_available
                    && side.bsd_hold_counter == 0
                    && !side.side_object_detected
                    && ![car.left_blindspot, car.right_blindspot][target_idx]
                    && input.ev4.as_ref().is_none_or(|r| {
                        !r.prohibited
                            && r.rear_available
                            && !r.rear_block[target_idx]
                            && !r.oem_blind[target_idx]
                    })
                    && target_front_clear(input, target_idx)
            });
        // Only known white/blue dashed and inner-dashed lines qualify for continuous retry.
        // When EV4 stock navi confirms an interior same-direction right lane, dusk/night 20/25
        // cannot be an oncoming yellow line or outer road edge.
        let ev4_right_interior = self.ev4_enabled
            && blinker == 2
            && car.can_valid
            && input.ev4.as_ref().is_some_and(|r| r.known() && r.lane < r.count);
        let atc_dashed_clear = (!self.ev4_enabled || city_pre_lane_move)
            && atc_inputs_clear
            && side.is_some_and(|side| {
                matches!(side.lane_line_info_raw, 10 | 15 | 30 | 35)
                    || (city_pre_lane_move
                        && ev4_right_interior
                        && matches!(side.lane_line_info_raw, 20 | 25))
            });
        if !(0.0..=0.15).contains(&(now - self.atc_dashed_time)) {
            self.atc_dashed_count = 0;
            self.ev4.ramp_open_count = 0;
        }
        let ramp_clear = !hold_route_lane
            && self.ev4_enabled
            && right_atc_lane_change
            && self.atc_type == "fork right"
            && self.lane_change_state == State::PreLaneChange
            && self.config.need_torque == 0
            && !self.next_lane_change
            && !atc_pre_lane_move
            && self.carrot_lane_change_count == 0
            && physical_stalk_press == 0
            && lever == 0
            && self.desire_disable_count == 0
            && self.lane_change_delay == 0.
            && self.auto_lane_change_enable
            && input.indicator.valid
            && input.indicator.assistant_valid
            && input.indicator.navigation_valid
            && input.lateral_active
            && car.can_valid
            && !trailer
            && !car.vehicle_sensors_invalid
            && car.v_ego.is_finite()
            && !below_speed
            && !car.steering_pressed
            && !car.cruise_cancel_state
            && car.drive
            && !car.steer_fault_temporary
            && !car.steer_fault_permanent
            && crate::ev4::fresh_line(input)
            && !car.right_blindspot
            && now >= self.ev4.oem_until(1)
            && target_front_clear(input, 1)
            && side.is_some_and(|side| {
                last_lane(side)
                    && side.lane_line_info_raw == 12
                    && side.bsd_hold_counter == 0
                    && !side.side_object_detected
                    && !side.rear.far_blocked()
                    && !side.rear.ttc_blocked()
            })
            && input.ev4.as_ref().is_some_and(|r| {
                r.isolated_right_fork
                    && r.stock
                    && input.navigation.x_turn_info == 4
                    && (1..=60).contains(&r.road_limit_speed)
                    && r.cruise
                    && !r.controlled_access_or_motorway
                    && !r.prohibited
                    && r.rear_available
                    && !r.rear_block[1]
                    && !r.oem_blind[1]
                    && !(r.known() && r.lane < r.count)
                    && input.navigation.x_dist_to_turn > 0.
                    && (input.navigation.x_dist_to_turn - r.junction_distance).abs() <= 15.
                    && r.junction_distance > 0.
                    && r.junction_distance <= 35.0_f64.min(car.v_ego * 1.7)
                    && !r.earlier_exit(input.navigation.x_dist_to_turn, 2)
            });
        let ramp = self.ev4.update_ramp_opening(input, side, ramp_clear);
        let ramp_ready = ramp.is_some();
        self.atc_dashed_time = now;
        self.atc_dashed_count = if atc_dashed_clear {
            self.atc_dashed_count.saturating_add(1)
        } else {
            0
        };
        let atc_dashed_ready = self.atc_dashed_count > 4 || short_ready;
        let target_blindspot = match blinker {
            1 => car.left_blindspot,
            2 => car.right_blindspot,
            _ => false,
        };
        let retry_blocked =
            atc_only && side.is_some_and(|side| !matches!(side.lane_line_info_mod, 0 | 5));
        let mut auto_trigger = false;
        if let Some(side) = side.filter(|_| enabled && !trailer) {
            auto_trigger = if ev4_automatic && ev4.passing
                || non_ev4_pre_lane_move
                || self.carrot_lane_change_count > 0
                || (self.tesla.enabled && self.tesla.app_direction != 0)
            {
                side.lane_change_available
            } else {
                self.auto_lane_change_enable
                    && side.edge_available
                    && (side.lane_available_trigger || side.lane_appeared)
                    && !side.side_object_detected
                    && side.bsd_hold_counter == 0
            };
            self.desire_log = format!(
                "{}:ALC={}, ",
                side.name,
                if self.auto_lane_change_enable {
                    "True"
                } else {
                    "False"
                }
            );
        } else {
            self.auto_lane_change_enable = false;
            self.next_lane_change = false;
        }
        // The fork cue may already say "canceled" when modeld samples the
        // driver's countersteer. The live blinker side is then gone. Use the
        // executing ATC maneuver's direction, never a new lamp, for this veto.
        let mut cancel_atc_change = false;
        if self.atc_lane_change && matches!(previous_state, State::Starting | State::Finishing) {
            let left = self.lane_change_direction == 1;
            let right = self.lane_change_direction == 2;
            cancel_atc_change = (left && self.atc_type == "fork left canceled")
                || (right && self.atc_type == "fork right canceled")
                || (car.steering_pressed
                    && ((left && car.steering_torque < 0.0)
                        || (right && car.steering_torque > 0.0)));
        }
        if risk_veto {
            cancel_atc_change |= self.atc_lane_change;
        }
        if cancel_atc_change {
            self.atc_active = 2;
            self.blinker_ignore = true;
            self.atc_dashed_count = 0;
            self.atc_repeat_crossed = false;
            self.next_lane_change = false;
            self.lane_change_ll_prob = 1.0;
        }
        self.ev4_cancel_reason = if risk_veto {
            1
        } else if veto_overtake != 0 {
            2
        } else if cancel_atc_change {
            3
        } else if previous_state != State::Off && !input.lateral_active {
            4
        } else if previous_state != State::Off && self.lane_change_timer > 10. {
            5
        } else {
            0
        };
        let blocked = risk_veto
            || cancel_atc_change
            || veto_overtake != 0
            || !input.lateral_active
            || self.lane_change_timer > 10.0
            || trailer
            || self.desire_disable_count > 0;
        // Input::validate guarantees at least 16 samples. A missing yaw
        // measurement must not poison the integrated angle across frames.
        let turn_allowed = !blocked
            && vehicle_ready
            && self.enable_turn_desires
            && self.turn_disable_count == 0
            && [0_usize, 5, 10, 15]
                .into_iter()
                .all(|i| input.model.orientation_rate_z[i].is_finite());
        if risk_veto {
            self.double_tap_side = 0;
            self.lane_change_ll_prob = 1.0;
        }
        if veto_overtake != 0 {
            self.blinker_ignore = true;
            self.lane_change_ll_prob = 1.0;
            if self.ev4_enabled {
                self.ev4
                    .fork_cancel
                    .oppose(input, self.driver_blinker_state);
            }
        }
        if blocked {
            self.lane_change_state = State::Off;
            self.lane_change_direction = 0;
            self.turn_direction = 0;
            self.maneuver_type = Maneuver::None;
        } else {
            let mut new_type = match side.filter(|_| enabled) {
                Some(side) => classify(
                    input,
                    side,
                    self.turn_desire_state,
                    &self.atc_type,
                    self.maneuver_type,
                ),
                None => Maneuver::None,
            };
            if (self.tesla.enabled && self.tesla.app_direction != 0) || non_ev4_pre_lane_move {
                new_type = Maneuver::LaneChange;
            }
            if self.assistant.active.as_ref().is_some_and(|a| !a.began)
                && new_type != Maneuver::LaneChange
            {
                self.assistant.publish(now, "rejected", "not_a_lane_change");
                self.carrot_lane_change_count = 0;
                self.tesla.app_direction = 0;
                enabled = false;
                new_type = Maneuver::None;
            }
            // BlinkerLatchedTurn: the driver's lever replaces the speed/lane-line guess.
            let (lever_type, lever_undecided) = if driver_enabled && side.is_some() {
                lever_maneuver(lever, car.v_ego, self.config.latched_turn, forced_turn)
            } else {
                (None, false)
            };
            match lever_type {
                Some(LeverChoice::Turn) => new_type = Maneuver::Turn,
                Some(LeverChoice::LaneChange) => new_type = Maneuver::LaneChange,
                None => {}
            }
            if self.press_unmasked && new_type == Maneuver::Turn && atc != blinker {
                new_type = Maneuver::LaneChange;
            }
            // A turn pocket can pass the lane-width gate before it passes the turn gate.
            let neutral_lamp = self.kick_supported && input.indicator.valid
                && car.turn_signal_driver_valid && car.turn_signal_driver_direction == 0 && !confirmed;
            let distance = input.navigation.x_dist_to_turn;
            let pending_turn = atc_enabled && !self.waiting_driver_request
                && (!driver_enabled || neutral_lamp) && remote.is_none() && assistant_direction.is_none()
                && self.carrot_lane_change_count == 0 && self.tesla.app_direction == 0
                && self.lane_change_state == State::PreLaneChange
                && matches!((blinker, self.atc_type.as_str()), (1, "turn left") | (2, "turn right"))
                && (0.0..=40.0).contains(&distance);
            if pending_turn && new_type == Maneuver::Turn {
                let index = usize::from(blinker == 2);
                let blocked = input.ev4.as_ref().is_some_and(|r| r.oem_blind[index] || r.earlier_exit(distance, blinker));
                let counter = car.steering_pressed && if blinker == 1 { car.steering_torque < 0. } else { car.steering_torque > 0. };
                if !input.indicator.navigation_valid || !car.can_valid || blocked || counter || target_blindspot
                    || !side.is_some_and(|s| !s.side_object_detected && s.bsd_hold_counter == 0)
                    || !target_front_clear(input, index) {
                    new_type = Maneuver::LaneChange;
                }
            }
            lever_decided_turn = lever_type == Some(LeverChoice::Turn);
            if self.maneuver_type == Maneuver::LaneChange
                && new_type == Maneuver::Turn
                && (!matches!(
                    self.lane_change_state,
                    State::PreLaneChange | State::Starting
                ) || self.lane_change_state == State::Starting
                    && matches!(self.atc_type.as_str(), "turn left" | "turn right")
                    && self.lane_change_ll_prob < 0.01
                    && (self.crossing.since >= 0.0 || self.lane_change_timer >= 2.0))
            {
                self.maneuver_type = Maneuver::Turn;
                self.lane_change_state = State::Off;
            } else if matches!(self.lane_change_state, State::Off | State::PreLaneChange) {
                self.maneuver_type = new_type;
            }
            if enabled && self.maneuver_type == Maneuver::Turn && self.enable_turn_desires {
                self.lane_change_state = State::Off;
                if !turn_allowed {
                    self.turn_direction = 0;
                    self.lane_change_direction = 0;
                } else {
                    self.turn_direction = if blinker == 1 { 1 } else { 2 };
                    self.lane_change_direction = self.turn_direction;
                }
            } else {
                self.turn_direction = 0;
                match self.lane_change_state {
                    State::Off => {
                        let (eff_lane, eff_count) = self.effective_lane_position(input);
                        let confirmed_interior = eff_count > 0
                            && (blinker == 2 && eff_lane < eff_count
                                || blinker == 1 && eff_lane > 1);
                        if let Some(side) = side.filter(|side| {
                            let non_ev4_pre_lane_retry = non_ev4_freeway_pre_move
                                && atc_controlled
                                && !driver_enabled
                                && now - self.lane_change_busy_time >= 3.0
                                && now - self.atc_pre_lane_cancel_time >= 10.0
                                && crate::ev4::fresh_line(input)
                                && side.lane_change_available
                                && freeway_retry_dashed(
                                    side.lane_line_info_raw,
                                    blinker,
                                    car.can_valid
                                        && (input.ev4.as_ref().is_some_and(|r| r.known())
                                            || confirmed_interior),
                                );
                            let new_request = !self.prev_desire_enabled
                                || non_ev4_pre_lane_retry
                                || (self.ev4.merge_active() && ev4_automatic)
                                || (driver_enabled && (driver_changed || stalk_press == blinker));
                            enabled
                                && (if freeway_pre {
                                    self.ev4
                                        .prepare_requested(input, side, blinker, new_request)
                                } else {
                                    new_request
                                })
                                && !below_speed
                        }) {
                            if freeway_pre {
                                self.ev4.preparing(input, blinker);
                            }
                            self.lane_change_state = State::PreLaneChange;
                            self.lane_change_ll_prob = 1.0;
                            self.lane_change_delay = self.config.delay_tenths * 0.1;
                            self.auto_lane_change_enable =
                                (last_lane(side) && !stock_interior_lane) || stock_last_lane;
                            self.next_lane_change = false;
                        }
                    }
                    State::PreLaneChange => {
                        if let Some(side) = side {
                            self.lane_change_direction = blinker;
                            if self.next_lane_change && driver_enabled && stalk_press == blinker {
                                self.next_lane_change = false;
                            }
                            let torque = car.steering_pressed
                                && if blinker == 1 {
                                    car.steering_torque > 0.0
                                } else {
                                    car.steering_torque < 0.0
                                };
                            let bsd_active = side.bsd_hold_counter > 0 && self.config.bsd >= 0;
                            let clear = (side.lane_available || side.edge_available)
                                && !side.side_object_detected
                                && !bsd_active
                                && !side.rear.far_blocked()
                                && !side.rear.ttc_blocked();
                            let unverified =
                                driver_enabled && self.ev4.unverified_lamp == blinker;
                            let in_tunnel = input.ev4.as_ref().is_some_and(|r| r.prohibited);
                            // A new lane can trigger ATC, but must pass the current LaneLineCheck policy.
                            let atc_geometry_release =
                                atc_only && auto_trigger && side.lane_change_available_geom;
                            let line_release = (ramp_ready
                                || ((atc_requested && driver_enabled && !unverified)
                                    || atc_geometry_release)
                                    && clear)
                                && !(city_atc_auto && !city_dashed_ok)
                                && !in_tunnel;
                            // A fresh opening can also admit a repeat after a confirmed crossing. Keep
                            // dashed confirmation separate and never count a remote command as an opening.
                            let atc_repeat_ready = atc_dashed_ready
                                || (right_atc_lane_change
                                    && !atc_pre_lane_move
                                    && !(city_atc_auto && !city_dashed_ok)
                                    && atc_geometry_release
                                    && atc_inputs_clear
                                    && self.carrot_lane_change_count == 0
                                    && !matches!(side.lane_line_info_mod, 0 | 5));
                            if atc_only
                                && ((last_lane(side) && !stock_interior_lane)
                                    || (stock_last_lane
                                        && !(self.next_lane_change
                                            && (side.lane_available_trigger
                                                || side.lane_appeared))))
                            {
                                self.auto_lane_change_enable = true;
                            }
                            if !enabled || below_speed {
                                self.lane_change_state = State::Off;
                                self.lane_change_direction = 0;
                            } else {
                                let solid = self.config.line_check >= 2
                                    && !side.lane_change_available_geom
                                    && (side.lane_available || side.edge_available);
                                let block_released = side.lane_change_available_released
                                    && (driver_enabled || self.auto_lane_change_enable)
                                    && !retry_blocked;
                                let gate = (side.lane_change_available_geom
                                    && (self.lane_change_delay == 0.0 || self.ev4.fast_triggered()))
                                    || side.lane_line_info_edge_detect
                                    || solid
                                    || block_released
                                    || line_release;
                                let mut steering_wait = false;
                                let start = if solid {
                                    line_release
                                        || (torque && !(bsd_active && self.config.bsd == 1))
                                } else if bsd_active {
                                    torque && self.config.bsd != 1
                                } else if side.rear.far_blocked() || side.rear.ttc_blocked() {
                                    torque
                                } else if self.config.need_torque > 0
                                    || in_tunnel
                                    || (self.next_lane_change
                                        && !(atc_auto || atc_repeat_ready))
                                {
                                    // An ATC repeat can admit itself after dash confirmation.
                                    steering_wait = self.config.need_torque > 0 || !atc_only;
                                    torque
                                } else if unverified {
                                    steering_wait =
                                        !torque && (side.lane_change_available || line_release);
                                    torque && (side.lane_change_available || line_release)
                                } else if driver_enabled || atc_auto {
                                    side.lane_change_available || line_release
                                } else {
                                    (torque
                                        || (!atc_manual_only
                                            && (auto_trigger
                                                || side.lane_line_info_edge_detect
                                                || block_released
                                                || atc_dashed_ready
                                                || ramp_ready)))
                                        && (side.lane_change_available || line_release)
                                };
                                // Only automatic Tesla requests wait for their own
                                // echoed, physically confirmed lamp session.
                                let signal_ready = !self.tesla.enabled
                                    || driver_enabled
                                    || (self.tesla.signal_request_id != 0
                                        && car.auto_turn_signal_ready_request_id
                                            == self.tesla.signal_request_id);
                                // ATC geometry or a matching blinker can otherwise bypass
                                // lane_change_available through line_release. Only gate entry.
                                // Steering into the first change can outlast Finishing.
                                // A second ATC request still needs a confirmed crossing.
                                let unconfirmed_repeat = atc_only
                                    && self.next_lane_change
                                    && !self.atc_repeat_crossed
                                    || unconfirmed_side == blinker
                                        && !physical_driver
                                        && (atc_only || atc_pre_lane_move || self.tbt_lane_input);
                                // A cached lamp must not start a crossing. A missed frame
                                // alone does not cancel a crossing already in progress.
                                let mut can_start = vehicle_ready
                                    && !input.indicator.car_state_stale
                                    && !unconfirmed_repeat
                                    && gate
                                    && !yellow[usize::from(blinker == 2)]
                                    && start
                                    && !lever_undecided
                                    && signal_ready;
                                // NooLaneLineGuard: the NOO model sees a solid or yellow
                                // line on that side; the change waits for a dashed one.
                                self.noo_line_blocked = noo_line_guarded(
                                    self.config.noo_line_guard,
                                    driver_enabled,
                                    input.navigation.noo_line_block,
                                    blinker,
                                );
                                if self.ev4_enabled
                                    && self.config.ev4.prefer_second
                                    && self.ev4.keep_right_active()
                                    && !driver_enabled
                                {
                                    can_start &= ev4_automatic && self.lane_change_delay == 0.;
                                }
                                if self.noo_line_blocked || (pending_turn && !torque) {
                                    can_start = false;
                                }
                                let non_ev4_new_auto_move =
                                    non_ev4_pre_lane_move || non_ev4_left_auto;
                                if can_start && non_ev4_new_auto_move && !driver_enabled && !torque
                                {
                                    let oem_bsd = input
                                        .ev4
                                        .as_ref()
                                        .is_some_and(|r| r.oem_blind[usize::from(blinker == 2)]);
                                    let earlier = input.ev4.as_ref().is_some_and(|r| {
                                        r.earlier_exit(input.navigation.x_dist_to_turn, blinker)
                                    });
                                    let solid_hold_clear = !self.ev4_enabled
                                        || now >= self.ev4.solid_until(usize::from(blinker == 2));
                                    can_start = atc_dashed_ready
                                        && self.lane_change_delay == 0.0
                                        && !hold_route_lane
                                        && !earlier
                                        && !oem_bsd
                                        && solid_hold_clear;
                                }
                                if can_start && !self.ev4_enabled && atc_only && !torque {
                                    let oem_bsd = input
                                        .ev4
                                        .as_ref()
                                        .is_some_and(|r| r.oem_blind[usize::from(blinker == 2)]);
                                    let earlier = input.ev4.as_ref().is_some_and(|r| {
                                        r.earlier_exit(input.navigation.x_dist_to_turn, blinker)
                                    });
                                    can_start = !earlier && !oem_bsd && !hold_route_lane;
                                    // Raw 0 also occurs on cars without OEM lane-type input.
                                    // Retain their geometry path.
                                    if right_atc_lane_change && side.lane_line_info_raw != 0 {
                                        can_start = can_start
                                            && if matches!(side.lane_line_info_mod, 0 | 5) {
                                                atc_dashed_ready
                                            } else {
                                                atc_inputs_clear
                                            };
                                    }
                                }
                                if can_start
                                    && self.ev4_enabled
                                    && (atc_only || ev4_automatic && !ev4.passing)
                                    && !torque
                                {
                                    let opening = atc_only
                                        && !ev4_automatic
                                        && self.auto_lane_change_enable
                                        && auto_trigger
                                        && line_release
                                        && side.edge_available
                                        && (side.lane_appeared || side.lane_available_trigger);
                                    let pure_atc = atc_only && !freeway_pre;
                                    let stable_required = freeway_pre
                                        || pure_atc
                                            && !ramp_ready
                                            && (blinker == 1
                                                || (side.lane_line_info_raw != 0
                                                    && matches!(side.lane_line_info_mod, 0 | 5)));
                                    let city = city_atc_auto && !ramp_ready;
                                    can_start = !hold_route_lane
                                        && (!stable_required || atc_auto)
                                        && (!city || city_dashed_ok)
                                        && self.ev4.atc_clear_for(
                                            input,
                                            side,
                                            blinker,
                                            opening,
                                            ramp,
                                        );
                                }
                                let voluntary_rear_check = !driver_enabled
                                    && (self.ev4.pass_direction() != 0
                                        || self.ev4.keep_right_active());
                                if can_start && !torque {
                                    can_start = self.ev4.rear_gap_blocked & blinker == 0
                                        && (!voluntary_rear_check
                                            || input
                                                .ev4
                                                .as_ref()
                                                .is_none_or(|r| r.object_gap_ready(blinker)));
                                }
                                let mut risk_wait = false;
                                if can_start && self.ev4_enabled && !torque {
                                    self.ev4.receding =
                                        driver_enabled && side.rear.receding && target_blindspot;
                                    can_start = !self.ev4.lane_risk(input, side, blinker);
                                    risk_wait = !can_start;
                                }
                                if hold_route_lane && !torque {
                                    can_start = false;
                                }
                                let city_lines_lost = self.ev4_enabled
                                    && atc_only
                                    && !atc_controlled
                                    && input.ev4.as_ref().is_some_and(|r| !r.known())
                                    && matches!(self.atc_type.as_str(), "atc left" | "atc right")
                                    && !torque
                                    && assistant_direction.is_none()
                                    && self.city_recovery[usize::from(blinker == 2)] > 0;
                                if city_lines_lost {
                                    can_start = false;
                                }
                                let mut signal_wait = !signal_ready;
                                let pending_city_signal = self.ev4.city.pending();
                                let guidance_side = match self.atc_type.as_str() {
                                    "atc left" | "turn left prepare" => 1,
                                    "atc right" | "turn right prepare" => 2,
                                    _ => 0,
                                };
                                let explicit_remote =
                                    driver_enabled && self.bluetooth_lane_signal == blinker;
                                if !physical_driver
                                    && !explicit_remote
                                    && !(torque && !pending_city_signal)
                                    && (pending_city_signal
                                        || (guidance_side != 0
                                            && guidance_side == self.ev4.city.blocked_direction())
                                        || (city_side != 0
                                            && assistant_direction.is_none()
                                            && self.carrot_lane_change_count == 0))
                                {
                                    let city_automatic = (atc_only && !atc_manual_only)
                                        || (city_direction != 0 && city_pre_lane_move && can_start);
                                    let native_ev4 = self.native_city_signal && !self.kick_supported;
                                    let front_clear =
                                        target_front_clear(input, usize::from(blinker == 2));
                                    let radar_valid =
                                        input.ev4.as_ref().is_some_and(|r| r.radar_valid);
                                    city_checked = auto_allowed
                                        && !city_lines_lost
                                        && city_side == blinker
                                        && city_automatic
                                        && input.indicator.navigation_valid
                                        && input.indicator.valid
                                        && input.indicator.assistant_valid
                                        && !below_speed
                                        && self.config.need_torque == 0
                                        && !driver_enabled
                                        && physical_stalk_press == 0
                                        && assistant_direction.is_none()
                                        && self.carrot_lane_change_count == 0
                                        && (!self.next_lane_change || self.atc_repeat_crossed)
                                        && radar_valid
                                        && self.ev4.city.candidate(
                                            input,
                                            side,
                                            blinker,
                                            front_clear,
                                            atc_only,
                                            native_ev4,
                                            ev4_right_interior && !atc_controlled,
                                            city_eff_lane,
                                        );
                                    let ready = city_checked
                                        && self.ev4.city.ready(
                                            input,
                                            blinker,
                                            self.boundary_indicator.blocked,
                                            native_ev4,
                                        );
                                    if self.ev4.city.pending() {
                                        self.boundary_indicator.own(now, blinker);
                                        self.own_lamp_solo = false;
                                    }
                                    signal_wait |= city_checked && !ready;
                                    can_start &= ready
                                        && front_clear
                                        && side.lane_available
                                        && !side.side_object_detected;
                                    if can_start {
                                        self.ev4.city.clear(false);
                                    }
                                }
                                // Never let a line opening, remote command or torque-free setting
                                // substitute for a driver signal and matching steering input.
                                can_start &=
                                    auto_allowed || (driver_enabled && driver == blinker && torque);
                                if can_start
                                    && assistant_direction.is_some()
                                    && !self.tesla.enabled
                                    && self.assistant.signal_route() != "ordinary"
                                {
                                    // Reserve our lamp before publishing its intent: a
                                    // delayed blink must never become driver input.
                                    self.boundary_indicator.own(now, blinker);
                                    self.own_lamp_solo = false;
                                    let d = assistant_direction.as_deref().unwrap_or_default();
                                    can_start = self.assistant.request_signal(now, d, car);
                                    signal_wait = !can_start;
                                } else if !self.assistant.signal_id().is_empty() {
                                    // Once armed, losing admission cancels the attempt.
                                    can_start = false;
                                    self.assistant.publish(
                                        now,
                                        "rejected",
                                        "lane_conditions_changed",
                                    );
                                    self.carrot_lane_change_count = 0;
                                    self.lane_change_state = State::Off;
                                    self.lane_change_direction = 0;
                                }
                                // Diagnostics only. Report safety and route holds ahead of steering.
                                if !can_start && self.lane_change_state == State::PreLaneChange {
                                    let auto_atc = atc_only || atc_pre_lane_move;
                                    let road = input.ev4.as_ref();
                                    wait_reason = if bsd_active
                                        || auto_atc
                                            && (target_blindspot
                                                || road.is_some_and(|r| {
                                                    r.oem_blind[target_idx]
                                                        || r.vision_blind[target_idx]
                                                        || r.legacy_blind[target_idx]
                                                })
                                                || self.ev4_enabled
                                                    && now < self.ev4.oem_until(target_idx))
                                    {
                                        WaitReason::Blindspot
                                    } else if !vehicle_ready
                                        || auto_atc
                                            && (!input.indicator.navigation_valid
                                                || !input.indicator.valid
                                                || !input.indicator.assistant_valid
                                                || road.is_some_and(|r| {
                                                    !r.rear_available || !r.radar_valid
                                                }))
                                    {
                                        WaitReason::Inputs
                                    } else if side.rear.far_blocked()
                                        || side.rear.ttc_blocked()
                                        || self.ev4.rear_gap_blocked & blinker != 0
                                        || road.is_some_and(|r| {
                                            voluntary_rear_check && !r.object_gap_ready(blinker)
                                                || auto_atc && r.rear_block[target_idx]
                                        })
                                    {
                                        WaitReason::Rear
                                    } else if auto_atc
                                        && (!target_front_clear(input, target_idx)
                                            || self.ev4_enabled
                                                && road.is_some_and(|r| {
                                                    r.front[target_idx] > 0.
                                                        && r.front[target_idx] < 7.
                                                }))
                                    {
                                        WaitReason::Front
                                    } else if side.side_object_detected {
                                        WaitReason::Side
                                    } else if risk_wait {
                                        WaitReason::Clearance
                                    } else if in_tunnel {
                                        WaitReason::Restricted
                                    } else if hold_route_lane {
                                        WaitReason::Route
                                    } else if unconfirmed_repeat
                                        || auto_atc
                                            && self.ev4_enabled
                                            && road.is_some_and(|r| {
                                                r.controlled
                                                    && !self.ev4.previous_crossed(r, blinker)
                                            })
                                    {
                                        WaitReason::Crossing
                                    } else if lever_undecided {
                                        WaitReason::Lever
                                    } else if !auto_allowed
                                        && !(driver_enabled && driver == blinker)
                                    {
                                        WaitReason::DriverSignal
                                    } else if !(side.lane_available || side.edge_available) {
                                        WaitReason::Lane
                                    } else if city_lines_lost
                                        || auto_atc && !crate::ev4::fresh_line(input)
                                    {
                                        WaitReason::Line
                                    } else if self.noo_line_blocked
                                        || yellow[target_idx]
                                        || city_atc_auto && !city_dashed_ok
                                        || auto_atc
                                            && !atc_manual_only
                                            && retry_blocked
                                            && !ramp_ready
                                    {
                                        WaitReason::Dashed
                                    } else if (!side.lane_change_available_geom && !line_release)
                                        || (auto_atc
                                            && self.ev4_enabled
                                            && !ramp_ready
                                            && !short_ready
                                            && now < self.ev4.solid_until(target_idx))
                                    {
                                        WaitReason::Line
                                    } else if self.lane_change_delay > 0.
                                        && !self.ev4.fast_triggered()
                                    {
                                        WaitReason::Delay
                                    } else if signal_wait {
                                        WaitReason::Signal
                                    } else if gate
                                        && !torque
                                        && (steering_wait
                                            || atc_manual_only
                                            || pending_turn
                                            || !auto_allowed)
                                    {
                                        WaitReason::Steering
                                    } else if auto_atc
                                        && !atc_auto
                                        && !atc_dashed_ready
                                        && (self.atc_dashed_count > 0
                                            || self.ev4.confirming_dashes(target_idx))
                                    {
                                        WaitReason::Dashed
                                    } else {
                                        WaitReason::None
                                    };
                                }
                                if can_start {
                                    if city_direction != 0 && city_pre_lane_move {
                                        let (city_start, city_count) =
                                            self.effective_city_lane_position(input);
                                        if city_count > 0 {
                                            let lane = i16::from(city_start);
                                            self.ev4.city_pre_lane_start = if city_direction == 1 {
                                                -lane
                                            } else {
                                                lane
                                            };
                                        }
                                    }
                                    self.ev4_manual_bsd_start = driver_enabled
                                        && driver == blinker
                                        && !self.tbt_lane_input
                                        && torque
                                        && (bsd_active
                                            || [car.left_blindspot, car.right_blindspot]
                                                [target_idx]);
                                    self.ev4.watch = self.ev4_enabled
                                        && !torque
                                        && crate::ev4::Policy::inside_lane(input);
                                    self.ev4.begin_ramp_preparation(
                                        input,
                                        freeway_pre && blinker == 2 && !torque,
                                    );
                                    if ev4_automatic {
                                        self.ev4.admitted(ev4, input);
                                    }
                                    if !driver_enabled
                                        && self.config.ev4.kick_model
                                        && !car.left_blinker
                                        && !car.right_blinker
                                    {
                                        self.boundary_indicator.own(now, blinker);
                                        self.own_lamp_solo = false;
                                    }
                                    self.lane_change_state = State::Starting;
                                }
                            }
                        } else {
                            self.lane_change_state = State::Off;
                            self.lane_change_direction = 0;
                        }
                    }
                    State::Starting => {
                        // A press before the centre crossed the line re-lights this
                        // change's lamp and is ignored, never a second request.
                        let since = self
                            .crossing
                            .update(&input.model.lane_lines, self.lane_change_direction == 1);
                        if stalk_press != 0 && since >= 0.0 {
                            self.queued_lane_change = stalk_press;
                        }
                        self.lane_change_ll_prob =
                            maximum(self.lane_change_ll_prob - 2.0 * DT, 0.0);
                        if input.lane_change_prob < 0.02 && self.lane_change_ll_prob < 0.01 {
                            self.lane_change_state = State::Finishing;
                            self.finishing_timer = 0.0;
                        }
                    }
                    State::Finishing => {
                        self.finishing_timer += DT;
                        if stalk_press != 0
                            && (self.crossing.since >= 0.0
                                || self.finishing_timer >= STALK_QUEUE_GUARD_S)
                        {
                            self.queued_lane_change = stalk_press;
                        }
                        self.lane_change_ll_prob = minimum(self.lane_change_ll_prob + DT, 1.0);
                        if self.lane_change_ll_prob > 0.99 {
                            normal_finish = true;
                            self.display_position.completed(self.lane_change_direction);
                            if self.ev4_enabled {
                                self.ev4
                                    .crossed_lane(self.lane_change_direction, &self.config.ev4);
                            } else {
                                self.ev4.completed_lane_non_ev4(self.lane_change_direction);
                            }
                            self.lane_change_direction = 0;
                            if enabled {
                                self.lane_change_state = State::PreLaneChange;
                                self.next_lane_change =
                                    !(driver_enabled && self.queued_lane_change == blinker);
                                self.atc_repeat_crossed = self.crossing.since >= 0.0;
                                if right_atc_lane_change {
                                    // Re-arm only at the new last lane. The previous opening may still be visible.
                                    self.auto_lane_change_enable = false;
                                }
                                self.queued_wait = 0.0;
                            } else {
                                self.lane_change_state = State::Off;
                            }
                        }
                    }
                }
            }
        }
        if matches!(self.lane_change_state, State::Off | State::PreLaneChange) {
            self.lane_change_timer = 0.0;
        } else {
            self.lane_change_timer += DT;
        }
        self.left.commit_last();
        self.right.commit_last();
        self.prev_desire_enabled = enabled;
        // A retained direction must still cancel on opposing torque even after
        // the live blinker or ATC cue drops. Python checks both sources
        // independently (desire_helper.py).
        let indicates = |d| blinker == d || self.lane_change_direction == d;
        let against = car.steering_pressed
            && ((car.steering_torque < 0.0 && indicates(1))
                || (car.steering_torque > 0.0 && indicates(2)));
        if !city_checked && self.ev4.city.pending() {
            self.ev4.city.clear(true);
            self.auto_turn_signal = 0;
            if self.lane_change_state == State::PreLaneChange && !physical_driver {
                self.lane_change_state = State::Off;
                self.lane_change_direction = 0;
            }
        }
        if self.lane_change_state != State::Off {
            self.lane_change_busy_time = now;
            if self.ev4_enabled {
                self.ev4.note_busy(now);
            }
        }
        let cancelled_maneuver = against && self.lane_change_state != State::Off;
        if cancelled_maneuver {
            self.ev4_cancel_reason = 2;
            if self.carrot_lane_change_count > 0 && self.carrot_blinker_state != 0 {
                self.vetoed_pulse_side = self.carrot_blinker_state;
                self.vetoed_pulse_frames = self.carrot_lane_change_count;
                self.carrot_lane_change_count = 0;
            }
            self.lane_change_direction = 0;
            self.lane_change_state = State::Off;
            self.blinker_ignore = true;
            self.atc_dashed_count = 0;
            self.atc_repeat_crossed = false;
            self.next_lane_change = false;
        }
        if (cancelled_maneuver || cancel_atc_change) && atc_pre_lane_move {
            self.atc_pre_lane_cancel_time = now;
        }
        if matches!(self.lane_change_state, State::Off | State::PreLaneChange) {
            self.crossing = LaneCrossing::default();
        }
        if self.lane_change_state == State::PreLaneChange && self.queued_lane_change != 0 {
            self.queued_wait += DT;
        }
        if self.lane_change_state == State::Off
            || (self.lane_change_state == State::Starting && previous_state == State::PreLaneChange)
            || (self.lane_change_state == State::PreLaneChange
                && (self.queued_wait >= LEVER_REQUEST_WAIT_S || self.queued_lane_change != blinker))
        {
            self.queued_lane_change = 0;
        }
        if self.double_tap_side != 0 {
            let changing = matches!(self.lane_change_state, State::Starting | State::Finishing);
            let since_press = self
                .last_press_frame
                .map_or(f64::INFINITY, |prev| self.frame.saturating_sub(prev) as f64 * DT);
            if (self.lane_change_state == State::Off && since_press > 1.0)
                || (blinker != 0 && blinker != self.double_tap_side)
            {
                self.double_tap_side = 0;
            } else if changing && previous_state != State::PreLaneChange {
                self.queued_lane_change = self.double_tap_side;
                self.double_tap_side = 0;
                self.queued_from_double = true;
            }
        }
        self.queued_from_double = self.queued_from_double && self.queued_lane_change != 0;
        self.lane_change_double = self.double_tap_side != 0 || self.queued_from_double;
        let hold = self.lever_wait.update_hold(self.lane_change_state, blinker);
        self.blinker_hold_direction = if self.queued_lane_change != 0 {
            self.queued_lane_change
        } else {
            hold
        };
        // Initial and repeat entries have a selected side before the control direction is set.
        self.lane_change_alert_direction =
            if self.lane_change_state == State::PreLaneChange && matches!(blinker, 1 | 2) {
                blinker
            } else {
                0
            };
        self.lane_change_wait_reason = if self.lane_change_alert_direction != 0 {
            wait_reason
        } else {
            WaitReason::None
        };
        self.lever_turn = lever_decided_turn && self.turn_direction != 0;
        self.desire = if self.turn_direction != 0 {
            self.lane_change_direction = self.turn_direction;
            self.turn_direction
        } else if matches!(self.lane_change_state, State::Starting | State::Finishing)
            && self.lane_change_direction != 0
        {
            self.lane_change_direction + 2
        } else {
            0
        };
        if self.tesla.enabled {
            self.tesla_auto_signal(input, atc_enabled, atc, driver, previous_state);
            if self.lane_change_state == State::Off || self.tesla.lane_completed {
                self.tesla.app_direction = 0;
            }
        }
        // Missing feedback is not completion; the caller reports unknown.
        let phase = match self.lane_change_state {
            State::Off => "off",
            State::PreLaneChange => "preLaneChange",
            State::Starting => "laneChangeStarting",
            State::Finishing => "laneChangeFinishing",
        };
        let direction = match self.lane_change_direction {
            1 => "left",
            2 => "right",
            _ => "none",
        };
        let crossed = self.crossing.since >= 0.;
        self.assistant.after(now, phase, direction, crossed);
        if matches!(self.lane_change_state, State::Off | State::Starting) {
            self.keep_pulse_timer = 0.0;
        } else if self.lane_change_state == State::PreLaneChange {
            self.keep_pulse_timer += DT;
            if self.keep_pulse_timer > 1.0 {
                self.keep_pulse_timer = 0.0;
            } else if matches!(self.desire, 5 | 6) {
                self.desire = 0;
            }
        }
        // Origin is latched before injected lamps can look like driver input.
        // preLaneChange is excluded: indicate only actual lane changes.
        let changing = matches!(self.lane_change_state, State::Starting | State::Finishing);
        if crossing && !changing {
            let completed = normal_finish && self.ev4_cancel_reason == 0;
            self.ev4_change_end = match (completed, previously_crossed) {
                (false, _) => 3,
                (true, false) => 2,
                (true, true) => 1,
            };
            self.atc_crossing.finish(
                self.atc_lane_change,
                previous_direction,
                completed,
                previously_crossed,
            );
        }
        // Record the initiator once: a matching route or releasing the driver's
        // lever during a manual change must not make it an ATC announcement
        // (carrot 1aebc9dc4).
        if !changing {
            self.atc_lane_change = false;
            self.ev4_manual_bsd_start = false;
            self.auto_overtake_direction = 0;
            self.keep_right_lane_change = false;
        } else if !matches!(previous_state, State::Starting | State::Finishing) {
            self.auto_overtake_direction = 0;
            self.keep_right_lane_change = false;
            if !driver_enabled
                && physical_stalk_press == 0
                && remote.is_none()
                && self.tesla.app_direction == 0
            {
                if self.ev4.pass_direction() == 1 && self.lane_change_direction == 1 {
                    self.auto_overtake_direction = 1;
                } else if self.ev4.pass_direction() == 2 && self.lane_change_direction == 2 {
                    self.auto_overtake_direction = 2;
                } else if self.ev4.keep_right_active() && self.lane_change_direction == 2 {
                    self.keep_right_lane_change = true;
                }
            }
            self.atc_lane_change = assistant_direction.is_none()
                && self.tesla.app_direction == 0
                && self.carrot_lane_change_count == 0
                && ((atc_enabled && !driver_enabled && (atc_only || atc_pre_lane_move))
                    || (self.tbt_lane_input && driver_enabled && physical_stalk_press == 0));
            if self.ev4_enabled && self.atc_lane_change {
                self.atc_crossing.start(self.lane_change_direction, input);
            }
        }
        let turning = matches!(self.desire, 1 | 2);
        let city_waiting =
            self.ev4.city.request_ns() != 0 && self.lane_change_state == State::PreLaneChange;
        let continuing = if self.auto_turn_signal_lane_change {
            changing || city_waiting
        } else {
            turning
        };
        if input.navigation.atc_blocked
            || !continuing
            || self.lane_change_direction != self.auto_turn_signal
        {
            self.auto_turn_signal = 0;
        }
        if self.auto_turn_signal == 0 && atc_enabled && !driver_enabled && self.atc_active == 1 {
            if turning && matches!(self.atc_type.as_str(), "turn left" | "turn right") {
                self.auto_turn_signal = self.lane_change_direction;
                self.auto_turn_signal_lane_change = false;
            } else if city_waiting
                || (self.lane_change_state == State::Starting
                    && (atc_only
                        || city_side != 0
                        || city_direction != 0
                        || atc_pre_lane_move))
            {
                self.auto_turn_signal = self.lane_change_direction;
                self.auto_turn_signal_lane_change = true;
            }
        }
        let auto_lc_signal = self.auto_turn_signal == 0
            && self.lane_change_state == State::Starting
            && matches!(self.lane_change_direction, 1 | 2)
            && !driver_enabled
            && physical_stalk_press == 0
            && remote.is_none()
            && assistant_direction.is_none()
            && self.tesla.app_direction == 0
            && (self.auto_overtake_direction != 0
                || self.keep_right_lane_change
                || self.ev4.merge_active());
        if auto_lc_signal {
            self.auto_turn_signal = self.lane_change_direction;
            self.auto_turn_signal_lane_change = true;
        }
        {
            let allowed = self.config.ev4.kick_model
                && !input.navigation.atc_blocked
                && !changing
                && self.desire_disable_count == 0
                && !driver_enabled
                && !self.blinker_ignore
                && self.atc_active != 2;
            let fork_veto = if self.ev4_enabled {
                self.ev4.fork_cancel.veto()
            } else {
                0
            };
            let (lamp, completed) = self.ev4_lamp.update(
                input,
                &self.atc_type,
                self.boundary_indicator.blocked,
                self.turn_disable_count != 0,
                allowed,
                fork_veto,
            );
            if lamp != 0 {
                self.boundary_indicator.own(now, lamp);
                self.own_lamp_solo = false;
                self.auto_turn_signal = lamp;
                self.auto_turn_signal_lane_change = false;
            } else if self.config.ev4.kick_model
                && !self.auto_turn_signal_lane_change
                && self.auto_turn_signal == completed
            {
                self.auto_turn_signal = 0;
            }
        }
        if self.ev4_enabled {
            if cancelled_maneuver || cancel_atc_change {
                self.ev4
                    .fork_cancel
                    .oppose(input, self.driver_blinker_state);
                self.ev4.driver_cancel(now, freeway_pre);
            }
        } else if cancelled_maneuver || cancel_atc_change {
            self.ev4.cancel_by_countersteer(&self.config.ev4);
        }
        if matches!(previous_state, State::Starting | State::Finishing)
            && matches!(self.lane_change_state, State::Off | State::PreLaneChange)
        {
            self.ev4.finished(
                previous_state == State::Finishing && self.lane_change_ll_prob > 0.99,
                previously_crossed,
                input,
                &self.config.ev4,
            );
        }
        self.lane_echo.update(
            now,
            self.auto_turn_signal,
            self.auto_turn_signal_lane_change,
        );
        self.city_lane_signal_request_ns = self.ev4.city.request_ns();
        Ok(self.desire)
    }
}

/// NooLaneLineGuard: whether a lane change toward `blinker` (1 left, 2 right)
/// waits on the NOO aux head's solid or yellow line. 1 holds automatic
/// changes only, 2 the driver's too.
pub fn noo_line_guarded(guard: i32, driver: bool, block: [bool; 2], blinker: u8) -> bool {
    let side = match blinker {
        1 => block[0],
        2 => block[1],
        _ => false,
    };
    side && (guard >= 2 || (guard == 1 && !driver))
}

/// Minimum front gap and 3 s closing projection for ATC lane-change admission
/// (matches `desire_lib/atc_gap.py`).
const ATC_FRONT_GAP_MIN_M: f64 = 5.0;
const ATC_FRONT_PREDICT_SEC: f64 = 3.0;

fn target_front_clear(input: &Input, side: usize) -> bool {
    let v_ego = input.car.v_ego;
    let lead_clear = |lead: &crate::types::Lead| {
        if !lead.status {
            return true;
        }
        if !lead.d_rel.is_finite() {
            return false;
        }
        if lead.d_rel < 0.0 {
            return true;
        }
        let v_rel = lead.v_relative(v_ego);
        v_rel.is_finite()
            && lead.d_rel >= ATC_FRONT_GAP_MIN_M
            && lead.d_rel + v_rel * ATC_FRONT_PREDICT_SEC >= ATC_FRONT_GAP_MIN_M
    };
    let ev4_tracks_clear = input.ev4.as_ref().is_none_or(|r| {
        r.radar_valid
            && r.tracks[side].iter().filter(|t| !t.cut_in).all(|t| {
                t.distance.is_finite()
                    && (t.distance < 0.0
                        || (t.relative.is_finite()
                            && t.distance >= ATC_FRONT_GAP_MIN_M
                            && t.distance + t.relative * ATC_FRONT_PREDICT_SEC
                                >= ATC_FRONT_GAP_MIN_M))
            })
    });
    ev4_tracks_clear
        && lead_clear(&input.leads[side])
        && input.objects[side].iter().all(lead_clear)
}

fn freeway_retry_dashed(line: i32, direction: u8, has_navi_lane: bool) -> bool {
    if has_navi_lane {
        matches!(line, 10 | 15 | 20 | 25) || direction == 2 && line == 35
    } else {
        matches!(line, 10 | 15 | 30 | 35)
    }
}

fn last_lane(side: &SideState) -> bool {
    side.lane_exist_count.counter <= 0 && !side.lane_change_available_geom
}

fn classify(
    input: &Input,
    side: &SideState,
    turn_desire: bool,
    atc: &str,
    old: Maneuver,
) -> Maneuver {
    let speed = input.car.v_ego * 3.6;
    let mut score = i32::from(speed < 30.0 || (speed < 40.0 && input.car.a_ego < -1.0));
    score += i32::from(speed < 40.0 && !side.lane_available && !side.edge_available);
    score += i32::from(speed < 40.0 && side.lane_exist_count.counter < 10);
    score += i32::from(turn_desire);
    if matches!(atc, "turn left" | "turn right") {
        score += 2;
    } else if matches!(atc, "fork left" | "fork right" | "atc left" | "atc right") {
        score -= 2;
    }
    if score >= 2 {
        let imminent = matches!(atc, "turn left" | "turn right")
            && (0.0..=20.0).contains(&input.navigation.x_dist_to_turn)
            && speed < 35.0
            && !side.lane_available;
        if side.dist_to_edge_far > 4.0 || imminent {
            Maneuver::Turn
        } else {
            old
        }
    } else {
        Maneuver::LaneChange
    }
}

#[cfg(test)]
mod atc_last_lane_tests {
    use super::DesireHelper;
    use crate::types::Navigation;

    fn blink(kind: &str, right_last: bool, distance: f64) -> u8 {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        // last_lane: no outer line for a while and no room to the edge
        helper.right.lane_exist_count.counter = if right_last { -5 } else { 5 };
        helper.right.lane_available = !right_last;
        helper.right.lane_change_available_geom = !right_last;
        let navigation = Navigation {
            atc_type: kind.into(),
            x_dist_to_turn: distance,
            ..Navigation::default()
        };
        helper
            .atc_blinker(&navigation, 0, None, Default::default(), 0)
            .0
    }

    #[test]
    fn atc_and_fork_always_blink_regardless_of_last_lane_or_distance() {
        assert_eq!(blink("atc right", true, 190.), 2);
        assert_eq!(blink("atc right", true, 90.), 2);
        assert_eq!(blink("atc right", false, 190.), 2);
        assert_eq!(blink("atc right", true, 45.), 2);
        assert_eq!(blink("atc left", false, 45.), 1);
        assert_eq!(blink("turn right", true, 190.), 2);
        assert_eq!(blink("fork right", true, 190.), 2);
    }

    #[test]
    fn rust_only_merge_atc_types_are_ignored_like_main() {
        assert_eq!(blink("merge left", false, 100.), 0);
        assert_eq!(blink("merge right", false, 100.), 0);
    }
}

#[cfg(test)]
mod lane_command_tests {
    use super::DesireHelper;
    use crate::types::Navigation;

    #[test]
    fn only_left_or_right_lane_change_commands_request_a_side() {
        for (argument, expected) in [
            ("LEFT", 1),
            ("RIGHT", 2),
            ("", 0),
            ("CANCEL", 0),
            ("left", 0),
        ] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            let navigation = Navigation {
                command_index: 7,
                command: "LANECHANGE".into(),
                argument: argument.into(),
                ..Navigation::default()
            };
            let (blinker, _) = helper.atc_blinker(&navigation, 0, None, Default::default(), 0);
            assert_eq!(blinker, expected, "{argument:?}");
            assert_eq!(helper.carrot_cmd_index_last, 7, "{argument:?} is consumed");
        }
    }
}

#[cfg(test)]
mod classify_tests {
    use super::{classify, Maneuver};
    use crate::{side::SideState, types::Input};

    #[test]
    fn near_edge_turn_requires_an_imminent_navigation_turn_without_an_outer_lane() {
        let mut side = SideState::new("right");
        side.dist_to_edge_far = 2.5;
        let mut input = Input::default();
        input.car.v_ego = 20. / 3.6;
        for (distance, lane, expected) in [
            (21., false, Maneuver::LaneChange),
            (20., false, Maneuver::Turn),
            (0., false, Maneuver::Turn),
            (-1., false, Maneuver::LaneChange),
            (10., true, Maneuver::LaneChange),
        ] {
            input.navigation.x_dist_to_turn = distance;
            side.lane_available = lane;
            assert_eq!(
                classify(&input, &side, false, "turn right", Maneuver::LaneChange),
                expected
            );
        }
    }

    #[test]
    fn near_edge_retains_old_maneuver_for_all_cars_until_edge_opens_or_imminent() {
        let mut side = SideState::new("left");
        side.dist_to_edge_far = 2.5; // centre line of a two-way road
        let mut input = Input::default();
        for kph in [15., 29., 35.] {
            input.car.v_ego = kph / 3.6;
            let got = classify(&input, &side, true, "", Maneuver::None);
            assert_eq!(got, Maneuver::None, "{kph}");
        }
        // Imminent ATC turn (< 35 kph, 0..=20 m, no outer lane) turns even with near edge.
        for (kph, distance, lane, expected) in [
            (34., 15., false, Maneuver::Turn),
            (35., 15., false, Maneuver::LaneChange),
            (34., 21., false, Maneuver::LaneChange),
            (34., 15., true, Maneuver::LaneChange),
        ] {
            input.car.v_ego = kph / 3.6;
            input.navigation.x_dist_to_turn = distance;
            side.lane_available = lane;
            let got = classify(&input, &side, false, "turn right", Maneuver::LaneChange);
            assert_eq!(got, expected, "{kph} {distance} lane {lane}");
        }
        side.lane_available = false;
        side.dist_to_edge_far = 5.;
        input.car.v_ego = 35. / 3.6;
        assert_eq!(
            classify(&input, &side, true, "", Maneuver::None),
            Maneuver::Turn
        );
    }
}

#[cfg(test)]
mod pocket_tests {
    use super::DesireHelper;
    use crate::types::{Config, Input, State};

    const N: usize = 33;

    /// Ego lane ±1.75 m. Before the pocket opens the left road edge (the
    /// centre-line bollards) is right next to the left line and no outer line
    /// is seen; once it opens a left lane 3.5 m wide appears.
    fn input(kph: f64, atc: &str, pocket_open: bool) -> Input {
        let mut input = Input {
            lateral_active: true,
            ..Input::default()
        };
        input.car.v_ego = kph / 3.6;
        input.car.drive = true;
        input.car.turn_signal_driver_valid = true;
        input.navigation.atc_type = atc.into();
        input.navigation.x_dist_to_turn = 45.;
        let line = |y: f64| vec![y; N];
        input.model.lane_lines = [line(-5.25), line(-1.75), line(1.75), line(5.25)];
        input.model.lane_line_probs = [if pocket_open { 0.9 } else { 0.0 }, 0.9, 0.9, 0.0];
        input.model.road_edges = [line(if pocket_open { -5.6 } else { -2.0 }), line(5.6)];
        input.model.orientation_rate_z = vec![0.; N];
        input
    }

    fn step(helper: &mut DesireHelper, input: &Input) {
        helper
            .update(input, Config::default, |_| None)
            .expect("valid model");
    }

    fn run(helper: &mut DesireHelper, input: &Input, frames: usize) {
        for _ in 0..frames {
            step(helper, input);
        }
    }

    /// The comma's own journalled lamp read every frame masks the lamp and does
    /// not look like a driver cancel on an active ATC request.
    #[test]
    fn the_commas_own_lamp_does_not_cancel_an_atc_lane_request() {
        let mut helper = DesireHelper::new(true, None).with_oem_bsm(true, false);
        let mut now = 100.;
        let mut frame = |helper: &mut DesireHelper, lamp: bool, journal: Option<(f64, i64)>| {
            now += 0.05;
            let mut input = input(60., "atc left", false);
            input.indicator.now = now;
            input.indicator.valid = true;
            input.indicator.journal = journal;
            input.car.left_blinker = lamp;
            step(helper, &input);
            now
        };
        let mut last = 0.;
        for _ in 0..3 {
            last = frame(&mut helper, false, None);
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        assert_ne!(helper.frame % 20, 0, "not on a config frame");
        // The card starts SPAS and journals ownership; the lamp follows.
        let stamp = last + 0.01;
        frame(&mut helper, false, Some((stamp, 1)));
        for _ in 0..40 {
            frame(&mut helper, true, Some((stamp, 1)));
        }
        assert_eq!(
            helper.lane_change_state,
            State::PreLaneChange,
            "owned lamp stays masked"
        );
    }

    #[test]
    fn atc_lane_change_exits_below_lane_change_speed() {
        for atc in ["atc left", "atc right"] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            let closed = |kph: f64| {
                let mut i = input(kph, atc, false);
                if atc == "atc right" {
                    i.model.road_edges[1] = vec![2.0; N];
                }
                i
            };
            run(&mut helper, &closed(65.), 40);
            assert_eq!(helper.lane_change_state, State::PreLaneChange, "{atc}");
            run(&mut helper, &closed(29.), 5);
            assert_eq!(helper.lane_change_state, State::Off, "{atc} at 29 kph");
            run(&mut helper, &input(20., atc, true), 20);
            assert_eq!(helper.lane_change_state, State::Off, "{atc} open at 20 kph");
            let mut nudge = input(20., atc, true);
            nudge.car.steering_pressed = true;
            nudge.car.steering_torque = if atc == "atc left" { 1. } else { -1. };
            run(&mut helper, &nudge, 5);
            assert_eq!(helper.lane_change_state, State::Off, "{atc} nudge at 20 kph");
        }
    }

    /// Route 00000cf5, 120 s: a one-touch to the right beside a car. The card's
    /// SPAS took over the lamp as the lever came back and journalled it; the
    /// request was dropped 0.2 s after the press and the driver steered across.
    fn tapped(solo: bool, frames: usize, alongside: usize) -> (DesireHelper, Option<usize>) {
        let mut helper = DesireHelper::new(true, None).with_oem_bsm(true, false);
        run(&mut helper, &middle_lane(60., ""), 10);
        let mut started = None;
        for i in 0..frames {
            let mut input = middle_lane(60., "");
            input.indicator.now = 100. + i as f64 * 0.05;
            input.indicator.valid = true;
            input.indicator.journal_solo = solo;
            // pressed for 0.15 s; the comma journals the lamp as it is released
            input.car.stalk_counts = [0, 1];
            input.car.blinker_lever = u8::from(i < 3);
            input.car.right_blinker = i >= 1;
            input.car.can_valid = true;
            input.car.right_blindspot = i < alongside;
            input.indicator.journal = (i >= 3).then_some((100.15, 2));
            step(&mut helper, &input);
            if helper.lane_change_state == State::Starting && started.is_none() {
                started = Some(i);
            }
        }
        (helper, started)
    }

    #[test]
    fn the_drivers_press_survives_the_comma_keeping_its_lamp_lit() {
        // the car alongside leaves after 1 s: the change starts
        let (_, started) = tapped(true, 75, 20);
        assert!(started.is_some_and(|i| i > 20), "{started:?}");
        // it stays alongside: the request ends with the one-touch, 4 s on
        let (helper, started) = tapped(true, 75, 999);
        assert_eq!(started, None);
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        let (helper, started) = tapped(true, 100, 999);
        assert_eq!(started, None);
        assert_eq!(helper.lane_change_state, State::Off);
        // and does not come back while the lamp is still the comma's
        assert_eq!(tapped(true, 140, 110).1, None);
    }

    #[test]
    fn one_press_is_one_lane_change() {
        // the lamp stays lit by the comma after the change: no second one
        let (helper, started) = tapped(true, 160, 0);
        assert!(started.is_some());
        assert_ne!(helper.lane_change_state, State::PreLaneChange);
    }

    #[test]
    fn an_unmasked_press_never_turns_and_never_cancels_atc_for_good() {
        let frame = |i: usize, kph: f64, atc: &str, side: u8| {
            let mut input = middle_lane(kph, atc);
            input.indicator.now = 100. + i as f64 * 0.05;
            input.indicator.valid = true;
            input.indicator.journal_solo = true;
            input.indicator.journal = Some((99.9, 3));
            input.car.can_valid = true;
            input.car.stalk_counts = [u8::from(side == 1), u8::from(side == 2)];
            input.car.left_blinker = side == 1;
            input.car.right_blinker = side == 2;
            input
        };
        // 29 km/h: hidden, no turn; 31 km/h braking: a lane change waits, no turn
        for (kph, waits) in [(29., false), (31., true)] {
            let mut helper = DesireHelper::new(true, None).with_oem_bsm(true, false);
            step(&mut helper, &frame(0, kph, "", 0));
            for i in 1..20 {
                let mut input = frame(i, kph, "", 2);
                input.car.a_ego = -1.5;
                input.model.desire_state[2] = 0.5;
                input.model.road_edges[1] = vec![2.2; N];
                input.model.lane_line_probs[3] = 0.;
                step(&mut helper, &input);
                assert!(!matches!(helper.desire, 1 | 2), "{kph} turned");
            }
            assert_eq!(
                helper.lane_change_state == State::PreLaneChange,
                waits,
                "{kph}"
            );
        }
        // a left tap just before "atc right": ATC yields, then asks again
        let mut helper = DesireHelper::new(true, None).with_oem_bsm(true, false);
        step(&mut helper, &frame(0, 60., "", 0));
        let mut left = frame(1, 60., "", 1);
        left.car.left_blindspot = true;
        step(&mut helper, &left);
        let mut left = frame(2, 60., "atc right", 1);
        left.car.left_blindspot = true;
        step(&mut helper, &left);
        assert_ne!(helper.atc_active, 2);
    }

    #[test]
    fn a_press_seen_while_the_comma_may_move_the_lever_is_not_the_drivers() {
        // the masked lamp was lit by tapping the lever on B-CAN: its echo
        // raises the counter too
        for (solo, expected) in [(false, 0), (true, 2)] {
            let mut helper = DesireHelper::new(true, None).with_oem_bsm(true, false);
            let mut input = middle_lane(60., "");
            input.indicator.now = 100.;
            input.indicator.valid = true;
            input.indicator.journal_solo = solo;
            input.indicator.journal = Some((99.99, 2));
            input.car.can_valid = true;
            step(&mut helper, &input);
            input.indicator.now = 100.1;
            input.car.stalk_counts = [0, 1];
            input.car.right_blinker = true;
            step(&mut helper, &input);
            assert_eq!(helper.driver_blinker_state, expected, "solo {solo}");
        }
    }

    #[test]
    fn navigation_turn_emits_desire_immediately_without_near_or_stop_line_hold() {
        for (kind, info, side) in [("turn left", 1, 1), ("turn right", 2, 2)] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            let mut turn = input(20., kind, false);
            turn.navigation.x_turn_info = info;
            // Far road edge classifies as Turn even at 34 m with stop_line_m / noo_turn_lines set.
            turn.navigation.x_dist_to_turn = 34.;
            turn.navigation.stop_line_m = Some(15.);
            turn.navigation.noo_turn_lines = Some([true, true]);
            turn.model.road_edges = [vec![-6.5; N], vec![6.5; N]];
            run(&mut helper, &turn, 5);
            assert_eq!(helper.desire, side, "{kind}: immediate desire at 34 m");
            assert_eq!(helper.auto_turn_signal, side, "{kind}: auto turn signal");
        }
        // Imminent turn (<= 20 m, < 35 kph, no outer lane) turns even with a near road edge.
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut imminent = input(20., "turn left", false);
        imminent.navigation.x_dist_to_turn = 15.;
        run(&mut helper, &imminent, 5);
        assert_eq!(helper.desire, 1, "imminent turnLeft");
    }

    fn turning(kph: f64, atc: &str, rate: f64, wheel: f64) -> Input {
        turning_ahead(kph, atc, rate, rate * 0.5, wheel)
    }

    /// The model's yaw rate now (`rate`) and from 1 s ahead (`ahead`).
    fn turning_ahead(kph: f64, atc: &str, rate: f64, ahead: f64, wheel: f64) -> Input {
        let mut input = input(kph, atc, false);
        input.navigation.x_dist_to_turn = 15.;
        input.model.orientation_rate_z =
            (0..N).map(|i| if i < 10 { rate } else { ahead }).collect();
        input.car.steering_angle_deg = wheel;
        input
    }

    /// Three lanes, the car in the middle: a lane already exists on both sides.
    fn middle_lane(kph: f64, atc: &str) -> Input {
        let mut input = input(kph, atc, false);
        input.model.lane_line_probs = [0.9; 4];
        input.model.road_edges = [vec![-8.75; N], vec![8.75; N]];
        input
    }

    /// Middle lane with fresh OEM white dashed right line (exact origin/main right-ATC path).
    fn dashed_right(kph: f64, atc: &str, now: f64) -> Input {
        let mut input = middle_lane(kph, atc);
        input.indicator.now = now;
        input.indicator.valid = true;
        input.indicator.assistant_valid = true;
        input.indicator.navigation_valid = true;
        input.car.right_lane_line = 10;
        input.car.lane_line_info_mono_time = ((now - 0.01) * 1e9) as u64;
        input.ev4 = Some(crate::ev4::Road {
            rear_available: true,
            radar_valid: true,
            ..Default::default()
        });
        input
    }

    #[test]
    fn ccnc_yellow_only_vetoes_missing_camera_color_in_mode_zero() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut car = middle_lane(60., "");
        run(&mut helper, &car, 25);
        assert!(helper.lane_change_available_left && helper.lane_change_available_right);
        for (mode, camera, fresh, left) in [
            (0, 0, Some("yellow"), false),
            (0, 0, None, false),
            (0, 0, Some("white"), true),
            (0, 10, Some("yellow"), true),
            (0, 20, Some("white"), false),
            (1, 0, Some("yellow"), true),
            (1, 1, Some("white"), false),
        ] {
            helper.config.line_check = mode;
            car.car.left_lane_line = camera;
            helper.set_lane_colors(Some([fresh, None]));
            step(&mut helper, &car);
            assert_eq!(helper.lane_change_available_left, left);
            assert!(helper.lane_change_available_right);
            assert_eq!(helper.left.lane_line_info_raw, camera);
            assert!(!helper.left.lane_line_info_edge_detect);
        }
    }

    #[test]
    fn ccnc_yellow_blocks_atc_geometry_and_matching_blinker_until_white() {
        for (cue, right, driver) in [
            ("atc right", true, false),
            ("fork right", true, false),
            ("atc right", true, true),
            ("atc left", false, true),
        ] {
            let mut h = DesireHelper::new(false, None).with_oem_bsm(true, false);
            let mut started = false;
            for f in 0..150 {
                let turn = if f < 10 { "" } else { cue };
                let open = driver || f >= 70;
                let mut car = middle_lane(70., turn);
                if !open {
                    if right {
                        car.model.lane_line_probs[3] = 0.0;
                        car.model.road_edges[1] = vec![2.0; N];
                    } else {
                        car.model.lane_line_probs[0] = 0.0;
                        car.model.road_edges[0] = vec![-2.0; N];
                    }
                }
                if right {
                    car.car.right_blinker = driver && f >= 85;
                } else {
                    car.car.left_blinker = driver && f >= 85;
                }
                car.indicator.now = f64::from(f) * 0.05;
                let color = if f < 95 { "yellow" } else { "white" };
                let colors = if right {
                    [None, Some(color)]
                } else {
                    [Some(color), None]
                };
                h.set_lane_colors(Some(colors));
                step(&mut h, &car);
                if h.lane_change_state == State::Starting {
                    assert!(f >= 95, "{cue}, driver={driver}, frame={f}");
                    started = true;
                    break;
                }
            }
            assert!(
                started,
                "{cue}, driver={driver}: white must release the veto"
            );
        }
    }

    #[test]
    fn ccnc_yellow_wait_only_extends_live_observations() {
        let mut h = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut car = middle_lane(60., "");
        let mut test = |h: &mut DesireHelper, now, yellow, blinker| {
            car.indicator.now = now;
            car.car.left_blinker = blinker;
            h.set_lane_colors(Some([if yellow { Some("yellow") } else { None }, None]));
            h.recognised_yellow(&car)[0]
        };
        assert!(test(&mut h, 1., true, false));
        assert!(test(&mut h, 6., false, true));
        h.lane_change_state = State::PreLaneChange;
        assert!(test(&mut h, 10., false, false));
        assert!(!test(&mut h, 15.001, false, true));
        assert!(test(&mut h, 16., true, true));
        h.crossing.since = 0.;
        assert!(!test(&mut h, 17., false, true));
        h.crossing.since = -1.;
        assert!(test(&mut h, 18., true, false));
        h.set_lane_colors(None);
        assert_eq!(h.recognised_yellow(&car), [false; 2]);
    }

    #[test]
    fn invalid_car_data_cannot_start_a_change() {
        for (can_valid, sensors_invalid, driving_gear) in [
            (false, false, true),
            (true, true, true),
            (true, false, false),
        ] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            run(&mut helper, &middle_lane(60., ""), 10);
            let mut input = middle_lane(60., "");
            input.car.right_blinker = true;
            input.car.can_valid = can_valid;
            input.car.vehicle_sensors_invalid = sensors_invalid;
            input.car.driving_gear = driving_gear;
            for _ in 0..60 {
                step(&mut helper, &input);
                assert_ne!(helper.lane_change_state, State::Starting);
            }
        }
    }

    #[test]
    fn non_ev4_atc_right_does_not_auto_start_into_existing_raw_zero_lane_from_bsd_or_flag() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        helper.config.atc_without_bsd = true;
        run(&mut helper, &middle_lane(60., ""), 25);
        // Flashing BSD or setting atc_without_bsd must not invent an automatic start.
        let mut lit = middle_lane(60., "atc right");
        lit.car.right_blindspot = true;
        run(&mut helper, &lit, 2);
        run(&mut helper, &middle_lane(60., "atc right"), 80);
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        // Driver steering torque still starts it.
        let mut nudge = middle_lane(60., "atc right");
        nudge.car.steering_pressed = true;
        nudge.car.steering_torque = -1.;
        let started = (0..10).any(|_| {
            step(&mut helper, &nudge);
            helper.lane_change_state == State::Starting
        });
        assert!(started, "driver torque starts right ATC");
    }

    fn guided(mut input: Input, count: i64, current: i64, on_route: &[i64]) -> Input {
        input.navigation.lane_count = count;
        input.navigation.current_lane = current;
        input.navigation.lanes_on_route = on_route.to_vec();
        input.navigation.lane_distance = 150.;
        input.navigation.x_dist_to_turn = 150.;
        input
    }

    #[test]
    fn non_ev4_left_atc_is_manual_only_without_pre_lane_even_with_guidance_or_opening() {
        for cue in ["atc left", "fork left"] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            helper.config.atc_without_bsd = true;
            // Close then open left lane with TMAP guidance and fresh dashes, pre_lane = false.
            let mut now = 10.0;
            for f in 0..90 {
                now += 0.05;
                let open = f >= 40;
                let mut frame = guided(input(60., if f < 10 { "" } else { cue }, open), 3, 2, &[1]);
                frame.indicator.now = now;
                frame.indicator.valid = true;
                frame.indicator.assistant_valid = true;
                frame.indicator.navigation_valid = true;
                frame.car.left_lane_line = 10;
                frame.car.lane_line_info_mono_time = ((now - 0.01) * 1e9) as u64;
                frame.ev4 = Some(crate::ev4::Road {
                    rear_available: true,
                    radar_valid: true,
                    ..Default::default()
                });
                step(&mut helper, &frame);
                assert_ne!(helper.lane_change_state, State::Starting, "{cue} frame {f}");
            }
            assert_eq!(helper.lane_change_state, State::PreLaneChange, "{cue}");
            // Driver torque confirms left ATC.
            let mut nudge = middle_lane(60., cue);
            nudge.car.steering_pressed = true;
            nudge.car.steering_torque = 1.;
            let started = (0..10).any(|_| {
                step(&mut helper, &nudge);
                helper.lane_change_state == State::Starting
            });
            assert!(started, "{cue}: driver torque starts it");
        }
    }

    #[test]
    fn tmap_in_route_lane_does_not_suppress_atc_and_merge_is_ignored() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        for frame in 0..20 {
            let atc = if frame < 5 { "" } else { "atc left" };
            step(&mut helper, &guided(middle_lane(60., atc), 3, 2, &[1, 2]));
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange);

        let mut merge_helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        run(&mut merge_helper, &middle_lane(70., ""), 10);
        for frame in 0..30 {
            step(&mut merge_helper, &middle_lane(70., "merge left"));
            assert_eq!(merge_helper.lane_change_state, State::Off, "frame {frame}");
            assert_eq!(merge_helper.atc_active, 0, "frame {frame}");
        }
    }

    #[test]
    fn turn_desire_disables_at_80_degrees_and_drops_immediately_without_hold() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        run(&mut helper, &turning(20., "turn left", 0.3, 40.), 20);
        assert_eq!(helper.desire, 1, "turnLeft");
        // Wheel past 80 deg with easing rate disables immediately (origin/main _check_desire_state).
        step(&mut helper, &turning(20., "turn left", 0.3, 120.));
        assert_eq!(helper.turn_disable_count, 200);
        assert_eq!(helper.desire, 0, "disabled immediately past 80 deg");

        // Dropping navigation to "none" immediately clears turn desire (no Rust-only turn hold).
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        run(&mut helper, &turning(20., "turn right", -0.3, -60.), 30);
        assert_eq!(helper.desire, 2, "turnRight");
        step(&mut helper, &turning(20., "none", -0.3, -60.));
        assert_eq!(helper.desire, 0, "no turn hold after navigation drops");
    }

    #[test]
    fn sport_and_manual_gears_allow_lane_changes_and_turns() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        helper.config.need_torque = 1;
        let mut frame = middle_lane(60., "");
        frame.car.drive = false;
        run(&mut helper, &frame, 20);
        frame.car.left_blinker = true;
        frame.car.blinker_lever = 1;
        run(&mut helper, &frame, 20);
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        frame.car.steering_pressed = true;
        frame.car.steering_torque = 1.;
        let started = (0..60).any(|_| {
            step(&mut helper, &frame);
            helper.lane_change_state == State::Starting
        });
        assert!(started);

        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut frame = turning(20., "turn right", -0.3, -60.);
        frame.car.drive = false;
        run(&mut helper, &frame, 30);
        assert_eq!(helper.desire, 2);
    }

    #[test]
    fn bad_inputs_block_turn_desire() {
        for reason in ["trailer", "off", "can", "sensors", "gear", "yaw", "lat"] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            run(&mut helper, &turning(20., "turn right", -0.3, -60.), 30);
            assert_eq!(helper.desire, 2);
            let mut frame = turning(20., "turn right", -0.3, -60.);
            match reason {
                "trailer" => frame.car.trailer_connected = true,
                "off" => helper.desire_disable_count = 1,
                "can" => frame.car.can_valid = false,
                "sensors" => frame.car.vehicle_sensors_invalid = true,
                "gear" => frame.car.driving_gear = false,
                "yaw" => frame.model.orientation_rate_z[0] = f64::NAN,
                _ => frame.lateral_active = false,
            }
            step(&mut helper, &frame);
            assert_eq!(helper.desire, 0, "{reason}");
            assert_eq!(helper.auto_turn_signal, 0, "{reason}");
            assert_eq!(helper.lane_change_direction, 0, "{reason}");
            helper.desire_disable_count = 0;
            step(&mut helper, &turning(20., "none", -0.3, -60.));
            assert_eq!(helper.desire, 0, "{reason}");
        }
    }

    #[test]
    fn ev4_waits_one_frame_for_direction_and_never_requests_an_idle_turn() {
        for side in [1, 2] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(true);
            let mut frame = middle_lane(60., "none");
            frame.ev4 = Some(Default::default());
            run(&mut helper, &frame, 10);
            frame.car.left_blinker = side == 1;
            frame.car.right_blinker = side == 2;
            step(&mut helper, &frame);
            assert_eq!(helper.lane_change_state, State::PreLaneChange);
            assert_eq!(helper.lane_change_alert_direction, side);
            assert_eq!(helper.lane_change_direction, 0);
            assert_eq!(helper.desire, 0);
            step(&mut helper, &frame);
            assert_eq!(helper.lane_change_direction, side);
            frame.lateral_active = false;
            step(&mut helper, &frame);
            assert_eq!(helper.lane_change_alert_direction, 0);
            assert_eq!(helper.lane_change_direction, 0);
            assert_eq!(helper.desire, 0);
        }
    }

    #[test]
    fn non_ev4_waits_one_frame_for_direction_matching_main() {
        for (kind, direction) in [("atc left", 1), ("atc right", 2)] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            run(&mut helper, &middle_lane(60., ""), 10);
            let frame = middle_lane(60., kind);
            for _ in 0..20 {
                step(&mut helper, &frame);
                if helper.lane_change_state == State::PreLaneChange {
                    break;
                }
            }
            assert_eq!(helper.lane_change_state, State::PreLaneChange, "{kind}");
            assert_eq!(helper.lane_change_alert_direction, direction, "{kind}");
            assert_eq!(helper.lane_change_direction, 0, "{kind}: transition frame");
            assert_eq!(helper.desire, 0, "{kind}");
            step(&mut helper, &frame);
            assert_eq!(helper.lane_change_direction, direction, "{kind}: next frame");
        }
    }

    #[test]
    fn a_fork_lane_change_still_ends_below_lane_change_speed() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        run(&mut helper, &input(65., "fork left", false), 40);
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        run(&mut helper, &input(29., "fork left", false), 5);
        assert_eq!(helper.lane_change_state, State::Off);
    }

    #[test]
    fn an_atc_change_waits_while_the_noo_model_sees_a_solid_line_on_that_side() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        helper.config.noo_line_guard = 1;
        let mut now = 10.0;
        for _ in 0..25 {
            now += 0.05;
            step(&mut helper, &dashed_right(60., "", now));
        }
        for _ in 0..40 {
            now += 0.05;
            let mut solid = dashed_right(60., "atc right", now);
            solid.navigation.noo_line_block = [false, true];
            step(&mut helper, &solid);
            assert_ne!(
                helper.lane_change_state,
                State::Starting,
                "solid on the right: waits"
            );
        }
        assert!(helper.noo_line_blocked);
        // The line on the other side does not matter.
        let mut started = false;
        for _ in 0..40 {
            now += 0.05;
            let mut left_only = dashed_right(60., "atc right", now);
            left_only.navigation.noo_line_block = [true, false];
            step(&mut helper, &left_only);
            started |= helper.lane_change_state == State::Starting;
            if started {
                break;
            }
        }
        assert!(started, "dashed on the right: starts");
        assert!(!helper.noo_line_blocked);
    }

    #[test]
    fn the_noo_line_guard_leaves_the_driver_unless_set_to_two() {
        use crate::helper::noo_line_guarded;
        assert!(noo_line_guarded(1, false, [false, true], 2));
        assert!(!noo_line_guarded(1, true, [false, true], 2));
        assert!(noo_line_guarded(2, true, [false, true], 2));
        assert!(!noo_line_guarded(0, false, [true, true], 1));
        assert!(!noo_line_guarded(2, false, [false, true], 1));
    }

    #[test]
    fn blindspot_during_starting_does_not_revert_to_pre_lane_change() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut now = 10.0;
        for _ in 0..25 {
            now += 0.05;
            step(&mut helper, &dashed_right(60., "", now));
        }
        let mut started = false;
        for _ in 0..20 {
            now += 0.05;
            step(&mut helper, &dashed_right(60., "atc right", now));
            if helper.lane_change_state == State::Starting {
                started = true;
                break;
            }
        }
        assert!(started, "a clear dashed right lane starts");
        now += 0.05;
        let mut alongside = dashed_right(60., "atc right", now);
        alongside.car.right_blindspot = true;
        alongside.lane_change_prob = 0.5;
        step(&mut helper, &alongside);
        assert_eq!(
            helper.lane_change_state,
            State::Starting,
            "origin/main does not revert Starting -> PreLaneChange on BSD"
        );
        assert_eq!(helper.desire, 4);
    }

    #[test]
    fn starting_waits_for_model_prob_without_lane_settled_cutoff() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        run(&mut helper, &middle_lane(60., ""), 10);
        let mut started = false;
        for k in 0..140 {
            let mut frame = middle_lane(60., "");
            frame.car.left_blinker = k < 60;
            frame.car.steering_pressed = (2..4).contains(&k);
            frame.car.steering_torque = 1.;
            frame.lane_change_prob = 0.5;
            let c = if k < 30 {
                0.05 * k as f64
            } else {
                0.05 * k as f64 - 3.5
            };
            frame.model.lane_lines[1] = vec![c - 1.75; N];
            frame.model.lane_lines[2] = vec![c + 1.75; N];
            step(&mut helper, &frame);
            started |= helper.lane_change_state == State::Starting;
            assert_ne!(
                helper.lane_change_state,
                State::Finishing,
                "frame {k}: stays Starting while lane_change_prob >= 0.02"
            );
        }
        assert!(started);
        let mut finish = middle_lane(60., "");
        finish.lane_change_prob = 0.0;
        step(&mut helper, &finish);
        assert_eq!(helper.lane_change_state, State::Finishing);
    }

    #[test]
    fn atc_off_does_not_auto_retry_after_three_seconds() {
        for kind in ["atc left", "atc right"] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            let frame = guided(middle_lane(60., kind), 4, 3, &[2]);
            run(&mut helper, &frame, 2);
            helper.lane_change_state = State::Off;
            helper.prev_desire_enabled = true;
            for f in 0..80 {
                step(&mut helper, &frame);
                assert_eq!(helper.lane_change_state, State::Off, "{kind} frame {f}");
            }
        }
    }

    #[test]
    fn a_fork_change_cancels_immediately_on_countersteer_or_fork_canceled_cue() {
        let start = |helper: &mut DesireHelper, now: &mut f64| {
            for _ in 0..25 {
                *now += 0.05;
                step(helper, &dashed_right(100., "", *now));
            }
            for _ in 0..20 {
                *now += 0.05;
                step(helper, &dashed_right(100., "fork right", *now));
                if helper.lane_change_state == State::Starting {
                    return;
                }
            }
            panic!("the fork change never started");
        };
        // Immediate single-frame countersteer cancel (origin/main fc3d9d1468, no 0.5 s hold).
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut now = 10.0;
        start(&mut helper, &mut now);
        assert!(helper.atc_lane_change);
        now += 0.05;
        let mut back = dashed_right(100., "fork right", now);
        back.car.steering_pressed = true;
        back.car.steering_torque = 1.;
        step(&mut helper, &back);
        assert_eq!(helper.lane_change_state, State::Off);
        assert_eq!(helper.lane_change_direction, 0);
        assert_eq!(helper.desire, 0);
        assert_eq!(helper.atc_active, 2);
        assert!(helper.blinker_ignore);
        assert_eq!(helper.lane_change_ll_prob, 1.0);
        assert!(!helper.atc_lane_change);
        assert_eq!(helper.auto_turn_signal, 0);
        // Subsequent frames while fork cue stays on keep atc_active == 2 and blinker_ignore == true.
        for _ in 0..5 {
            now += 0.05;
            step(&mut helper, &dashed_right(100., "fork right", now));
            assert_eq!(helper.lane_change_state, State::Off);
            assert_eq!(helper.atc_active, 2);
            assert!(helper.blinker_ignore);
            assert_eq!(helper.desire, 0);
        }
        // Once ATC cue drops to "none", atc_active and blinker_ignore reset cleanly.
        now += 0.05;
        step(&mut helper, &dashed_right(100., "none", now));
        assert_eq!(helper.atc_active, 0);
        assert!(!helper.blinker_ignore);

        // Explicit "fork right canceled" cue during Finishing cancels before FSM transitions.
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut now = 20.0;
        start(&mut helper, &mut now);
        for _ in 0..40 {
            now += 0.05;
            let mut finish_in = dashed_right(100., "fork right", now);
            finish_in.lane_change_prob = 0.0;
            step(&mut helper, &finish_in);
            if helper.lane_change_state == State::Finishing {
                break;
            }
        }
        assert_eq!(helper.lane_change_state, State::Finishing);
        assert!(helper.atc_lane_change);
        now += 0.05;
        step(&mut helper, &dashed_right(100., "fork right canceled", now));
        assert_eq!(helper.lane_change_state, State::Off);
        assert_eq!(helper.lane_change_direction, 0);
        assert_eq!(helper.atc_active, 2);
        assert!(helper.blinker_ignore);
        assert_eq!(helper.lane_change_ll_prob, 1.0);
        assert!(!helper.next_lane_change);
        // One-frame skewed "fork right" after cancellation stays suppressed.
        now += 0.05;
        step(&mut helper, &dashed_right(100., "fork right", now));
        assert_eq!(helper.lane_change_state, State::Off);
        assert_eq!(helper.atc_active, 2);
        assert!(helper.blinker_ignore);
    }

    #[test]
    fn an_executing_atc_change_cancelled_by_countersteer_stays_suppressed_until_cue_drops() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut now = 10.0;
        for _ in 0..25 {
            now += 0.05;
            step(&mut helper, &dashed_right(60., "", now));
        }
        let mut started = false;
        for _ in 0..20 {
            now += 0.05;
            step(&mut helper, &dashed_right(60., "atc right", now));
            if helper.lane_change_state == State::Starting {
                started = true;
                break;
            }
        }
        assert!(started && helper.atc_lane_change);
        now += 0.05;
        let mut back = dashed_right(60., "atc right", now);
        back.car.steering_pressed = true;
        back.car.steering_torque = 1.;
        step(&mut helper, &back);
        assert_eq!(helper.lane_change_state, State::Off);
        assert_eq!(helper.atc_active, 2);
        assert!(helper.blinker_ignore);
        for _ in 0..300 {
            now += 0.05;
            step(&mut helper, &dashed_right(60., "atc right", now));
            assert_eq!(helper.lane_change_state, State::Off);
            assert_eq!(helper.atc_active, 2);
            assert!(helper.blinker_ignore);
        }
    }

    #[test]
    fn non_ev4_executing_atc_cancels_on_countersteer_after_live_cue_drops() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut now = 10.0;
        for _ in 0..25 {
            now += 0.05;
            step(&mut helper, &dashed_right(60., "", now));
        }
        let mut started = false;
        for _ in 0..20 {
            now += 0.05;
            step(&mut helper, &dashed_right(60., "atc right", now));
            if helper.lane_change_state == State::Starting {
                started = true;
                break;
            }
        }
        assert!(started && !helper.ev4_enabled && helper.lane_change_direction == 2);

        // Live ATC cue drops to "none" (blinker == 0): maneuver continues without torque.
        now += 0.05;
        step(&mut helper, &dashed_right(60., "none", now));
        assert_eq!(helper.lane_change_state, State::Starting);
        assert_eq!(helper.lane_change_direction, 2);

        // Opposing torque cancels the executing maneuver even though the live cue already dropped.
        now += 0.05;
        let mut cancel_frame = dashed_right(60., "none", now);
        cancel_frame.car.steering_pressed = true;
        cancel_frame.car.steering_torque = 1.0;
        step(&mut helper, &cancel_frame);
        assert_eq!(helper.lane_change_state, State::Off);
        assert_eq!(helper.lane_change_direction, 0);
        assert_eq!(helper.desire, 0);
        assert_eq!(helper.atc_active, 2);
        assert!(helper.blinker_ignore);
        assert_eq!(helper.lane_change_ll_prob, 1.0);
        assert!(!helper.atc_lane_change);
    }
}

#[cfg(test)]
mod remote_lane_tests {
    use super::DesireHelper;
    use crate::types::{Config, Input, State};

    const N: usize = 33;

    /// Ego lane ±1.75 m; with `left_lane` a 3.5 m lane opens on the left,
    /// otherwise the road edge sits on the left line (a two-way road).
    fn input(kph: f64, left_lane: bool) -> Input {
        let mut input = Input {
            lateral_active: true,
            ..Input::default()
        };
        input.car.v_ego = kph / 3.6;
        input.car.drive = true;
        input.car.can_valid = true;
        input.car.turn_signal_driver_valid = true;
        let line = |y: f64| vec![y; N];
        input.model.lane_lines = [line(-5.25), line(-1.75), line(1.75), line(5.25)];
        input.model.lane_line_probs = [if left_lane { 0.9 } else { 0.0 }, 0.9, 0.9, 0.0];
        input.model.road_edges = [line(if left_lane { -5.6 } else { -2.0 }), line(5.6)];
        input.model.orientation_rate_z = vec![0.; N];
        input
    }

    /// Settle on `input`, press the remote's laneLeft once, run on.
    /// Returns (reached Starting, any turn desire, lamp request at Starting).
    fn press(input: &Input) -> (bool, bool, Option<(u8, bool)>) {
        let mut helper = DesireHelper::new(true, None).with_oem_bsm(true, false);
        for _ in 0..40 {
            helper
                .update(input, Config::default, |_| None)
                .expect("valid model");
        }
        let mut pending = true;
        let (mut started, mut turned, mut lamp) = (false, false, None);
        for _ in 0..20 {
            helper
                .update(input, Config::default, |allowed| {
                    (allowed && std::mem::take(&mut pending)).then(|| "laneLeft".to_owned())
                })
                .expect("valid model");
            turned |= matches!(helper.desire, 1 | 2);
            if helper.lane_change_state == State::Starting && !started {
                started = true;
                lamp = Some((helper.auto_turn_signal, helper.auto_turn_signal_lane_change));
            }
        }
        (started, turned, lamp)
    }

    #[test]
    fn a_remote_lane_change_at_speed_starts_without_auto_turn_signal() {
        let (started, turned, lamp) = press(&input(60., true));
        assert!(started);
        assert!(!turned);
        assert_eq!(lamp, Some((0, false)));
    }

    #[test]
    fn a_remote_lane_change_below_min_speed_is_ignored() {
        for (case, why) in [
            (input(20., true), "below MIN_SPEED with lane"),
            (input(20., false), "below MIN_SPEED without lane"),
            (input(8., true), "walking pace"),
        ] {
            let (started, turned, _) = press(&case);
            assert!(!started, "{why}");
            assert!(!turned, "{why}: no turn desire either");
        }
    }
}

#[cfg(test)]
mod turn_pulse_tests {
    use super::DesireHelper;
    use crate::types::{Config, Input};

    const N: usize = 33;

    #[test]
    fn model_desire_matches_desire_without_one_frame_gap_on_held_turn() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut input = Input {
            lateral_active: true,
            ..Input::default()
        };
        input.car.v_ego = 20. / 3.6;
        input.car.drive = true;
        input.navigation.atc_type = "turn right".into();
        input.navigation.x_dist_to_turn = 15.;
        input.model.lane_lines = [-5.25, -1.75, 1.75, 5.25].map(|y| vec![y; N]);
        input.model.lane_line_probs = [0.0, 0.9, 0.9, 0.0];
        input.model.road_edges = [vec![-2.0; N], vec![5.6; N]];
        input.model.orientation_rate_z = vec![0.; N];
        // Model desire_state stays 0 ("forgotten") for 10 s: origin/main never drops a frame.
        input.model.desire_state = [0.; 8];
        for frame in 0..200 {
            helper
                .update(&input, Config::default, |_| None)
                .expect("valid model");
            assert_eq!(helper.model_desire(), helper.desire, "frame {frame}");
            if frame >= 1 {
                assert_eq!(helper.desire, 2, "frame {frame}");
                assert_eq!(helper.model_desire(), 2, "frame {frame}");
            }
        }
    }
}

#[cfg(test)]
mod ev4_city_signal_tests {
    use super::DesireHelper;
    use crate::ev4::{Road, Settings};
    use crate::types::{Config, Input, State};

    const N: usize = 33;

    #[test]
    fn city_waiting_sets_auto_turn_signal_during_pre_lane_change() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(true);
        let cfg = || Config {
            ev4: Settings {
                city_signal: Some(true),
                ..Settings::default()
            },
            ..Config::default()
        };
        let line = |y: f64| vec![y; N];
        let mut now = 100.0;
        let make_input = |t: f64, atc: &str, turn_info: i32| {
            let mut input = Input {
                lateral_active: true,
                ..Input::default()
            };
            input.indicator.now = t;
            input.indicator.valid = true;
            input.indicator.assistant_valid = true;
            input.indicator.navigation_valid = true;
            input.car.v_ego = 50.0 / 3.6;
            input.car.right_lane_line = 10;
            input.car.lane_line_info_mono_time = ((t - 0.05) * 1e9) as u64;
            input.navigation.atc_type = atc.into();
            input.navigation.x_turn_info = turn_info;
            input.navigation.x_dist_to_turn = 180.0;
            input.model.lane_lines = [line(-5.25), line(-1.75), line(1.75), line(5.25)];
            input.model.lane_line_probs = [0.0, 0.9, 0.9, 0.9];
            input.model.road_edges = [line(-2.2), line(5.6)];
            input.model.orientation_rate_z = vec![0.0; N];
            input.ev4 = Some(Road {
                stock: true,
                controlled: false,
                city_signal_valid: true,
                radar_valid: true,
                rear_available: true,
                lane: 1,
                count: 2,
                ..Road::default()
            });
            input
        };
        // Settle right lane geometry so PreLaneChange sees lane_change_available_geom.
        for _ in 0..25 {
            now += 0.05;
            helper
                .update(&make_input(now, "", 0), cfg, |_| None)
                .expect("valid model");
        }
        // Trigger right city ATC pre-signal: EV4 enters PreLaneChange then waits on CitySignal receipt.
        for _ in 0..3 {
            now += 0.05;
            helper
                .update(&make_input(now, "atc right", 2), cfg, |_| None)
                .expect("valid model");
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        assert_ne!(helper.ev4.city.request_ns(), 0);
        assert_eq!(helper.auto_turn_signal, 2);
        assert!(helper.auto_turn_signal_lane_change);
        // Next frame keeps the pre-signal lamp while city_waiting persists.
        now += 0.05;
        let mut next = make_input(now, "atc right", 2);
        next.ev4.as_mut().unwrap().city_signal_sent = helper.ev4.city.request_ns();
        helper.update(&next, cfg, |_| None).expect("valid model");
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        assert_eq!(helper.auto_turn_signal, 2);
        assert!(helper.auto_turn_signal_lane_change);
    }
}

#[cfg(test)]
mod atc_lane_line_check_tests {
    use super::DesireHelper;
    use crate::ev4::{Exit, Road};
    use crate::types::{Config, Input, Lead, State};

    const N: usize = 33;

    struct AtcDrive {
        helper: DesireHelper,
        input: Input,
        config: Config,
        now: f64,
        stale_line: bool,
    }

    #[test]
    fn wait_reason_tracks_live_admission_and_clears_on_start() {
        use super::WaitReason;
        let mut d = AtcDrive::new(false);
        d.input.car.right_lane_line = 11;
        assert_eq!(d.step(10), State::PreLaneChange);
        assert_eq!(d.helper.lane_change_wait_reason, WaitReason::Dashed);
        d.input.car.right_lane_line = 10;
        d.helper.lane_change_delay = 0.5;
        assert_eq!(d.step(2), State::PreLaneChange);
        assert_eq!(d.helper.lane_change_wait_reason, WaitReason::Delay);
        d.config.need_torque = 1;
        d.helper.config.need_torque = 1;
        assert_eq!(d.step(20), State::PreLaneChange);
        assert_eq!(d.helper.lane_change_wait_reason, WaitReason::Steering);
        d.input.ev4.as_mut().unwrap().rear_block[1] = true;
        assert_eq!(d.step(1), State::PreLaneChange);
        assert_eq!(d.helper.lane_change_wait_reason, WaitReason::Rear);
        d.input.ev4.as_mut().unwrap().rear_block[1] = false;
        d.config.need_torque = 0;
        d.helper.config.need_torque = 0;
        assert_eq!(d.step(10), State::Starting);
        assert!(d.helper.atc_lane_change && !d.input.car.steering_pressed);
        assert_eq!(d.helper.lane_change_wait_reason, WaitReason::None);
    }

    #[test]
    fn ev4_wait_reports_conflicting_traffic_and_stale_inputs_before_steering() {
        use super::WaitReason;
        let mut d = AtcDrive::new(true);
        d.input.car.right_lane_line = 10;
        d.input.car.right_blindspot = true;
        assert_eq!(d.step(2), State::PreLaneChange);
        assert_eq!(d.helper.lane_change_wait_reason, WaitReason::Blindspot);
        let mut d = AtcDrive::new(true);
        d.input.car.right_lane_line = 10;
        d.input.leads[1].status = true;
        d.input.leads[1].d_rel = 22.49;
        d.input.leads[1].v_rel = Some(-5.9);
        assert_eq!(d.step(2), State::PreLaneChange);
        assert_eq!(d.helper.lane_change_wait_reason, WaitReason::Front);
        d.input.ev4.as_mut().unwrap().radar_valid = false;
        assert_eq!(d.step(1), State::PreLaneChange);
        assert_eq!(d.helper.lane_change_wait_reason, WaitReason::Inputs);
        d.input.lateral_active = false;
        assert_eq!(d.step(1), State::Off);
        assert_eq!(d.helper.lane_change_wait_reason, WaitReason::None);
    }

    #[test]
    fn nearby_turn_waits_for_turn_geometry_and_clear_side() {
        for blocked in [false, true] {
            let mut d = AtcDrive::new(false);
            d.input.navigation.atc_type = "turn right".into();
            d.input.navigation.x_dist_to_turn = 31.;
            d.input.car.v_ego = 16.8;
            d.input.model.road_edges[1] = vec![4.7; N];
            d.input.car.right_lane_line = 10;
            assert_eq!(d.step(6), State::PreLaneChange);
            d.input.navigation.x_dist_to_turn = 18.;
            d.input.model.road_edges[1] = vec![6.2; N];
            d.input.car.right_blindspot = blocked;
            d.step(5);
            assert_eq!(d.helper.desire, if blocked { 0 } else { 2 });
        }
    }

    impl AtcDrive {
        fn new(ev4: bool) -> Self {
            let helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(ev4);
            let mut input = Input {
                lateral_active: true,
                lane_change_prob: 0.5,
                ..Input::default()
            };
            input.car.can_valid = true;
            input.car.drive = true;
            input.car.driving_gear = true;
            input.car.v_ego = 20.0;
            input.car.left_lane_line = 11;
            input.car.right_lane_line = 21;
            input.model.lane_lines = [-5.4, -1.8, 1.8, 5.4].map(|y| vec![y; N]);
            input.model.road_edges = [-8.0, 8.0].map(|y| vec![y; N]);
            input.model.lane_line_probs = [1.0; 4];
            input.model.orientation_rate_z = vec![0.0; N];
            input.indicator.valid = true;
            input.indicator.assistant_valid = true;
            input.indicator.navigation_valid = true;
            input.ev4 = Some(Road {
                rear_available: true,
                radar_valid: true,
                ..Road::default()
            });
            let mut drive = Self {
                helper,
                input,
                config: Config::default(),
                now: 10.0,
                stale_line: false,
            };
            drive.step(30); // Existing adjacent lane: do not arm the last-lane shortcut.
            drive.input.navigation.atc_type = "fork right".into();
            drive.step(3);
            assert_eq!(drive.helper.lane_change_state, State::PreLaneChange);
            assert!(!drive.helper.auto_lane_change_enable);
            drive
        }

        fn step(&mut self, frames: usize) -> State {
            let cfg = self.config.clone();
            for _ in 0..frames {
                self.now += 0.05;
                self.input.indicator.now = self.now;
                let age = if self.stale_line { 1.0 } else { 0.01 };
                self.input.car.lane_line_info_mono_time = ((self.now - age) * 1e9) as u64;
                self.helper
                    .update(&self.input, || cfg.clone(), |_| None)
                    .expect("valid model");
            }
            self.helper.lane_change_state
        }

        fn open_right_lane(&mut self, mode: i32, line: i32) {
            self.open_right_lane_from(mode, 11, line);
        }

        fn open_right_lane_from(&mut self, mode: i32, closed_line: i32, line: i32) {
            self.open_right_lane_expect_armed(mode, closed_line, line, true);
        }

        fn open_right_lane_expect_armed(
            &mut self,
            mode: i32,
            closed_line: i32,
            line: i32,
            armed: bool,
        ) {
            self.config.line_check = mode;
            self.helper.config.line_check = mode;
            self.input.car.right_lane_line = closed_line;
            self.input.model.lane_line_probs[3] = 0.0;
            self.input.model.lane_lines[3] = vec![2.8; N];
            self.input.model.road_edges[1] = vec![2.8; N];
            assert_eq!(self.step(30), State::PreLaneChange);
            assert_eq!(self.helper.auto_lane_change_enable, armed);
            self.input.car.right_lane_line = line;
            self.input.model.lane_line_probs[3] = 1.0;
            self.input.model.lane_lines[3] = vec![5.4; N];
            self.input.model.road_edges[1] = vec![8.0; N];
        }

        fn finish_right_atc(&mut self, crossed: bool) {
            assert_eq!(self.helper.lane_change_state, State::Starting);
            if crossed {
                self.input.model.lane_lines[2][0] = 0.3;
                self.step(1);
                self.input.model.lane_lines[2][0] = 2.1;
                self.step(1);
                self.input.model.lane_lines[2][0] = 1.8;
            }
            let prev_prob = self.input.lane_change_prob;
            self.input.lane_change_prob = 0.0;
            for _ in 0..50 {
                if self.step(1) == State::PreLaneChange {
                    break;
                }
            }
            self.input.lane_change_prob = prev_prob;
            assert_eq!(self.helper.lane_change_state, State::PreLaneChange);
            assert_eq!(self.helper.lane_change_alert_direction, 2);
            assert_eq!(self.helper.lane_change_direction, 0);
            assert_eq!(self.helper.desire, 0);
            assert!(self.helper.next_lane_change);
            assert_eq!(self.helper.atc_repeat_crossed, crossed);
            assert_eq!(self.helper.ev4_change_end, if crossed { 1 } else { 2 });
            assert!(!self.helper.atc_lane_change);
        }
    }

    fn manjong_exits(xd: f64) -> Vec<Exit> {
        [
            (2, 0, -681.0, 154.0),
            (1, 2, -395.0, 0.0),
            (2, 0, -245.0, 129.0),
            (1, 2, -4.0, 0.0),
        ]
        .into_iter()
        .map(|(source, side, rel, length)| Exit {
            source,
            side,
            distance: xd + rel,
            length,
        })
        .collect()
    }

    #[test]
    fn atc_confirms_dashes_without_an_extra_solid_hold() {
        for mode in [0, 1, 2] {
            let mut drive = AtcDrive::new(false);
            drive.config.line_check = mode;
            drive.helper.config.line_check = mode;
            drive.input.car.right_lane_line = 11;
            drive.stale_line = true;
            assert_eq!(drive.step(40), State::PreLaneChange, "mode={mode}");
            drive.stale_line = false;
            for _ in 0..5 {
                // One-frame dashed flicker inside a solid line must not start.
                drive.input.car.right_lane_line = 10;
                drive.step(1);
                drive.input.car.right_lane_line = 11;
                assert_eq!(drive.step(4), State::PreLaneChange, "mode={mode}");
            }
            drive.input.car.right_lane_line = 10;
            assert_eq!(drive.step(4), State::PreLaneChange, "mode={mode}");
            assert_eq!(drive.step(1), State::Starting, "mode={mode}");
            assert!(!drive.input.car.steering_pressed);
        }
    }

    #[test]
    fn non_ev4_right_atc_blocks_when_navigation_invalid() {
        let mut drive = AtcDrive::new(false);
        drive.input.indicator.navigation_valid = false;
        drive.input.car.right_lane_line = 10;
        assert_eq!(drive.step(20), State::PreLaneChange);
        assert!(!drive.helper.atc_lane_change);

        drive.input.indicator.navigation_valid = true;
        assert_eq!(drive.step(5), State::Starting);
        assert!(drive.helper.atc_lane_change);
    }

    #[test]
    fn atc_new_lane_obeys_lane_line_check() {
        for repeat in [false, true] {
            for mode in [0, 1, 2] {
                for line in [11, 14, 2, 21] {
                    let mut drive = AtcDrive::new(false);
                    if repeat {
                        drive.input.car.right_lane_line = 10;
                        assert_eq!(drive.step(10), State::Starting);
                        drive.finish_right_atc(true);
                    }
                    drive.open_right_lane(mode, line);
                    let allowed = mode == 0 && line != 21;
                    assert_eq!(
                        drive.step(10),
                        if allowed {
                            State::Starting
                        } else {
                            State::PreLaneChange
                        },
                        "repeat={repeat}, mode={mode}, line={line}"
                    );
                    assert!(drive.helper.right.lane_available_trigger);
                    assert!(!drive.input.car.steering_pressed);
                    assert_eq!(
                        drive.helper.atc_lane_change, allowed,
                        "repeat={repeat}, mode={mode}, line={line}"
                    );
                }
            }
        }
    }

    #[test]
    fn held_torque_cannot_repeat_unconfirmed_atc() {
        let mut drive = AtcDrive::new(false);
        drive.open_right_lane(0, 11);
        assert_eq!(drive.step(10), State::Starting);
        drive.input.car.steering_pressed = true;
        drive.input.car.steering_torque = -540.;
        drive.finish_right_atc(false);
        for _ in 0..12 {
            assert_eq!(drive.step(1), State::PreLaneChange);
            assert!(!drive.helper.atc_lane_change);
        }
    }

    #[test]
    fn unconfirmed_atc_cannot_restart_after_a_short_cue_gap() {
        for valid in [true, false] {
            let mut d = AtcDrive::new(true);
            d.input.navigation.x_turn_info = 4;
            d.input.navigation.x_dist_to_turn = 150.;
            d.input.ev4.as_mut().unwrap().controlled = true;
            d.input.car.right_lane_line = 10;
            assert_eq!(
                d.step(36),
                State::Starting,
                "{:?}",
                d.helper.lane_change_wait_reason
            );
            d.finish_right_atc(false);
            d.input.navigation.atc_type = "none".into();
            d.input.indicator.navigation_valid = valid;
            d.input.navigation.x_turn_info = -1;
            d.input.navigation.x_dist_to_turn = 0.;
            d.step(3);
            d.input.indicator.navigation_valid = true;
            d.input.navigation.x_turn_info = 4;
            d.input.navigation.x_dist_to_turn = 130.;
            d.input.navigation.atc_type = "fork right".into();
            for _ in 0..24 {
                assert!(!matches!(d.step(1), State::Starting | State::Finishing));
            }
            assert_eq!(
                d.helper.lane_change_wait_reason,
                super::WaitReason::Crossing
            );
            d.input.navigation.atc_type = "none".into();
            d.step(3);
            d.input.navigation.atc_type = "fork right".into();
            d.input.navigation.x_dist_to_turn = 400.;
            assert_eq!(d.step(20), State::Starting);
        }
    }

    #[test]
    fn unconfirmed_atc_uses_published_turn_codes_and_empty_timeout() {
        let mut guard = crate::ev4::route::AtcCrossing::default();
        let mut input = AtcDrive::new(true).input;
        input.navigation.x_turn_info = 4;
        input.navigation.x_dist_to_turn = 150.;
        input.indicator.now = 1.;
        guard.start(2, &input);
        guard.finish(true, 2, true, false);
        input.navigation.x_dist_to_turn = 250.;
        input.indicator.now = 1.05;
        assert_eq!(guard.observe(&input), 2);
        input.navigation.x_turn_info = -1;
        input.navigation.x_dist_to_turn = 0.;
        for i in 0..25 {
            input.indicator.now = 1.1 + f64::from(i) * 0.05;
            assert_eq!(guard.observe(&input), 2); // Contradictory direction.
        }
        input.navigation.atc_type = "none".into();
        for i in 0..=20 {
            input.indicator.now = 4. + f64::from(i) * 0.05;
            assert_eq!(guard.observe(&input), 2);
        }
        input.indicator.now = 5.05;
        assert_eq!(guard.observe(&input), 0);
        input.navigation.x_turn_info = 4;
        input.navigation.x_dist_to_turn = 150.;
        guard.start(2, &input);
        guard.finish(true, 2, true, false);
        for turn in [9, 10, 12, 255, 11] {
            input.navigation.x_turn_info = turn;
            input.indicator.now += 0.05;
            assert_eq!(guard.observe(&input), if turn == 11 { 0 } else { 2 });
        }
    }

    #[test]
    fn unconfirmed_atc_needs_continuous_valid_absence() {
        for gap in [
            "invalid",
            "clock",
            "unsupported",
            "contradictory",
            "held",
            "continuous",
        ] {
            let mut d = AtcDrive::new(true);
            d.input.navigation.x_turn_info = 4;
            d.input.navigation.x_dist_to_turn = 150.;
            d.input.ev4.as_mut().unwrap().controlled = true;
            d.input.car.right_lane_line = 10;
            assert_eq!(d.step(36), State::Starting);
            d.finish_right_atc(false);
            d.input.navigation.atc_type = "none".into();
            d.input.navigation.x_turn_info = -1;
            d.input.navigation.x_dist_to_turn = 0.;
            d.step(5);
            match gap {
                "invalid" => {
                    d.input.indicator.navigation_valid = false;
                    d.step(22);
                    d.input.indicator.navigation_valid = true;
                }
                "clock" => d.now += 1.,
                "unsupported" => {
                    d.input.navigation.x_turn_info = 255;
                    d.input.navigation.x_dist_to_turn = 65535.;
                    d.step(22);
                }
                "contradictory" => {
                    d.input.navigation.x_dist_to_turn = 900.;
                    d.step(22);
                }
                "held" => {
                    d.input.navigation.x_turn_info = 4;
                    d.input.navigation.x_dist_to_turn = 0.;
                    d.step(12);
                    d.input.navigation.x_dist_to_turn = -50.;
                    d.step(12);
                }
                _ => {
                    d.step(18);
                }
            }
            d.input.navigation.x_turn_info = -1;
            d.input.navigation.x_dist_to_turn = 0.;
            d.step(1);
            d.input.navigation.atc_type = "fork right".into();
            d.input.navigation.x_turn_info = 4;
            d.input.navigation.x_dist_to_turn = 130.;
            if gap == "continuous" {
                assert_eq!(d.step(20), State::Starting);
            } else {
                for _ in 0..24 {
                    assert!(
                        !matches!(d.step(1), State::Starting | State::Finishing),
                        "{gap}"
                    );
                }
                assert_eq!(
                    d.helper.lane_change_wait_reason,
                    super::WaitReason::Crossing
                );
            }
        }
    }

    #[test]
    fn new_driver_request_after_unconfirmed_atc_keeps_bsd_policy() {
        for (mode, blind, allowed) in [(0, false, true), (0, true, true), (1, true, false)] {
            let mut d = AtcDrive::new(true);
            d.config.bsd = mode;
            d.helper.config.bsd = mode;
            d.input.navigation.x_turn_info = 4;
            d.input.navigation.x_dist_to_turn = 150.;
            d.input.car.right_lane_line = 10;
            d.input.ev4.as_mut().unwrap().controlled = true;
            assert_eq!(d.step(36), State::Starting);
            d.finish_right_atc(false);
            d.input.navigation.atc_type = "none".into();
            d.step(3);
            d.input.navigation.atc_type = "fork right".into();
            d.input.car.right_blindspot = blind;
            assert_eq!(d.step(12), State::PreLaneChange);
            d.input.car.turn_signal_driver_valid = true;
            d.input.car.blinker_lever = 2;
            d.input.car.turn_signal_driver_direction = 2;
            d.input.car.right_blinker = true;
            d.input.car.stalk_counts[1] = 1;
            d.input.car.steering_pressed = true;
            d.input.car.steering_torque = -300.;
            assert_eq!((0..10).any(|_| d.step(1) == State::Starting), allowed);
            assert_eq!(d.helper.ev4_manual_bsd_start, blind && allowed);
            d.step(1);
            assert!(!d.helper.ev4_manual_bsd_start);
        }
    }

    #[test]
    fn new_lane_repeat_needs_crossing() {
        let mut drive = AtcDrive::new(false);
        drive.open_right_lane(0, 11);
        assert_eq!(drive.step(10), State::Starting);
        drive.finish_right_atc(false);
        drive.open_right_lane(0, 11);
        assert_eq!(drive.step(15), State::PreLaneChange);
        assert!(drive.helper.right.lane_available_trigger);
    }

    #[test]
    fn repeat_cannot_reuse_previous_opening() {
        let mut drive = AtcDrive::new(false);
        drive.open_right_lane(0, 11);
        drive.input.model.road_edges[1] = vec![5.6; N];
        assert_eq!(drive.step(10), State::Starting);
        drive.finish_right_atc(true);
        assert!(drive.helper.right.lane_appeared);
        assert_eq!(drive.step(20), State::PreLaneChange);
        drive.open_right_lane(0, 11);
        assert_eq!(drive.step(10), State::Starting);
    }

    #[test]
    fn repeat_cannot_reuse_previous_opening_with_stock_navi_last_lane() {
        let mut drive = AtcDrive::new(true);
        drive.input.ev4.as_mut().unwrap().controlled = true;
        drive.open_right_lane_from(0, 14, 14);
        drive.input.model.road_edges[1] = vec![5.6; N];
        assert_eq!(drive.step(10), State::Starting);
        {
            let r = drive.input.ev4.as_mut().unwrap();
            r.lane = 3;
            r.count = 3;
        }
        drive.finish_right_atc(true);
        assert!(drive.helper.right.lane_appeared);
        assert_eq!(drive.step(20), State::PreLaneChange);
        assert!(!drive.helper.auto_lane_change_enable);
        drive.open_right_lane_from(0, 14, 14);
        assert_eq!(drive.step(10), State::Starting);
    }

    #[test]
    fn repeat_opening_keeps_dashed_confirmation() {
        let mut drive = AtcDrive::new(false);
        drive.open_right_lane(0, 11);
        assert_eq!(drive.step(10), State::Starting);
        drive.finish_right_atc(true);
        drive.open_right_lane(1, 10);
        assert_eq!(drive.step(11), State::PreLaneChange);
        assert_eq!(drive.step(1), State::Starting);
    }

    #[test]
    fn atc_new_lane_still_requires_clear_inputs() {
        for repeat in [false, true] {
            for block in [
                "stale_line",
                "rear",
                "rear_missing",
                "bsd",
                "bsd_raw",
                "radar",
                "inputs",
                "nav_invalid",
                "front_gap",
                "earlier_exit",
                "torque_setting",
                "gear",
                "steer_fault",
                "can",
            ] {
                let ev4 = block == "earlier_exit";
                let mut drive = AtcDrive::new(ev4);
                if ev4 {
                    let r = drive.input.ev4.as_mut().unwrap();
                    r.controlled = true;
                    r.lane = 2;
                    r.count = 3;
                    drive.input.navigation.x_dist_to_turn = 528.0;
                }
                if repeat {
                    drive.input.car.right_lane_line = 10;
                    // EV4 retains the 1 s solid_until hold from the fixture's initial yellow line.
                    assert_eq!(
                        drive.step(if ev4 { 25 } else { 10 }),
                        State::Starting,
                        "block={block}"
                    );
                    drive.finish_right_atc(true);
                }
                if ev4 {
                    // OEM lane 2 of 3 vetoes the camera's rightmost-lane shortcut.
                    drive.open_right_lane_expect_armed(0, 14, 14, false);
                    drive.input.ev4.as_mut().unwrap().exits = manjong_exits(528.0);
                } else {
                    drive.open_right_lane(0, 11);
                }
                drive.stale_line = block == "stale_line";
                if let Some(r) = drive.input.ev4.as_mut() {
                    r.rear_block[1] = block == "rear";
                    r.rear_available = block != "rear_missing";
                    r.oem_blind[1] = block == "bsd";
                    r.radar_valid = block != "radar";
                }
                drive.input.car.right_blindspot = block == "bsd_raw";
                drive.input.indicator.valid = block != "inputs";
                drive.input.indicator.navigation_valid = block != "nav_invalid";
                if block == "front_gap" {
                    drive.input.objects[1].push(Lead {
                        status: true,
                        d_rel: 32.0,
                        v_rel: Some(-10.0),
                        v_lead: Some(10.0),
                        radar_track_id: -1,
                    });
                } else if block == "torque_setting" {
                    drive.config.need_torque = 1;
                    drive.helper.config.need_torque = 1;
                } else if block == "gear" {
                    drive.input.car.drive = false;
                } else if block == "steer_fault" {
                    drive.input.car.steer_fault_temporary = true;
                } else if block == "can" {
                    drive.input.car.can_valid = false;
                }
                assert_eq!(
                    drive.step(15),
                    State::PreLaneChange,
                    "repeat={repeat}, block={block}"
                );
            }
        }
    }

    #[test]
    fn atc_solid_line_torque_override_requires_mode_two() {
        for mode in [1, 2] {
            let mut drive = AtcDrive::new(false);
            drive.open_right_lane(mode, 11);
            assert_eq!(drive.step(10), State::PreLaneChange, "mode={mode}");
            drive.input.car.steering_pressed = true;
            drive.input.car.steering_torque = -1.0;
            assert_eq!(
                drive.step(2),
                if mode == 2 {
                    State::Starting
                } else {
                    State::PreLaneChange
                },
                "mode={mode}"
            );
        }
    }

    #[test]
    fn raw_zero_geometry_path_starts_without_oem_line_metadata() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut input = Input {
            lateral_active: true,
            lane_change_prob: 0.5,
            ..Input::default()
        };
        input.car.v_ego = 20.0;
        input.car.right_lane_line = 0;
        input.navigation.atc_type = "fork right".into();
        input.model.lane_lines = [-5.4, -1.8, 1.8, 2.8].map(|y| vec![y; N]);
        input.model.road_edges = [-8.0, 2.8].map(|y| vec![y; N]);
        input.model.lane_line_probs = [1.0, 1.0, 1.0, 0.0];
        input.model.orientation_rate_z = vec![0.0; N];
        for _ in 0..30 {
            helper
                .update(&input, Config::default, |_| None)
                .expect("valid model");
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        assert!(helper.auto_lane_change_enable);
        input.model.lane_line_probs[3] = 1.0;
        input.model.lane_lines[3] = vec![5.4; N];
        input.model.road_edges[1] = vec![8.0; N];
        for _ in 0..10 {
            helper
                .update(&input, Config::default, |_| None)
                .expect("valid model");
        }
        assert_eq!(helper.lane_change_state, State::Starting);
    }

    #[test]
    fn ev4_opening_obeys_lane_line_check_and_retains_solid_hold() {
        for (mode, closed_line, open_line, expected) in [
            (0, 14, 14, State::Starting),
            (0, 14, 21, State::PreLaneChange),
            (0, 11, 11, State::PreLaneChange), // EV4 keeps the 1 s solid_until hold
            (1, 14, 14, State::PreLaneChange),
            (2, 14, 14, State::PreLaneChange),
        ] {
            let mut drive = AtcDrive::new(true);
            drive.input.ev4.as_mut().unwrap().controlled = true;
            drive.open_right_lane_from(mode, closed_line, open_line);
            assert_eq!(
                drive.step(10),
                expected,
                "mode={mode}, closed={closed_line}, open={open_line}"
            );
        }
    }

    #[test]
    fn ev4_repeat_opening_obeys_lane_line_check_and_solid_hold() {
        for (mode, closed_line, open_line, expected) in [
            (0, 14, 14, State::Starting),
            (0, 14, 21, State::PreLaneChange),
            (0, 11, 11, State::PreLaneChange), // EV4 keeps the 1 s solid_until hold
            (1, 14, 14, State::PreLaneChange),
            (2, 14, 14, State::PreLaneChange),
            (1, 11, 10, State::PreLaneChange), // EV4 dashed repeat keeps solid_until hold
        ] {
            let mut drive = AtcDrive::new(true);
            drive.input.ev4.as_mut().unwrap().controlled = true;
            drive.open_right_lane_from(0, 14, 14);
            assert_eq!(drive.step(10), State::Starting);
            drive.finish_right_atc(true);
            drive.open_right_lane_from(mode, closed_line, open_line);
            assert_eq!(
                drive.step(10),
                expected,
                "mode={mode}, closed={closed_line}, open={open_line}"
            );
            assert_eq!(
                drive.helper.atc_dashed_count, 0,
                "mode={mode}, closed={closed_line}, open={open_line}"
            );
            assert_eq!(
                drive.helper.atc_lane_change,
                expected == State::Starting,
                "mode={mode}, closed={closed_line}, open={open_line}"
            );
        }
    }

    #[test]
    fn non_ev4_city_dashed_hold_gates_repeat_opening_and_stabilizes_at_0_3s() {
        let mut drive = AtcDrive::new(false);
        drive.config.ev4.pre_lane = true;
        drive.config.ev4.city_pre_lane_distance = 400;
        drive.helper.config.ev4 = drive.config.ev4.clone();
        drive.input.ev4.as_mut().unwrap().controlled = false;
        drive.input.car.right_lane_line = 10;
        drive.step(1);
        assert!(!drive.helper.ev4.city_line_ready(drive.now, 2));
        drive.step(4);
        assert!(!drive.helper.ev4.city_line_ready(drive.now, 2));
        drive.step(3);
        assert!(drive.helper.ev4.city_line_ready(drive.now, 2));

        // Repeat opening under city_atc_auto is blocked when line is not 10/15 for 0.3 s.
        let mut drive = AtcDrive::new(false);
        drive.config.ev4.pre_lane = true;
        drive.config.ev4.city_pre_lane_distance = 400;
        drive.helper.config.ev4 = drive.config.ev4.clone();
        drive.input.ev4.as_mut().unwrap().controlled = false;
        drive.input.car.right_lane_line = 10;
        assert_eq!(drive.step(10), State::Starting);
        drive.finish_right_atc(true);
        drive.open_right_lane(0, 12);
        assert_eq!(drive.step(10), State::PreLaneChange);
    }

    #[test]
    fn ev4_non_highway_line_12_opening_obeys_lane_line_check_and_solid_hold() {
        for (mode, closed_line, open_line, expected) in [
            (0, 12, 12, State::Starting),
            (1, 12, 12, State::PreLaneChange),
            (0, 11, 12, State::PreLaneChange), // EV4 solid_until hold still applies
            (0, 14, 14, State::PreLaneChange), // non-highway line 14 stays blocked
        ] {
            let mut drive = AtcDrive::new(true);
            drive.input.ev4.as_mut().unwrap().controlled = false;
            drive.open_right_lane_from(mode, closed_line, open_line);
            assert_eq!(
                drive.step(10),
                expected,
                "mode={mode}, closed={closed_line}, open={open_line}"
            );
        }
    }
}

#[cfg(test)]
mod non_ev4_auto_lane_tests {
    use super::{target_front_clear, DesireHelper};
    use crate::ev4::{Road, Settings, Track};
    use crate::types::{Config, Input, State, DT};

    const N: usize = 33;

    fn highway_input() -> Input {
        let mut input = Input {
            lateral_active: true,
            lane_change_prob: 0.01,
            ..Input::default()
        };
        input.car.can_valid = true;
        input.car.drive = true;
        input.car.driving_gear = true;
        input.car.v_ego = 29.0;
        input.car.left_lane_line = 0;
        input.car.right_lane_line = 0;
        input.model.lane_lines = [-5.4, -1.8, 1.8, 5.4].map(|y| vec![y; N]);
        input.model.road_edges = [-8.0, 8.0].map(|y| vec![y; N]);
        input.model.lane_line_probs = [1.0; 4];
        input.model.orientation_rate_z = vec![0.0; N];
        input.indicator.valid = true;
        input.indicator.assistant_valid = true;
        input.indicator.navigation_valid = true;
        input.ev4 = Some(Road {
            controlled: true,
            cruise: true,
            set_speed: 31.0,
            lane: 2,
            count: 4,
            radar_valid: true,
            rear_available: false,
            ..Road::default()
        });
        input
    }

    fn base_config() -> Config {
        Config {
            delay_tenths: 20.0,
            ev4: Settings {
                pass: true,
                return_after_pass: true,
                min_speed: 60,
                drop: 10,
                max_drop: 0,
                fast_diff: 20,
                slow_time: 3,
                cooldown: 15,
                keep_right_time: 0,
                ..Settings::default()
            },
            ..Config::default()
        }
    }

    #[test]
    fn ev4_two_lane_return_requires_confirmed_counts_and_a_fresh_wait() {
        for bsm in [false, true] {
            let mut helper = DesireHelper::new(false, None)
                .with_ev4(true)
                .with_oem_bsm(bsm, false);
            let mut cfg = base_config();
            cfg.ev4.prefer_second = true;
            cfg.ev4.keep_right_time = 20;
            cfg.delay_tenths = 0.;
            helper.config = cfg.clone();
            let mut i = highway_input();
            i.car.left_lane_line = 11;
            i.car.right_lane_line = 10;
            let r = i.ev4.as_mut().unwrap();
            r.second_lane_road = true;
            r.rear_available = true;
            r.rear_object_clear = 2;
            let mut step = |lane, count, mapped, frames| {
                let r = i.ev4.as_mut().unwrap();
                r.lane = lane;
                r.count = count;
                r.guidance.mapped = mapped;
                let mut starts = 0;
                for _ in 0..frames {
                    i.indicator.now += DT;
                    i.car.lane_line_info_mono_time = ((i.indicator.now - 0.01) * 1e9) as u64;
                    let previous = helper.lane_change_state;
                    helper.update(&i, || cfg.clone(), |_| None).unwrap();
                    if helper.lane_change_state == State::Starting && previous != State::Starting {
                        assert_eq!(helper.lane_change_direction, 2);
                        assert!(helper.keep_right_lane_change);
                        starts += 1;
                    }
                }
                starts
            };
            assert_eq!(step(1, 2, 0, 500), 0); // Missing map.
            assert_eq!(step(1, 3, 2, 500), 0); // Mismatched widening.
            assert_eq!(step(1, 2, 2, 450), 0);
            assert_eq!(step(1, 2, 0, 1), 0); // Lose confirmation just before the move.
            assert_eq!(step(1, 2, 2, 459), 0); // Wait 20 s plus 3 s of clearance again.
            assert_eq!(step(1, 2, 2, 10), i32::from(bsm));
            assert_eq!(step(2, 2, 2, 250), 0);
        }
    }

    #[test]
    fn ev4_second_lane_waits_for_each_crossing_and_stops_in_two() {
        let mut helper = DesireHelper::new(false, None)
            .with_ev4(true)
            .with_oem_bsm(true, false);
        let mut cfg = base_config();
        cfg.ev4.pass = false;
        cfg.ev4.prefer_second = true;
        cfg.ev4.keep_right_time = 2;
        cfg.delay_tenths = 0.;
        helper.config = cfg.clone();
        let mut input = highway_input();
        input.car.left_lane_line = 10;
        input.car.right_lane_line = 15;
        let r = input.ev4.as_mut().unwrap();
        r.second_lane_road = true;
        r.lane = 4;
        r.rear_available = true;
        r.rear = [23.; 2];
        let step = |helper: &mut DesireHelper, input: &mut Input, n: usize| {
            let mut started = vec![];
            for _ in 0..n {
                input.indicator.now += 0.05;
                input.car.lane_line_info_mono_time = ((input.indicator.now - 0.01) * 1e9) as u64;
                let previous = helper.lane_change_state;
                helper.update(input, || cfg.clone(), |_| None).unwrap();
                if helper.lane_change_state == State::Starting && previous != State::Starting {
                    started.push(helper.lane_change_direction);
                }
            }
            started
        };
        assert!(step(&mut helper, &mut input, 98).is_empty());
        assert_eq!(step(&mut helper, &mut input, 300), vec![1]);
        input.ev4.as_mut().unwrap().lane = 3;
        assert_eq!(step(&mut helper, &mut input, 300), vec![1]);
        input.ev4.as_mut().unwrap().lane = 2;
        assert!(step(&mut helper, &mut input, 200).is_empty());
        input.ev4.as_mut().unwrap().lane = 1;
        assert_eq!(step(&mut helper, &mut input, 200), vec![2]);
    }

    #[test]
    fn no_factory_bsm_or_stale_canfd_blocks_fast_slow_atc_and_remote_requests() {
        for (installed, require_live, live) in [
            (false, false, false),
            (false, true, true),
            (true, true, false),
        ] {
            for request in ["fast", "slow", "atc", "app", "remote"] {
                let mut helper = DesireHelper::default().with_oem_bsm(installed, require_live);
                let mut input = highway_input();
                let mut cfg = base_config();
                cfg.delay_tenths = 0.;
                helper.config = cfg.clone();
                let r = input.ev4.as_mut().unwrap();
                r.rear_available = live;
                r.lead = matches!(request, "fast" | "slow");
                r.radar = request == "fast";
                r.id = 55;
                r.speed = 20.;
                r.distance = 55.;
                if request == "slow" {
                    input.car.v_ego = 20.;
                }
                for frame in 0..150 {
                    input.indicator.now += 0.05;
                    if frame == 30 {
                        if request == "atc" {
                            input.navigation.atc_type = "fork right".into();
                        } else if request == "app" {
                            input.navigation.command = "LANECHANGE".into();
                            input.navigation.command_index = 42;
                            input.navigation.argument = "LEFT".into();
                        }
                    }
                    if frame == 60 && request == "app" {
                        input.ev4.as_mut().unwrap().rear_available = true;
                    }
                    helper.update(&input, || cfg.clone(), |_| {
                        (frame == 30 && request == "remote").then(|| "laneLeft".into())
                    }).unwrap();
                    assert_eq!(helper.auto_overtake_direction, 0, "{request}");
                    assert_eq!(helper.lane_change_state, State::Off, "{request}");
                }
            }
        }
    }

    #[test]
    fn losing_canfd_bsm_cancels_pending_pass_but_not_started_crossing() {
        for drop_before_start in [true, false] {
            let mut helper = DesireHelper::default().with_oem_bsm(true, true);
            let mut input = highway_input();
            let cfg = base_config();
            helper.config = cfg.clone();
            let r = input.ev4.as_mut().unwrap();
            r.rear_available = true;
            r.lead = true;
            r.radar = true;
            r.id = 42;
            r.speed = 20.;
            r.distance = 55.;
            let target = if drop_before_start { State::PreLaneChange } else { State::Starting };
            for _ in 0..80 {
                input.indicator.now += 0.05;
                helper.update(&input, || cfg.clone(), |_| None).unwrap();
                if helper.lane_change_state == target {
                    break;
                }
            }
            assert_eq!(helper.lane_change_state, target);
            input.ev4.as_mut().unwrap().rear_available = false;
            input.indicator.now += 0.05;
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
            assert_eq!(helper.lane_change_state, if drop_before_start { State::Off } else { State::Starting });
        }
    }

    #[test]
    fn missing_bsm_requires_driver_blinker_and_matching_torque() {
        let mut helper = DesireHelper::default();
        let mut input = highway_input();
        for frame in 0..100 {
            input.indicator.now += 0.05;
            input.car.left_blinker = frame >= 30;
            input.car.steering_pressed = frame >= 80;
            input.car.steering_torque = if frame >= 80 { 1. } else { 0. };
            helper.update(&input, Config::default, |_| None).unwrap();
            if helper.lane_change_state == State::Starting {
                assert!(frame >= 80);
                return;
            }
        }
        panic!("manual confirmation did not start a lane change");
    }

    #[test]
    fn fast_preemptive_overtake_bypasses_delay_while_slow_overtake_waits() {
        // Fast pre-emptive overtake bypasses 2.0 s lane_change_delay.
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let cfg = base_config();
        helper.config = cfg.clone();
        let mut input = highway_input();
        for _ in 0..25 {
            input.indicator.now += 0.05;
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
        }
        {
            let r = input.ev4.as_mut().unwrap();
            r.lead = true;
            r.radar = true;
            r.id = 42;
            r.distance = 60.0;
            r.speed = 20.0;
            r.accel = 0.0;
        }
        let mut entered_pre = false;
        for _ in 0..20 {
            input.indicator.now += 0.05;
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
            if helper.lane_change_state == State::PreLaneChange {
                entered_pre = true;
                break;
            }
        }
        assert!(entered_pre);
        assert_eq!(helper.lane_change_alert_direction, 1);
        assert_eq!(helper.lane_change_direction, 0);
        assert!(helper.lane_change_delay > 1.5);
        assert!(helper.ev4.fast_triggered());

        // Very next frame must enter Starting despite lane_change_delay > 0.
        input.indicator.now += 0.05;
        helper.update(&input, || cfg.clone(), |_| None).unwrap();
        assert_eq!(helper.lane_change_state, State::Starting);
        assert_eq!(helper.auto_overtake_direction, 1);
        assert_eq!(helper.lane_change_alert_direction, 0);

        // Slow overtake must wait out the full 2.0 s lane_change_delay.
        let mut slow_helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        slow_helper.config = cfg.clone();
        let mut slow_input = highway_input();
        slow_input.car.v_ego = 18.0;
        for _ in 0..25 {
            slow_input.indicator.now += 0.05;
            slow_helper
                .update(&slow_input, || cfg.clone(), |_| None)
                .unwrap();
        }
        {
            let r = slow_input.ev4.as_mut().unwrap();
            r.lead = true;
            r.radar = false;
            r.speed = 18.0;
            r.distance = 40.0;
        }
        let mut slow_pre = false;
        for _ in 0..65 {
            slow_input.indicator.now += 0.05;
            slow_helper
                .update(&slow_input, || cfg.clone(), |_| None)
                .unwrap();
            if slow_helper.lane_change_state == State::PreLaneChange {
                slow_pre = true;
                break;
            }
        }
        assert!(slow_pre);
        assert!(!slow_helper.ev4.fast_triggered());
        for _ in 0..39 {
            slow_input.indicator.now += 0.05;
            slow_helper
                .update(&slow_input, || cfg.clone(), |_| None)
                .unwrap();
            assert_eq!(slow_helper.lane_change_state, State::PreLaneChange);
        }
        slow_input.indicator.now += 0.05;
        slow_helper
            .update(&slow_input, || cfg.clone(), |_| None)
            .unwrap();
        assert_eq!(slow_helper.lane_change_state, State::Starting);
        assert_eq!(slow_helper.auto_overtake_direction, 1);
    }

    #[test]
    fn b1_confirmed_lane_pulses_do_not_queue_a_second_change() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut cfg = base_config();
        cfg.delay_tenths = 0.0;
        helper.config = cfg.clone();
        let mut input = highway_input();
        for _ in 0..25 {
            input.indicator.now += 0.05;
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
        }
        {
            let r = input.ev4.as_mut().unwrap();
            r.lead = true;
            r.radar = true;
            r.id = 55;
            r.distance = 55.0;
            r.speed = 20.0;
            r.accel = 0.0;
        }
        for _ in 0..20 {
            input.indicator.now += 0.05;
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
            if helper.lane_change_state == State::Starting {
                break;
            }
        }
        assert_eq!(helper.lane_change_state, State::Starting);
        assert_eq!(helper.auto_overtake_direction, 1);

        assert_eq!(helper.auto_turn_signal, 1);
        helper.indicator_config.external_lane_signal = true;
        let sent = input.indicator.now + 0.01;
        input.car.left_blinker = true;
        input.car.blinker_lever = 1;
        for _ in 0..2 {
            input.indicator.now += 0.05;
            input.car.stalk_counts[0] += 1;
            input.indicator.lane_feedback = Some(serde_json::json!({
                "time": input.indicator.now, "source_ready":true, "state":"sending",
                "last_command":{"time":sent,"lane":"left"}
            }));
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
            assert_eq!(helper.auto_overtake_direction, 1);
            assert_eq!(helper.double_tap_side, 0);
            assert_eq!(helper.queued_lane_change, 0);
            assert_eq!(helper.last_press_side, 0);
        }
    }

    #[test]
    fn non_ev4_overtake_survives_lamp_echo_returns_right_and_keep_right_latches() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut cfg = base_config();
        cfg.delay_tenths = 0.0;
        helper.config = cfg.clone();
        let mut input = highway_input();
        for _ in 0..25 {
            input.indicator.now += 0.05;
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
        }
        {
            let r = input.ev4.as_mut().unwrap();
            r.lead = true;
            r.radar = true;
            r.id = 55;
            r.distance = 55.0;
            r.speed = 20.0;
            r.accel = 0.0;
        }
        for _ in 0..20 {
            input.indicator.now += 0.05;
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
            if helper.lane_change_state == State::Starting {
                break;
            }
        }
        assert_eq!(helper.lane_change_state, State::Starting);
        assert_eq!(helper.auto_overtake_direction, 1);

        // Echo left blinker lamp during Starting and Finishing (no stalk press):
        // must NOT cancel overtake and must arm return_pending once moved to lane 1.
        input.car.left_blinker = true;
        input.ev4.as_mut().unwrap().lane = 1;
        let mut finished = false;
        for _ in 0..40 {
            input.indicator.now += 0.05;
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
            if matches!(helper.lane_change_state, State::Off | State::PreLaneChange) {
                finished = true;
                break;
            }
        }
        assert!(finished);
        assert_eq!(helper.auto_overtake_direction, 0);

        // Lamp turns off; wait 5 s + 3 s clear for automatic right return.
        input.car.left_blinker = false;
        input.ev4.as_mut().unwrap().lead = false;
        let mut returning = false;
        for _ in 0..120 {
            input.indicator.now += 0.05;
            helper.update(&input, || cfg.clone(), |_| None).unwrap();
            if helper.lane_change_state == State::Starting {
                returning = true;
                break;
            }
        }
        assert!(returning);
        assert_eq!(helper.lane_change_direction, 2);
        assert_eq!(helper.auto_overtake_direction, 2);

        // Countersteer against executing right return cancels back to Off immediately.
        input.car.steering_pressed = true;
        input.car.steering_torque = 2.0;
        input.indicator.now += 0.05;
        helper.update(&input, || cfg.clone(), |_| None).unwrap();
        assert_eq!(helper.lane_change_state, State::Off);
        assert_eq!(helper.auto_overtake_direction, 0);

        // Non-EV4 KeepRight latches keep_right_lane_change at Starting.
        let mut kr_helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut kr_cfg = base_config();
        kr_cfg.delay_tenths = 0.0;
        kr_cfg.ev4.pass = false;
        kr_cfg.ev4.keep_right_time = 2;
        kr_helper.config = kr_cfg.clone();
        let mut kr_input = highway_input();
        kr_input.ev4.as_mut().unwrap().lane = 1;
        let mut kr_started = false;
        for _ in 0..140 {
            kr_input.indicator.now += 0.05;
            kr_helper
                .update(&kr_input, || kr_cfg.clone(), |_| None)
                .unwrap();
            if kr_helper.lane_change_state == State::Starting {
                kr_started = true;
                break;
            }
        }
        assert!(kr_started);
        assert_eq!(kr_helper.lane_change_direction, 2);
        assert!(kr_helper.keep_right_lane_change);
        assert_eq!(kr_helper.auto_overtake_direction, 0);
    }

    #[test]
    fn non_ev4_target_front_clear_ignores_cut_in_and_rear_far_blocks_side() {
        let mut input = highway_input();
        // Cut-in track at 2 m is excluded from ATC target_front_clear; normal track at 2 m blocks.
        input.ev4.as_mut().unwrap().tracks[1].push(Track {
            distance: 2.0,
            relative: -2.0,
            path: -3.0,
            y: -3.0,
            radar: true,
            radar_track_id: 10,
            cut_in: true,
        });
        assert!(target_front_clear(&input, 1));
        input.ev4.as_mut().unwrap().tracks[1][0].cut_in = false;
        assert!(!target_front_clear(&input, 1));

        // Corner radar far-rear detection blocks side availability on non-EV4 too.
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut side_input = highway_input();
        for _ in 0..25 {
            side_input.indicator.now += 0.05;
            helper
                .update(&side_input, Config::default, |_| None)
                .unwrap();
        }
        assert!(helper.right.lane_change_available);
        side_input.ev4.as_mut().unwrap().rear[1] = 25.0;
        side_input.indicator.now += 0.05;
        helper
            .update(&side_input, Config::default, |_| None)
            .unwrap();
        assert!(helper.right.rear.far_blocked());
        assert!(!helper.right.lane_change_available);
    }
}

#[cfg(test)]
mod domain3_parity_tests {
    use super::DesireHelper;
    use crate::ev4::{route::Guidance, Road, Settings};
    use crate::types::{Config, IndicatorConfig, Input, State, DT};

    const N: usize = 33;

    fn open_road_input(now: f64) -> Input {
        let mut input = Input {
            lateral_active: true,
            lane_change_prob: 0.5,
            ..Input::default()
        };
        input.indicator.now = now;
        input.indicator.valid = true;
        input.indicator.assistant_valid = true;
        input.indicator.navigation_valid = true;
        input.car.can_valid = true;
        input.car.drive = true;
        input.car.driving_gear = true;
        input.car.v_ego = 20.0;
        input.car.left_lane_line = 10;
        input.car.right_lane_line = 10;
        input.car.lane_line_info_mono_time = ((now - 0.02) * 1e9) as u64;
        input.model.lane_lines = [-5.4, -1.8, 1.8, 5.4].map(|y| vec![y; N]);
        input.model.road_edges = [-8.0, 8.0].map(|y| vec![y; N]);
        input.model.lane_line_probs = [1.0; 4];
        input.model.orientation_rate_z = vec![0.0; N];
        input.ev4 = Some(Road {
            radar_valid: true,
            rear_available: true,
            cruise: true,
            ..Road::default()
        });
        input
    }

    #[test]
    fn non_ev4_kick_model_owns_lamp_and_drives_tbt_turn_blinker() {
        let mut helper = DesireHelper::new(true, None).with_oem_bsm(true, false).with_kick(true);
        let cfg = || Config {
            ev4: Settings {
                kick_model: true,
                ..Settings::default()
            },
            ..Config::default()
        };
        // Advance past frame 100 so kick_model loads just like DesireHelper._update_params_periodic.
        let mut now = 10.0;
        for _ in 0..100 {
            now += DT;
            let input = open_road_input(now);
            helper.update(&input, cfg, |_| None).unwrap();
        }
        assert!(helper.config.ev4.kick_model);

        // Non-EV4 TBT turn blinker lights and owns the lamp even with ev4 == None.
        now += DT;
        let mut turn_input = open_road_input(now);
        turn_input.ev4 = None;
        turn_input.navigation.atc_type = "turn right".into();
        turn_input.navigation.x_turn_info = 2;
        turn_input.navigation.x_dist_to_turn = 30.0;
        helper.update(&turn_input, cfg, |_| None).unwrap();
        assert_eq!(helper.auto_turn_signal, 2);
        assert!(!helper.auto_turn_signal_lane_change);
        assert_ne!(helper.boundary_indicator.blocked & 2, 0);

        // Longitudinal control goes away inside the turn: the lamp we started ends at once.
        now += DT;
        turn_input.indicator.now = now;
        turn_input.car.steering_angle_deg = -70.0;
        helper.update(&turn_input, cfg, |_| None).unwrap();
        assert_eq!(helper.auto_turn_signal, 2);
        // The wire hands a blocked cue over as "none".
        turn_input.navigation.atc_type = "none".into();
        turn_input.navigation.atc_blocked = true;
        helper.update(&turn_input, cfg, |_| None).unwrap();
        assert_eq!(helper.auto_turn_signal, 0);

        // Non-EV4 lane-change start owns the kicked lamp via boundary_indicator.own.
        let mut lc_helper = DesireHelper::new(true, None).with_oem_bsm(true, false).with_kick(true);
        lc_helper.frame = 99;
        now = 20.0;
        for _ in 0..25 {
            now += DT;
            let input = open_road_input(now);
            lc_helper.update(&input, cfg, |_| None).unwrap();
        }
        for _ in 0..10 {
            now += DT;
            let mut input = open_road_input(now);
            input.navigation.atc_type = "fork right".into();
            input.navigation.x_turn_info = 4;
            input.navigation.x_dist_to_turn = 150.0;
            lc_helper.update(&input, cfg, |_| None).unwrap();
            if lc_helper.lane_change_state == State::Starting {
                break;
            }
        }
        assert_eq!(lc_helper.lane_change_state, State::Starting);
        assert_ne!(lc_helper.boundary_indicator.blocked & 2, 0);
    }

    #[test]
    fn non_ev4_kick_city_lane_signal_gates_lane_change_via_physical_hold_feedback() {
        let mut helper = DesireHelper::new(true, None).with_oem_bsm(true, false).with_kick(true);
        let cfg = || Config {
            ev4: Settings {
                city_signal: Some(true),
                ..Settings::default()
            },
            ..Config::default()
        };
        let mut now = 50.0;
        for _ in 0..25 {
            now += DT;
            let mut input = open_road_input(now);
            input.indicator.config = Some(IndicatorConfig {
                kick: true,
                auto_blinker_mode2: true,
                city_signal: Some(true),
                ..IndicatorConfig::default()
            });
            helper.update(&input, cfg, |_| None).unwrap();
        }
        // Trigger non-EV4 city ATC right with stock nav on city road (controlled=false).
        for _ in 0..3 {
            now += DT;
            let mut input = open_road_input(now);
            input.car.turn_signal_driver_valid = true;
            input.car.turn_signal_driver_direction = 0;
            input.navigation.atc_type = "atc right".into();
            input.navigation.x_turn_info = 2;
            input.navigation.x_dist_to_turn = 180.0;
            if let Some(r) = input.ev4.as_mut() {
                r.stock = true;
                r.controlled = false;
                r.lane = 1;
                r.count = 2;
            }
            helper.update(&input, cfg, |_| None).unwrap();
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        let req = helper.city_lane_signal_request_ns;
        assert_ne!(req, 0);
        assert_eq!(helper.auto_turn_signal, 2);

        // Feed physical-hold.json receipt + real blinker_lamp until 2s and 30m travel pass.
        let mut started = false;
        for _ in 0..60 {
            now += DT;
            let mut input = open_road_input(now);
            input.car.turn_signal_driver_valid = true;
            input.car.turn_signal_driver_direction = 0;
            input.car.blinker_lamp = 2;
            input.indicator.feedback = Some(serde_json::json!({
                "stamp": now - 0.01,
                "mode": 2,
                "city_lane_signal": {
                    "request": req,
                    "direction": "right",
                    "id": "kick-city-1",
                }
            }));
            input.navigation.atc_type = "atc right".into();
            input.navigation.x_turn_info = 2;
            input.navigation.x_dist_to_turn = 180.0;
            if let Some(r) = input.ev4.as_mut() {
                r.stock = true;
                r.controlled = false;
                r.lane = 1;
                r.count = 2;
            }
            helper.update(&input, cfg, |_| None).unwrap();
            if helper.lane_change_state == State::Starting {
                started = true;
                break;
            }
        }
        assert!(started);
    }

    #[test]
    fn centerline_return_guard_triggers_after_delay_respects_cooldown_and_disable() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut now = 10.0;
        let make = |t: f64| {
            let mut input = open_road_input(t);
            input.car.left_lane_line = 11;
            input.car.right_lane_line = 21; // yellow line on right -> wrong-way
            input
        };
        // Settle geometry for 10 frames without yellow first, then 29 frames with yellow (< 1.5 s).
        for _ in 0..10 {
            now += DT;
            let input = open_road_input(now);
            helper.update(&input, Config::default, |_| None).unwrap();
        }
        for _ in 0..29 {
            now += DT;
            helper.update(&make(now), Config::default, |_| None).unwrap();
            assert!(!helper.centerline_return_active);
        }
        // Frame 30 reaches 1.5 s: triggers right return pulse and 10 s cooldown.
        now += DT;
        helper.update(&make(now), Config::default, |_| None).unwrap();
        assert!(helper.centerline_return_active);
        assert_eq!(helper.carrot_blinker_state, 2);
        assert_eq!(helper.lane_change_state, State::PreLaneChange);

        // Disabled setting must never trigger.
        let mut off_helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let off_cfg = || Config {
            ev4: Settings {
                centerline_return_guard: false,
                ..Settings::default()
            },
            ..Config::default()
        };
        let mut t2 = 10.0;
        for _ in 0..45 {
            t2 += DT;
            off_helper.update(&make(t2), off_cfg, |_| None).unwrap();
        }
        assert!(!off_helper.centerline_return_active);
        assert_eq!(off_helper.lane_change_state, State::Off);
    }

    #[test]
    fn fork_cancel_uses_live_commanded_lamps_bitmask() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(true);
        let mut now = 10.0;
        // Establish fork right + driver countersteer opposition to arm ForkCancel veto=2.
        let mut input = open_road_input(now);
        input.navigation.atc_type = "fork right canceled".into();
        input.navigation.x_turn_info = 4;
        input.navigation.x_dist_to_turn = 200.0;
        input.car.steering_pressed = true;
        input.car.steering_torque = 5.0;
        helper.update(&input, Config::default, |_| None).unwrap();

        // Dark gap >= 0.5 s releases the veto once a fresh non-commanded lamp appears.
        // Keep atc_type = "none" with x_turn_info = 4 so ATC stays idle while ForkCancel tracks fork=2.
        for _ in 0..12 {
            now += DT;
            let mut dark = open_road_input(now);
            dark.navigation.atc_type = "none".into();
            dark.navigation.x_turn_info = 4;
            dark.navigation.x_dist_to_turn = 180.0;
            helper.update(&dark, Config::default, |_| None).unwrap();
        }
        // Lamp returns while carControl is actively commanding right blinker (commanded_lamps=2):
        // must STAY masked (driver == 0) even though helper.auto_turn_signal == 0.
        now += DT;
        let mut echoed = open_road_input(now);
        echoed.navigation.atc_type = "none".into();
        echoed.navigation.x_turn_info = 4;
        echoed.navigation.x_dist_to_turn = 175.0;
        echoed.car.right_blinker = true;
        echoed.indicator.commanded_lamps = 2;
        assert_eq!(helper.auto_turn_signal, 0);
        helper.update(&echoed, Config::default, |_| None).unwrap();
        assert_eq!(helper.driver_blinker_state, 2);
        assert_eq!(helper.lane_change_state, State::Off);

        // Once commanded_lamps drops to 0 and lamp goes dark then fresh right_blinker lights,
        // ForkCancel releases and accepts the driver's right blinker.
        now += DT;
        let mut clear = open_road_input(now);
        clear.navigation.atc_type = "none".into();
        clear.navigation.x_turn_info = 4;
        clear.navigation.x_dist_to_turn = 170.0;
        helper.update(&clear, Config::default, |_| None).unwrap();

        now += DT;
        let mut fresh = open_road_input(now);
        fresh.navigation.atc_type = "none".into();
        fresh.navigation.x_turn_info = 4;
        fresh.navigation.x_dist_to_turn = 165.0;
        fresh.car.right_blinker = true;
        fresh.indicator.commanded_lamps = 0;
        helper.update(&fresh, Config::default, |_| None).unwrap();
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
    }

    #[test]
    fn city_pre_lane_direction_starts_lane_change_and_sets_atc_lane_change() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let cfg = || Config {
            ev4: Settings {
                pre_lane: true,
                city_pre_lane_distance: 400,
                ..Settings::default()
            },
            ..Config::default()
        };
        let mut now = 10.0;
        for _ in 0..25 {
            now += DT;
            let input = open_road_input(now);
            helper.update(&input, cfg, |_| None).unwrap();
        }
        let mut started = false;
        for _ in 0..12 {
            now += DT;
            let mut input = open_road_input(now);
            input.navigation.atc_type = "turn right prepare".into();
            input.navigation.x_turn_info = 2;
            input.navigation.x_dist_to_turn = 250.0;
            if let Some(r) = input.ev4.as_mut() {
                r.controlled = false;
                r.lane = 1;
                r.count = 3;
            }
            helper.update(&input, cfg, |_| None).unwrap();
            if helper.lane_change_state == State::Starting {
                started = true;
                break;
            }
        }
        assert!(started);
        assert!(helper.atc_lane_change);
        assert_eq!(helper.auto_turn_signal, 2);
        assert!(helper.auto_turn_signal_lane_change);
        assert_eq!(helper.ev4.city_pre_lane_start, 1);
        // Longitudinal control went away mid-change: the stock navigation lamp ends at once.
        now += DT;
        let mut input = open_road_input(now);
        input.navigation.atc_type = "none".into();
        input.navigation.atc_blocked = true;
        input.navigation.x_turn_info = 2;
        input.navigation.x_dist_to_turn = 240.0;
        helper.update(&input, cfg, |_| None).unwrap();
        assert_eq!(helper.lane_change_state, State::Starting);
        assert_eq!(helper.auto_turn_signal, 0);
    }

    fn prep_config() -> Config {
        Config {
            ev4: Settings {
                pre_lane: true,
                pre_lane_distance: 2000,
                ..Settings::default()
            },
            ..Config::default()
        }
    }

    fn recommended_fork(now: f64, distance: f64, mask: u16) -> Input {
        let mut i = open_road_input(now);
        i.car.left_lane_line = 15;
        i.car.right_lane_line = 15;
        i.navigation.atc_type = "fork right prepare".into();
        i.navigation.x_turn_info = 4;
        i.navigation.x_dist_to_turn = distance;
        let r = i.ev4.as_mut().unwrap();
        r.controlled = true;
        r.lane = 3;
        r.count = 4;
        r.guidance = Guidance {
            external: true,
            suggested: mask,
            lanes: 4,
            ..Default::default()
        };
        i
    }

    #[test]
    fn recommendation_flicker_does_not_clear_cancel_for_same_preparation() {
        for ev4 in [false, true] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(ev4);
            helper.frame = 99;
            let mut now = 10.0;
            helper
                .update(&open_road_input(now), prep_config, |_| None)
                .unwrap();
            helper.atc_active = 2;
            for frame in 0..55 {
                now += DT;
                let i = recommended_fork(now, 750., if frame < 5 { 0b1100 } else { 0 });
                helper.update(&i, prep_config, |_| None).unwrap();
                assert_eq!(helper.atc_active, 2, "ev4={ev4} frame={frame}");
                assert_eq!(helper.lane_change_state, State::Off);
                assert_eq!(helper.auto_turn_signal, 0);
                assert!(!helper.atc_pre_lane_move);
            }
            // Ending the cue releases the veto. A fresh fork can start normally.
            now += DT;
            helper
                .update(&open_road_input(now), prep_config, |_| None)
                .unwrap();
            assert_eq!(helper.atc_active, 0);
            assert!(!helper.blinker_ignore);
            assert!((0..40).any(|_| {
                now += DT;
                let i = recommended_fork(now, 500., 0b1000);
                helper.update(&i, prep_config, |_| None).unwrap();
                helper.lane_change_state == State::Starting
            }));
        }
    }

    #[test]
    fn countersteer_veto_survives_temporary_recommendation_of_current_lane() {
        for ev4 in [false, true] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(ev4);
            let mut now = 10.0;
            for _ in 0..100 {
                now += DT;
                helper
                    .update(&open_road_input(now), prep_config, |_| None)
                    .unwrap();
            }
            let mut canceled_at = None;
            for frame in 0..300 {
                now += DT;
                let hold = canceled_at.is_some_and(|f| frame <= f + 5);
                let mut i =
                    recommended_fork(now, 540. - frame as f64, if hold { 0b1100 } else { 0b1000 });
                if canceled_at.is_none() && helper.lane_change_state == State::Starting {
                    assert!(helper.atc_lane_change);
                    i.car.steering_pressed = true;
                    i.car.steering_torque = 1.0;
                    canceled_at = Some(frame);
                }
                helper.update(&i, prep_config, |_| None).unwrap();
                if canceled_at.is_some() {
                    assert_eq!(helper.atc_active, 2, "ev4={ev4} frame={frame}");
                    assert!(helper.blinker_ignore);
                    assert_eq!(helper.lane_change_state, State::Off);
                    assert_eq!(helper.auto_turn_signal, 0);
                    assert!(!helper.atc_lane_change);
                }
            }
            assert!(canceled_at.is_some_and(|f| f < 40));
        }
    }

    #[test]
    fn timing_hold_cannot_bypass_countersteer_cooldown() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let cfg = || Config {
            delay_tenths: 10.0,
            ev4: Settings {
                pre_lane: true,
                ..Settings::default()
            },
            ..Config::default()
        };
        let mut now = 10.0;
        let mut step = |speed, distance, against| {
            now += DT;
            let mut i = open_road_input(now);
            i.car.v_ego = speed;
            i.car.steering_pressed = against;
            i.car.steering_torque = if against { 1.0 } else { 0.0 };
            i.navigation.atc_type = "fork right prepare".into();
            i.navigation.x_turn_info = 4;
            i.navigation.x_dist_to_turn = distance;
            let r = i.ev4.as_mut().unwrap();
            r.controlled = true;
            r.lane = 2;
            r.count = 4;
            r.guidance = Guidance {
                external: true,
                suggested: 0b1100,
                lanes: 4,
                ..Default::default()
            };
            helper.update(&i, cfg, |_| None).unwrap();
            helper.lane_change_state
        };
        for _ in 0..100 {
            assert_eq!(step(25., 650., false), State::Off);
        }
        for _ in 0..8 {
            assert_eq!(step(25., 620., false), State::PreLaneChange);
        }
        assert_eq!(step(25., 620., true), State::Off);
        for _ in 0..10 {
            assert_eq!(step(23., 620., false), State::Off);
        }
        for _ in 0..180 {
            assert_eq!(step(23., 600., false), State::Off);
        }
        assert!((0..45).any(|_| step(23., 600., false) == State::Starting));
    }

    #[test]
    fn timing_hold_does_not_rearm_an_unconfirmed_lane_crossing() {
        for (ev4, city) in [(false, false), (true, false), (true, true)] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(ev4);
            let cfg = || Config {
                ev4: Settings {
                    pre_lane: true,
                    ..Settings::default()
                },
                ..Config::default()
            };
            let mut now = 10.0;
            let mut step = |lane, distance, probability| {
                now += DT;
                let mut i = open_road_input(now);
                i.car.v_ego = if city { 15.0 } else { 20.0 };
                i.lane_change_prob = probability;
                i.navigation.atc_type = if city {
                    "turn right prepare"
                } else {
                    "fork right prepare"
                }
                .into();
                i.navigation.x_turn_info = if city { 2 } else { 4 };
                i.navigation.x_dist_to_turn = distance;
                let r = i.ev4.as_mut().unwrap();
                r.controlled = !city;
                r.lane = lane;
                r.count = 4;
                r.guidance = Guidance {
                    external: true,
                    suggested: 0b1100,
                    lanes: 4,
                    ..Default::default()
                };
                helper.update(&i, cfg, |_| None).unwrap();
                helper.lane_change_state
            };
            let first = if city { 460.0 } else { 1050.0 };
            for _ in 0..30 {
                assert_eq!(step(1, first + 1.0, 0.5), State::Off);
            }
            assert!((0..35).any(|_| step(1, first, 0.5) == State::Starting));
            // An updated stock index alone is not a physical crossing.
            for _ in 0..55 {
                step(2, first, 0.0);
            }
            let second = if city { 310.0 } else { 550.0 };
            for _ in 0..100 {
                assert!(!matches!(
                    step(2, second, 0.5),
                    State::Starting | State::Finishing
                ));
            }
        }
    }

    #[test]
    fn freeway_pre_lane_sets_atc_lane_change_audio_flag() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(true);
        let cfg = || Config {
            ev4: Settings {
                pre_lane: true,
                pre_lane_distance: 2000,
                ..Settings::default()
            },
            ..Config::default()
        };
        let mut now = 10.0;
        for _ in 0..25 {
            now += DT;
            let mut input = open_road_input(now);
            if let Some(r) = input.ev4.as_mut() {
                r.controlled = true;
                r.lane = 1;
                r.count = 3;
            }
            helper.update(&input, cfg, |_| None).unwrap();
        }
        let mut started = false;
        for _ in 0..15 {
            now += DT;
            let mut input = open_road_input(now);
            input.navigation.atc_type = "fork right prepare".into();
            input.navigation.x_turn_info = 4;
            input.navigation.x_dist_to_turn = 1200.0;
            if let Some(r) = input.ev4.as_mut() {
                r.controlled = true;
                r.lane = 1;
                r.count = 3;
            }
            helper.update(&input, cfg, |_| None).unwrap();
            if helper.lane_change_state == State::Starting {
                started = true;
                break;
            }
        }
        assert!(started);
        assert!(helper.atc_lane_change);
    }

    #[test]
    fn vetoed_pulse_frames_flags_conflict_without_latching_atc_active() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(true);
        helper.carrot_lane_change_count = 10;
        helper.carrot_blinker_state = 1;
        helper.lane_change_state = State::PreLaneChange;
        helper.lane_change_direction = 1;
        let mut now = 10.0;
        let mut input = open_road_input(now);
        // Countersteer cancels the queued left pulse -> saves vetoed_pulse_side=1, frames>0.
        input.car.steering_pressed = true;
        input.car.steering_torque = -5.0;
        helper.update(&input, Config::default, |_| None).unwrap();
        assert_eq!(helper.vetoed_pulse_side, 1);
        assert!(helper.vetoed_pulse_frames > 0);

        // Next frame: right guidance appears alongside a right lamp echo (no lever).
        // Must flag lamp_conflict=2 / unverified_lamp=2 without latching atc_active=2.
        now += DT;
        let mut next = open_road_input(now);
        next.car.right_blinker = true;
        next.navigation.atc_type = "fork right".into();
        next.navigation.x_turn_info = 4;
        next.navigation.x_dist_to_turn = 300.0;
        helper.update(&next, Config::default, |_| None).unwrap();
        assert_eq!(helper.ev4.lamp_conflict, 2);
        assert_eq!(helper.ev4.unverified_lamp, 2);
        assert_ne!(helper.atc_active, 2);
    }

    #[test]
    fn non_ev4_hold_route_lane_suppresses_automatic_atc_start() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut now = 10.0;
        for _ in 0..25 {
            now += DT;
            let input = open_road_input(now);
            helper.update(&input, Config::default, |_| None).unwrap();
        }
        for _ in 0..12 {
            now += DT;
            let mut input = open_road_input(now);
            input.navigation.atc_type = "fork right".into();
            input.navigation.x_turn_info = 4;
            input.navigation.x_dist_to_turn = 150.0;
            if let Some(r) = input.ev4.as_mut() {
                r.stock = false;
                r.lane = 2;
                r.count = 3;
                r.guidance = Guidance {
                    external: true,
                    suggested: 2, // lane 2 is already recommended -> hold
                    lanes: 3,
                    ..Default::default()
                };
            }
            helper.update(&input, Config::default, |_| None).unwrap();
            assert_ne!(helper.lane_change_state, State::Starting);
        }
    }

    #[test]
    fn ev4_isolated_right_fork_ramp_ready_starts_before_parallel_lane() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false).with_ev4(true);
        let mut now = 10.0;
        let base = |t: f64, edges: Vec<f64>| {
            let mut input = open_road_input(t);
            input.car.right_lane_line = 12; // white undecided
            input.navigation.atc_type = "fork right".into();
            input.navigation.x_turn_info = 4;
            input.navigation.x_dist_to_turn = 24.0;
            input.model.lane_line_probs = [0.0, 0.9, 0.5, 0.0];
            input.model.road_edge_stds = [0.3, 0.4];
            input.model.road_edges[1] = edges;
            input.ev4 = Some(Road {
                stock: true,
                controlled: true,
                controlled_access_or_motorway: false,
                isolated_right_fork: true,
                road_limit_speed: 50,
                cruise: true,
                is_exit: true,
                junction_side: 2,
                junction_distance: 24.0,
                radar_valid: true,
                rear_available: true,
                ..Road::default()
            });
            input
        };
        // Settle last-lane state on narrow shoulder (edge at 3.8 m, line at 1.8 m -> dist 2.0 m).
        for _ in 0..25 {
            now += DT;
            helper
                .update(&base(now, vec![3.8; N]), Config::default, |_| None)
                .unwrap();
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        assert!(helper.auto_lane_change_enable);

        // Diverge opens ahead for 5 frames while 1 s probe stays narrow, then clears at 1 s probe.
        let mut opening = vec![3.8; 11];
        opening.extend([4.1, 4.3, 4.5, 4.6, 4.7]);
        opening.extend(std::iter::repeat_n(4.9, 17));
        for _ in 0..5 {
            now += DT;
            helper
                .update(&base(now, opening.clone()), Config::default, |_| None)
                .unwrap();
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange);

        let mut wide = vec![4.1; 9];
        wide.extend([4.25, 4.45, 4.55, 4.65, 4.75, 4.85, 4.95]);
        wide.extend(std::iter::repeat_n(5.05, 17));
        now += DT;
        helper
            .update(&base(now, wide.clone()), Config::default, |_| None)
            .unwrap();
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        now += DT;
        helper
            .update(&base(now, wide), Config::default, |_| None)
            .unwrap();
        assert_eq!(helper.lane_change_state, State::Starting);
        assert!(helper.atc_lane_change);
        assert!(!helper.right.edge_available);
        assert!(!helper.right.lane_available);
    }

    fn ramp_config() -> Config {
        let mut cfg = Config::default();
        cfg.ev4.pre_lane = true;
        cfg.line_check = 1;
        cfg
    }

    fn ramp_input(distance: u16) -> Input {
        let mut i = open_road_input(10.0 + f64::from(200 - distance) * DT);
        i.navigation.atc_type = if distance > 65 {
            "fork right prepare"
        } else {
            "fork right"
        }
        .into();
        i.navigation.x_dist_to_turn = f64::from(distance);
        i.navigation.x_turn_info = 4;
        let r = i.ev4.as_mut().unwrap();
        r.controlled = true;
        r.stock = true;
        r.turn_source = 1;
        r.turn_display_type = 0x42;
        r.guidance.turn = 4;
        r.road_limit_speed = 50;
        r.is_exit = true;
        r.junction_side = 2;
        r.junction_distance = f64::from(distance);
        r.isolated_right_fork = distance <= 120;
        i.model.road_edge_stds = [0.3, 0.65];
        if distance <= 110 {
            i.car.right_lane_line = 11;
            i.model.lane_line_probs = [0., 0.9, 0.5, 0.];
            i.model.road_edges[1] = vec![3.8; N];
        }
        if distance <= 108 {
            i.lane_change_prob = 0.;
        }
        if distance <= 32 {
            i.car.right_lane_line = 12;
            let mut edge = if distance > 26 {
                [vec![3.8; 11], vec![4.1, 4.3, 4.5, 4.6, 4.7]].concat()
            } else {
                [vec![4.1; 9], vec![4.25, 4.45, 4.55, 4.65, 4.75, 4.85, 4.95]].concat()
            };
            edge.resize(N, if distance > 26 { 4.9 } else { 5.05 });
            i.model.road_edges[1] = edge;
        }
        i
    }

    fn prepared_ramp(crossed: bool, change: impl Fn(u16, &mut Input)) -> DesireHelper {
        let mut h = DesireHelper::new(false, None)
            .with_oem_bsm(true, false)
            .with_ev4(true);
        let mut started = false;
        let mut finished = false;
        for d in (26..=160).rev() {
            let mut i = ramp_input(d);
            if crossed && d == 116 {
                i.model.lane_lines[2][0] = 0.3;
            } else if d == 115 {
                i.model.lane_lines[2][0] = 2.1;
            }
            change(d, &mut i);
            h.update(&i, ramp_config, |_| None).unwrap();
            started |= h.lane_change_state == State::Starting && h.atc_lane_change;
            finished |= h.lane_change_state == State::Finishing;
            if d <= 32 {
                assert_eq!(h.lane_change_state, State::PreLaneChange, "distance {d}");
            }
        }
        assert!(started && finished);
        assert!(!h
            .ev4
            .previous_crossed(ramp_input(25).ev4.as_ref().unwrap(), 2));
        h
    }

    #[test]
    fn prepared_ic_requires_two_current_width_checks_after_crossing() {
        for (std, repeat) in [(0.68, false), (0.852, false), (0.852, true)] {
            let mut h = prepared_ramp(true, |d, i| {
                if repeat && d == 30 {
                    i.car.lane_line_info_mono_time = ramp_input(31).car.lane_line_info_mono_time;
                }
            });
            let mut i = ramp_input(25);
            i.model.road_edge_stds[1] = std;
            h.update(&i, ramp_config, |_| None).unwrap();
            assert_eq!(h.lane_change_state, State::Starting);
            assert!(h.atc_lane_change && h.lane_change_direction == 2);
            assert!(!h.ev4.previous_crossed(i.ev4.as_ref().unwrap(), 2));
            // The same opening must not launch another lane change.
            let mut finished = false;
            for _ in 0..55 {
                i.indicator.now += DT;
                i.car.lane_line_info_mono_time += 50_000_000;
                h.update(&i, ramp_config, |_| None).unwrap();
                finished |= h.lane_change_state == State::Finishing;
                if finished {
                    assert_ne!(h.lane_change_state, State::Starting);
                }
            }
            assert!(finished && matches!(h.lane_change_state, State::Off | State::PreLaneChange));
        }
    }

    #[test]
    fn prepared_ic_discards_a_changed_approach_even_if_guidance_recovers() {
        let faults: [fn(&mut Input); 12] = [
            |i| i.ev4.as_mut().unwrap().turn_source = 0,
            |i| i.ev4.as_mut().unwrap().turn_display_type = 0,
            |i| i.ev4.as_mut().unwrap().turn_unconfirmed = true,
            |i| i.ev4.as_mut().unwrap().mainline = true,
            |i| i.ev4.as_mut().unwrap().junction_side = 1,
            |i| i.ev4.as_mut().unwrap().count = 2,
            |i| i.ev4.as_mut().unwrap().lane = 15,
            |i| i.ev4.as_mut().unwrap().isolated_right_fork = false,
            |i| i.ev4.as_mut().unwrap().junction_distance += 20.,
            |i| i.ev4.as_mut().unwrap().guidance.external = true,
            |i| i.car.steering_pressed = true,
            |i| i.car.vehicle_sensors_invalid = true,
        ];
        for (n, fault) in faults.into_iter().enumerate() {
            let mut h = prepared_ramp(true, |d, i| {
                if d == 75 {
                    fault(i);
                }
            });
            for d in (23..=25).rev() {
                h.update(&ramp_input(d), ramp_config, |_| None).unwrap();
                assert_ne!(h.lane_change_state, State::Starting, "interruption {n}");
            }
        }
    }

    #[test]
    fn prepared_ic_requires_a_crossing_during_the_completed_move() {
        for late in [false, true] {
            let mut h = prepared_ramp(false, |d, i| {
                if late && d == 75 {
                    i.model.lane_lines[2][0] = 0.3;
                } else if late && d == 74 {
                    i.model.lane_lines[2][0] = 2.1;
                }
            });
            h.update(&ramp_input(25), ramp_config, |_| None).unwrap();
            assert_eq!(h.lane_change_state, State::PreLaneChange);
        }
    }

    #[test]
    fn prepared_ic_rechecks_clearance_and_rejects_stale_or_noisy_probes() {
        let faults: [fn(&mut Input); 17] = [
            |i| i.car.right_lane_line = 11,
            |i| i.car.right_lane_line = 22,
            |i| i.car.right_lane_line = 0,
            |i| i.car.lane_line_info_mono_time = 0,
            |i| i.car.lane_line_info_mono_time = ramp_input(26).car.lane_line_info_mono_time,
            |i| i.indicator.now += 0.2,
            |i| i.model.road_edge_stds[1] = f64::from(0.9_f32),
            |i| {
                i.model.road_edge_stds[1] = 0.85;
                for y in &mut i.model.road_edges[1] {
                    *y -= 0.04;
                }
            },
            |i| i.model.lane_line_probs[3] = 0.8,
            |i| i.ev4.as_mut().unwrap().radar_valid = false,
            |i| {
                i.objects[1].push(crate::types::Lead {
                    status: true,
                    d_rel: 18.,
                    v_rel: Some(-6.),
                    ..Default::default()
                })
            },
            |i| i.ev4.as_mut().unwrap().oem_blind[1] = true,
            |i| i.ev4.as_mut().unwrap().rear_block[1] = true,
            |i| i.ev4.as_mut().unwrap().rear_available = false,
            |i| i.ev4.as_mut().unwrap().vision_blind[1] = true,
            |i| i.car.steering_pressed = true,
            |i| i.lateral_active = false,
        ];
        for (n, fault) in faults.into_iter().enumerate() {
            let mut h = prepared_ramp(true, |_, _| {});
            let mut i = ramp_input(25);
            fault(&mut i);
            h.update(&i, ramp_config, |_| None).unwrap();
            assert_ne!(h.lane_change_state, State::Starting, "final check {n}");
            assert!(!h.atc_lane_change);
        }
        // The first width probe, unlike the confirming frame, must be strict.
        let mut h = prepared_ramp(true, |d, i| {
            if d == 26 {
                i.model.road_edge_stds[1] = 0.85;
            }
        });
        h.update(&ramp_input(25), ramp_config, |_| None).unwrap();
        assert_eq!(h.lane_change_state, State::PreLaneChange);
    }

    #[test]
    fn freeway_preparation_prefers_stock_then_confident_sensor_then_geometry() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut input = open_road_input(10.);
        input.navigation.atc_type = "fork right prepare".into();
        input.navigation.x_dist_to_turn = 1200.;
        input.ev4.as_mut().unwrap().controlled = true;
        let direction = |h: &DesireHelper, i: &Input| h.freeway_pre_lane_direction(i, true, 2000.);
        helper.right.lane_change_available_geom = true;
        helper.display_position.sensor = true;
        helper.display_position.count = 3;
        helper.display_position.lane = 3;
        helper.display_position.confidence = 64;
        assert_eq!(direction(&helper, &input), 2);
        helper.display_position.confidence = 65;
        assert_eq!(direction(&helper, &input), 0);
        input.ev4.as_mut().unwrap().lane = 2;
        input.ev4.as_mut().unwrap().count = 3;
        assert_eq!(direction(&helper, &input), 2);

        input.ev4.as_mut().unwrap().lane = 0;
        input.navigation.atc_type = "fork left prepare".into();
        helper.left.lane_change_available_geom = true;
        helper.display_position.lane = 1;
        assert_eq!(direction(&helper, &input), 0);
        helper.display_position.lane = 4;
        assert_eq!(direction(&helper, &input), 1);
        helper.display_position.lane = 2;
        helper.left.lane_change_available_geom = false;
        helper.left.lane_exist_count.counter = -1;
        assert_eq!(direction(&helper, &input), 1);
        helper.display_position.sensor = false;
        assert_eq!(direction(&helper, &input), 0);
    }

    #[test]
    fn freeway_retry_without_stock_lane_accepts_only_white_or_blue_dashed() {
        for (line, no_lane, stock_left, stock_right) in [
            (0, false, false, false),
            (10, true, true, true),
            (11, false, false, false),
            (12, false, false, false),
            (15, true, true, true),
            (20, false, true, true),
            (25, false, true, true),
            (30, true, false, false),
            (31, false, false, false),
            (35, true, false, true),
        ] {
            assert_eq!(super::freeway_retry_dashed(line, 1, false), no_lane);
            assert_eq!(super::freeway_retry_dashed(line, 2, false), no_lane);
            assert_eq!(super::freeway_retry_dashed(line, 1, true), stock_left);
            assert_eq!(super::freeway_retry_dashed(line, 2, true), stock_right);
        }
    }

    #[test]
    fn non_ev4_freeway_pre_lane_starts_and_respects_stock_last_lane() {
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let cfg = || Config {
            ev4: Settings {
                pre_lane: true,
                pre_lane_distance: 2000,
                ..Settings::default()
            },
            ..Config::default()
        };
        let mut now = 10.0;
        for _ in 0..25 {
            now += DT;
            let mut input = open_road_input(now);
            if let Some(r) = input.ev4.as_mut() {
                r.controlled = true;
                r.lane = 1;
                r.count = 3;
            }
            helper.update(&input, cfg, |_| None).unwrap();
        }
        let mut started = false;
        for _ in 0..15 {
            now += DT;
            let mut input = open_road_input(now);
            input.navigation.atc_type = "fork right prepare".into();
            input.navigation.x_turn_info = 4;
            input.navigation.x_dist_to_turn = 1200.0;
            if let Some(r) = input.ev4.as_mut() {
                r.controlled = true;
                r.lane = 1;
                r.count = 3;
            }
            helper.update(&input, cfg, |_| None).unwrap();
            if helper.lane_change_state == State::Starting {
                started = true;
                break;
            }
        }
        assert!(started);
        assert!(helper.atc_lane_change);
        assert_eq!(helper.auto_turn_signal, 2);
        assert!(helper.auto_turn_signal_lane_change);

        // Already in the rightmost stock lane: freeway pre-lane stays off, and
        // active "fork right" arms auto_lane_change_enable via stock_last_lane even on non-EV4.
        let mut last_helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut now = 10.0;
        for _ in 0..25 {
            now += DT;
            let mut input = open_road_input(now);
            if let Some(r) = input.ev4.as_mut() {
                r.controlled = true;
                r.lane = 3;
                r.count = 3;
            }
            last_helper.update(&input, cfg, |_| None).unwrap();
        }
        for _ in 0..10 {
            now += DT;
            let mut input = open_road_input(now);
            input.navigation.atc_type = "fork right prepare".into();
            input.navigation.x_turn_info = 4;
            input.navigation.x_dist_to_turn = 1200.0;
            if let Some(r) = input.ev4.as_mut() {
                r.controlled = true;
                r.lane = 3;
                r.count = 3;
            }
            last_helper.update(&input, cfg, |_| None).unwrap();
            assert_eq!(last_helper.lane_change_state, State::Off);
        }
        for _ in 0..3 {
            now += DT;
            let mut input = open_road_input(now);
            input.navigation.atc_type = "fork right".into();
            input.navigation.x_turn_info = 4;
            input.navigation.x_dist_to_turn = 300.0;
            if let Some(r) = input.ev4.as_mut() {
                r.controlled = true;
                r.lane = 3;
                r.count = 3;
            }
            last_helper.update(&input, cfg, |_| None).unwrap();
        }
        assert_eq!(last_helper.lane_change_state, State::PreLaneChange);
        assert!(last_helper.auto_lane_change_enable);
    }

    #[test]
    fn ev4_city_pre_lane_uses_navi_interior_lane_for_dusk_20_dashes() {
        for (lane, count, expect_start) in [(2, 4, true), (4, 4, false)] {
            let mut helper = DesireHelper::new(false, None)
                .with_oem_bsm(true, false)
                .with_ev4(true);
            let cfg = || Config {
                ev4: Settings {
                    pre_lane: true,
                    city_pre_lane_distance: 400,
                    ..Settings::default()
                },
                ..Config::default()
            };
            let mut now = 10.0;
            for _ in 0..25 {
                now += DT;
                let mut input = open_road_input(now);
                input.car.right_lane_line = 20;
                if let Some(r) = input.ev4.as_mut() {
                    r.controlled = false;
                    r.lane = lane;
                    r.count = count;
                }
                helper.update(&input, cfg, |_| None).unwrap();
            }
            let mut started = false;
            for _ in 0..12 {
                now += DT;
                let mut input = open_road_input(now);
                input.navigation.atc_type = "turn right prepare".into();
                input.navigation.x_turn_info = 2;
                input.navigation.x_dist_to_turn = 250.0;
                input.car.right_lane_line = 20;
                if let Some(r) = input.ev4.as_mut() {
                    r.controlled = false;
                    r.lane = lane;
                    r.count = count;
                }
                helper.update(&input, cfg, |_| None).unwrap();
                if helper.lane_change_state == State::Starting {
                    started = true;
                    break;
                }
            }
            assert_eq!(started, expect_start, "lane={lane}/{count}");
        }
    }

    #[test]
    fn navi_interior_lane_blocks_false_last_lane_atc_arming() {
        for (lane, count, expected) in [(3, 5, false), (5, 5, true), (0, 0, true)] {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            let mut now = 10.0;
            for _ in 0..30 {
                now += DT;
                let mut input = open_road_input(now);
                input.navigation.atc_type = "fork right".into();
                input.navigation.x_turn_info = 4;
                input.navigation.x_dist_to_turn = 300.0;
                input.car.right_lane_line = 11;
                input.model.lane_line_probs[3] = 0.0;
                input.model.lane_lines[3] = vec![2.8; 33];
                input.model.road_edges[1] = vec![2.8; 33];
                if let Some(r) = input.ev4.as_mut() {
                    r.controlled = true;
                    r.lane = lane;
                    r.count = count;
                }
                helper.update(&input, Config::default, |_| None).unwrap();
            }
            assert_eq!(helper.lane_change_state, State::PreLaneChange);
            assert_eq!(
                helper.auto_lane_change_enable, expected,
                "lane={lane}/{count}"
            );
        }
    }

    #[test]
    fn ev4_route_hold_uses_current_frame_position_without_one_frame_lag() {
        let mut helper = DesireHelper::new(false, None)
            .with_oem_bsm(true, false)
            .with_ev4(true);
        helper.frame = 99;
        let cfg = prep_config;
        let mut now = 10.0;

        // Frame 1: EV4 stock camera lane 3/4 is in recommended mask 0b1100 -> held.
        now += DT;
        let mut f1 = recommended_fork(now, 750.0, 0b1100);
        f1.navigation.atc_type = "fork right".into();
        f1.navigation.x_dist_to_turn = 180.0;
        f1.lane_observation.lane = 3;
        f1.lane_observation.count = 4;
        f1.lane_observation.controlled = true;
        f1.lane_observation.ev4_controlled = true;
        helper.update(&f1, cfg, |_| None).unwrap();
        assert_eq!(helper.ev4_lane_position(), (3, 4, 100));

        // Frame 2: stock camera drops to 0/0 and road edges disappear (conf <= 60 < 65).
        // Must NOT hold using frame 1's stale confidence=100; allow_tbt_lane and prep must see current frame.
        now += DT;
        let mut f2 = recommended_fork(now, 180.0, 0b1100);
        f2.navigation.atc_type = "fork right".into();
        f2.model.road_edges = [vec![0.0; 33], vec![0.0; 33]];
        f2.lane_observation.lane = 0;
        f2.lane_observation.count = 0;
        f2.lane_observation.controlled = true;
        f2.lane_observation.ev4_controlled = true;
        if let Some(r) = f2.ev4.as_mut() {
            r.lane = 0;
            r.count = 0;
            r.guidance.mapped = 0;
        }
        helper.update(&f2, cfg, |_| None).unwrap();
        assert!(helper.ev4_lane_position().2 < 65);
        assert!(!helper.ev4.hold_route_lane(
            &f2,
            State::PreLaneChange,
            true,
            helper.ev4.sensor_lane_position()
        ));
    }

    #[test]
    fn ev4_crossing_requires_sustained_loss_of_all_lines() {
        let mut helper = DesireHelper::new(false, None).with_ev4(true);
        let mut i = open_road_input(10.);
        i.model.lane_line_probs = [0.075, 0.315, 0.09, 0.01];
        for n in 1..=4 {
            i.indicator.now += DT;
            helper.observe_city_boundaries(&i);
            assert_eq!(helper.city_no_line_frames, n);
        }
        i.indicator.now += DT;
        i.model.lane_line_probs[2] = 0.5;
        helper.observe_city_boundaries(&i);
        assert_eq!(helper.city_no_line_frames, 0);
        assert_eq!(helper.city_recovery, [4, 3]);
        i.model.lane_line_probs = [0.9, 0.52, 0.1, 0.8];
        i.indicator.now += DT;
        helper.observe_city_boundaries(&i);
        assert_eq!(helper.city_recovery, [3, 4]);
        i.model.lane_line_probs = [0.9, 0.45, 0.5, 0.8];
        i.indicator.now += DT;
        helper.observe_city_boundaries(&i);
        assert_eq!(helper.city_recovery, [4, 3]);
        i.indicator.now += 0.1;
        for n in 1..=4 {
            i.indicator.now += DT;
            helper.observe_city_boundaries(&i);
            assert_eq!(helper.city_recovery, [4, 4 - n]);
        }
    }

    #[test]
    fn ev4_city_boundary_history_is_per_side_and_rejects_gaps() {
        let mut helper = DesireHelper::new(false, None).with_ev4(true);
        let mut i = open_road_input(10.);
        for n in 0..4 {
            i.indicator.now = 10. + f64::from(n) * DT;
            i.model.lane_line_probs = [0.5, 0.9, 0.911, 0.035];
            helper.observe_city_boundaries(&i);
        }
        assert_eq!(helper.city_boundary_frames, [4, 0]);
        i.model.lane_line_probs = [0.5; 4];
        i.indicator.now += 0.11;
        helper.observe_city_boundaries(&i);
        assert_eq!(helper.city_boundary_frames, [1, 1]);
        i.indicator.now += DT;
        i.model.lane_line_probs[2] = f64::NAN;
        helper.observe_city_boundaries(&i);
        assert_eq!(helper.city_boundary_frames, [2, 0]);
        i.indicator.now -= DT;
        helper.observe_city_boundaries(&i);
        assert_eq!(helper.city_boundary_frames, [1, 0]);
        i.indicator.navigation_valid = false;
        helper.observe_city_boundaries(&i);
        assert_eq!(helper.city_boundary_frames, [0, 0]);
    }

    #[test]
    fn city_pre_lane_and_last_lane_arming_use_anchored_sensor_position() {
        let cfg = || Config {
            ev4: Settings {
                pre_lane: true,
                city_pre_lane_distance: 500,
                pre_lane_distance: 2000,
                ..Settings::default()
            },
            ..Config::default()
        };
        let run_city = |mapped: u8,
                        left_edge: f64,
                        right_edge: f64,
                        left_line: i32,
                        right_line: i32,
                        ev4,
                        outer| {
            let mut helper = DesireHelper::new(false, None)
                .with_oem_bsm(true, false)
                .with_ev4(ev4);
            let mut now = 10.0;
            let mut started = false;
            for _ in 0..35 {
                now += DT;
                let mut input = open_road_input(now);
                input.navigation.atc_type = "turn right prepare".into();
                input.navigation.x_turn_info = 2;
                input.navigation.x_dist_to_turn = 250.0;
                input.car.v_ego = 15.0;
                input.car.left_lane_line = left_line;
                input.car.right_lane_line = right_line;
                input.model.road_edges[0] = vec![left_edge; 33];
                input.model.road_edges[1] = vec![right_edge; 33];
                input.model.lane_line_probs[3] = outer;
                input.lane_observation.mapped = mapped;
                input.lane_observation.controlled = false;
                if let Some(r) = input.ev4.as_mut() {
                    r.controlled = false;
                    r.lane = 0;
                    r.count = 0;
                    r.guidance.mapped = mapped;
                }
                helper.update(&input, cfg, |_| None).unwrap();
                if helper.lane_change_state == State::Starting {
                    started = true;
                    break;
                }
            }
            (started, helper)
        };

        // Anchored sensor (yellow left + mapped=3, conf >= 75) at lane 1/3 starts city pre-lane.
        let (started, h_ok) = run_city(3, -1.8, 8.8, 21, 15, false, 1.);
        assert!(started);
        assert_eq!(h_ok.ev4.city_pre_lane_start, 1);
        assert!(!run_city(3, -1.8, 8.8, 21, 10, true, 0.035).0);
        assert!(run_city(3, -1.8, 8.8, 21, 10, true, 1.).0);
        assert!(run_city(3, -1.8, 8.8, 21, 10, false, 0.035).0);

        // Unanchored vision edges only (mapped=0, dashed both sides, conf=65 < 75) stays off.
        let (started_un, h_un) = run_city(0, -5.2, 5.2, 10, 15, false, 1.);
        assert!(!started_un);
        assert_eq!(h_un.display_lane_position().3, 65);

        // Already rightmost lane (3/3) stays off.
        let (started_edge, _) = run_city(3, -8.8, 1.8, 10, 15, false, 1.);
        assert!(!started_edge);

        // Interior sensor estimate (2/4, conf >= 65) blocks false last-lane arming.
        let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
        let mut now = 10.0;
        for _ in 0..30 {
            now += DT;
            let mut input = open_road_input(now);
            input.navigation.atc_type = "fork right".into();
            input.navigation.x_turn_info = 4;
            input.navigation.x_dist_to_turn = 300.0;
            input.car.left_lane_line = 10;
            input.car.right_lane_line = 11;
            input.car.right_blindspot = true;
            input.model.lane_line_probs[3] = 0.0;
            input.model.lane_lines[3] = vec![2.8; 33];
            input.model.road_edges[0] = vec![-5.2; 33];
            input.model.road_edges[1] = vec![5.2; 33];
            input.lane_observation.mapped = 4;
            input.lane_observation.controlled = true;
            if let Some(r) = input.ev4.as_mut() {
                r.controlled = true;
                r.lane = 0;
                r.count = 0;
                r.guidance.mapped = 4;
            }
            helper.update(&input, Config::default, |_| None).unwrap();
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        assert!(!helper.auto_lane_change_enable);
    }

    #[test]
    fn non_ev4_highway_dusk_20_is_allowed_while_city_20_stays_blocked() {
        let run = |controlled: bool| {
            let mut helper = DesireHelper::new(false, None).with_oem_bsm(true, false);
            let cfg = || Config {
                line_check: 0,
                ..Config::default()
            };
            let mut now = 10.0;
            for _ in 0..20 {
                now += DT;
                let mut input = open_road_input(now);
                input.car.left_lane_line = 20;
                input.car.right_lane_line = 20;
                input.lane_observation.controlled = controlled;
                input.ev4 = None;
                helper.update(&input, cfg, |_| None).unwrap();
            }
            (
                helper.lane_change_available_left,
                helper.lane_change_available_right,
            )
        };
        assert_eq!(run(true), (true, true));
        assert_eq!(run(false), (false, false));
    }

    #[test]
    fn stale_state_clears_remote_permissions_but_still_masks_our_own_lamp() {
        let mut helper = DesireHelper::new(true, None).with_kick(true);
        helper.indicator_config = IndicatorConfig {
            kick: true,
            auto_blinker_mode2: true,
            ..IndicatorConfig::default()
        };
        let mut input = open_road_input(10.);
        input.indicator.tbt_lane_request = true;
        input.indicator.bluetooth_lane = 2;
        helper.update_indicators(&input);
        assert!(helper.tbt_lane_signal);
        assert_eq!(helper.remote_lane(), 2);
        input.indicator.car_state_stale = true;
        input.indicator.journal = Some((10., 2));
        helper.update_indicators(&input);
        assert!(!helper.tbt_lane_signal);
        assert_eq!(helper.remote_lane(), 0);
        assert_eq!(helper.boundary_indicator.filter_lamp(2), 0);
        input.indicator.car_state_stale = false;
        input.indicator.valid = false;
        helper.update_indicators(&input);
        assert!(!helper.tbt_lane_signal);
        assert_eq!(helper.remote_lane(), 0);
    }

    #[test]
    fn lane_entry_waits_for_new_state_without_aborting_a_crossing() {
        let mut helper = DesireHelper::new(false, None)
            .with_ev4(true)
            .with_oem_bsm(true, false);
        for step in 0..22 {
            let mut input = open_road_input(10. + f64::from(step) * DT);
            if step >= 10 {
                input.car.right_blinker = true;
                input.car.stalk_counts = [0, 1];
                input.indicator.car_state_stale = (11..16).contains(&step) || step == 21;
            }
            helper.update(&input, Config::default, |_| None).unwrap();
            if (11..16).contains(&step) {
                assert_eq!(helper.lane_change_state, State::PreLaneChange);
            }
            if step >= 20 {
                assert_eq!(helper.lane_change_state, State::Starting);
            }
        }
    }

    #[test]
    fn driver_and_atc_ignore_voluntary_object_gap_but_respect_signed_rear_gap() {
        // Driver blinker under HDA-off (rear_gap_check_required=true, rear_object_clear=0)
        // is allowed when BSD/signed rear radar are clear, but blocked by rear_gap_blocked.
        for blocked in [0u8, 2u8] {
            let mut helper = DesireHelper::new(false, None)
                .with_ev4(true)
                .with_oem_bsm(true, false);
            let mut now = 10.0;
            for step in 0..16 {
                now += DT;
                let mut input = open_road_input(now);
                input.car.right_lane_line = 10;
                if let Some(r) = input.ev4.as_mut() {
                    r.rear_display_active = false;
                    r.rear_gap_check_required = true;
                    r.rear_object_clear = 0;
                    r.rear_gap_blocked = blocked;
                    r.rear = [0.0; 2];
                }
                if step >= 10 {
                    input.car.right_blinker = true;
                    input.car.stalk_counts = [0, 1];
                }
                helper.update(&input, Config::default, |_| None).unwrap();
            }
            assert_eq!(
                helper.lane_change_state,
                if blocked == 0 {
                    State::Starting
                } else {
                    State::PreLaneChange
                }
            );
            if blocked != 0 {
                assert_eq!(helper.lane_change_wait_reason, super::WaitReason::Rear);
            }
        }
    }

    #[test]
    fn hda_saturated_far_clear_unblocks_driver_entry_and_reblocks_on_loss() {
        let mut helper = DesireHelper::new(false, None)
            .with_ev4(true)
            .with_oem_bsm(true, false);
        let mut now = 10.0;
        let make = |t: f64, blinker: bool, clear: u8| {
            let mut input = open_road_input(t);
            input.car.right_lane_line = 10;
            input.car.right_blinker = blinker;
            input.car.stalk_counts = [0, u8::from(blinker)];
            if let Some(r) = input.ev4.as_mut() {
                r.rear_display_active = true;
                r.rear_gap_check_required = false;
                r.rear_object_clear = clear;
                r.rear[1] = 25.0;
                r.rear_lateral[1] = 3.1;
            }
            input
        };
        for _ in 0..10 {
            now += DT;
            helper.update(&make(now, false, 0), Config::default, |_| None).unwrap();
        }
        for _ in 0..4 {
            now += DT;
            helper.update(&make(now, true, 0), Config::default, |_| None).unwrap();
        }
        assert!(helper.right.rear.far_blocked());
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        assert_eq!(helper.lane_change_wait_reason, super::WaitReason::Rear);

        for _ in 0..4 {
            now += DT;
            helper.update(&make(now, true, 2), Config::default, |_| None).unwrap();
        }
        assert!(!helper.right.rear.far_blocked());
        assert_eq!(helper.lane_change_state, State::Starting);

        now += DT;
        helper.update(&make(now, true, 0), Config::default, |_| None).unwrap();
        assert!(helper.right.rear.far_blocked());
    }
}
