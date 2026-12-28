use super::{
    vehicle_tbt::{
        atc_city_turn_speed, is_off_ramp_display_type, is_slight_turn_display_type,
        vehicle_navi_tbt_maneuver, ATC_ADAPTIVE_KEEP_RATIO, ATC_ADAPTIVE_MAIN_LIMIT_RATIO,
        ATC_ADAPTIVE_MIN_KPH, ATC_SLIGHT_TURN_ARTERIAL_LIMIT_KPH, ATC_SLIGHT_TURN_ARTERIAL_MIN_KPH,
        ATC_SLIGHT_TURN_MIN_KPH, ATC_TURN_MODERATE_DEG, ATC_TURN_SHARP_DEG, RAMP_TAPER_LEAD_SEC,
    },
    CarState, CarrotServ, TurnResult,
};

pub fn turn_mapping(kind: i64, instruction: bool) -> (&'static str, &'static str, i64) {
    match kind {
        12 => ("turn", "left", 1),
        16 => ("turn", "sharp left", 1),
        13 => ("turn", "right", 2),
        19 => ("turn", "sharp right", 2),
        1000 if instruction => ("turn", "slight left", 1),
        1001 if instruction => ("turn", "slight right", 2),
        1002 if instruction => ("fork", "slight left", 3),
        1003 if instruction => ("fork", "slight right", 4),
        1006 if instruction => ("off ramp", "left", 3),
        1007 if instruction => ("off ramp", "right", 4),
        102 | 105 | 112 | 115 => ("off ramp", "slight left", 3),
        101 | 104 | 111 | 114 => ("off ramp", "slight right", 4),
        7 | 44 | 17 | 75 | 76 | 118 => ("fork", "left", 3),
        6 | 43 | 73 | 74 | 123 | 124 | 117 => ("fork", "right", 4),
        131 | 132 => ("rotary", "slight right", 5),
        140 | 141 => ("rotary", "slight left", 5),
        133 => ("rotary", "right", 5),
        134 | 135 => ("rotary", "sharp right", 5),
        136..=138 => ("rotary", "sharp left", 5),
        139 => ("rotary", "left", 5),
        142 => ("rotary", "straight", 5),
        14 => ("turn", "uturn", if instruction { 5 } else { 7 }),
        201 => ("arrive", "straight", if instruction { 5 } else { 8 }),
        51..=55 => ("notification", "straight", 0),
        153 | 154 | 249 => ("", "", 6),
        _ => ("invalid", "", -1),
    }
}
fn interpolate(x: f64, bp: &[f64], values: &[f64]) -> f64 {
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
/// Seconds of travel per lane to cross before a turn when AtcLaneChangeTime is
/// unset (the setting defaults to 8 s: room to wait for a gap in traffic).
pub const LANE_CHANGE_S: f64 = 5.;
/// The farthest an ATC lane change starts before its turn or fork.
pub const LANE_START_MAX: f64 = 1000.;
/// A fork's lane changes finish this many seconds (at the road limit) before it.
const FORK_FINISH_S: f64 = 2.;

/// Where a turn's ATC lane changes start. carrot starts them 160-350 m before
/// a turn by road limit whatever the road's width; on a road of `lanes` lanes
/// (node-link, AtcLaneCount) each lane beyond two adds LANE_CHANGE_S of travel
/// at the road limit (4 lanes at 50 km/h: 200 -> 339 m).
/// Where a turn's ATC lane changes start from TMAP's lane guidance: `changes`
/// lane changes to the nearest route lane, each LANE_CHANGE_S of travel at the
/// road limit, finished by `turn_start` (where the turn desire begins); never
/// before carrot's `fork_start`, at most LANE_START_MAX. `per_lane` s each.
pub fn guided_start(
    fork_start: f64,
    changes: u8,
    road_limit: f64,
    turn_start: f64,
    per_lane: f64,
) -> f64 {
    if changes == 0 {
        return fork_start;
    }
    (f64::from(changes) * road_limit.max(30.) / 3.6 * per_lane + turn_start)
        .clamp(fork_start, LANE_START_MAX.max(fork_start))
}

/// Over 30 turns on 10 drives (2026-11/12) the car's heading change began
/// about 11 m before TMAP's turn point on a left turn and about 6 m after it on
/// a right turn (half the turn done +2 m and -8 m). The turn phase, the turn
/// speed and its end are placed by this point, so a right turn's came early and
/// a left turn's late.
pub const LEFT_TURN_EARLY_M: f64 = 10.;
pub const RIGHT_TURN_LATE_M: f64 = 7.;

/// TMAP's distance to the turn, moved to where the car turns (AtcTurnPointShift).
pub fn shifted_turn_distance(turn_info: i64, distance: f64) -> f64 {
    match turn_info {
        1 => distance - LEFT_TURN_EARLY_M,
        2 => distance + RIGHT_TURN_LATE_M,
        _ => distance,
    }
}

pub fn lane_start(fork_start: f64, lanes: Option<u8>, road_limit: f64, per_lane: f64) -> f64 {
    match lanes {
        Some(n) if n >= 3 => (fork_start + f64::from(n - 2) * road_limit.max(30.) / 3.6 * per_lane)
            .clamp(fork_start, LANE_START_MAX.max(fork_start)),
        _ => fork_start,
    }
}

impl CarrotServ {
    pub fn update_tbt(&mut self) {
        self.nav.turn_info = turn_mapping(self.nav.turn_type, false).2;
        self.nav.next_turn_info = turn_mapping(self.nav.next_turn_type, false).2;
        if self.nav.turn_distance > 0. && self.nav.turn_info > 0 {
            self.nav.x_turn_distance = self.nav.turn_distance;
        }
        if self.nav.next_turn_distance > 0. && self.nav.next_turn_info > 0 {
            self.nav.x_next_turn_distance = self.nav.next_turn_distance + self.nav.turn_distance;
        }
    }
    pub fn auto_turn(
        &mut self,
        turn: (i64, f64),
        car: Option<&CarState>,
        check: bool,
    ) -> TurnResult {
        self.auto_turn_with_context(turn, car, check, false, false)
    }

    pub fn auto_turn_with_context(
        &mut self,
        turn: (i64, f64),
        car: Option<&CarState>,
        check: bool,
        highway: bool,
        controlled_access: bool,
    ) -> TurnResult {
        let (turn_info, raw_distance) = turn;
        let controlled_access = controlled_access || highway;
        let v_ego_kph = car.map_or(0.0, |c| c.v_ego * 3.6);
        let mut turn_speed = self.settings.auto_turn_speed;
        let road_speed = self.nav.road_limit;
        let mut fork_speed = road_speed;
        let highway_speed = self.settings.auto_turn_highway_speed;
        let mut ramp_fork_speed: Option<f64> = None;
        let mut city_curve = None;
        let mut approach = v_ego_kph;
        if controlled_access && matches!(turn_info, 1 | 2 | 3 | 4 | 11) && check {
            let (app, _) = self.atc_approach_speed(turn_info, raw_distance, v_ego_kph, true);
            approach = app;
            ramp_fork_speed =
                self.atc_ramp_fork_speed(car, turn_info, raw_distance, approach, highway);
        }
        if let Some(rfs) = ramp_fork_speed {
            turn_speed = rfs;
            fork_speed = rfs;
        } else if highway && highway_speed > 0.0 {
            turn_speed = highway_speed;
            fork_speed = highway_speed;
        } else if controlled_access && matches!(turn_info, 1 | 2 | 3 | 4 | 11) {
            let (app, main_limit) =
                self.atc_approach_speed(turn_info, raw_distance, v_ego_kph, check);
            approach = app;
            let floor = ATC_ADAPTIVE_MIN_KPH.max(ATC_ADAPTIVE_MAIN_LIMIT_RATIO * main_limit);
            let adaptive = floor.max(ATC_ADAPTIVE_KEEP_RATIO * approach);
            let disp_type = self.vehicle_navi_tbt_display_type;
            let is_off_ramp_exit = self.vehicle_navi_tbt_active
                && (is_off_ramp_display_type(disp_type)
                    || (disp_type == 0x2C && matches!(turn_info, 2 | 4)));
            let target = if is_off_ramp_exit {
                adaptive
            } else {
                road_speed.max(adaptive)
            };
            turn_speed = target;
            fork_speed = target;
        } else if matches!(turn_info, 1 | 2) && self.vehicle_navi_tbt_active && turn_speed > 0. {
            let configured = turn_speed;
            let disp_type = self.vehicle_navi_tbt_display_type;
            let mut angle = None;
            if check {
                let (app, _) = self.atc_approach_speed(turn_info, raw_distance, v_ego_kph, true);
                approach = app;
                angle = self.atc_city_turn_angle(turn_info, raw_distance, self.speed.tick_now);
                if let Some(car) = car {
                    city_curve = self.atc_city_curve(
                        car,
                        vehicle_navi_tbt_maneuver(disp_type, turn_info),
                        turn,
                    );
                }
            }
            if is_slight_turn_display_type(disp_type) {
                let mut slight_floor = ATC_SLIGHT_TURN_MIN_KPH;
                if road_speed >= ATC_SLIGHT_TURN_ARTERIAL_LIMIT_KPH
                    && angle.is_none_or(|a| a < ATC_TURN_MODERATE_DEG)
                {
                    slight_floor = ATC_SLIGHT_TURN_ARTERIAL_MIN_KPH
                        .max(ATC_ADAPTIVE_KEEP_RATIO * approach);
                }
                if check && angle.is_none_or(|a| a < ATC_TURN_SHARP_DEG) {
                    slight_floor = slight_floor.max(self.gentle_turn_kph);
                }
                turn_speed = turn_speed.max(road_speed.min(slight_floor));
            } else if check
                && turn_info == 1
                && disp_type == super::gentle_turn::PLAIN_LEFT_DISPLAY_TYPE
            {
                // A matched map radius still replaces it.
                turn_speed = turn_speed.max(road_speed.min(self.gentle_turn_kph));
            }
            if angle.is_some() {
                turn_speed =
                    turn_speed.max(atc_city_turn_speed(angle, configured, road_speed, approach));
            }
        }
        let tg_speed = if self.settings.use_hipass {
            0.0
        } else {
            road_speed
        };
        let fork_start = interpolate(self.nav.road_limit, &[30., 50., 100.], &[160., 200., 350.]);
        let turn_start = interpolate(
            num_traits::ToPrimitive::to_f64(&self.nav.next_road_width).unwrap_or(0.),
            &[5., 10.],
            &[43., 60.],
        );
        let lanes = if check && self.settings.atc_lane_count {
            self.nav.atc_lanes.map(|(here, _)| here)
        } else {
            None
        };
        let changes = if check && self.settings.atc_lane_count {
            self.nav
                .lane_guide
                .as_ref()
                .and_then(|guide| guide.changes_for(raw_distance))
        } else {
            None
        };
        if check {
            self.nav.atc_lane_changes = changes;
        }
        // Turn phase and turn speed from where the car turns rather than
        // TMAP's turn point (TMAP's lane guidance above keeps its own distance).
        // Stock vNAVI reports the physical turn point directly and is never shifted.
        let distance = if self.settings.atc_turn_point_shift && !self.vehicle_navi_tbt_active {
            shifted_turn_distance(turn_info, raw_distance)
        } else {
            raw_distance
        };
        // TMAP's lane guidance knows the car's lane; the node-link only the
        // lane count, so it assumes the far side.
        let per_lane = if self.settings.atc_lane_change_time > 0. {
            self.settings.atc_lane_change_time
        } else {
            LANE_CHANGE_S
        };
        let lane_changes_start = |finish: f64| match changes {
            Some(k) => guided_start(fork_start, k, self.nav.road_limit, finish, per_lane),
            None => lane_start(fork_start, lanes, self.nav.road_limit, per_lane),
        };
        let turn_lane_start = lane_changes_start(turn_start);
        // A fork (a highway exit from lane 1, say) used carrot's fixed 160-350 m
        // whatever the lanes to cross: three changes at 100 km/h in 350 m.
        let fork_lane_start =
            lane_changes_start(self.nav.road_limit.max(30.) / 3.6 * FORK_FINISH_S);
        let (city_speed, city_end) =
            city_curve.unwrap_or((turn_speed, self.settings.auto_turn_end * turn_speed / 3.6));
        let (kind, mut speed, end, start) = match turn_info {
            1 => ("turn left", city_speed, city_end, turn_lane_start),
            2 => ("turn right", city_speed, city_end, turn_lane_start),
            5 => (
                "straight",
                turn_speed,
                self.settings.auto_turn_end * turn_speed / 3.6,
                turn_start,
            ),
            3 => (
                "fork left",
                fork_speed,
                self.settings.auto_turn_end * fork_speed / 3.6,
                fork_lane_start,
            ),
            4 => (
                "fork right",
                fork_speed,
                self.settings.auto_turn_end * fork_speed / 3.6,
                fork_lane_start,
            ),
            11 => (
                "fork",
                fork_speed,
                self.settings.auto_turn_end * fork_speed / 3.6,
                fork_start,
            ),
            6 => (
                "straight",
                tg_speed,
                self.settings.auto_turn_end * tg_speed / 3.6,
                fork_start,
            ),
            7 => ("straight", 1., 5., 1000.),
            8 => ("straight", 1., 5., 1000.),
            _ => ("none", 0., 0., 1000.),
        };
        let mut kind = kind.to_owned();
        if distance > start {
            kind.push_str(" prepare");
            if check {
                self.speed.atc_activate_count = (self.speed.atc_activate_count - 1).min(0);
            }
        } else {
            if check {
                self.speed.atc_activate_count = (self.speed.atc_activate_count + 1).max(0);
            }
            if matches!(kind.as_str(), "turn left" | "turn right") && distance > turn_start {
                kind = if kind == "turn left" {
                    "atc left"
                } else {
                    "atc right"
                }
                .into();
            }
        }
        if check
            && matches!(kind.as_str(), "turn left prepare" | "turn right prepare")
            && self.vehicle_navi_tbt_active
            && self.settings.stock_city_pre_lane
            && !controlled_access
        {
            if let Some(car) = car.filter(|c| !c.car_state_invalid && c.can_valid && !c.navi_motorway)
            {
                let lookahead_m = 55.0_f64.min(road_speed.max(0.0) / 3.6 * 3.5);
                let has_lane_position = 1 <= car.vehicle_navi_current_lane
                    && car.vehicle_navi_current_lane <= car.vehicle_navi_lane_count
                    && car.vehicle_navi_lane_count < 15;
                if !has_lane_position
                    && !car.navi_tunnel
                    && !car.navi_roundabout
                    && distance <= self.settings.stock_city_distance.min(start + lookahead_m)
                {
                    kind = if turn_info == 1 {
                        "atc left"
                    } else {
                        "atc right"
                    }
                    .into();
                }
            }
        }
        if self.settings.auto_turn_map_change > 0 && check {
            match self.speed.atc_activate_count {
                2 => {
                    self.command.command_index += 100;
                    self.command.command = "DISPLAY".into();
                    self.command.argument = "MAP".into();
                    self.command.command_text = true;
                    self.command.argument_text = true;
                    self.command.command_hashable = true;
                }
                -50 => {
                    self.command.command_index += 100;
                    self.command.command = "DISPLAY".into();
                    self.command.argument = "ROAD".into();
                    self.command.command_text = true;
                    self.command.argument_text = true;
                    self.command.command_hashable = true;
                }
                _ => {}
            }
        }
        if check {
            let armed = distance >= 0.
                && distance < start
                && matches!(kind.as_str(), "fork left" | "fork right");
            let (pressed, torque) = car.map_or((false, 0.), |car| {
                (car.steering_pressed, car.steering_torque)
            });
            if self.speed.fork_cancel.update(
                self.speed.tick_now,
                armed,
                kind == "fork left",
                pressed,
                torque,
            ) {
                kind.push_str(" canceled");
            }
        }
        let mut desired = 250.0;
        let keep_mainline =
            check && self.atc_keep_left_mainline(car, turn_info, distance, highway);
        if check && self.vehicle_navi_tbt_distance_unconfirmed {
            return TurnResult {
                desired,
                kind,
                speed,
                distance: end,
            };
        }
        if speed > 0. && distance > 0. && !(check && self.speed.fork_cancel.paused) && !keep_mainline
        {
            let decel = self.settings.deceleration;
            let safe_sec = if city_curve.is_some() { 0. } else { 2. };
            let mut approach_dist = distance - end;
            if let Some(car) = car {
                if check
                    && ramp_fork_speed.is_some()
                    && self.atc_confirmed_exit_taper(car, turn_info, distance)
                {
                    approach_dist -= (v_ego_kph / 3.6).max(0.0) * RAMP_TAPER_LEAD_SEC;
                }
            }
            desired = desired.min(super::speed::current_speed(
                approach_dist,
                (speed, safe_sec),
                decel,
            ));
            if check
                && controlled_access
                && !highway
                && turn_info == 4
                && self.vehicle_navi_tbt_active
                && !self.speed.external_active
                && self.settings.vehicle_ramp_curve_control
            {
                if let Some(car) = car.filter(|c| {
                    c.vehicle_navi_isolated_right_fork
                        && !c.car_state_invalid
                        && c.can_valid
                        && !c.navi_motorway
                        && road_speed > 0.0
                        && road_speed <= 60.0
                        && (c.vehicle_navi_junction_distance - distance).abs() <= 15.0
                }) {
                    let ceiling = ATC_ADAPTIVE_MIN_KPH
                        .max(self.settings.curve_lower_limit)
                        .max(road_speed)
                        .max(ATC_ADAPTIVE_KEEP_RATIO * approach);
                    speed = speed.min(ceiling);
                    desired = desired.min(super::speed::current_speed(
                        car.vehicle_navi_junction_distance,
                        (ceiling, safe_sec),
                        decel,
                    ));
                }
            }
        }
        TurnResult {
            desired,
            kind,
            speed,
            distance: end,
        }
    }
}

#[cfg(test)]
mod lane_start_tests {
    use super::lane_start;

    #[test]
    fn wide_roads_start_the_lane_changes_earlier() {
        assert_eq!(lane_start(200., None, 50., 5.), 200.);
        assert_eq!(lane_start(200., Some(2), 50., 5.), 200.);
        assert!((lane_start(200., Some(4), 50., 5.) - 338.9).abs() < 0.1);
        assert_eq!(lane_start(350., Some(8), 100., 8.), 1000.);
        assert_eq!(lane_start(200., Some(3), 0., 5.), 200. + 30. / 3.6 * 5.);
    }
}

#[cfg(test)]
mod uturn_arrive_tests {
    use crate::serv::{settings::Settings, CarrotServ};

    fn serv() -> CarrotServ {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({"bump_speed":0.,"bump_time":0.,"bump_end_distance":0.,"control_end":0.,"rear_hold_distance":0.,"control_mode":0,"vehicle_can_control":0,"school_control":false,"camera_control_mode":0,"safety_factor":0.,"deceleration":1.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":20.,"auto_turn_map_change":0,"auto_turn_control":2,"auto_turn_end":3.,"curve_lower_limit":0.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"en"})).unwrap();
        settings.atc_lane_count = false;
        let mut serv = CarrotServ::new(settings);
        serv.nav.road_limit = 50.;
        serv
    }

    #[test]
    fn a_fork_from_lane_1_prepares_by_the_lanes_to_cross() {
        use crate::serv::types::LaneGuide;
        let mut s = serv();
        s.settings.atc_lane_count = true;
        s.settings.atc_lane_change_time = 8.;
        s.nav.road_limit = 100.;
        // lane 1 of 3, the exit lane is lane 3: two changes, start 500 m before.
        s.nav.lane_guide = LaneGuide::from_tmap(true, 3, 1, 600, &[0, 0, 16]);
        assert_eq!(
            s.auto_turn((4, 600.), None, true).kind,
            "fork right prepare"
        );
        s.nav.lane_guide = LaneGuide::from_tmap(true, 3, 1, 480, &[0, 0, 16]);
        assert_eq!(
            s.auto_turn((4, 480.), None, true).kind,
            "fork right",
            "carrot's fixed 350 m would still wait here"
        );
        // Already in the exit lane: carrot's distance.
        s.nav.lane_guide = LaneGuide::from_tmap(true, 3, 3, 480, &[0, 0, 16]);
        assert_eq!(
            s.auto_turn((4, 480.), None, true).kind,
            "fork right prepare"
        );
    }

    #[test]
    fn uturn_uses_origin_main_stop_speed_and_straight_kind() {
        let mut s = serv();
        let far = s.auto_turn((7, 1200.), None, false);
        assert_eq!(far.kind, "straight prepare");
        assert_eq!(far.speed, 1.);
        assert_eq!(far.distance, 5.);

        let mid = s.auto_turn((7, 400.), None, false);
        assert_eq!(mid.kind, "straight");
        assert_eq!(mid.speed, 1.);
        assert_eq!(mid.distance, 5.);

        let near = s.auto_turn((7, 50.), None, false);
        assert_eq!(near.kind, "straight");
        assert!(near.desired < 40., "expected slowdown near U-turn: {}", near.desired);

        let at = s.auto_turn((7, 5.), None, false);
        assert_eq!(at.kind, "straight");
        assert_eq!(at.desired, 1.);
    }

    #[test]
    fn arrival_uses_origin_main_stop_speed_and_straight_kind() {
        let mut s = serv();
        let far = s.auto_turn((8, 1200.), None, false);
        assert_eq!(far.kind, "straight prepare");
        assert_eq!(far.speed, 1.);
        assert_eq!(far.distance, 5.);

        let near = s.auto_turn((8, 50.), None, false);
        assert_eq!(near.kind, "straight");
        assert!(near.desired < 40., "expected slowdown near arrival: {}", near.desired);

        let at = s.auto_turn((8, 5.), None, false);
        assert_eq!(at.kind, "straight");
        assert_eq!(at.desired, 1.);
    }

    #[test]
    fn the_turn_phase_follows_where_the_car_turns() {
        let mut s = serv();
        s.settings.atc_turn_point_shift = true;
        // turn desire from 43 m (a narrow next road): a left turn 50 m from
        // TMAP's point is 40 m from where the car turns
        assert_eq!(s.auto_turn((1, 50.), None, false).kind, "turn left");
        // a right turn 40 m from TMAP's point is 47 m from where the car turns
        assert_eq!(s.auto_turn((2, 40.), None, false).kind, "atc right");
        s.settings.atc_turn_point_shift = false;
        assert_eq!(s.auto_turn((1, 50.), None, false).kind, "atc left");
        assert_eq!(s.auto_turn((2, 40.), None, false).kind, "turn right");
        assert_eq!(
            crate::serv::turn::shifted_turn_distance(3, 100.),
            100.,
            "forks keep TMAP's point"
        );
    }

    #[test]
    fn fork_cancellation_releases_atc_braking_for_the_current_maneuver() {
        use crate::serv::CarState;
        let mut s = serv();
        let neutral = CarState::default();
        let against = CarState {
            steering_pressed: true,
            steering_torque: 0.5,
            ..CarState::default()
        };
        s.speed.tick_now = 1.0;
        let before = s.auto_turn((4, 100.), Some(&neutral), true);
        assert_eq!(before.kind, "fork right");
        assert!(before.desired < 250., "expected fork braking: {}", before.desired);

        // Opposing steering torque latches fork cancellation on the first frame.
        s.speed.tick_now = 1.1;
        let canceled = s.auto_turn((4, 100.), Some(&against), true);
        assert_eq!(canceled.kind, "fork right canceled");
        assert!(s.speed.fork_cancel.paused);
        assert_eq!(canceled.desired, 250.);

        // Cancelling the current fork must not drop braking for a subsequent turn (check = false).
        let next = s.auto_turn((1, 50.), Some(&against), false);
        assert!(next.desired < 250., "next turn still slows: {}", next.desired);

        // Releasing the wheel keeps the fork cancelled for the remainder of the fork.
        s.speed.tick_now = 5.1;
        let still_canceled = s.auto_turn((4, 100.), Some(&neutral), true);
        assert_eq!(still_canceled.kind, "fork right canceled");
        assert!(s.speed.fork_cancel.paused);
        assert_eq!(still_canceled.desired, 250.);

        // Leaving the fork window clears the latched cancellation.
        s.speed.tick_now = 6.0;
        let cleared = s.auto_turn((4, 1000.), Some(&neutral), true);
        assert!(!s.speed.fork_cancel.paused);
        assert!(!cleared.kind.ends_with(" canceled"));
    }
}

#[cfg(test)]
mod guided_start_tests {
    use super::guided_start;
    use crate::serv::types::LaneGuide;

    #[test]
    fn tmap_lanes_set_how_early_the_lane_changes_start() {
        // lane 1 of 4, a right turn from lane 4: three changes at 50 km/h
        let guide = LaneGuide::from_tmap(true, 4, 1, 300, &[0, 0, 0, 16]).unwrap();
        assert_eq!(guide.changes_for(320.), Some(3));
        let start = guided_start(200., 3, 50., 50., 5.);
        assert!((start - 258.3).abs() < 0.1, "{start}");
        let start = guided_start(200., 3, 50., 50., 8.);
        assert!((start - 383.3).abs() < 0.1, "8 s a lane: {start}");
        assert_eq!(
            guided_start(200., 1, 50., 50., 5.),
            200.,
            "one change fits carrot's window"
        );
        assert_eq!(guided_start(200., 0, 50., 50., 8.), 200.);
        assert_eq!(guided_start(350., 6, 100., 60., 8.), 1000.);
    }

    #[test]
    fn a_highway_exit_from_lane_1_starts_by_the_lanes_to_cross() {
        // 100 km/h, lane 1 of 3, exit on the right: two changes, 8 s each,
        // finished 2 s (56 m) before the fork: 500 m instead of carrot's 350 m.
        let start = guided_start(350., 2, 100., 100. / 3.6 * 2., 8.);
        assert!((start - 500.).abs() < 0.1, "{start}");
        // three changes: 722 m
        let start = guided_start(350., 3, 100., 100. / 3.6 * 2., 8.);
        assert!((start - 722.2).abs() < 0.1, "{start}");
    }

    #[test]
    fn guidance_for_another_point_or_without_the_lane_is_not_used() {
        let guide = LaneGuide::from_tmap(true, 4, 2, 150, &[8, 8, 0, 0]).unwrap();
        assert_eq!(guide.changes_for(140.), Some(0), "already in a route lane");
        assert_eq!(guide.changes_for(400.), None, "another point");
        assert!(LaneGuide::from_tmap(true, 4, -1, 150, &[8, 8, 0, 0]).is_none());
        assert!(LaneGuide::from_tmap(false, 4, 2, 150, &[8, 8, 0, 0]).is_none());
        assert!(LaneGuide::from_tmap(true, 4, 2, 150, &[0, 0, 0, 0]).is_none());
    }
}

#[cfg(test)]
mod vehicle_navi_turn_tests {
    use crate::serv::{
        settings::Settings,
        vehicle_tbt::TurnStatus,
        CarState, CarrotServ,
    };

    fn serv() -> CarrotServ {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({
            "bump_speed": 0., "bump_time": 0., "bump_end_distance": 0.,
            "control_end": 6., "rear_hold_distance": 0., "control_mode": 2,
            "vehicle_can_control": 1, "school_control": false, "camera_control_mode": 1,
            "safety_factor": 1., "deceleration": 1.0, "countdown_mode": 0,
            "turn_speed_mode": 0, "map_turn_factor": 1., "auto_turn_speed": 30.,
            "auto_turn_map_change": 0, "auto_turn_control": 2, "auto_turn_end": 5.,
            "curve_lower_limit": 30., "is_metric": true, "road_limit_offset": -1.,
            "curve_factor": 1., "language": "en"
        }))
        .unwrap();
        settings.atc_lane_count = false;
        settings.atc_turn_point_shift = true;
        let mut s = CarrotServ::new(settings);
        s.turn_status_reader.status_override = Some(None);
        s.map_ramp.status_override = Some(None);
        s
    }

    #[test]
    fn highway_adaptive_ramp_fork_and_hipass_rules() {
        let mut s = serv();
        s.settings.auto_turn_highway_speed = 65.;
        s.nav.road_limit = 100.;
        let fast = CarState { v_ego: 100. / 3.6, ..CarState::default() };
        assert_eq!(s.auto_turn_with_context((4, 100.), Some(&fast), true, true, true).speed, 65.);
        assert_eq!(s.auto_turn_with_context((6, 100.), Some(&fast), true, true, true).speed, 100.);
        assert_eq!(s.auto_turn_with_context((9, 100.), Some(&fast), true, true, true).speed, 0.);
        assert_eq!(s.auto_turn_with_context((11, 100.), Some(&fast), true, true, true).kind, "fork");

        // UseHiPass skips tollgate decel while keeping forks active.
        s.settings.use_hipass = true;
        let tg = s.auto_turn_with_context((6, 60.), Some(&fast), true, true, true);
        assert_eq!((tg.speed, tg.desired, tg.kind.as_str()), (0., 250., "straight"));
        assert!(s.auto_turn_with_context((4, 120.), Some(&fast), true, true, true).speed > 0.);

        // Adaptive expressway floor (0.6x main_limit) & off-ramp exit below mainline limit.
        let mut sa = serv();
        sa.settings.auto_turn_highway_speed = 0.;
        sa.nav.road_limit = 110.;
        let slow70 = CarState { v_ego: 70. / 3.6, ..CarState::default() };
        sa.auto_turn_with_context((4, 700.), Some(&slow70), true, false, true);
        sa.nav.road_limit = 40.;
        assert!((sa.auto_turn_with_context((4, 300.), Some(&slow70), true, false, true).speed - 66.).abs() < 1e-6);

        let mut so = serv();
        so.vehicle_navi_tbt_active = true;
        so.vehicle_navi_tbt_display_type = 0x11;
        so.nav.road_limit = 100.;
        let c105 = CarState { v_ego: 105. / 3.6, ..CarState::default() };
        so.auto_turn_with_context((4, 600.), Some(&c105), true, true, true);
        assert!((so.auto_turn_with_context((4, 300.), Some(&c105), true, true, true).speed - 84.).abs() < 1e-6);

        // Ramp curve overrides fixed highway speed and latches across dropout.
        let mut sr = serv();
        sr.settings.auto_turn_highway_speed = 65.;
        sr.settings.vehicle_ramp_curve_control = true;
        sr.settings.vehicle_curve_mpp_control = true;
        sr.settings.vehicle_curve_speed_factor = 1.0;
        sr.settings.vehicle_curve_control_end = 3.0;
        sr.vehicle_navi_tbt_active = true;
        sr.nav.road_limit = 100.;
        let mut rc = CarState {
            v_ego: 95. / 3.6,
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_is_ramp: true,
            vehicle_navi_curve_distance: 420.,
            vehicle_navi_curve_speed: 40.,
            vehicle_navi_curve_curvature: -0.01,
            ..CarState::default()
        };
        let expected = crate::serv::speed::current_speed(120., (40., 3.0), 1.0);
        let speed = sr.auto_turn_with_context((4, 300.), Some(&rc), true, true, true).speed;
        assert!((speed - expected).abs() < 1e-6);
        rc.vehicle_navi_curve_is_ramp = false;
        assert!((sr.auto_turn_with_context((4, 250.), Some(&rc), true, true, true).speed - expected).abs() < 1e-6);
    }

    #[test]
    fn city_slight_turn_arterial_angle_and_no_shift_on_stock_tbt() {
        let mut s = serv();
        s.settings.auto_turn_speed = 25.;
        s.vehicle_navi_tbt_active = true;
        s.vehicle_navi_tbt_display_type = 0x43;
        s.nav.road_limit = 60.;
        s.speed.tick_now = 100.;
        // Stock TBT is NOT shifted by AtcTurnPointShift: at 45 m with turn_start=43 m, stays "atc left".
        assert_eq!(s.auto_turn_with_context((1, 45.), None, true, false, false).kind, "atc left");

        // Measured angle latches sharpest and eases shallow turns.
        s.speed.tick_now = 100.3;
        s.turn_status_reader.status_override = Some(Some(TurnStatus {
            nav_type: "turn".into(),
            modifier: "right".into(),
            distance: 180.,
            angle: 12.,
            curve: None,
            mono: 100.2,
        }));
        let c62 = CarState { v_ego: 62. / 3.6, ..CarState::default() };
        s.auto_turn_with_context((2, 500.), Some(&c62), true, false, false);
        assert!((s.auto_turn_with_context((2, 180.), Some(&c62), true, false, false).speed - 49.6).abs() < 1e-6);

        // Arterial 70 km/h slight turn 0x42 keeps 80% approach when angle is absent.
        let mut sa = serv();
        sa.vehicle_navi_tbt_active = true;
        sa.vehicle_navi_tbt_display_type = 0x42;
        sa.nav.road_limit = 70.;
        let c75 = CarState { v_ego: 75.6 / 3.6, ..CarState::default() };
        assert!((sa.auto_turn_with_context((2, 350.), Some(&c75), true, false, false).speed - 75.6 * 0.8).abs() < 1e-6);
    }

    #[test]
    fn early_city_lane_window_keep_mainline_taper_lead_and_ev4_isolated_fork() {
        // Early city lane window with 55 m cap and block conditions.
        let mut s = serv();
        s.settings.stock_city_pre_lane = true;
        s.settings.stock_city_distance = 500.;
        s.vehicle_navi_tbt_active = true;
        s.nav.road_limit = 70.;
        let car = CarState { can_valid: true, v_ego: 55. / 3.6, ..CarState::default() };
        assert_eq!(s.auto_turn_with_context((2, 316.), Some(&car), true, false, false).kind, "turn right prepare");
        assert_eq!(s.auto_turn_with_context((2, 315.), Some(&car), true, false, false).kind, "atc right");
        for block in ["tunnel", "roundabout", "motorway", "invalid", "known_lane"] {
            let mut bcar = car.clone();
            match block {
                "tunnel" => bcar.navi_tunnel = true,
                "roundabout" => bcar.navi_roundabout = true,
                "motorway" => bcar.navi_motorway = true,
                "invalid" => bcar.car_state_invalid = true,
                _ => {
                    bcar.vehicle_navi_current_lane = 2;
                    bcar.vehicle_navi_lane_count = 2;
                }
            }
            assert_eq!(s.auto_turn_with_context((2, 315.), Some(&bcar), true, false, false).kind, "turn right prepare", "block={block}");
        }

        // Unconfirmed distance returns desired = 250.
        s.vehicle_navi_tbt_distance_unconfirmed = true;
        assert_eq!(s.auto_turn_with_context((2, 40.), Some(&car), true, false, false).desired, 250.);
        s.vehicle_navi_tbt_distance_unconfirmed = false;

        // Keep-left mainline suppresses slowdown and survives unknown junction side.
        let mut sm = serv();
        sm.vehicle_navi_tbt_active = true;
        sm.nav.road_limit = 100.;
        let mut mc = CarState {
            can_valid: true,
            v_ego: 103. / 3.6,
            vehicle_navi_junction_type: 1,
            vehicle_navi_junction_side: 2,
            vehicle_navi_junction_distance: 249.,
            ..CarState::default()
        };
        assert_eq!(sm.auto_turn_with_context((3, 408.), Some(&mc), true, true, true).desired, 250.);
        mc.vehicle_navi_junction_side = 0;
        mc.vehicle_navi_junction_distance = 500.;
        assert_eq!(sm.auto_turn_with_context((3, 60.), Some(&mc), true, true, true).desired, 250.);

        // Confirmed exit taper subtracts 2.0 s lead from approach_dist.
        let mut st = serv();
        st.settings.deceleration = 1.5;
        st.settings.vehicle_ramp_curve_control = true;
        st.settings.vehicle_curve_mpp_control = true;
        st.settings.vehicle_curve_control_end = 3.0;
        st.vehicle_navi_tbt_active = true;
        st.vehicle_navi_tbt_display_type = 0x93;
        let mut tc = CarState {
            can_valid: true,
            v_ego: 96. / 3.6,
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_is_ramp: true,
            vehicle_navi_curve_speed: 47.,
            vehicle_navi_curve_distance: 415.,
            vehicle_navi_curve_curvature: 0.007,
            vehicle_navi_junction_type: 1,
            vehicle_navi_junction_side: 2,
            vehicle_navi_junction_distance: 130.,
            vehicle_navi_junction_lane: 5,
            vehicle_navi_current_lane: 4,
            vehicle_navi_lane_count: 4,
            ..CarState::default()
        };
        let confirmed = st.auto_turn_with_context((4, 285.), Some(&tc), true, true, true);
        tc.vehicle_navi_current_lane = 2; // not in exit/adjacent lane -> no taper lead
        st.atc_ramp_fork = None;
        let baseline = st.auto_turn_with_context((4, 285.), Some(&tc), true, true, true);
        assert!(confirmed.desired < baseline.desired);

        // EV4 isolated right fork ceiling applies without leaking into atc_ramp_fork.
        let mut si = serv();
        si.settings.vehicle_curve_control = true;
        si.settings.vehicle_ramp_curve_control = true;
        si.settings.vehicle_curve_mpp_control = true;
        si.settings.vehicle_curve_speed_factor = 1.0;
        si.settings.vehicle_curve_control_end = 3.0;
        si.vehicle_navi_tbt_active = true;
        si.nav.road_limit = 40.;
        let mut ic = CarState {
            can_valid: true,
            v_ego: 75. / 3.6,
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_distance: 210.,
            vehicle_navi_curve_speed: 50.,
            vehicle_navi_curve_curvature: -0.01,
            vehicle_navi_junction_distance: 30.,
            ..CarState::default()
        };
        assert!((si.auto_turn_with_context((4, 25.), Some(&ic), true, false, true).desired - 75.).abs() < 1e-6);
        ic.vehicle_navi_isolated_right_fork = true;
        assert!((si.auto_turn_with_context((4, 25.), Some(&ic), true, false, true).desired - 60.).abs() < 1e-6);
        ic.vehicle_navi_isolated_right_fork = false;
        assert!((si.auto_turn_with_context((4, 25.), Some(&ic), true, false, true).desired - 75.).abs() < 1e-6);
    }
}
