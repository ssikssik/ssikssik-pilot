//! Mirror the EV4 lane veto in desire_lib/lane_estimator.py. Guidance can
//! suppress an unnecessary automatic move but cannot request a new one.
use super::{Input, Policy, Road, State};
use serde::{Deserialize, Serialize};

/// A brief loss of a lane cue must not rearm the same unconfirmed move.
#[derive(Default)]
pub(crate) struct AtcCrossing {
    side: u8,
    turn: i32,
    distance: f64,
    last: f64,
    empty_since: Option<f64>,
    blocked: bool,
}

impl AtcCrossing {
    fn maneuver(turn: i32, distance: f64) -> bool {
        // Stock-only display codes are not new CarrotMan instructions.
        matches!(turn, 1..=8 | 11) && 0. < distance && distance <= f64::from(i32::MAX)
    }

    pub(crate) fn start(&mut self, side: u8, input: &Input) {
        self.turn = input.navigation.x_turn_info;
        self.distance = input.navigation.x_dist_to_turn;
        self.side = if Self::maneuver(self.turn, self.distance) {
            side
        } else {
            0
        };
        self.last = input.indicator.now;
        self.empty_since = None;
        self.blocked = false;
    }

    pub(crate) fn observe(&mut self, input: &Input) -> u8 {
        if self.side == 0 {
            return 0;
        }
        let nav = &input.navigation;
        let (turn, distance) = (nav.x_turn_info, nav.x_dist_to_turn);
        let valid = input.indicator.navigation_valid;
        let now = input.indicator.now;
        // An instruction still shown at 0..-50 m is not an empty route.
        let empty = (turn == -1 && (f64::from(i32::MIN)..=0.).contains(&distance)
            || turn == 0 && (-50. ..=f64::from(i32::MAX)).contains(&distance))
            && matches!(nav.atc_type.as_str(), "" | "none" | "none prepare");
        if valid && empty {
            // Only continuous valid absence counts. Match drivingd freshness.
            match self.empty_since {
                Some(since) if now > self.last && now - self.last < 0.35 => {
                    if now - since > 1. + 1e-6 {
                        self.side = 0;
                    }
                }
                _ => self.empty_since = Some(now),
            }
            self.last = now;
        } else {
            self.empty_since = None;
            if valid && Self::maneuver(turn, distance) {
                // Same reset distance as ForkCancel. Keep following the original
                // instruction through prepare/execute and lane-count changes.
                if turn != self.turn || distance > self.distance + 100. {
                    self.side = 0;
                } else {
                    self.distance = distance;
                }
            }
        }
        if self.blocked {
            self.side
        } else {
            0
        }
    }

    pub(crate) fn finish(&mut self, atc: bool, direction: u8, completed: bool, crossed: bool) {
        if atc {
            self.blocked = completed && !crossed;
        } else if completed && crossed && direction == self.side {
            self.side = 0;
        }
    }
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default)]
pub struct Guidance {
    pub external: bool,
    pub suggested: u16,
    pub lanes: u8,
    pub mapped: u8,
    pub hold: bool,
    pub fork_lane: u8,
    pub fork_prep_lane: u8,
    pub turn: i8,
    pub distance: f32,
    pub stamp: u64,
    pub confirmed: bool,
    pub opening_mono_time: u64,
}

impl Policy {
    // A pending request retains its identity, but clear-lane time does not
    // accumulate during the hold. Passing requests have a separate owner.
    pub(crate) fn delay_preparation(&mut self, request: &mut super::Request, keep_pending: bool) {
        self.dashed_frames = [0; 2];
        if !keep_pending && !request.passing {
            self.prepare_direction = 0;
            request.side = 0;
        }
    }

    pub(crate) fn hold_route_lane(
        &self,
        i: &Input,
        state: State,
        ev4_enabled: bool,
        sensor: (u8, u8, u8),
    ) -> bool {
        let Some(r) = &i.ev4 else { return false };
        if !(i.indicator.valid
            && i.indicator.navigation_valid
            && i.indicator.assistant_valid
            && i.car.can_valid
            && matches!(state, State::Off | State::PreLaneChange))
        {
            return false;
        }
        if r.stock && !ev4_enabled {
            return false;
        }
        r.guidance.satisfied(r, i, sensor)
    }
}

pub(crate) fn ev4_late_atc_move(r: &Road, i: &Input, repeat: bool) -> bool {
    let n = &i.navigation;
    let turn = n.x_turn_info;
    let d = n.x_dist_to_turn;
    if !r.stock
        || r.guidance.external
        || r.turn_source != 1
        || !i.car.can_valid
        || turn != i32::from(r.guidance.turn)
        || !d.is_finite()
        || d <= 0.0
        || !r.guidance.distance.is_finite()
        || r.guidance.distance <= 0.0
        || (f64::from(r.guidance.distance) - d).abs() > 30.0
        || r.known()
    {
        return false;
    }
    let kind = n.atc_type.as_str();
    let dist = f64::from(r.guidance.distance);
    if repeat && matches!((turn, kind), (1, "atc left") | (2, "atc right")) {
        return !r.mainline && dist <= 5.0 * i.car.v_ego;
    }
    if !(turn == 4
        && kind == "fork right"
        && r.turn_display_type == 0x93
        && r.mainline
        && r.curve_route_state != 1
        && dist <= 4.0 * i.car.v_ego)
    {
        return false;
    }
    let matched = r.is_exit
        && r.junction_side == 2
        && r.junction_distance > 0.0
        && (r.junction_distance - dist).abs() <= 15.0;
    !matched
}

impl Guidance {
    fn stock_fork_source_matches(&self, r: &Road, i: &Input, max_distance: f64) -> bool {
        let n = &i.navigation;
        let turn = n.x_turn_info;
        let d = n.x_dist_to_turn;
        let kind = n.atc_type.as_str();
        if !r.stock
            || self.external
            || !i.car.can_valid
            || !self.confirmed
            || self.stamp == 0
            || !(0.0..=0.55).contains(&(super::can_now(i) - self.stamp as f64 * 1e-9))
            || turn != i32::from(self.turn)
            || !(30.0..=max_distance).contains(&f64::from(self.distance))
            || !d.is_finite()
            || d <= 0.0
            || (d - f64::from(self.distance)).abs() > 30.0
            || !(2..=5).contains(&self.mapped)
            || !(self.mapped..=self.mapped + 1).contains(&r.count)
            || !r.known()
        {
            return false;
        }
        matches!(
            (turn, kind),
            (3, "fork left" | "fork left prepare" | "atc left")
                | (4, "fork right" | "fork right prepare" | "atc right")
        )
    }

    pub(crate) fn stock_fork_matches(&self, r: &Road, i: &Input) -> bool {
        self.stock_fork_source_matches(r, i, 700.0)
            && if self.turn == 3 {
                r.lane == self.fork_lane && r.lane < self.mapped
            } else {
                self.fork_lane == self.mapped + 1 && r.lane >= self.mapped
            }
    }

    fn satisfied(&self, r: &Road, i: &Input, sensor: (u8, u8, u8)) -> bool {
        if r.stock {
            return self.hold && self.stock_fork_matches(r, i);
        }
        self.external_target(r, i, sensor)
            .is_some_and(|(lane, target)| target.is_none_or(|target| target == lane))
    }

    // None inside a valid match means every recommendation is behind us.
    fn external_target(
        &self,
        r: &Road,
        i: &Input,
        sensor: (u8, u8, u8),
    ) -> Option<(u8, Option<u8>)> {
        let n = &i.navigation;
        let turn = n.x_turn_info;
        let d = n.x_dist_to_turn;
        let kind = n.atc_type.as_str();
        if !i.car.can_valid || !d.is_finite() || d <= 0.0 {
            return None;
        }
        let count = self.lanes;
        let mask = self.suggested;
        if !self.external
            || !(2..15).contains(&count)
            || mask == 0
            || mask >= (1u16 << count)
            || !(self.mapped == 0 || self.mapped == count)
            || !(1..=4).contains(&turn)
        {
            return None;
        }
        let exit = matches!((turn, kind), (3, "fork left") | (4, "fork right"));
        if exit
            && r.count == count
            && r.lane == if turn == 3 { 1 } else { count }
            && r.is_exit
            && i32::from(r.junction_side) == turn - 2
            && r.junction_distance > 0.0
            && (r.junction_distance - d).abs() <= 15.0
        {
            return None;
        }
        let (lane, total) = if r.lane == 0 && r.count == 0 && (65..=100).contains(&sensor.2) {
            (sensor.0, sensor.1)
        } else {
            (r.lane, r.count)
        };
        if total != count || !(1..=count).contains(&lane) {
            return None;
        }
        let recommended = |n: &u8| mask & (1u16 << (*n - 1)) != 0;
        let target = if matches!(turn, 1 | 3) {
            (1..=lane).rev().find(recommended)
        } else {
            (lane..=count).find(recommended)
        };
        Some((lane, target))
    }
}

#[derive(Debug, PartialEq)]
pub(crate) struct LanePreparation {
    pub target: Option<u8>,
    pub changes: u8,
    pub start_distance: f64,
    pub wait: bool,
}

fn activation_distance(limit_kph: i32) -> f64 {
    let limit = f64::from(limit_kph.clamp(30, 100));
    if limit <= 50.0 {
        160.0 + 2.0 * (limit - 30.0)
    } else {
        200.0 + 3.0 * (limit - 50.0)
    }
}

/// Timing can only delay an existing preparation request, never select a direction.
pub(crate) fn atc_prep_plan(
    i: &Input,
    ev4_enabled: bool,
    max_distance: f64,
    delay: f64,
    sensor: (u8, u8, u8),
) -> Option<LanePreparation> {
    let r = i.ev4.as_ref()?;
    let g = &r.guidance;
    let n = &i.navigation;
    let turn = n.x_turn_info;
    let d = n.x_dist_to_turn;
    let speed = i.car.v_ego;
    if !matches!(
        (turn, n.atc_type.as_str()),
        (1, "turn left prepare")
            | (2, "turn right prepare")
            | (3, "fork left prepare")
            | (4, "fork right prepare")
    ) || !max_distance.is_finite()
        || max_distance <= 0.0
        || !speed.is_finite()
        || speed <= 0.0
        || !delay.is_finite()
    {
        return None;
    }
    let (target, changes) = if r.stock {
        let target = g.fork_prep_lane;
        let bound = if target == 0 {
            max_distance + 30.0
        } else {
            2500.0
        };
        if !ev4_enabled
            || !r.controlled
            || !g.stock_fork_source_matches(r, i, bound)
            || r.curve_route_state != 1
            || r.count != g.mapped
        {
            return None;
        }
        if target == 0 {
            // Before a prediction arrives, budget up to the mainline edge without
            // targeting it. Leave the final 700 m to the existing fork logic.
            if d <= 700.0 || d > max_distance || g.distance <= 700.0 {
                return None;
            }
            let moves = if turn == 3 {
                r.lane - 1
            } else {
                r.count - r.lane
            };
            if moves == 0 {
                return None;
            }
            (None, moves)
        } else if (turn == 3 && target <= r.lane && target < r.count)
            || (turn == 4 && target == r.count)
        {
            (Some(target), target.abs_diff(r.lane))
        } else {
            return None;
        }
    } else {
        // High-confidence hybrid lane estimates (matching atcLaneCount) can also
        // schedule preparation timing when stock camera lane numbers are absent.
        let (lane, target) = g.external_target(r, i, sensor)?;
        (target, target?.abs_diff(lane))
    };
    let start_distance = if changes == 0 {
        0.0
    } else {
        let reserve = if r.controlled {
            350.0
        } else {
            activation_distance(r.road_limit_speed)
        };
        let first = (speed * (10.0 + delay.max(0.0))).max(if r.controlled { 200.0 } else { 100.0 });
        let extra = if r.controlled {
            first.max(500.0)
        } else {
            first
        };
        let budget = reserve + first + f64::from(changes - 1) * extra;
        budget
            .max(if target.is_none() { 700.0 } else { 0.0 })
            .min(max_distance)
    };
    Some(LanePreparation {
        target,
        changes,
        start_distance,
        wait: d > start_distance,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn prep_input(stock: bool) -> Input {
        let mut i = Input::default();
        i.navigation.atc_type = "fork right prepare".into();
        i.navigation.x_turn_info = 4;
        i.navigation.x_dist_to_turn = 2000.0;
        i.indicator.boot = 50.0;
        i.ev4 = Some(Road {
            controlled: true,
            stock,
            lane: 2,
            count: 4,
            curve_route_state: 1,
            guidance: Guidance {
                external: !stock,
                suggested: 0b1100,
                lanes: 4,
                mapped: 4,
                confirmed: true,
                turn: 4,
                stamp: 49_900_000_000,
                distance: 2030.0,
                ..Default::default()
            },
            ..Default::default()
        });
        i
    }

    #[test]
    fn preparation_uses_first_recommendation_speed_delay_and_limit() {
        let mut i = prep_input(false);
        i.car.v_ego = 25.0;
        let plan = atc_prep_plan(&i, false, 2000.0, 2.0, (0, 0, 0)).unwrap();
        assert_eq!(
            plan,
            LanePreparation {
                target: Some(3),
                changes: 1,
                start_distance: 650.0,
                wait: true
            }
        );
        i.navigation.x_dist_to_turn = 400.0;
        let capped = atc_prep_plan(&i, false, 400.0, 2.0, (0, 0, 0)).unwrap();
        assert_eq!((capped.start_distance, capped.wait), (400.0, false));
        i.navigation.atc_type = "turn right prepare".into();
        i.navigation.x_turn_info = 2;
        i.car.v_ego = 10.0;
        for (limit, start) in [(30, 260.), (50, 300.), (80, 390.), (100, 450.)] {
            let r = i.ev4.as_mut().unwrap();
            r.controlled = false;
            r.road_limit_speed = limit;
            assert_eq!(
                atc_prep_plan(&i, true, 500., 0., (0, 0, 0))
                    .unwrap()
                    .start_distance,
                start
            );
        }
        i.ev4.as_mut().unwrap().guidance.suggested = 1;
        assert!(atc_prep_plan(&i, false, 500., 0., (0, 0, 0)).is_none());
        i.ev4.as_mut().unwrap().guidance.suggested = 4;
        i.ev4.as_mut().unwrap().lane = 0;
        assert!(atc_prep_plan(&i, false, 500., 0., (0, 0, 0)).is_none());
    }

    #[test]
    fn native_preparation_budgets_a_late_forecast_without_targeting_an_exit() {
        let mut i = prep_input(true);
        let plan = |i: &Input| atc_prep_plan(i, true, 2000., 0., (0, 0, 0));
        for (turn, lane, target, start) in [
            (4, 3, 0, 700.),
            (4, 2, 0, 1050.),
            (3, 4, 0, 1550.),
            (4, 3, 4, 550.),
            (4, 1, 4, 1550.),
            (3, 4, 2, 1050.),
            (3, 2, 2, 0.),
        ] {
            i.navigation.atc_type = if turn == 3 {
                "fork left prepare"
            } else {
                "fork right prepare"
            }
            .into();
            i.navigation.x_turn_info = turn;
            let r = i.ev4.as_mut().unwrap();
            r.guidance.turn = turn as i8;
            r.lane = lane;
            r.guidance.fork_prep_lane = target;
            let p = plan(&i).unwrap();
            assert_eq!(p.target, (target > 0).then_some(target));
            assert_eq!(p.start_distance, start);
            assert!(p.wait);
        }
        i.navigation.x_dist_to_turn = 700.;
        let g = &mut i.ev4.as_mut().unwrap().guidance;
        g.distance = 705.;
        g.fork_prep_lane = 0;
        assert!(plan(&i).is_none());
    }

    #[test]
    fn native_preparation_requires_a_matching_fresh_route_and_mainline_target() {
        let mut i = prep_input(true);
        i.ev4.as_mut().unwrap().guidance.fork_prep_lane = 4;
        assert!(atc_prep_plan(&i, true, 2000., 0., (0, 0, 0)).is_some());
        assert!(atc_prep_plan(&i, false, 2000., 0., (0, 0, 0)).is_none());
        let faults: [fn(&mut Road); 7] = [
            |r| r.guidance.stamp = 49_449_999_999,
            |r| r.guidance.external = true,
            |r| r.count = 5,
            |r| r.guidance.distance = 2031.,
            |r| r.guidance.turn = 3,
            |r| r.curve_route_state = 0,
            |r| r.guidance.fork_prep_lane = 5,
        ];
        for fault in faults {
            let mut bad = i.clone();
            fault(bad.ev4.as_mut().unwrap());
            assert!(atc_prep_plan(&bad, true, 2000., 0., (0, 0, 0)).is_none());
        }
    }

    #[test]
    fn ssikssik_lane_veto_requires_a_matching_fresh_fork() {
        let mut input = Input::default();
        input.navigation.atc_type = "fork right prepare".into();
        input.navigation.x_turn_info = 4;
        input.navigation.x_dist_to_turn = 220.0;
        input.indicator.now = 4.0;
        let r = Road {
            stock: true,
            lane: 3,
            count: 3,
            ..Default::default()
        };
        let g = Guidance {
            hold: true,
            confirmed: true,
            mapped: 3,
            fork_lane: 4,
            turn: 4,
            stamp: 3_800_000_000,
            distance: 225.0,
            ..Default::default()
        };
        assert!(g.satisfied(&r, &input, (0, 0, 0)));
        input.indicator.now = 4.36;
        assert!(!g.satisfied(&r, &input, (0, 0, 0)));
        input.indicator.now = 4.0;
        input.navigation.x_turn_info = 3;
        assert!(!g.satisfied(&r, &input, (0, 0, 0)));
    }

    #[test]
    fn ssikssik_recommendation_never_requests_a_reversal_or_blocks_a_matched_exit() {
        let mut input = Input::default();
        input.navigation.atc_type = "fork right".into();
        input.navigation.x_turn_info = 4;
        input.navigation.x_dist_to_turn = 120.0;
        let mut g = Guidance {
            external: true,
            suggested: 2,
            lanes: 3,
            ..Default::default()
        };
        let mut r = Road::default();
        assert!(!g.satisfied(&r, &input, (2, 3, 64)));
        assert!(g.satisfied(&r, &input, (2, 3, 65)));
        assert!(!g.satisfied(&r, &input, (1, 3, 90)));
        r.lane = 3;
        r.count = 3;
        assert!(g.satisfied(&r, &input, (0, 0, 0)));
        r.is_exit = true;
        r.junction_side = 2;
        r.junction_distance = 110.0;
        assert!(!g.satisfied(&r, &input, (0, 0, 0)));
        g.lanes = 255;
        assert!(!g.satisfied(&r, &input, (0, 0, 0)));
    }

    #[test]
    fn stock_fork_stamp_uses_boottime_under_suspend_offset() {
        let mut input = Input::default();
        input.navigation.atc_type = "fork right prepare".into();
        input.navigation.x_turn_info = 4;
        input.navigation.x_dist_to_turn = 220.0;
        // Simulate 500 s suspend skew: monotonic = 50 s, boottime = 550 s.
        input.indicator.now = 50.0;
        input.indicator.boot = 550.0;
        let r = Road {
            stock: true,
            lane: 3,
            count: 3,
            ..Default::default()
        };
        let g = Guidance {
            hold: true,
            confirmed: true,
            mapped: 3,
            fork_lane: 4,
            turn: 4,
            stamp: 549_800_000_000,
            distance: 225.0,
            ..Default::default()
        };
        assert!(g.satisfied(&r, &input, (0, 0, 0)));
        input.indicator.boot = 550.36;
        assert!(!g.satisfied(&r, &input, (0, 0, 0)));
    }

    #[test]
    fn non_ev4_hold_route_lane_respects_external_recommendation_but_not_stock() {
        let mut input = Input::default();
        input.indicator.valid = true;
        input.indicator.navigation_valid = true;
        input.indicator.assistant_valid = true;
        input.navigation.atc_type = "fork right".into();
        input.navigation.x_turn_info = 4;
        input.navigation.x_dist_to_turn = 120.0;
        input.ev4 = Some(Road {
            stock: false,
            lane: 2,
            count: 3,
            guidance: Guidance {
                external: true,
                suggested: 2, // lane 2 recommended
                lanes: 3,
                ..Default::default()
            },
            ..Default::default()
        });
        let p = Policy::default();
        assert!(p.hold_route_lane(&input, State::PreLaneChange, false, (0, 0, 0)));

        // Stock fork hold stays EV4-only.
        input.ev4.as_mut().unwrap().stock = true;
        input.ev4.as_mut().unwrap().guidance.external = false;
        input.ev4.as_mut().unwrap().guidance.hold = true;
        input.ev4.as_mut().unwrap().guidance.confirmed = true;
        input.ev4.as_mut().unwrap().guidance.mapped = 3;
        input.ev4.as_mut().unwrap().guidance.fork_lane = 4;
        input.ev4.as_mut().unwrap().guidance.turn = 4;
        input.ev4.as_mut().unwrap().guidance.distance = 120.0;
        input.ev4.as_mut().unwrap().guidance.stamp = 3_900_000_000;
        input.ev4.as_mut().unwrap().lane = 3;
        input.indicator.boot = 4.0;
        assert!(!p.hold_route_lane(&input, State::PreLaneChange, false, (0, 0, 0)));
        assert!(p.hold_route_lane(&input, State::PreLaneChange, true, (0, 0, 0)));
    }

    #[test]
    fn ev4_late_atc_move_vetoes_unlocated_repeat_city_and_unmatched_projected_exit() {
        let mut input = Input::default();
        input.car.v_ego = 10.0;
        input.navigation.atc_type = "atc right".into();
        input.navigation.x_turn_info = 2;
        input.navigation.x_dist_to_turn = 40.0;
        let mut r = Road {
            stock: true,
            turn_source: 1,
            mainline: false,
            guidance: Guidance {
                turn: 2,
                distance: 40.0,
                ..Default::default()
            },
            ..Default::default()
        };
        assert!(!ev4_late_atc_move(&r, &input, false));
        assert!(ev4_late_atc_move(&r, &input, true));
        // Known lane position disables late-move veto.
        r.lane = 1;
        r.count = 2;
        assert!(!ev4_late_atc_move(&r, &input, true));

        // Unmatched projected 0x93 right exit within 4 s.
        input.car.v_ego = 20.0;
        input.navigation.atc_type = "fork right".into();
        input.navigation.x_turn_info = 4;
        input.navigation.x_dist_to_turn = 70.0;
        r = Road {
            stock: true,
            turn_source: 1,
            mainline: true,
            turn_display_type: 0x93,
            curve_route_state: 0,
            guidance: Guidance {
                turn: 4,
                distance: 70.0,
                ..Default::default()
            },
            ..Default::default()
        };
        assert!(ev4_late_atc_move(&r, &input, false));
        // Matching exit junction clears veto.
        r.is_exit = true;
        r.junction_side = 2;
        r.junction_distance = 75.0;
        assert!(!ev4_late_atc_move(&r, &input, false));
    }

    #[test]
    fn preparation_uses_confident_sensor_position_when_stock_lane_is_absent() {
        let mut i = prep_input(false);
        i.car.v_ego = 25.0;
        i.navigation.x_dist_to_turn = 900.0;
        let r = i.ev4.as_mut().unwrap();
        r.lane = 0;
        r.count = 0;
        r.guidance.mapped = 4;
        let plan = atc_prep_plan(&i, false, 2000.0, 0.0, (2, 4, 75)).unwrap();
        assert_eq!(
            plan,
            LanePreparation {
                target: Some(3),
                changes: 1,
                start_distance: 600.0,
                wait: true,
            }
        );
        // Low confidence or count mismatch must fall back to None.
        assert!(atc_prep_plan(&i, false, 2000.0, 0.0, (2, 4, 64)).is_none());
        assert!(atc_prep_plan(&i, false, 2000.0, 0.0, (2, 3, 85)).is_none());
        // Partial stock camera data (lane=0, count=4) must not substitute sensor data.
        i.ev4.as_mut().unwrap().count = 4;
        assert!(atc_prep_plan(&i, false, 2000.0, 0.0, (2, 4, 85)).is_none());
    }
}
