//! EV4 CanfdBlinkerKick turn ownership. The command stays separate from
//! maneuver intent: a stopped queue can need the lamp before a turn desire.
use super::{Input, SideState, DT};

// Allow one frame of speed skew around the 0.3 m/s lateral cutoff.
const TURN_ROLL_MAX_MPS: f64 = 0.5;

#[derive(Default)]
pub(crate) struct TurnSignal {
    side: u8,
    entered: bool,
    unwind: f64,
    tail: f64,
    completed: Option<(u8, String, f64)>,
}

impl TurnSignal {
    fn clear(&mut self) {
        self.side = 0;
        self.entered = false;
        self.unwind = 0.;
        self.tail = 0.;
    }

    fn complete(&mut self, cue: u8, kind: &str, distance: f64) {
        if cue == self.side {
            self.completed = Some((cue, kind.into(), distance));
        }
        self.clear();
    }

    pub(crate) fn update(
        &mut self,
        i: &Input,
        kind: &str,
        mask: u8,
        disabled: bool,
        allowed: bool,
        fork_veto: u8,
    ) -> (u8, u8) {
        let c = &i.car;
        let d = i.navigation.x_dist_to_turn;
        let turn = match kind {
            "turn left" => 1,
            "turn right" => 2,
            _ => 0,
        };
        let mut cue = turn;
        if matches!(kind, "atc left" | "atc right")
            && matches!(i.navigation.x_turn_info, 1 | 2)
            && (0.0..=120.).contains(&d)
        {
            let candidate = if kind == "atc left" { 1 } else { 2 };
            if c.standstill || c.v_ego < 3. || self.side == candidate {
                cue = candidate;
            }
        }
        if let Some((last, old_kind, old_d)) = &mut self.completed {
            if cue != *last || kind != old_kind || (d >= 15. && d > *old_d + 20.) {
                self.completed = None;
            } else {
                *old_d = d;
            }
        }
        let lamps = u8::from(c.left_blinker) | (u8::from(c.right_blinker) << 1);
        // A steering pause may only bridge the same lamp we already own.
        let rolling_hold = i.indicator.turn_hold_allowed
            && i.indicator.valid
            && c.can_valid
            && cue != 0
            && cue == self.side
            && i.navigation.x_turn_info == i32::from(cue)
            && (0.0..=TURN_ROLL_MAX_MPS).contains(&c.v_ego);
        let low_speed = (c.standstill || rolling_hold)
            && i.ev4.as_ref().is_some_and(|r| r.lat_enabled)
            && !c.steer_fault_temporary
            && !c.steer_fault_permanent;
        if !allowed
            || !(i.lateral_active || low_speed)
            || !c.drive
            || c.cruise_cancel_state
            || c.trailer_connected
            || c.blinker_lever != 0
            || i.ev4.as_ref().is_some_and(|r| r.prohibited)
            || lamps == 3
        {
            if c.blinker_lever != 0 && self.side != 0 {
                self.complete(cue, kind, d);
            } else {
                self.clear();
            }
        } else {
            let angle = if c.steering_angle_deg.is_finite() {
                c.steering_angle_deg
            } else {
                0.
            };
            let sign = |s| if s == 1 { 1. } else { -1. };
            let entered = |s| {
                let a = angle * sign(s);
                turn == s
                    && c.v_ego >= 1. / 3.6
                    && ((d <= 25. && a >= 45.) || a >= 60. || (disabled && a >= 35.))
            };
            if self.side != 0 {
                self.entered |= entered(self.side);
                if self.entered {
                    let a = angle * sign(self.side);
                    let abort =
                        c.steering_pressed && c.steering_torque * sign(self.side) < 0. && a < -10.;
                    self.unwind = if a <= 30. { self.unwind + DT } else { 0. };
                    self.tail = if self.side == cue { 0. } else { self.tail + DT };
                    if abort || a <= 20. || self.unwind >= 0.15 || self.tail >= 5. {
                        self.complete(cue, kind, d);
                    }
                } else if cue != self.side {
                    self.clear();
                }
            }
            let available = |s| fork_veto != s && (lamps == 0 || (lamps == s && mask & s != 0));
            if self.side == 0 && cue != 0 && self.completed.is_none() && available(cue) {
                self.side = cue;
                self.entered = entered(cue);
            }
            if self.side != 0 && !available(self.side) {
                self.clear();
            }
        }
        (self.side, self.completed.as_ref().map_or(0, |done| done.0))
    }
}

/// Preserve the driver's veto for the same exit. A delayed lamp is feedback
/// until it goes dark or the driver issues a new physical request.
#[derive(Default)]
pub(crate) struct ForkCancel {
    fork: u8,
    distance: f64,
    veto: u8,
    tail: u8,
    dark_since: Option<f64>,
    released: bool,
    cancelled_cue: bool,
    handoff: Option<(f64, f64)>,
    pub(crate) confirm_left: bool,
}

impl ForkCancel {
    pub(crate) fn veto(&self) -> u8 {
        self.veto
    }

    fn update_handoff(&mut self, i: &Input) {
        self.confirm_left = false;
        let Some(r) = i
            .ev4
            .as_ref()
            .filter(|r| i.car.can_valid && !r.guidance.external)
        else {
            self.handoff = None;
            return;
        };
        let now = i.indicator.now;
        let cue = i.navigation.atc_type.as_str();
        let stock = r.stock && r.mainline && r.turn_source == 1;
        if stock
            && self.cancelled_cue
            && self.veto == 2
            && cue == "fork right canceled"
            && self.distance > 0.
            && self.distance <= 100.
        {
            self.handoff = Some((now, 500.));
        } else if let Some((last, limit)) = self.handoff.take() {
            if !(0.0..=0.5).contains(&(now - last)) {
                return;
            }
            if self.fork == 0 && cue == "none" {
                self.handoff = Some((last, limit));
            } else if stock
                && self.fork == 1
                && matches!(cue, "fork left" | "fork left prepare")
                && self.distance > 0.
                && self.distance <= limit
            {
                self.confirm_left = true;
                self.handoff = Some((now, limit.min(self.distance + 100.)));
            }
        }
    }

    pub(crate) fn oppose(&mut self, i: &Input, lamp: u8) {
        let c = &i.car;
        if i.indicator.navigation_valid
            && self.distance > 0.
            && self.distance <= 2000.
            && c.steering_pressed
            && ((self.fork == 1 && c.steering_torque < 0.)
                || (self.fork == 2 && c.steering_torque > 0.))
        {
            self.veto = self.fork;
            self.dark_since = None;
            self.released = false;
            if lamp == self.veto {
                self.tail = lamp;
            }
        }
    }

    pub(crate) fn mask_lamp(&mut self, i: &Input, lamp: u8, stalk: u8, commanded: u8) -> bool {
        if !i.lateral_active {
            *self = Self::default();
            return false;
        }
        if i.indicator.navigation_valid {
            let nav = &i.navigation;
            let fork = match nav.x_turn_info {
                3 => 1,
                4 => 2,
                _ => 0,
            };
            if fork != self.fork || nav.x_dist_to_turn > self.distance + 100. {
                self.veto = 0;
                self.dark_since = None;
                self.cancelled_cue = false;
            }
            self.fork = fork;
            self.distance = nav.x_dist_to_turn;
            if matches!(
                nav.atc_type.as_str(),
                "fork left canceled" | "fork right canceled"
            ) {
                if !self.cancelled_cue {
                    self.oppose(i, lamp);
                    self.cancelled_cue = self.veto != 0;
                }
            } else {
                self.cancelled_cue = false;
            }
            self.update_handoff(i);
        }
        if !i.indicator.valid || !i.car.can_valid {
            self.dark_since = None;
        } else {
            if lamp != self.tail || stalk == self.tail {
                self.tail = 0;
            }
            if self.veto != 0 {
                let fresh = lamp == self.veto
                    && self.tail != lamp
                    && self.released
                    && commanded & lamp == 0;
                if stalk == self.veto || fresh && (!i.car.steering_pressed || !self.cancelled_cue) {
                    self.veto = 0;
                    self.tail = 0;
                } else if lamp == self.veto {
                    self.tail = self.veto;
                }
                if lamp != 0 || i.car.steering_pressed {
                    self.dark_since = None;
                } else {
                    let now = i.indicator.now;
                    self.released |= now - *self.dark_since.get_or_insert(now) >= 0.5;
                }
            }
        }
        lamp != 0 && (lamp == self.veto || lamp == self.tail)
    }
}

/// Observe native EV4 or Kick physical-hold feedback for city lane signaling.
pub(crate) struct CitySignal {
    request: u64,
    side: u8,
    source: u8,
    turn_distance: f64,
    hold_id: Option<String>,
    first_light: Option<f64>,
    last_light: f64,
    last_update: f64,
    last_speed: f64,
    travel: f64,
    blocked: u8,
    last_traffic: f64,
    last_open_edge: f64,
}

impl Default for CitySignal {
    fn default() -> Self {
        Self {
            request: 0,
            side: 0,
            source: 0,
            turn_distance: 0.0,
            hold_id: None,
            first_light: None,
            last_light: 0.0,
            last_update: 0.0,
            last_speed: 0.0,
            travel: 0.0,
            blocked: 0,
            last_traffic: f64::NEG_INFINITY,
            last_open_edge: f64::NEG_INFINITY,
        }
    }
}

impl CitySignal {
    pub(crate) fn clear(&mut self, cancelled: bool) {
        let blocked = if cancelled { self.side } else { 0 };
        *self = Self {
            blocked,
            ..Default::default()
        };
    }
    pub(crate) fn pending(&self) -> bool {
        self.request != 0
    }
    pub(crate) fn request_ns(&self) -> u64 {
        self.request
    }
    pub(crate) fn blocked_direction(&self) -> u8 {
        self.blocked
    }
    pub(crate) fn clear_blocked_if_changed(&mut self, i: &Input) {
        let guidance_side = match i.navigation.atc_type.as_str() {
            "atc left" | "turn left prepare" => 1,
            "atc right" | "turn right prepare" => 2,
            _ => 0,
        };
        if i.indicator.navigation_valid && guidance_side != self.blocked && !self.pending() {
            self.blocked = 0;
        }
    }

    pub(crate) fn cue(
        &mut self,
        i: &Input,
        enabled: bool,
        city_pre_lane_enabled: bool,
        max_distance: f64,
        effective_lane: (u8, u8),
    ) -> u8 {
        if !enabled {
            return 0;
        }
        let Some(r) = &i.ev4 else {
            return 0;
        };
        if !r.stock || r.guidance.external || r.controlled {
            return 0;
        }
        let n = &i.navigation;
        let side = n.x_turn_info;
        let d = n.x_dist_to_turn;
        if !matches!(side, 1 | 2) || !d.is_finite() || d <= 0.0 {
            return 0;
        }
        let side_u8 = side as u8;
        let kind = n.atc_type.as_str();
        if (side == 1 && kind == "atc left") || (side == 2 && kind == "atc right") {
            return side_u8;
        }
        let (lane, count) = if r.known() {
            (r.lane, r.count)
        } else if r.lane == 0
            && r.count == 0
            && effective_lane.0 > 0
            && effective_lane.0 <= effective_lane.1
            && effective_lane.1 < 15
        {
            effective_lane
        } else {
            (0, 0)
        };
        if city_pre_lane_enabled
            && d <= max_distance
            && ((side == 1 && kind == "turn left prepare")
                || (side == 2 && kind == "turn right prepare"))
            && count > 0
            && lane != if side == 1 { 1 } else { count }
        {
            return side_u8;
        }
        0
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn candidate(
        &mut self,
        i: &Input,
        side: &SideState,
        direction: u8,
        front_clear: bool,
        near: bool,
        native_ev4: bool,
        allow_right_dusk: bool,
        effective_lane: (u8, u8),
    ) -> bool {
        let Some(r) = &i.ev4 else {
            return false;
        };
        let c = &i.car;
        let now = i.indicator.now;
        let d = i.navigation.x_dist_to_turn;
        if !matches!(direction, 1 | 2) {
            return false;
        }
        let (lane, count) = if r.known() {
            (r.lane, r.count)
        } else if r.lane == 0
            && r.count == 0
            && effective_lane.0 > 0
            && effective_lane.0 <= effective_lane.1
            && effective_lane.1 < 15
        {
            effective_lane
        } else {
            (0, 0)
        };
        let outermost = count > 0 && lane == if direction == 1 { 1 } else { count };
        let bsd = if direction == 1 {
            c.left_blindspot || r.oem_blind[0]
        } else {
            c.right_blindspot || r.oem_blind[1] || r.rear_block[1]
        };
        let traffic = side.object_detected_count > 0 || !front_clear;
        if traffic {
            self.last_traffic = now;
        }
        let same_request = self.request != 0 && self.side == direction;
        let traffic_clearing = same_request && (0.0..=0.4).contains(&(now - self.last_traffic));
        let dusk_right = direction == 2 && allow_right_dusk;
        let obscured_lane = near
            && d <= (16.0 * c.v_ego).min(200.0)
            && (matches!(side.lane_line_info_raw, 10 | 15)
                || dusk_right && matches!(side.lane_line_info_raw, 20 | 25))
            && (traffic || traffic_clearing);
        let near_edge = side.dist_to_edge;
        let far_edge = side.dist_to_edge_far;
        let usable_edges =
            near_edge > 0.0 && near_edge.is_finite() && far_edge > 0.0 && far_edge.is_finite();
        if side.lane_change_available_geom || (usable_edges && near_edge.min(far_edge) > 2.5) {
            self.last_open_edge = now;
        }
        let keep_lamp = same_request
            && obscured_lane
            && usable_edges
            && !side.lane_available
            && side.object_detected_count > 0
            && (0.0..=0.35).contains(&(now - self.last_open_edge));
        let driver_source_ok = if native_ev4 {
            r.city_signal_valid
        } else {
            c.turn_signal_driver_valid && c.turn_signal_driver_direction == 0
        };
        d > 0.0
            && c.can_valid
            && c.v_ego.is_finite()
            && c.drive
            && driver_source_ok
            && c.blinker_lever == 0
            && !c.steering_pressed
            && !c.steer_fault_temporary
            && !c.steer_fault_permanent
            && !c.cruise_cancel_state
            && !r.prohibited
            && r.rear_available
            && !bsd
            && !outermost
            && (side.lane_available || obscured_lane)
            && (side.lane_change_available_geom || keep_lamp)
            && (matches!(side.lane_line_info_raw, 10 | 15 | 30 | 35)
                || dusk_right && matches!(side.lane_line_info_raw, 20 | 25))
            && super::fresh_line(i)
    }

    pub(crate) fn ready(
        &mut self,
        i: &Input,
        direction: u8,
        mask: u8,
        native_ev4: bool,
    ) -> bool {
        let Some(r) = &i.ev4 else {
            return false;
        };
        let now = i.indicator.now;
        let d = i.navigation.x_dist_to_turn;
        let c = &i.car;
        let lamps = u8::from(c.left_blinker) | u8::from(c.right_blinker) << 1;
        if self.blocked == direction || !matches!(direction, 1 | 2) {
            return false;
        }
        if !self.pending() {
            if lamps != 0 || c.blinker_lamp != 0 {
                return false;
            }
            self.side = direction;
            self.source = r.turn_source;
            self.request = (now * 1e9) as u64;
            self.last_update = now;
            self.turn_distance = d;
            self.last_speed = c.v_ego;
            return false;
        }
        let dt = now - self.last_update;
        self.last_update = now;
        if !(0.0..=0.2).contains(&dt)
            || now - self.request as f64 * 1e-9 >= 8.0
            || self.side != direction
            || self.source != r.turn_source
            || d > self.turn_distance + 30.0
            || lamps != 0 && lamps != direction
            || c.blinker_lamp != 0 && c.blinker_lamp != direction
        {
            self.clear(true);
            return false;
        }
        self.turn_distance = d;
        let (confirmed, receipt_id) = if native_ev4 {
            let ok = r.city_signal_valid
                && r.city_signal_sent == self.request
                && mask & direction != 0;
            (ok, ok.then(|| self.request.to_string()))
        } else {
            let expected_dir = if direction == 1 { "left" } else { "right" };
            let id = i
                .indicator
                .feedback
                .as_ref()
                .and_then(serde_json::Value::as_object)
                .and_then(|record| {
                    let stamp = record.get("stamp")?.as_f64()?;
                    let mode = record.get("mode")?.as_i64()?;
                    if !((0.0..0.2).contains(&(now - stamp)) && mode == 2 && mask & direction != 0)
                    {
                        return None;
                    }
                    let receipt = record.get("city_lane_signal")?.as_object()?;
                    let req = receipt.get("request")?.as_u64()?;
                    let dir = receipt.get("direction")?.as_str()?;
                    let id = receipt.get("id")?.as_str()?;
                    (req == self.request
                        && dir == expected_dir
                        && !id.is_empty()
                        && id.len() <= 100)
                        .then(|| id.to_owned())
                });
            (id.is_some(), id)
        };
        if let Some(held) = &self.hold_id {
            if !confirmed || receipt_id.as_deref() != Some(held.as_str()) {
                self.clear(true);
                return false;
            }
        }
        if confirmed {
            if let Some(id) = receipt_id {
                self.hold_id = Some(id);
            }
            if c.blinker_lamp == direction {
                self.last_light = now;
                self.first_light.get_or_insert(now);
            }
            if self.first_light.is_some() && now - self.last_light >= 1.0 {
                self.clear(true);
                return false;
            }
            if self.first_light.is_some_and(|first| now > first) {
                self.travel += 0.5 * (self.last_speed + c.v_ego) * dt;
            }
        }
        self.last_speed = c.v_ego;
        self.first_light.is_some_and(|first| now - first >= 2.0) && self.travel >= 30.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn opposed_exit_requires_confirmation_for_a_close_left_handoff() {
        let mut i = Input::default();
        i.ev4 = Some(super::super::Road {
            stock: true,
            mainline: true,
            turn_source: 1,
            ..Default::default()
        });
        i.lateral_active = true;
        i.car.can_valid = true;
        i.car.steering_pressed = true;
        i.car.steering_torque = 1.;
        i.indicator.navigation_valid = true;
        i.indicator.valid = true;
        let mut state = ForkCancel::default();
        for (stamp, turn, cue, d, expected) in [
            (1., 4, "fork right canceled", 99., false),
            (1.1, 0, "none", 0., false),
            (1.5, 3, "fork left prepare", 490., true),
            (1.8, 3, "fork left", 100., true),
            (2., 3, "fork left", 201., false),
            (3., 4, "fork right canceled", 100., false),
            (3.51, 3, "fork left", 40., false),
        ] {
            i.navigation.atc_type = cue.into();
            i.navigation.x_turn_info = turn;
            i.navigation.x_dist_to_turn = d;
            i.indicator.now = stamp;
            state.mask_lamp(&i, 0, 0, 0);
            assert_eq!(state.confirm_left, expected, "{stamp}");
        }
    }
    #[test]
    fn city_receipt_requires_the_same_request_and_actual_lamp_time_and_travel() {
        let mut i = Input::default();
        i.ev4 = Some(super::super::Road {
            city_signal_valid: true,
            ..Default::default()
        });
        let mut signal = CitySignal::default();
        i.indicator.now = 1.;
        assert!(!signal.ready(&i, 2, 0, true));
        i.car.blinker_lamp = 2;
        i.car.v_ego = 10.;
        for n in 1..=40 {
            i.indicator.now = 1. + n as f64 * DT;
            assert!(!signal.ready(&i, 2, 2, true));
        }
        i.ev4.as_mut().unwrap().city_signal_sent = 1_000_000_000;
        for n in 41..=100 {
            i.indicator.now = 1. + n as f64 * DT;
            assert!(!signal.ready(&i, 2, 2, true));
        }
        i.indicator.now += 0.1;
        assert!(signal.ready(&i, 2, 2, true));
        i.ev4.as_mut().unwrap().city_signal_sent = 0;
        assert!(!signal.ready(&i, 2, 2, true));
        assert!(!signal.pending());
    }

    #[test]
    fn non_ev4_kick_city_signal_accepts_physical_hold_json_receipt_and_prepare_cue() {
        let mut i = Input::default();
        i.ev4 = Some(super::super::Road {
            stock: true,
            controlled: false,
            lane: 1,
            count: 2,
            ..Default::default()
        });
        i.navigation.atc_type = "turn right prepare".into();
        i.navigation.x_turn_info = 2;
        i.navigation.x_dist_to_turn = 300.0;
        let mut signal = CitySignal::default();
        assert_eq!(signal.cue(&i, true, false, 500.0, (0, 0)), 0);
        assert_eq!(signal.cue(&i, true, true, 500.0, (0, 0)), 2);

        i.indicator.now = 10.0;
        i.car.v_ego = 15.0;
        assert!(!signal.ready(&i, 2, 0, false));
        let req = signal.request_ns();
        assert_eq!(req, 10_000_000_000);
        i.car.blinker_lamp = 2;
        for n in 1..=42 {
            let now = 10.0 + n as f64 * DT;
            i.indicator.now = now;
            i.indicator.feedback = Some(serde_json::json!({
                "stamp": now - 0.02,
                "mode": 2,
                "city_lane_signal": {
                    "request": req,
                    "direction": "right",
                    "id": "hold-42",
                }
            }));
            let ready = signal.ready(&i, 2, 2, false);
            if n < 41 {
                assert!(!ready, "n={n}");
            } else {
                assert!(ready, "n={n}");
            }
        }
    }
    #[test]
    fn veto_masks_delayed_feedback_but_respects_the_next_lever_press() {
        let mut i = Input::default();
        i.indicator.valid = true;
        i.indicator.navigation_valid = true;
        i.navigation.x_turn_info = 4;
        i.navigation.x_dist_to_turn = 490.;
        let mut cancel = ForkCancel::default();
        assert!(!cancel.mask_lamp(&i, 0, 0, 0));
        i.car.steering_pressed = true;
        i.car.steering_torque = 5.;
        cancel.oppose(&i, 0);
        i.indicator.now += 1.;
        i.car.steering_pressed = false;
        assert!(cancel.mask_lamp(&i, 2, 0, 0));
        i.navigation.x_dist_to_turn = 850.;
        assert!(cancel.mask_lamp(&i, 2, 0, 0));
        assert!(!cancel.mask_lamp(&i, 2, 2, 0));
    }

    #[test]
    fn rolling_hold_only_keeps_an_existing_matching_turn() {
        let mut i = Input::default();
        i.ev4 = Some(super::super::Road {
            lat_enabled: true,
            ..Default::default()
        });
        i.car.v_ego = 0.2;
        i.car.can_valid = true;
        i.indicator.valid = true;
        i.indicator.turn_hold_allowed = true;
        i.navigation.x_turn_info = 1;
        i.navigation.x_dist_to_turn = 39.;
        let step = |s: &mut TurnSignal, i: &Input| s.update(i, "turn left", 1, false, true, 0).0;
        let mut signal = TurnSignal::default();
        i.lateral_active = false;
        assert_eq!(step(&mut signal, &i), 0);
        let check_veto = |change: fn(&mut Input)| {
            let mut signal = TurnSignal::default();
            let mut input = i.clone();
            input.lateral_active = true;
            assert_eq!(step(&mut signal, &input), 1);
            input.lateral_active = false;
            assert_eq!(step(&mut signal, &input), 1);
            change(&mut input);
            assert_eq!(step(&mut signal, &input), 0);
        };
        check_veto(|i| i.indicator.turn_hold_allowed = false);
        check_veto(|i| i.indicator.valid = false);
        check_veto(|i| i.car.can_valid = false);
        check_veto(|i| i.ev4.as_mut().unwrap().lat_enabled = false);
        check_veto(|i| i.car.steer_fault_temporary = true);
        check_veto(|i| i.car.steer_fault_permanent = true);
        check_veto(|i| i.car.v_ego = 0.501);
        check_veto(|i| i.car.v_ego = -0.01);
        check_veto(|i| i.car.drive = false);
        check_veto(|i| i.car.cruise_cancel_state = true);
        check_veto(|i| i.car.trailer_connected = true);
        check_veto(|i| i.car.blinker_lever = 1);
        check_veto(|i| (i.car.left_blinker, i.car.right_blinker) = (true, true));
        check_veto(|i| i.navigation.x_turn_info = 2);
        check_veto(|i| i.navigation.x_turn_info = 0);

        i.lateral_active = true;
        assert_eq!(step(&mut signal, &i), 1);
        i.lateral_active = false;
        i.navigation.x_turn_info = 2;
        assert_eq!(signal.update(&i, "turn right", 0, false, true, 0).0, 0);
    }

    #[test]
    fn a_turn_is_not_rearmed_on_the_same_cue_after_unwind() {
        let mut i = Input::default();
        i.ev4 = Some(super::super::Road::default());
        i.navigation.x_dist_to_turn = 20.;
        i.car.steering_angle_deg = 50.;
        let mut signal = TurnSignal::default();
        assert_eq!(signal.update(&i, "turn left", 0, false, true, 0).0, 1);
        i.car.steering_angle_deg = 15.;
        assert_eq!(signal.update(&i, "turn left", 0, false, true, 0), (0, 1));
        assert_eq!(signal.update(&i, "turn left", 0, false, true, 0), (0, 1));
        i.navigation.x_dist_to_turn = 60.;
        assert_eq!(signal.update(&i, "turn left", 0, false, true, 0).0, 1);
        i.car.blinker_lever = 1;
        assert_eq!(signal.update(&i, "turn left", 0, false, true, 0).0, 0);

        // Non-EV4 (ev4 == None) still works when not prohibited, and respects fork_veto.
        i.car.blinker_lever = 0;
        i.ev4 = None;
        i.navigation.x_dist_to_turn = 100.;
        assert_eq!(signal.update(&i, "turn left", 0, false, true, 1).0, 0);
        assert_eq!(signal.update(&i, "turn left", 0, false, true, 0).0, 1);
    }

    #[test]
    fn city_signal_uses_effective_hybrid_lane_for_prepare_and_outermost() {
        let mut i = Input::default();
        i.car.can_valid = true;
        i.car.v_ego = 15.0;
        i.car.drive = true;
        i.car.turn_signal_driver_valid = true;
        i.car.lane_line_info_mono_time = 9_990_000_000;
        i.indicator.now = 10.0;
        i.navigation.atc_type = "turn right prepare".into();
        i.navigation.x_turn_info = 2;
        i.navigation.x_dist_to_turn = 250.0;
        i.ev4 = Some(super::super::Road {
            stock: true,
            controlled: false,
            rear_available: true,
            ..Default::default()
        });
        let mut sig = CitySignal::default();
        assert_eq!(sig.cue(&i, true, true, 500.0, (2, 4)), 2);
        assert_eq!(sig.cue(&i, true, true, 500.0, (4, 4)), 0);
        i.ev4.as_mut().unwrap().count = 4;
        assert_eq!(sig.cue(&i, true, true, 500.0, (2, 4)), 0);
        i.ev4.as_mut().unwrap().count = 0;

        let mut side = SideState::new("right");
        side.lane_line_info_raw = 15;
        side.dist_to_edge = 5.0;
        side.dist_to_edge_far = 5.0;
        side.lane_available = true;
        side.lane_change_available_geom = true;
        assert!(sig.candidate(&i, &side, 2, true, false, false, false, (2, 4)));
        assert!(!sig.candidate(&i, &side, 2, true, false, false, false, (4, 4)));
    }
}
