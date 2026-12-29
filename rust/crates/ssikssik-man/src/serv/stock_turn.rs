//! Stock navigation may steer, change lanes and light a lamp by itself only while
//! longitudinal control is active, unless `VehicleNaviAllowWithoutLong` is on
//! (carrot ca353b97a `tbt_signal.StockTurnResumeGuard`).

/// Does not join a close intersection turn when longitudinal control returns mid-steer.
#[derive(Clone, Debug, serde::Serialize)]
pub struct StockTurnResumeGuard {
    was_active: bool,
    #[serde(skip)]
    continuing_side: i64,
    blocked_side: i64,
    last_seen: f64,
}

impl Default for StockTurnResumeGuard {
    fn default() -> Self {
        Self {
            was_active: false,
            continuing_side: 0,
            blocked_side: 0,
            last_seen: f64::NEG_INFINITY,
        }
    }
}

impl StockTurnResumeGuard {
    const NEAR_M: f64 = 30.;
    const TURN_ANGLE_DEG: f64 = 45.;
    const GAP_S: f64 = 1.;
    const NEW_TURN_M: f64 = 40.;

    pub fn blocked(
        &mut self,
        now: f64,
        required: bool,
        active: bool,
        side: i64,
        distance: f64,
        angle: f64,
    ) -> bool {
        self.blocked_with_hold(now, required, active, (side, distance), angle, false)
    }

    pub(super) fn blocked_with_hold(
        &mut self,
        now: f64,
        required: bool,
        active: bool,
        turn: (i64, f64),
        angle: f64,
        held_only: bool,
    ) -> bool {
        let (side, distance) = turn;
        if !required {
            self.was_active = false;
            self.continuing_side = 0;
            self.blocked_side = 0;
            return false;
        }
        let near = matches!(side, 1 | 2) && (0. ..=Self::NEAR_M).contains(&distance);
        // Brief missing TBT packets and steering returning to center do not create a new maneuver.
        let new_turn = side > 0 && (side != self.blocked_side || distance > Self::NEW_TURN_M);
        if self.blocked_side != 0
            && (new_turn || !(0. ..=Self::GAP_S).contains(&(now - self.last_seen)))
        {
            self.blocked_side = 0;
        }
        if near && active && !self.was_active && angle.abs() >= Self::TURN_ANGLE_DEG {
            self.blocked_side = side;
        }
        self.was_active = active;
        // A retained turn can only continue an uninterrupted maneuver.
        let city = matches!(side, 1 | 2);
        let continuing =
            self.continuing_side == side && (0. ..=Self::GAP_S).contains(&(now - self.last_seen));
        let blocked = !active
            || self.blocked_side != 0
            || (city && (held_only || distance < 0.) && !continuing);
        self.continuing_side = if city && !blocked && -35. < distance && distance <= 35. {
            side
        } else {
            0
        };
        if self.continuing_side != 0 || self.blocked_side != 0 && side == self.blocked_side {
            self.last_seen = now;
        }
        blocked
    }

    pub(super) fn interrupted(&self, side: i64) -> bool {
        self.continuing_side != side
    }
}

#[cfg(test)]
mod tests {
    use super::StockTurnResumeGuard;

    #[test]
    fn a_turn_already_being_steered_is_left_to_the_driver() {
        let mut g = StockTurnResumeGuard::default();
        assert!(g.blocked(0., true, false, 1, 20., 0.));
        // Longitudinal control returns with the wheel already turned.
        assert!(g.blocked(0.1, true, true, 1, 15., 60.));
        // Neither the wheel returning nor a short gap starts another maneuver.
        assert!(g.blocked(0.2, true, true, 1, 5., 0.));
        assert!(g.blocked(0.8, true, true, -1, 0., 0.));
        assert!(g.blocked(1.0, true, true, 1, 3., 0.));
        // A distant turn does.
        assert!(!g.blocked(1.1, true, true, 1, 41., 0.));
    }

    #[test]
    fn a_straight_wheel_a_far_turn_or_the_option_do_not_block() {
        let mut g = StockTurnResumeGuard::default();
        assert!(!g.blocked(0., true, true, 1, 20., 44.));
        g = StockTurnResumeGuard::default();
        assert!(!g.blocked(0., true, true, 1, 31., 90.));
        g = StockTurnResumeGuard::default();
        assert!(g.blocked(0., true, true, 2, 30., -45.));
        assert!(!g.blocked(0.1, false, false, 2, 30., -45.));
        g = StockTurnResumeGuard::default();
        assert!(g.blocked(0., true, true, 2, 30., -45.));
        assert!(!g.blocked(1.1, true, true, -1, 0., 0.));
    }
}
