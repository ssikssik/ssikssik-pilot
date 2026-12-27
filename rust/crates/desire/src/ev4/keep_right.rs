//! Timed return from lane 1, or one confirmed step toward lane 2 on EV4 mainlines.
use super::{Move, Road};
use crate::{
    side::SideState,
    types::{Config, Input, State, DT},
};

#[derive(Default)]
pub(super) struct KeepRight {
    origin: Option<(u8, u8)>,
    expected: Option<(u8, u8)>,
    arrival: f64,
    dwell: f64,
    clear: f64,
    pub(super) cooldown: f64,
    pub active: bool,
    until: f64,
}
impl KeepRight {
    pub fn left(&self) -> bool {
        self.origin.is_some_and(|(lane, _)| lane > 2)
    }
    pub fn admitted(&mut self) {
        if let Some((lane, count)) = self.origin {
            self.expected = Some((if lane == 1 { 2 } else { lane - 1 }, count));
            self.arrival = 0.;
        }
    }
    pub fn waiting(&self) -> bool {
        self.active || self.dwell > 0.
    }
    pub fn tick(&mut self) {
        self.cooldown = (self.cooldown - DT).max(0.);
    }
    pub fn reset(&mut self) {
        self.origin = None;
        self.arrival = 0.;
        self.dwell = 0.;
        self.clear = 0.;
        self.active = false;
    }
    pub fn clear_gap(&mut self) {
        self.clear = 0.;
    }
    pub(super) fn timed_active(&self) -> bool {
        self.active && self.origin.is_none()
    }
    pub(super) fn start_cooldown(&mut self, setting: i32, cancelled: bool) {
        self.cooldown =
            self.cooldown
                .max(f64::from(setting).max(if cancelled { 60. } else { 30. }));
    }
    pub fn finish(&mut self, setting: i32, cancelled: bool) {
        if self.active && (cancelled || self.origin.is_none()) {
            self.start_cooldown(setting, cancelled);
        }
        self.reset();
    }
    #[cfg(test)]
    pub(super) fn cooldown(&self) -> f64 {
        self.cooldown
    }
    #[cfg(test)]
    pub(super) fn dwell(&self) -> f64 {
        self.dwell
    }
    pub fn update(
        &mut self,
        i: &Input,
        r: &Road,
        current: (u8, u8),
        cfg: &Config,
        sides: [&SideState; 2],
        state: State,
        gap: bool,
    ) -> bool {
        if cfg.ev4.keep_right_time <= 0
            || !r.cruise
            || !r.controlled
            || r.junction
            || i.car.v_ego < 60. / 3.6
            || self.cooldown > 0.
        {
            self.reset();
            return false;
        }
        if cfg.ev4.prefer_second {
            let turn = &r.guidance;
            if !r.second_lane_valid(Move::KeepRight, current)
                || r.turn_unconfirmed
                || (turn.distance > 0. && turn.distance <= 2000. && !matches!(turn.turn, -1 | 9))
            {
                self.reset();
                return false;
            }
            if let Some(expected) = self.expected {
                if state != State::Off || (current != expected && current.0 != 2) {
                    self.reset();
                    return false;
                }
                self.arrival += DT;
                if self.arrival >= 1. {
                    self.expected = None;
                }
            }
            if current.0 == 2 {
                self.origin = None;
                self.active = false;
                self.dwell = 0.;
                self.clear = 0.;
                return false;
            }
            if self.origin != Some(current) {
                self.reset();
                if state != State::Off {
                    return false;
                }
                self.origin = Some(current);
            }
        } else if self.origin.is_some() {
            self.reset();
        }
        if self.active {
            if !gap || i.indicator.now >= self.until {
                self.active = false;
                self.clear = 0.;
            }
            return self.active;
        }
        if state != State::Off {
            self.clear = 0.;
            return false;
        }
        let [left, right] = sides;
        let in_first = (right.lane_available || right.edge_available)
            && if r.known() && r.count >= 2 {
                r.lane == 1
            } else {
                left.lane_exist_count.counter <= 0
                    && !left.lane_change_available_geom
                    && left.dist_to_edge < 3.2
                    && i.model.lane_line_probs[0] < 0.3
            };
        if !cfg.ev4.prefer_second && !in_first {
            self.dwell = if left.lane_available {
                0.
            } else {
                (self.dwell - 2. * DT).max(0.)
            };
            self.clear = 0.;
            return false;
        }
        self.dwell += DT;
        self.clear = if self.dwell >= f64::from(cfg.ev4.keep_right_time)
            && gap
            && (!cfg.ev4.prefer_second || self.expected.is_none())
        {
            self.clear + DT
        } else {
            0.
        };
        self.active = self.clear >= 3.;
        if self.active {
            self.until = i.indicator.now + super::pulse_duration(cfg);
        }
        self.active
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finish_preserves_existing_larger_cooldown_and_long_setting() {
        let mut kr = KeepRight {
            active: true,
            cooldown: 120.,
            ..Default::default()
        };
        kr.finish(90, true);
        assert!(!kr.active);
        assert_eq!(kr.cooldown, 120.);

        kr.active = true;
        kr.cooldown = 0.;
        kr.finish(90, true);
        assert_eq!(kr.cooldown, 90.);

        kr.active = true;
        kr.cooldown = 0.;
        kr.finish(15, true);
        assert_eq!(kr.cooldown, 60.);

        kr.active = true;
        kr.cooldown = 0.;
        kr.finish(15, false);
        assert_eq!(kr.cooldown, 30.);

        kr.active = true;
        kr.cooldown = 75.;
        kr.finish(15, false);
        assert_eq!(kr.cooldown, 75.);
    }

    #[test]
    fn pre_lane_change_abort_preserves_dwell_and_reconfirms_clear_only() {
        let mut kr = KeepRight::default();
        let mut i = Input::default();
        i.car.v_ego = 80. / 3.6;
        let r = Road {
            cruise: true,
            controlled: true,
            lane: 1,
            count: 3,
            ..Default::default()
        };
        let mut cfg = Config::default();
        cfg.ev4.keep_right_time = 20;
        let mut left = SideState::new("left");
        let mut right = SideState::new("right");
        left.lane_available = false;
        right.lane_available = true;
        let sides = [&left, &right];

        // Accumulate 20 s dwell + 3 s clear to arm keep_right.
        let mut armed = false;
        for _ in 0..480 {
            i.indicator.now += DT;
            if kr.update(&i, &r, (r.lane, r.count), &cfg, sides, State::Off, true) {
                armed = true;
                break;
            }
        }
        assert!(armed);
        let dwell_at_arm = kr.dwell();
        assert!(dwell_at_arm >= 20.);

        // Abort during PreLaneChange when gap drops: dwell is preserved, clear resets.
        i.indicator.now += DT;
        assert!(!kr.update(&i, &r, (r.lane, r.count), &cfg, sides, State::PreLaneChange, false));
        assert!(!kr.active);
        assert_eq!(kr.clear, 0.);
        assert_eq!(kr.dwell(), dwell_at_arm);

        // Once gap returns in State::Off, re-arming needs only 3 s clear (~60 frames), not 20 s dwell.
        let mut frames = 0;
        for _ in 0..70 {
            i.indicator.now += DT;
            frames += 1;
            if kr.update(&i, &r, (r.lane, r.count), &cfg, sides, State::Off, true) {
                break;
            }
        }
        assert!(kr.active);
        assert!(
            (59..=62).contains(&frames),
            "expected ~60 frames clear only, got {frames}"
        );

        // Pulse timeout abort (now >= until) also preserves dwell.
        let dwell_before_timeout = kr.dwell();
        i.indicator.now += 1.0;
        assert!(!kr.update(&i, &r, (r.lane, r.count), &cfg, sides, State::PreLaneChange, true));
        assert!(!kr.active);
        assert_eq!(kr.clear, 0.);
        assert_eq!(kr.dwell(), dwell_before_timeout);
    }
}
