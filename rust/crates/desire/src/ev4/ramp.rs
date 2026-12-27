//! Distinguish entry onto a single stock IC branch from another preparation
//! lane change when the OEM supplies no lane numbers.
use super::{can_now, Input, Policy, Road, SideState, State, SOLID_HOLD_S};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Opening {
    Ordinary,
    AfterPreparation,
}

fn same_stock_fork(i: &Input, r: &Road, remaining: f64) -> bool {
    let d = i.navigation.x_dist_to_turn;
    r.stock
        && !r.guidance.external
        && r.guidance.turn == 4
        && matches!(
            i.navigation.atc_type.as_str(),
            "fork right prepare" | "fork right"
        )
        && i.navigation.x_turn_info == 4
        && r.turn_source == 1
        && r.turn_display_type == 0x42
        && !r.turn_unconfirmed
        && r.controlled
        && !r.controlled_access_or_motorway
        && !r.mainline
        && !r.prohibited
        && r.lane == 0
        && r.count == 0
        && r.is_exit
        && r.junction_side == 2
        && d > 0.
        && r.junction_distance > 0.
        && (d - r.junction_distance).abs() <= 15.
        && (remaining - r.junction_distance).abs() <= 15.
}

#[derive(Default)]
pub(super) struct Preparation {
    distance: f64,
    completed: bool,
    first: u64,
    stamp: u64,
    samples: u8,
    width: Option<(f64, f64)>,
}

impl Preparation {
    fn observe(
        &mut self,
        i: &Input,
        side: Option<&SideState>,
        clear: bool,
        since_solid: f64,
    ) -> bool {
        // Count distinct white observations, with both width probes in the same
        // uninterrupted opening. A stale sample or a veto discards the run.
        let stamp = i.car.lane_line_info_mono_time;
        // Before the width checks, one camera packet can span two model
        // frames. It cannot increment the sample count or admit a move.
        if clear
            && self.samples > 0
            && stamp == self.stamp
            && self.width.is_none()
            && Policy::right_ramp_opening(&i.model)
        {
            return false;
        }
        let delta = stamp.saturating_sub(self.stamp);
        self.stamp = stamp;
        if !clear || !(1..=100_000_000).contains(&delta) {
            self.samples = 0;
            self.width = None;
        }
        let Some(side) = side.filter(|_| clear && delta > 0) else {
            return false;
        };
        let near = side.dist_to_edge;
        let far = side.dist_to_edge_far;
        let wide = near.is_finite() && far.is_finite() && near > 2.5 && far > 2.5;
        let pair = self.width.is_some() && wide && side.edge_count.true_count >= 2;
        // Only a second, non-narrowing width probe can confirm an established
        // diverge with a slightly noisier edge. It cannot extend the run.
        let confirm = self.samples >= 5
            && side.edge_count.true_count == 2
            && self.width.is_some_and(|(n, f)| near >= n && far >= f);
        if Policy::right_ramp_opening(&i.model) {
            if self.samples == 0 {
                self.first = stamp;
            }
            self.samples = self.samples.saturating_add(1);
            self.width = wide.then_some((near, far));
        } else {
            self.samples = 0;
            self.width = None;
            // The model reports Float32. A reported 0.90 must fail the bound.
            if !confirm || !Policy::ramp_shape(&i.model, f64::from(0.9_f32)) {
                return false;
            }
        }
        pair && since_solid >= 0.35
            && stamp.saturating_sub(self.first) >= 200_000_000
            && (confirm || self.samples >= 5)
    }
}

impl Policy {
    pub(crate) fn begin_ramp_preparation(&mut self, i: &Input, right_preparation: bool) {
        self.prepared_ramp = i
            .ev4
            .as_ref()
            .filter(|r| {
                right_preparation
                    && i.navigation.atc_type == "fork right prepare"
                    && same_stock_fork(i, r, i.navigation.x_dist_to_turn)
            })
            .map(|r| Preparation {
                distance: r.junction_distance,
                ..Preparation::default()
            });
    }

    pub(super) fn track_ramp(&mut self, i: &Input, r: &Road, state: State) {
        let Some(prep) = self.prepared_ramp.as_mut() else {
            return;
        };
        if !matches!(state, State::Starting | State::Finishing) && !prep.completed
            || prep.completed && !r.isolated_right_fork
            || self.prepare_side != 2
            || self.started_lane != Some((2, 0))
            || i.car.steering_pressed
            || i.car.blinker_lever != 0
            || !r.cruise
            || !same_stock_fork(i, r, self.remaining)
            || r.junction_distance > prep.distance
        {
            self.prepared_ramp = None;
        } else {
            prep.distance = r.junction_distance;
        }
    }

    pub(super) fn finish_ramp_preparation(&mut self, i: &Input, completed: bool, crossed: bool) {
        if let Some(p) = self.prepared_ramp.as_mut() {
            p.completed =
                completed && crossed && i.ev4.as_ref().is_some_and(|r| r.isolated_right_fork);
        }
    }

    pub(crate) fn update_ramp_opening(
        &mut self,
        i: &Input,
        side: Option<&SideState>,
        clear: bool,
    ) -> Option<Opening> {
        let ordinary = clear && i.ev4.as_ref().is_some_and(|r| self.previous_crossed(r, 2));
        self.ramp_open_count = if ordinary && Self::right_ramp_opening(&i.model) {
            self.ramp_open_count.saturating_add(1)
        } else {
            0
        };
        if self.ramp_open_count > 4
            && side.is_some_and(|s| {
                s.edge_count.true_count >= 2 && s.dist_to_edge > 2.5 && s.dist_to_edge_far > 2.5
            })
        {
            return Some(Opening::Ordinary);
        }
        let prep = self.prepared_ramp.as_mut().filter(|p| p.completed)?;
        let p = &self.position;
        let last_lane = p.sensor && p.confidence >= 75 && p.lane > 0 && p.lane == p.count;
        let age = can_now(i) - i.car.lane_line_info_mono_time as f64 * 1e-9;
        let clear = clear && age < 0.15 && self.crossing.since >= 0. && last_lane;
        let since_solid = i.indicator.now - (self.solid_until[1] - SOLID_HOLD_S);
        prep.observe(i, side, clear, since_solid)
            .then_some(Opening::AfterPreparation)
    }
}
