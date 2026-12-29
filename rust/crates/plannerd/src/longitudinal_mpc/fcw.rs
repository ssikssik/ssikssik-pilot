//! A lane change may temporarily lift the lead obstacle while the original
//! vehicle is still directly ahead. Check the last FCW grid interval for
//! continuity, independently of the strike counter and acceleration limits.
use super::trajectory::TIMES;
use crate::radar::Radar;

pub(super) const CRASH_DISTANCE: f64 = 0.25;
const END: usize = 8;
const _: () = assert!(TIMES[END] < 5. && TIMES[END + 1] >= 5.);
const FRESH_NS: u64 = 100_000_000;
const FRAME_NS: u64 = 50_000_000;
// Radar and planner may sample ego speed 100 ms apart. Allow a change
// of 10 m/s² over the full freshness window for this supplemental check.
const MAX_SPEED_RESIDUAL: f64 = 1.;

#[derive(Clone, Copy)]
struct Edge {
    gap: f64,
    closing: f64,
}

#[derive(Clone, Copy)]
struct Lead {
    track: i32,
    radar: u64,
    model: u64,
    car: u64,
    distance: f64,
    closing: f64,
    y: f64,
    path: f64,
    lateral_speed: f64,
}

impl Lead {
    fn selected(state: &Radar, speed: f64, model: u64, radar: u64, car: u64) -> Option<Self> {
        let lead = &state.lead_one;
        // Require both lateral estimates inside the central metre used in
        // overtake path matching throughout this additional frame.
        let lateral_speed = lead.v_lat.abs();
        let bound = 1. - lateral_speed * (FRAME_NS as f64 * 1e-9);
        if state.radar_fault
            || state.lead_two.status
            || state.cut_in
            || state.closing_merge
            || state.lead_cut_in_risk.status
            || !lead.status
            || !lead.radar
            || lead.radar_track_id <= 0 // Hyundai reserves ID zero for SCC.
            || !(0.9 < lead.model_prob && lead.model_prob <= 1.)
            || lead.cut_out_confidence != 0.
            || lead.cut_out_time != 0.
            || lead.v_lead_k != lead.v_lead
            || lead.a_lead_k != lead.a_lead
            || ((speed - lead.v_lead) + lead.v_rel).abs() > MAX_SPEED_RESIDUAL
            || !(0. ..=1.5).contains(&lead.a_lead_tau)
            || !(lead.d_path.abs() < bound && lead.y_rel.abs() < bound)
            || ![speed, lead.d_rel, lead.v_rel, lead.v_lead, lead.a_lead_k, lead.a_rel, lead.j_lead, lead.score]
                .iter().all(|x| x.is_finite())
            || lead.d_rel <= 0.
            || lead.v_rel >= -0.2
            || lead.v_lead <= 0.
            || speed - lead.v_lead <= 0.2
        {
            return None;
        }
        Some(Self {
            track: lead.radar_track_id,
            radar,
            model,
            car,
            distance: lead.d_rel,
            closing: -lead.v_rel,
            y: lead.y_rel,
            path: lead.d_path,
            lateral_speed,
        })
    }

    fn continues(self, last: Self) -> bool {
        let dt = self.radar.saturating_sub(last.radar);
        let time = dt as f64 * 1e-9;
        // Allow the same residual on each axis after accounting for motion.
        let side = self.lateral_speed.max(last.lateral_speed) * time + CRASH_DISTANCE;
        self.track == last.track
            && (1..=FRESH_NS).contains(&dt)
            && (1..=FRESH_NS).contains(&self.model.saturating_sub(last.model))
            && (1..=FRESH_NS).contains(&self.car.saturating_sub(last.car))
            && last.distance > self.distance
            && last.distance - self.distance
                <= self.closing.max(last.closing) * time + CRASH_DISTANCE
            && (self.y - last.y).abs() <= side
            && (self.path - last.path).abs() <= side
    }
}

#[derive(Clone, Copy)]
struct Observation {
    lead: Lead,
    edge: Edge,
    strikes: u64,
}

impl Observation {
    fn continues(self, last: Self) -> bool {
        if self.strikes != last.strikes + 1
            || !self.lead.continues(last.lead)
            || self.edge.gap >= last.edge.gap
            || self.edge.gap >= CRASH_DISTANCE
        {
            return false;
        }
        // Align the first prediction with the next observation by no more
        // than one 20 Hz frame. The other two must pass the original test.
        let dt = (self.lead.radar - last.lead.radar)
            .min(self.lead.model - last.lead.model)
            .min(FRAME_NS) as f64
            * 1e-9;
        self.strikes == 2 || last.edge.gap - last.edge.closing * dt < CRASH_DISTANCE
    }
}

#[derive(Default)]
pub(crate) struct Boundary {
    raw: Option<Lead>,
    edge: Option<Edge>,
    previous: Option<Observation>,
}

impl Boundary {
    // Observe every received selection, including polls with no solve.
    // A dropped selection may invalidate a chain, never add a strike.
    pub(crate) fn receive(
        &mut self,
        now: u64,
        [model, radar]: [u64; 2],
        [md, car]: [u64; 2],
        state: &Radar,
        speed: f64,
        valid: bool,
    ) {
        let prior = self.raw.take();
        let valid = valid
            && md == model
            && fresh(now, radar)
            && fresh(radar, md)
            && fresh(radar, car)
            && fresh(now, car);
        self.raw = if valid {
            Lead::selected(state, speed, model, radar, car)
        } else {
            None
        };
        if !self
            .raw
            .zip(prior)
            .is_some_and(|(new, old)| new.continues(old))
        {
            self.previous = None;
        }
    }

    pub(super) fn prepare(&mut self, lead: &[[f64; 2]; 13], ego: &[[f64; 3]; 13]) {
        let gap = |i: usize| lead[i][0] - ego[i][0];
        let end = gap(END);
        let velocity = ego[END][1] - lead[END][1];
        let before = (gap(END - 1) - end) / (TIMES[END] - TIMES[END - 1]);
        let after = (end - gap(END + 1)) / (TIMES[END + 1] - TIMES[END]);
        self.edge = (end.is_finite()
            && velocity.is_finite()
            && velocity > 0.
            && before.is_finite()
            && after.is_finite()
            && before > 0.
            && after > 0.)
            .then_some(Edge {
                gap: end,
                closing: before.min(after).min(velocity),
            });
    }

    pub(crate) fn observe(
        &mut self,
        now: u64,
        model: u64,
        radar: u64,
        state: &Radar,
        speed: f64,
        strikes: u64,
    ) {
        let last = self.previous.take();
        let (Some(edge), Some(raw)) = (self.edge.take(), self.raw) else {
            return;
        };
        if strikes > 2
            || !fresh(now, radar)
            || !fresh(now, model)
            || !fresh(now, raw.car)
            || raw.radar != radar
            || raw.model != model
            || raw.track != state.lead_one.radar_track_id
        {
            return;
        }
        // A live overlay can change kinematics after the original selection.
        let Some(lead) = Lead::selected(state, speed, model, radar, raw.car) else {
            return;
        };
        let sample = Observation {
            lead,
            edge,
            strikes,
        };
        if (strikes == 0 && edge.gap >= CRASH_DISTANCE)
            || last.is_some_and(|old| sample.continues(old))
        {
            self.previous = Some(sample);
        }
    }

    pub(crate) fn warning(&self, now: u64, model: u64, radar: u64) -> bool {
        self.previous.is_some_and(|s| {
            s.strikes == 2
                && s.edge.gap <= 0.
                && s.lead.model == model
                && s.lead.radar == radar
                && self.raw.is_some_and(|r| r.radar == radar)
                && fresh(now, radar)
                && fresh(now, model)
                && fresh(now, s.lead.car)
        })
    }
}

fn fresh(now: u64, stamp: u64) -> bool {
    stamp != 0 && now.checked_sub(stamp).is_some_and(|age| age <= FRESH_NS)
}

#[cfg(test)]
mod tests;
