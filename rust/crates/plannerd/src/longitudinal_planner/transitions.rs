//! One-sided limits on the final cruise output. Never feed these back into
//! the MPC state or into the next cycle's lead and closing-merge decisions.
use super::{CarrotPlanner, Input, LongitudinalPlanner};
use crate::types::{MpcSource, PlannerMode};
use openpilot_cereal::custom_capnp::carrot_man;

/// Confirm an existing stock selection against its live distance and speed.
/// Missing, ambiguous and unselected warnings must not create a constraint.
pub fn selected_goal(nav: carrot_man::Reader<'_>, bump_distance: f64) -> Option<(f64, f64)> {
    if nav.get_external_route_active() {
        return None;
    }
    let source = nav.get_desired_source().ok()?.to_str().ok()?;
    let distance = match source {
        "hda_atc"
            if nav.get_vehicle_navi_atc_active() && matches!(nav.get_x_turn_info(), 1 | 2) =>
        {
            f64::from(nav.get_x_dist_to_turn())
        }
        "hda_bump" => bump_distance,
        _ => return None,
    };
    let candidates = nav.get_deceleration_candidates().ok()?;
    if !(distance > 0. && distance <= 150.) || candidates.len() > 16 {
        return None;
    }
    let mut found = None;
    for c in candidates {
        if c.get_source().ok()?.to_str().ok()? != source {
            continue;
        }
        let target = f64::from(c.get_target_kph());
        let d = f64::from(c.get_distance_m());
        let speed = f64::from(c.get_speed_kph());
        if found.is_some()
            || !(10. ..=35.).contains(&target)
            || !(d > 0. && d <= 150. && (d - distance).abs() <= 3.)
            || !(0. ..=1.).contains(&(speed - f64::from(nav.get_desired_speed())).abs())
        {
            return None;
        }
        found = Some((target, d));
    }
    found
}

#[derive(Clone, Copy)]
struct Approach {
    stamp: u64,
    bump: bool,
    want: f64,
    goal: Option<(f64, f64)>,
}

#[derive(Default)]
struct Bump {
    since: u64,
    last_nav: u64,
    sightings: u8,
    release: u64,
    limit: f64,
    nearest: f64,
    active: bool,
}

impl Bump {
    fn cap(&mut self, stamp: u64, nav: Approach, speed: f64, previous: f64) -> Option<f64> {
        if nav.stamp == 0
            || !stamp
                .checked_sub(nav.stamp)
                .is_some_and(|age| age <= 200_000_000)
            || nav.stamp < self.last_nav
            || !(4. ..=14.).contains(&speed)
            || !(nav.want > 0. && nav.want <= 200.)
        {
            *self = Self::default();
            return None;
        }
        if self.last_nav != 0 && nav.stamp - self.last_nav > 200_000_000 {
            *self = Self::default();
        }
        let fresh = self.last_nav != nav.stamp;
        self.last_nav = nav.stamp;
        // Arm only on a sustained, selected bump at its endpoint.
        if nav.bump
            && nav
                .goal
                .is_some_and(|(target, d)| d <= 12. && (nav.want - target).abs() <= 2.)
        {
            if self.since == 0 {
                self.since = nav.stamp;
            }
            self.sightings = self.sightings.saturating_add(u8::from(fresh));
            self.nearest = 0.;
            self.limit = nav.want;
            self.release = 0;
            self.active = false;
            return None;
        }
        if self.since != 0 {
            if self.sightings >= 4
                && nav.stamp - self.since >= 200_000_000
                && nav.want >= self.limit + 4.
            {
                self.release = nav.stamp;
            }
            self.since = 0;
            self.sightings = 0;
        }
        if self.release == 0 {
            return None;
        }
        let age = stamp - self.release;
        // A second bump may take several navigation updates to become controlling.
        if age > 8_000_000_000 || (!self.active && age > 1_250_000_000) {
            *self = Self::default();
            return None;
        }
        let Some((target, distance)) = nav.goal.filter(|(_, d)| *d > 12. && *d <= 145.) else {
            if self.active {
                *self = Self::default();
            }
            return None;
        };
        // Do not transfer the old release to a different or faster goal.
        // Allow the same +/-3 m position tolerance on both observations.
        if target > self.limit + 3. || (self.active && distance > self.nearest + 6.) {
            *self = Self::default();
            return None;
        }
        if !self.active && (nav.want < self.limit + 4. || previous > 0.1) {
            return None;
        }
        self.nearest = if self.active {
            self.nearest.min(distance)
        } else {
            distance
        };
        self.active = true;
        // Reserve 3 s plus braking distance at 1 m/s². Scale propulsion
        // with the time left, never replace the planner braking profile.
        let reserve = (speed.powi(2) - (target / 3.6).powi(2)).max(0.) / 2.;
        Some(0.35 * ((distance - reserve) / speed - 3.).clamp(0., 9.) / 9.)
    }
}

#[derive(Default)]
pub(super) struct Transitions {
    pub(super) unshaped: Option<f64>,
    stamp: u64,
    previous: f64,
    recovering: bool,
    last_limit: u64,
    speed_trim: f64,
    bump_trim: f64,
    positive_error: f64,
    handoff: bool,
    bump: Bump,
}

struct Tick {
    stamp: u64,
    requested: f64,
    target_speed: f64,
    acceleration: f64,
    fcw: bool,
    speed: f64,
    rise: f64,
    cap: f64,
    approach: Option<Approach>,
    margin: Option<f64>,
    takeover: bool,
    release_rate: Option<f64>,
}

impl Transitions {
    fn step(&mut self, tick: Tick) -> (f64, f64) {
        let Tick {
            stamp,
            requested,
            target_speed,
            acceleration,
            fcw,
            speed,
            rise,
            cap,
            mut approach,
            mut margin,
            takeover,
            release_rate,
        } = tick;
        let elapsed = if self.stamp == 0 {
            0
        } else {
            stamp.saturating_sub(self.stamp)
        };
        self.stamp = stamp;
        if !(1..=150_000_000).contains(&elapsed)
            || ![requested, target_speed, acceleration, speed]
                .iter()
                .all(|f| f.is_finite())
            || (fcw
                && !((self.recovering || self.handoff || self.speed_trim > 0.) && requested > 0.))
        {
            *self = Self {
                stamp,
                previous: if requested.is_finite() { requested } else { 0. },
                ..Self::default()
            };
            return (requested, target_speed);
        }
        let dt = f64::from(u32::try_from(elapsed).unwrap_or_default()) * 1e-9;
        let previous = self.previous;
        let mut result = requested;
        if takeover {
            // Keep an active goal only while still selected and corroborated.
            // Never arm a new bump or passing limit under a signal, merge or lead.
            self.handoff = true;
            margin = None;
            approach =
                approach.filter(|n| self.bump.active && n.goal.is_some_and(|(_, d)| d > 12.));
        }
        if fcw {
            // An alert must not release an existing propulsion cap upwards.
            self.handoff = true;
            self.bump = Bump::default();
            result = result.min(previous.max(0.));
        } else if let Some(nav) = approach {
            if let Some(bound) = self.bump.cap(stamp, nav, speed, previous) {
                // Only unwind existing braking, for at most one second and
                // by at most 0.5 m/s² relative to the request.
                // Do not prolong a separate owner's brake after it releases.
                if !self.handoff && stamp - self.bump.release <= 1_000_000_000 && previous < 0. {
                    result = requested.min((requested - 0.5).max(previous + 1.5 * dt));
                }
                result = result.min(bound.max(previous - 1.25 * dt));
            }
        } else {
            self.bump = Bump::default();
        }
        // The gap already projects 1.5 s ahead. A second time-based
        // projection would cut boost even during a clean pass.
        if let Some(room) = margin.filter(|d| *d > 0. && *d < 1.5 && requested > 0. && !fcw) {
            result = result.min((previous - 1.5 * dt).max(cap * room / 1.5));
        }
        if (self.recovering || self.handoff) && result > 0. {
            // Ease back into ordinary cruise after navigation or the lead clears.
            let recovery = if self.bump.active || margin.is_some() {
                rise
            } else {
                rise.min(0.5)
            };
            // Mirror the active yield from published propulsion, without
            // feeding MPC state or creating a new braking request.
            let bound = release_rate.map_or(previous.max(0.) + recovery * dt, |rate| {
                (previous - rate * dt).max(0.)
            });
            result = result.min(bound);
        }
        self.recovering = result < requested;
        self.previous = result;

        // The speed loop would otherwise replace the acceleration we just
        // removed. Trim positive error only, then blend it back gradually.
        let excess = (target_speed - speed).max(0.);
        if self.recovering {
            self.last_limit = stamp;
        }
        let braking = self.bump.active
            && result < 0.
            && self.last_limit != 0
            && stamp.saturating_sub(self.last_limit) <= 1_000_000_000;
        let prior_trim = self.speed_trim.max(self.bump_trim);
        self.speed_trim = if braking || (self.recovering && result == 0.) {
            excess
        } else if self.recovering {
            excess.min(self.speed_trim + dt)
        } else {
            excess.min((self.speed_trim - 0.35 * dt).max(0.))
        };
        let mut corrected = target_speed - self.speed_trim;
        if braking && excess > 0. {
            // The measured speed can still fall during the next planner
            // period. Allow 0.01 m/s for speed quantisation at 20 Hz.
            corrected =
                corrected.min((speed + acceleration.clamp(-1.5, -0.2) * dt.min(0.05)).max(0.));
        }
        if self.handoff {
            // A short signal request may trim vTargetNow to ego speed. Do
            // not restore all the removed PID error in one sample on release.
            let growth = if self.recovering || fcw || release_rate.is_some() {
                0.
            } else {
                0.35 * dt
            };
            corrected = corrected.min(speed + self.positive_error + growth);
            self.handoff = release_rate.is_some() || self.recovering || corrected < target_speed;
        }
        self.positive_error = (corrected - speed).max(0.);

        // Do not feed the published bump adjustment back into the state
        // that admits or ends handoff to a lead, signal or FCW.
        self.bump_trim = 0.;
        if self.bump.active
            && !takeover
            && !self.handoff
            && margin.is_none()
            && release_rate.is_none()
            && result > 0.
        {
            let falling = !self.recovering
                && result < previous
                && self.last_limit != 0
                && stamp.saturating_sub(self.last_limit) <= 200_000_000;
            self.bump_trim = excess.min(if falling {
                prior_trim
            } else {
                (prior_trim - 0.35 * dt).max(0.)
            });
            if self.recovering && corrected > speed && acceleration < -0.5 {
                // Account for half a period of falling speed between plans.
                let drift = (-acceleration - 0.5).min(1.5) * 0.5 * dt.min(0.05);
                corrected = (corrected - drift.min(0.25 * result)).max(speed);
            }
            corrected = corrected.min(target_speed - self.bump_trim);
        }
        (result, corrected)
    }
}

impl LongitudinalPlanner {
    pub(super) fn limit_transitions(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        stamp: u64,
        blocked: bool,
        predecel: bool,
    ) {
        let profile = self.vehicle.profile;
        let car = input.carrot.car;
        let radar = input.carrot.radar;
        let closing = radar.closing_merge;
        let hazard = closing || predecel || radar.lead_cut_in_risk.status || radar.cut_in;
        let takeover = hazard
            || carrot.prepare_control_active
            || self.model_course_active
            || matches!(self.mpc.source, MpcSource::Lead0 | MpcSource::Lead1);
        if blocked
            || !profile.accel_transitions
            || !profile.propulsion_guard
            || profile.lane_change_rise_mps3 <= 0.
            || !self.vehicle.longitudinal_control
            || self.mpc.mode != PlannerMode::Acc
            || self.mpc.source == MpcSource::E2e
            || self.mpc.solution_status != 0
            || self.should_stop
            || self.coasting_target > 0.
            || !input.enabled
            || !input.long_active_checks
            || !input.closing_merge_checks
            || !input.carrot.lane_valid
            || stamp == 0
            || stamp
                .checked_sub(input.carrot.car_ns)
                .is_none_or(|age| age > 150_000_000)
            || !car.can_valid
            || !car.drive
            || car.paddle_pause
            || car.regen_braking
            || !car.is_forward_driving()
            || car.gas_pressed
            || car.brake_pressed
            || car.standstill
            || car.brake_hold_active
            || car.paddle_stop_active
            || car.soft_hold_active != 0
            || carrot.soft_hold_active != 0
            || carrot.start_decision.as_ref().is_some_and(|d| d.hold)
            || radar.radar_fault
            || (takeover
                && !(self.transitions.bump.active
                    || self.transitions.recovering
                    || self.transitions.handoff
                    || self.transitions.speed_trim > 0.))
        {
            self.transitions = Transitions::default();
            return;
        }
        let release_rate = if carrot.prepare_control_active
            && !carrot
                .prepare_decision
                .as_ref()
                .is_some_and(|d| d.recovering)
        {
            // Match PrepareAccel. Its braking and MPC history stay authoritative,
            // even if the light clears a frame later.
            Some(if self.signal_constraints.easing {
                1.5
            } else {
                0.25
            })
        } else if closing {
            Some(0.75)
        } else if hazard || self.model_course_active {
            Some(0.)
        } else {
            None
        };
        let approach = input
            .carrot
            .navigation
            .filter(|_| !carrot.lane_change_active && !carrot.lane_change_ignore_lead_active)
            .map(|n| Approach {
                stamp: n.stamp_ns,
                bump: n.desired_source == "hda_bump",
                want: n.desired_speed,
                goal: n.selected_goal,
            });
        let requested = self.target_acceleration;
        (self.target_acceleration, self.target_speed) = self.transitions.step(Tick {
            stamp,
            requested,
            target_speed: self.target_speed,
            acceleration: car.a_ego,
            fcw: self.fcw,
            speed: car.v_ego,
            rise: profile.lane_change_rise_mps3,
            cap: profile.ignored_lead_cap_mps2,
            approach,
            margin: carrot.lane_change_follow_margin,
            takeover,
            release_rate,
        });
        self.transitions.unshaped = Some(requested);
    }
}

#[cfg(test)]
mod tests;
