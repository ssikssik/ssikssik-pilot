use super::{config::ramp_lane_change_accel_scale, CarrotPlanner, Input};
use crate::{
    lane_change_gap::{self, Plan, Reason},
    number::timestamp_seconds,
    Error,
};
use openpilot_cereal::log_capnp::{LaneChangeDirection, LaneChangeState};

const DT_MDL: f64 = 0.05;
pub const LANE_CHANGE_BOOST_HOLD_S: f64 = 1.5;
const FAST_RADAR_MAX_SELECTION_AGE_NS: i128 = 150_000_000;

const LANE_CHANGE_IGNORE_LEAD_MAX_S: f64 = 3.5;
const LANE_CHANGE_IGNORE_LEAD_MIN_VEGO_MPS: f64 = 8.3;
const LANE_CHANGE_IGNORE_LEAD_MIN_DREL_M: f64 = 14.0;
const LANE_CHANGE_IGNORE_LEAD_MIN_HEADWAY_S: f64 = 0.55;
const LANE_CHANGE_IGNORE_LEAD_MIN_VLEAD_MPS: f64 = 5.0;
const LANE_CHANGE_IGNORE_LEAD_MIN_ALEAD_MPS2: f64 = -2.0;
const LANE_CHANGE_IGNORE_LEAD_MAX_CLOSING_MPS: f64 = 3.5;
const LANE_CHANGE_IGNORE_LEAD_MIN_TTC_S: f64 = 2.8;
const LANE_CHANGE_IGNORE_LEAD_FAR_MIN_DREL_M: f64 = 30.0;
const LANE_CHANGE_IGNORE_LEAD_FAR_MAX_CLOSING_MPS: f64 = 10.0;
const LANE_CHANGE_IGNORE_LEAD_FAR_MIN_TTC_S: f64 = 3.5;
const LANE_CHANGE_IGNORE_LEAD_COMFORT_BRAKE: f64 = 2.4;

impl CarrotPlanner {
    pub(super) fn update_desire(&mut self, input: &Input<'_>) -> Result<(), Error> {
        let meta = &input.model.meta;
        self.lane_change_active = matches!(
            meta.lane_change_state,
            LaneChangeState::LaneChangeStarting | LaneChangeState::LaneChangeFinishing
        );

        // Keep the faster MPC response for a moment after the manoeuvre so the
        // acceleration that started during the lane change is not re-smoothed.
        let boost_enabled =
            self.config.lane_change_fast_accel || self.config.lane_change_ignore_lead;
        if boost_enabled && self.lane_change_active {
            self.lane_change_boost_hold = LANE_CHANGE_BOOST_HOLD_S;
        } else {
            self.lane_change_boost_hold = if boost_enabled {
                (self.lane_change_boost_hold - DT_MDL).max(0.0)
            } else {
                0.0
            };
        }
        self.lane_change_accel_boost =
            boost_enabled && (self.lane_change_active || self.lane_change_boost_hold > 0.0);
        self.lane_change_accel_scale = ramp_lane_change_accel_scale(
            self.lane_change_accel_scale,
            self.lane_change_accel_boost,
            DT_MDL,
        );

        self.update_lane_change_gap(input)?;
        self.update_lane_change_ignore_lead(input)?;
        Ok(())
    }

    fn update_lane_change_gap(&mut self, input: &Input<'_>) -> Result<(), Error> {
        let meta = &input.model.meta;
        let car = input.car;
        let starting = meta.lane_change_state == LaneChangeState::LaneChangeStarting;
        // Require a single lamp on the model's chosen side before using
        // the destination lane to relax the following gap.
        let lamps = (car.left_blinker, car.right_blinker);
        let direction = match (meta.lane_change_direction, lamps) {
            (LaneChangeDirection::Left, (true, false)) => -1,
            (LaneChangeDirection::Right, (false, true)) => 1,
            _ => 0,
        };
        let desire = match direction {
            -1 => meta.desire_state.get(3),
            1 => meta.desire_state.get(4),
            _ => None,
        }
        .copied()
        .filter(|p| (0. ..=1.).contains(p));
        // A partial prediction must neither terminate planning nor grant gap
        // relief. Keep lane_change_active so other acceleration assists stay off.
        let valid = input.lane_valid
            && (!starting || desire.is_some())
            && input.model_ns != 0
            && input.radar_ns != 0
            && input.model_ns.abs_diff(input.radar_ns) <= 200_000_000;
        if !self.lane_change_active || !valid || direction == 0 {
            self.desire_state = 0.;
            self.desire_state_count = 0;
            self.lane_change_tracker.reset();
            self.lane_change_gap = Plan {
                active: self.lane_change_active,
                reason: if self.lane_change_active {
                    Reason::InvalidInput
                } else {
                    Reason::Inactive
                },
                ..Plan::default()
            };
            self.lane_change_model_ns = 0;
            return Ok(());
        }
        if let Some(probability) = desire.filter(|_| starting) {
            self.desire_state = probability;
            if direction != self.lane_change_tracker.direction() {
                self.desire_state_count = 0;
            }
            if self.model_updated {
                self.desire_state_count = self.desire_state_count.saturating_add(1);
            }
        } else {
            self.desire_state = 0.;
            self.desire_state_count = 0;
        }
        let fast = self.config.lane_change_fast_accel;
        let repeated = input.model_ns == self.lane_change_model_ns;
        let pose_valid = input.pose_valid
            && input.pose_ns != 0
            && input.model_ns.abs_diff(input.pose_ns) <= 150_000_000;
        let frame = lane_change_gap::Input {
            now: timestamp_seconds(input.model_ns)?,
            direction,
            speed: car.v_ego,
            yaw_rate: if pose_valid { input.yaw_rate } else { f64::NAN },
            path_t: input.model.position.t.as_slice(),
            path_x: input.model.position.x.as_slice(),
            path_y: input.model.position.y.as_slice(),
            primary: Some(input.radar.lead_one),
            secondary: Some(input.radar.lead_two),
            side_lead: fast.then_some(if direction == -1 {
                input.radar.lead_left
            } else {
                input.radar.lead_right
            }),
            blindspot: if direction == -1 {
                car.left_blindspot
            } else {
                car.right_blindspot
            },
            valid,
            legacy_side_input: false,
            fast,
        };
        self.lane_change_gap = self.lane_change_tracker.update_frame(
            &frame,
            std::mem::take(&mut self.lane_change_gap),
            repeated,
        )?;
        self.lane_change_model_ns = input.model_ns;
        Ok(())
    }

    pub(super) fn reset_lane_change_ignore_lead(&mut self) {
        self.lane_change_ignore_lead_active = false;
        self.lc_ignore_active_session = false;
        self.lc_ignore_started_s = 0.0;
        self.lc_ignore_entry_id = None;
        self.lc_ignore_last_drel = None;
        self.lc_ignore_departed = false;
    }

    fn update_lane_change_ignore_lead(&mut self, input: &Input<'_>) -> Result<(), Error> {
        if !self.config.lane_change_ignore_lead {
            self.reset_lane_change_ignore_lead();
            return Ok(());
        }

        let meta = &input.model.meta;
        if meta.lane_change_state != LaneChangeState::LaneChangeStarting {
            self.reset_lane_change_ignore_lead();
            return Ok(());
        }

        if !input.sensors_valid {
            self.lane_change_ignore_lead_active = false;
            return Ok(());
        }

        let state = input.car;
        let radar = input.radar;
        let now_s = timestamp_seconds(input.model_ns)?;
        let v_ego = state.v_ego;
        let direction = match meta.lane_change_direction {
            LaneChangeDirection::Left => -1,
            LaneChangeDirection::Right => 1,
            LaneChangeDirection::None => {
                if state.left_blinker != state.right_blinker {
                    if state.left_blinker {
                        -1
                    } else {
                        1
                    }
                } else {
                    0
                }
            }
        };

        if direction == 0
            || state.brake_pressed
            || !v_ego.is_finite()
            || v_ego < LANE_CHANGE_IGNORE_LEAD_MIN_VEGO_MPS
        {
            self.lane_change_ignore_lead_active = false;
            return Ok(());
        }

        // Never accelerate past a slower lead while executing or preparing an ATC exit/turn maneuver.
        if self.atc_active {
            self.lane_change_ignore_lead_active = false;
            return Ok(());
        }
        if let Some(nav) = input.navigation {
            let atc_type = nav.atc_type.as_str();
            let x_dist = nav.x_dist_to_turn;
            if direction == 1 && atc_type.contains("right") && x_dist > 0.0 && x_dist <= 2000.0 {
                self.lane_change_ignore_lead_active = false;
                return Ok(());
            }
            if !atc_type.is_empty()
                && !atc_type.ends_with(" prepare")
                && !matches!(atc_type, "none" | "straight")
            {
                self.lane_change_ignore_lead_active = false;
                return Ok(());
            }
        }

        let lead = &radar.lead_one;
        if !self.lc_ignore_active_session {
            self.lc_ignore_active_session = true;
            self.lc_ignore_started_s = now_s;
            if lead.status {
                self.lc_ignore_entry_id =
                    (lead.radar && lead.radar_track_id >= 0).then_some(lead.radar_track_id);
                self.lc_ignore_last_drel = Some(lead.d_rel);
                self.lc_ignore_departed = false;
            } else {
                self.lc_ignore_entry_id = None;
                self.lc_ignore_last_drel = None;
                self.lc_ignore_departed = true;
            }
        }

        if self.lc_ignore_departed
            || (now_s - self.lc_ignore_started_s) > LANE_CHANGE_IGNORE_LEAD_MAX_S
        {
            self.lane_change_ignore_lead_active = false;
            return Ok(());
        }

        if !lead.status {
            self.lc_ignore_departed = true;
            self.lane_change_ignore_lead_active = false;
            return Ok(());
        }

        let d_rel = lead.d_rel;
        let v_lead = lead.v_lead;
        let a_lead = lead.a_lead_k;
        if !(d_rel.is_finite() && v_lead.is_finite() && a_lead.is_finite()) {
            self.lane_change_ignore_lead_active = false;
            return Ok(());
        }

        // Confirm leadOne is still the original departing lead; never ignore a new destination-lane lead.
        if let Some(entry_id) = self.lc_ignore_entry_id {
            if !(lead.radar && lead.radar_track_id == entry_id) {
                self.lc_ignore_departed = true;
                self.lane_change_ignore_lead_active = false;
                return Ok(());
            }
        } else if (lead.radar && lead.radar_track_id >= 0)
            || self
                .lc_ignore_last_drel
                .is_none_or(|last| (d_rel - last).abs() > 6.0)
        {
            self.lc_ignore_departed = true;
            self.lane_change_ignore_lead_active = false;
            return Ok(());
        }
        self.lc_ignore_last_drel = Some(d_rel);

        // Hard collision-safety guards on the departing lead and target-side blindspot.
        let blindspot = if direction == -1 {
            state.left_blindspot
        } else {
            state.right_blindspot
        };
        if blindspot {
            self.lane_change_ignore_lead_active = false;
            return Ok(());
        }
        let min_drel = LANE_CHANGE_IGNORE_LEAD_MIN_DREL_M
            .max(LANE_CHANGE_IGNORE_LEAD_MIN_HEADWAY_S * v_ego);
        if d_rel < min_drel
            || v_lead < LANE_CHANGE_IGNORE_LEAD_MIN_VLEAD_MPS
            || a_lead < LANE_CHANGE_IGNORE_LEAD_MIN_ALEAD_MPS2
        {
            self.lane_change_ignore_lead_active = false;
            return Ok(());
        }
        let closing = v_ego - v_lead;
        let far_left_overtake = direction == -1
            && d_rel >= LANE_CHANGE_IGNORE_LEAD_FAR_MIN_DREL_M
            && closing <= LANE_CHANGE_IGNORE_LEAD_FAR_MAX_CLOSING_MPS
            && (closing <= 0.2 || (d_rel / closing) >= LANE_CHANGE_IGNORE_LEAD_FAR_MIN_TTC_S);
        if !far_left_overtake {
            if closing > LANE_CHANGE_IGNORE_LEAD_MAX_CLOSING_MPS {
                self.lane_change_ignore_lead_active = false;
                return Ok(());
            }
            if closing > 0.2 && (d_rel / closing) < LANE_CHANGE_IGNORE_LEAD_MIN_TTC_S {
                self.lane_change_ignore_lead_active = false;
                return Ok(());
            }
        }

        // Destination-lane front obstacle check: never accelerate into a close or slower vehicle ahead in the target lane.
        let t_follow = self.following.value.max(0.7);
        let stop_dist = self.config.stop_distance.max(4.0);
        let primary_side = if direction == -1 {
            &radar.lead_left
        } else {
            &radar.lead_right
        };
        let extra_side = if direction == -1 {
            radar.leads_left.as_slice()
        } else {
            radar.leads_right.as_slice()
        };
        let side_candidates = std::iter::once(primary_side)
            .chain(extra_side.iter())
            .chain(std::iter::once(&radar.lead_two));

        for cand in side_candidates {
            if !cand.status {
                continue;
            }
            if self
                .lc_ignore_entry_id
                .is_some_and(|entry_id| cand.radar_track_id == entry_id)
            {
                continue;
            }
            let c_drel = cand.d_rel;
            let c_vlead = cand.v_lead;
            if !(c_drel.is_finite() && c_vlead.is_finite()) || c_drel <= 0.0 {
                continue;
            }
            if c_vlead > v_ego + 2.0 {
                // Target-lane car pulling away rapidly: only require a basic clearance floor.
                if c_drel <= (12.0_f64).max(stop_dist + 4.0) {
                    self.lane_change_ignore_lead_active = false;
                    return Ok(());
                }
            } else {
                let safe_gap = stop_dist
                    + t_follow * v_ego
                    + (v_ego.powi(2) - c_vlead.max(0.0).powi(2)).max(0.0)
                        / (2.0 * LANE_CHANGE_IGNORE_LEAD_COMFORT_BRAKE);
                if c_drel <= safe_gap || (c_drel < 15.0 && c_vlead < v_ego + 1.0) {
                    self.lane_change_ignore_lead_active = false;
                    return Ok(());
                }
            }
        }

        self.lane_change_ignore_lead_active = true;
        Ok(())
    }

    /// Recheck the selected lead during the manoeuvre and its acceleration tail.
    pub fn protect_lane_change_follow(&mut self, input: &Input<'_>, enabled: bool) {
        let previous = self.lane_change_closing_track.take();
        self.lane_change_restore_follow = false;
        self.lane_change_closing = false;
        self.lane_change_follow_margin = None;
        let in_window = self.lane_change_accel_boost || self.lane_change_ignore_lead_active;
        if !enabled || (!in_window && previous.is_none()) {
            return;
        }

        let mut valid = input.sensors_valid && !input.radar.radar_fault;
        // Model and radar can lag together while a new liveTracks frame triggers
        // planning. An expired selection can still be present in the fallback view.
        if valid {
            let stamps = [input.car_ns, input.model_ns, input.radar_ns];
            let min_stamp = stamps[0].min(stamps[1]).min(stamps[2]);
            let max_stamp = stamps[0].max(stamps[1]).max(stamps[2]);
            let live_age = i128::from(input.live_tracks_ns) - i128::from(input.radar_ns);
            valid = min_stamp > 0
                && max_stamp - min_stamp <= 200_000_000
                && live_age <= FAST_RADAR_MAX_SELECTION_AGE_NS;
        }

        let lead = &input.radar.lead_one;
        let v_ego = input.car.v_ego;
        if valid && !lead.status {
            return;
        }

        // An early cancellation can expire the boost while still closing on the
        // same vehicle. Only carry protection across continuous radar updates.
        if !in_window {
            let Some((prev_id, prev_radar_ns)) = previous else {
                return;
            };
            let radar_delta = i128::from(input.radar_ns) - i128::from(prev_radar_ns);
            if !valid
                || prev_id != lead.radar_track_id
                || !(0..=200_000_000).contains(&radar_delta)
            {
                return;
            }
        }

        if valid
            && [v_ego, lead.d_rel, lead.v_rel, lead.v_lead, lead.a_lead_k]
                .iter()
                .all(|v| v.is_finite())
            && lead.d_rel > 0.0
        {
            // A gap that disappears within the boost hold is already too small to
            // drop leadOne. Do not assume a turn signal means ego has moved aside.
            let closing = (-lead.v_rel).max(v_ego - lead.v_lead);
            let horizon = LANE_CHANGE_BOOST_HOLD_S;
            let gap = lead.d_rel - closing.max(0.0) * horizon
                + 0.5 * lead.a_lead_k.min(0.0) * horizon.powi(2);
            let minimum = LANE_CHANGE_IGNORE_LEAD_MIN_DREL_M
                .max(LANE_CHANGE_IGNORE_LEAD_MIN_HEADWAY_S * v_ego);
            if gap > minimum {
                if self.lane_change_accel_boost
                    && self.lane_change_ignore_lead_active
                    && lead.radar
                    && lead.radar_track_id >= 0
                    && closing > 0.2
                    && v_ego >= LANE_CHANGE_IGNORE_LEAD_MIN_VEGO_MPS
                {
                    self.lane_change_follow_margin = Some(gap - minimum);
                }
                return;
            }
            // Only fresh, selected radar data can request additional deceleration.
            self.lane_change_closing = lead.radar
                && lead.radar_track_id >= 0
                && closing > 0.2
                && v_ego >= LANE_CHANGE_IGNORE_LEAD_MIN_VEGO_MPS;
        }

        if self.lane_change_closing {
            self.lane_change_closing_track = Some((lead.radar_track_id, input.radar_ns));
        } else if !in_window {
            return;
        }

        // Stale or malformed data vetoes relief but cannot create a brake request.
        // Keep tracking the original entry ID so a handoff never restarts ignore.
        self.lane_change_restore_follow = true;
        self.lane_change_ignore_lead_active = false;
        self.lane_change_accel_boost = false;
        self.lane_change_accel_scale = 1.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        car_state::CarState,
        carrot::Navigation,
        lead::Lead,
        model::Model,
        parameters::Parameters,
        radar::Radar,
        types::Personality,
    };

    const V_EGO: f64 = 25.0;

    struct ZeroParams;
    impl Parameters for ZeroParams {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            Ok(0)
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.0)
        }
    }

    fn radar_lead(distance: f64, speed: f64, track: i32, accel: f64, status: bool) -> Lead {
        Lead {
            status,
            radar: true,
            radar_track_id: track,
            d_rel: distance,
            y_rel: 0.0,
            v_rel: speed - V_EGO,
            v_lead: speed,
            a_lead_k: accel,
            ..Lead::default()
        }
    }

    fn make_input<'a>(
        car: &'a CarState,
        model: &'a Model,
        radar: &'a Radar,
        nav: Option<&'a Navigation>,
        t_ns: u64,
    ) -> Input<'a> {
        Input {
            car,
            model,
            radar,
            personality: Personality::Standard,
            navigation: nav,
            navigation_receive_time: None,
            mode_checks: true,
            lane_valid: true,
            model_ns: t_ns,
            radar_ns: t_ns,
            car_ns: t_ns,
            live_tracks_ns: 0,
            sensors_valid: true,
            pose_ns: t_ns,
            pose_valid: true,
            yaw_rate: 0.0,
        }
    }

    #[test]
    fn boost_hold_persists_after_manoeuvre_and_runs_without_blinker() -> Result<(), Error> {
        let mut planner = CarrotPlanner::new(&mut ZeroParams)?;
        planner.config.lane_change_fast_accel = false;
        planner.config.lane_change_ignore_lead = true;
        let car = CarState {
            v_ego: 24.0,
            ..CarState::default()
        };
        let radar = Radar {
            lead_one: radar_lead(20.0, 22.0, 38, 0.0, true),
            ..Radar::default()
        };
        let mut model = Model::default();
        model.meta.lane_change_state = LaneChangeState::LaneChangeStarting;
        model.meta.lane_change_direction = LaneChangeDirection::Left;

        // No blinker: lane_change_gap resets, yet boost & ignore_lead still activate!
        let input = make_input(&car, &model, &radar, None, 10_000_000_000);
        planner.update_desire(&input)?;
        assert!(planner.lane_change_accel_boost);
        assert!(planner.lane_change_ignore_lead_active);
        assert_eq!(planner.lane_change_boost_hold, LANE_CHANGE_BOOST_HOLD_S);
        assert!(planner.lane_change_accel_scale > 1.0);

        // Transition to Off: hold decays over 1.5 s (30 steps at 0.05 s)
        model.meta.lane_change_state = LaneChangeState::Off;
        for step in 1..=29 {
            let input = make_input(&car, &model, &radar, None, 10_000_000_000 + step * 50_000_000);
            planner.update_desire(&input)?;
            assert!(planner.lane_change_accel_boost, "step {step}");
            assert!(!planner.lane_change_ignore_lead_active);
        }
        let input = make_input(&car, &model, &radar, None, 11_500_000_000);
        planner.update_desire(&input)?;
        assert!(!planner.lane_change_accel_boost);
        assert_eq!(planner.lane_change_boost_hold, 0.0);

        // interrupt_model clears all new lane-change state
        planner.lane_change_accel_boost = true;
        planner.lane_change_restore_follow = true;
        planner.lane_change_closing = true;
        planner.lane_change_closing_track = Some((38, 10_000_000_000));
        planner.lane_change_boost_hold = 1.0;
        planner.lane_change_accel_scale = 1.4;
        planner.lane_change_ignore_lead_active = true;
        planner.lc_ignore_active_session = true;
        planner.lc_ignore_entry_id = Some(38);
        planner.interrupt_model();
        assert!(!planner.lane_change_accel_boost);
        assert!(!planner.lane_change_restore_follow);
        assert!(!planner.lane_change_closing);
        assert!(planner.lane_change_closing_track.is_none());
        assert_eq!(planner.lane_change_boost_hold, 0.0);
        assert_eq!(planner.lane_change_accel_scale, 1.0);
        assert!(!planner.lane_change_ignore_lead_active);
        assert!(!planner.lc_ignore_active_session);
        assert!(planner.lc_ignore_entry_id.is_none());
        Ok(())
    }

    #[test]
    fn lane_change_ignore_lead_activates_immediately_and_enforces_safety_guards()
    -> Result<(), Error> {
        let mut p = CarrotPlanner::new(&mut ZeroParams)?;
        p.config.lane_change_ignore_lead = true;
        p.following.value = 1.0;
        p.config.stop_distance = 6.0;
        // Set traffic stop_distance to 1000.0 to prove config.stop_distance is used, NOT self.stop_distance!
        p.stop_distance = 1000.0;

        #[allow(clippy::too_many_arguments)]
        fn step_ignore(
            planner: &mut CarrotPlanner,
            t_s: f64,
            state: LaneChangeState,
            dir: LaneChangeDirection,
            v_ego: f64,
            lead: Lead,
            side: Option<Lead>,
            left_bsd: bool,
            atc_type: &str,
            x_dist: f64,
        ) -> Result<bool, Error> {
            let car = CarState {
                v_ego,
                left_blindspot: left_bsd,
                ..CarState::default()
            };
            let mut model = Model::default();
            model.meta.lane_change_state = state;
            model.meta.lane_change_direction = dir;
            let mut radar = Radar {
                lead_one: lead,
                ..Radar::default()
            };
            if let Some(s) = side {
                radar.lead_left = s;
            }
            let nav = Navigation {
                atc_type: atc_type.to_owned(),
                x_dist_to_turn: x_dist,
                ..Navigation::default()
            };
            let input = make_input(&car, &model, &radar, Some(&nav), (t_s * 1e9).round() as u64);
            planner.update_lane_change_ignore_lead(&input)?;
            Ok(planner.lane_change_ignore_lead_active)
        }

        let base_lead = radar_lead(20.0, 22.0, 38, 0.0, true);
        // 1. Frame 1 activation even without blinker
        assert!(step_ignore(
            &mut p,
            10.0,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            false,
            "none",
            0.0,
        )?);
        // 2. Blindspot revokes, clearing resumes on same lead
        assert!(!step_ignore(
            &mut p,
            10.2,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            true,
            "none",
            0.0,
        )?);
        assert!(step_ignore(
            &mut p,
            10.4,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            false,
            "none",
            0.0,
        )?);
        // 3. Hard braking, close gap, high closing, far-left overtake, ATC right exit, side obstacle
        assert!(!step_ignore(
            &mut p,
            10.6,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            radar_lead(20.0, 22.0, 38, -2.5, true),
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(!step_ignore(
            &mut p,
            10.8,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            19.0,
            radar_lead(12.5, 17.2, 38, 0.0, true),
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(!step_ignore(
            &mut p,
            11.0,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            30.0,
            radar_lead(20.0, 25.0, 38, 0.0, true),
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(step_ignore(
            &mut p,
            11.02,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            30.6,
            radar_lead(65.0, 22.2, 38, 0.0, true),
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(!step_ignore(
            &mut p,
            11.04,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            30.6,
            radar_lead(30.0, 21.6, 38, 0.0, true),
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(!step_ignore(
            &mut p,
            11.06,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            33.0,
            radar_lead(65.0, 22.0, 38, 0.0, true),
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(!step_ignore(
            &mut p,
            11.08,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Right,
            30.6,
            radar_lead(65.0, 22.2, 38, 0.0, true),
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(!step_ignore(
            &mut p,
            11.1,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Right,
            24.0,
            base_lead,
            None,
            false,
            "fork right prepare",
            576.0,
        )?);
        assert!(!step_ignore(
            &mut p,
            11.2,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            Some(radar_lead(20.0, 21.0, 99, 0.0, true)),
            false,
            "none",
            0.0,
        )?);
        // Fast receding target-lane car (> v_ego + 2 m/s) with >= 12 m clearance allowed
        assert!(step_ignore(
            &mut p,
            11.3,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            26.0,
            radar_lead(19.0, 25.5, 38, 0.0, true),
            Some(radar_lead(17.2, 35.5, 99, 0.0, true)),
            false,
            "none",
            0.0,
        )?);
        assert!(step_ignore(
            &mut p,
            11.4,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            Some(radar_lead(90.0, 26.0, 99, 0.0, true)),
            false,
            "none",
            0.0,
        )?);
        // 4. Track handoff permanently ends ignore for this manoeuvre
        assert!(!step_ignore(
            &mut p,
            11.6,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            radar_lead(45.0, 25.0, 77, 0.0, true),
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(!step_ignore(
            &mut p,
            11.8,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            false,
            "none",
            0.0,
        )?);

        // 5. Timeout (> 3.5 s) & LaneChangeFinishing revoke
        let mut p2 = CarrotPlanner::new(&mut ZeroParams)?;
        p2.config.lane_change_ignore_lead = true;
        assert!(step_ignore(
            &mut p2,
            20.0,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(step_ignore(
            &mut p2,
            23.4,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(!step_ignore(
            &mut p2,
            23.6,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            false,
            "none",
            0.0,
        )?);

        let mut p3 = CarrotPlanner::new(&mut ZeroParams)?;
        p3.config.lane_change_ignore_lead = true;
        assert!(step_ignore(
            &mut p3,
            30.0,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            false,
            "none",
            0.0,
        )?);
        assert!(!step_ignore(
            &mut p3,
            30.5,
            LaneChangeState::LaneChangeFinishing,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            false,
            "none",
            0.0,
        )?);

        // 6. Toggle off disables completely
        let mut p4 = CarrotPlanner::new(&mut ZeroParams)?;
        p4.config.lane_change_ignore_lead = false;
        assert!(!step_ignore(
            &mut p4,
            40.0,
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Left,
            24.0,
            base_lead,
            None,
            false,
            "none",
            0.0,
        )?);
        Ok(())
    }

    #[test]
    fn protect_lane_change_follow_parametrized_gap_and_handoff() -> Result<(), Error> {
        let cases = [
            (15.94, 1.82, 0.0, true, true),
            (12.55, 1.54, 0.0, true, true),
            (16.0, 0.5, -1.5, true, true),
            (16.0, 0.5, 0.0, false, false),
            (12.0, -2.0, 0.0, true, false),
            (19.0, 0.5, 0.0, false, false),
            (65.0, 8.4, 0.0, false, false),
        ];
        let car = CarState {
            v_ego: V_EGO,
            ..CarState::default()
        };
        let model = Model::default();
        for (distance, closing, accel, restore, coast) in cases {
            let mut planner = CarrotPlanner::new(&mut ZeroParams)?;
            planner.lane_change_accel_boost = true;
            planner.lane_change_ignore_lead_active = true;
            planner.lane_change_accel_scale = 1.5;
            planner.lc_ignore_entry_id = Some(1);
            let radar = Radar {
                lead_one: radar_lead(distance, V_EGO - closing, 1, accel, true),
                ..Radar::default()
            };
            let input = make_input(&car, &model, &radar, None, 1_000_000_000);
            planner.protect_lane_change_follow(&input, true);
            assert_eq!(planner.lane_change_restore_follow, restore);
            assert_eq!(planner.lane_change_closing, coast);
            if !restore && closing > 0.2 {
                let room = planner.lane_change_follow_margin.unwrap();
                assert!((room - (distance - 1.5 * closing - 14.)).abs() < 1e-10);
            } else {
                assert!(planner.lane_change_follow_margin.is_none());
            }
            assert_eq!(planner.lane_change_ignore_lead_active, !restore);
            assert_eq!(planner.lane_change_accel_boost, !restore);
            assert_eq!(planner.lane_change_accel_scale, if restore { 1.0 } else { 1.5 });
            // Entry ID must be preserved across veto!
            assert_eq!(planner.lc_ignore_entry_id, Some(1));

            // No retained obstacle on track handoff or disappearance.
            for replacement in [
                radar_lead(60.0, 24.0, 3, 0.0, true),
                radar_lead(0.0, 0.0, -1, 0.0, false),
            ] {
                let radar2 = Radar {
                    lead_one: replacement,
                    ..Radar::default()
                };
                planner.lane_change_accel_boost = true;
                let input2 = make_input(&car, &model, &radar2, None, 1_000_000_000);
                planner.protect_lane_change_follow(&input2, true);
                assert!(!planner.lane_change_closing);
                assert!(!planner.lane_change_restore_follow);
            }
        }
        Ok(())
    }

    #[test]
    fn protect_lane_change_follow_stale_fault_and_timestamp_matrix() -> Result<(), Error> {
        let car = CarState {
            v_ego: V_EGO,
            ..CarState::default()
        };
        let model = Model::default();

        for reason in ["invalid", "stale", "nan", "vision", "disabled", "expired", "fault"] {
            let mut planner = CarrotPlanner::new(&mut ZeroParams)?;
            planner.lane_change_accel_boost = reason != "expired";
            planner.lane_change_ignore_lead_active = false;
            planner.lane_change_accel_scale = 1.5;
            planner.lane_change_restore_follow = true;
            planner.lane_change_closing = true;
            let mut lead = radar_lead(12.0, 23.0, 1, 0.0, true);
            if reason == "vision" {
                lead.radar = false;
            }
            if reason == "nan" {
                lead.v_rel = f64::NAN;
            }
            let radar = Radar {
                lead_one: lead,
                radar_fault: reason == "fault",
                ..Radar::default()
            };
            let mut input = make_input(&car, &model, &radar, None, 1_000_000_000);
            if reason == "invalid" {
                input.sensors_valid = false;
            }
            if reason == "stale" {
                input.radar_ns = 0;
            }
            planner.protect_lane_change_follow(&input, reason != "disabled");
            assert!(!planner.lane_change_closing, "reason {reason}");
            assert_eq!(
                planner.lane_change_restore_follow,
                !matches!(reason, "disabled" | "expired"),
                "reason {reason}"
            );
        }

        // Jointly old model & radar vs car_ns or stale liveTracks age (> 150 ms)
        for (car_ns, live_ns) in [
            (1_300_000_000_u64, 1_300_000_000_u64),
            (1_000_000_000_u64, 1_160_000_000_u64),
            (1_300_000_000_u64, 1_050_000_000_u64),
        ] {
            let mut planner = CarrotPlanner::new(&mut ZeroParams)?;
            planner.lane_change_accel_boost = true;
            planner.lane_change_ignore_lead_active = true;
            planner.lane_change_accel_scale = 1.5;
            let radar = Radar {
                lead_one: radar_lead(12.0, V_EGO - 2.0, 32, 0.0, true),
                ..Radar::default()
            };
            let mut input = make_input(&car, &model, &radar, None, 1_000_000_000);
            input.car_ns = car_ns;
            input.live_tracks_ns = live_ns;
            planner.protect_lane_change_follow(&input, true);
            assert!(planner.lane_change_restore_follow);
            assert!(!planner.lane_change_closing);
            assert!(!planner.lane_change_ignore_lead_active);
            assert!(!planner.lane_change_accel_boost);
        }

        // Independent ignore_lead is guarded even when accel_boost is false
        let mut planner = CarrotPlanner::new(&mut ZeroParams)?;
        planner.lane_change_accel_boost = false;
        planner.lane_change_ignore_lead_active = true;
        let radar = Radar {
            lead_one: radar_lead(15.94, V_EGO - 1.82, 1, 0.0, true),
            ..Radar::default()
        };
        let input = make_input(&car, &model, &radar, None, 1_000_000_000);
        planner.protect_lane_change_follow(&input, true);
        assert!(planner.lane_change_restore_follow && planner.lane_change_closing);
        assert!(!planner.lane_change_ignore_lead_active && !planner.lane_change_accel_boost);
        Ok(())
    }

    #[test]
    fn closing_protection_outlasts_boost_only_during_continuous_same_lead_closure()
    -> Result<(), Error> {
        let model = Model::default();
        for release in [
            "lost", "handoff", "stale", "invalid", "pause", "rewind", "override", "slow",
            "opening", "clear",
        ] {
            let mut planner = CarrotPlanner::new(&mut ZeroParams)?;
            planner.lane_change_accel_boost = true;
            planner.lane_change_ignore_lead_active = false;
            planner.lane_change_accel_scale = 1.0;
            planner.lane_change_boost_hold = 0.05;
            let mut car = CarState {
                v_ego: V_EGO,
                ..CarState::default()
            };
            let mut lead = radar_lead(13.2, V_EGO - 1.44, 32, 0.0, true);
            let mut sensors_valid = true;

            let do_step = |p: &mut CarrotPlanner,
                               i: u64,
                               car: &CarState,
                               lead: Lead,
                               valid: bool,
                               stale_radar: bool,
                               enabled: bool| {
                let ts = 1_000_000_000 + i * 50_000_000;
                let radar = Radar {
                    lead_one: lead,
                    ..Radar::default()
                };
                let mut input = make_input(car, &model, &radar, None, ts);
                input.sensors_valid = valid;
                if stale_radar {
                    input.radar_ns = ts - 300_000_000;
                }
                p.protect_lane_change_follow(&input, enabled);
            };

            do_step(&mut planner, 0, &car, lead, sensors_valid, false, true);
            assert!(planner.lane_change_closing);
            planner.lane_change_boost_hold = 0.0;
            for i in 1..10 {
                lead.d_rel -= 0.07;
                do_step(&mut planner, i, &car, lead, sensors_valid, false, true);
                assert!(
                    planner.lane_change_closing && planner.lane_change_restore_follow,
                    "release={release} i={i}"
                );
                assert!(!planner.lane_change_accel_boost && !planner.lane_change_ignore_lead_active);
            }

            match release {
                "lost" => lead.status = false,
                "handoff" => lead.radar_track_id = 33,
                "invalid" => sensors_valid = false,
                "slow" => car.v_ego = 7.0,
                "opening" => {
                    lead.v_lead = V_EGO + 1.0;
                    lead.v_rel = 1.0;
                }
                "clear" => lead.d_rel = 30.0,
                _ => {}
            }
            let step_idx = match release {
                "pause" => 14,
                "rewind" => 7,
                _ => 10,
            };
            do_step(
                &mut planner,
                step_idx,
                &car,
                lead,
                sensors_valid,
                release == "stale",
                release != "override",
            );
            assert!(
                !planner.lane_change_closing && !planner.lane_change_restore_follow,
                "release={release} should stop protection"
            );

            // A reused ID cannot re-arm the expired lane-change guard.
            car.v_ego = V_EGO;
            sensors_valid = true;
            let rearmed_lead = radar_lead(12.0, V_EGO - 2.0, 32, 0.0, true);
            let next_idx = if release == "pause" { 15 } else { 11 };
            do_step(&mut planner, next_idx, &car, rearmed_lead, sensors_valid, false, true);
            assert!(
                !planner.lane_change_closing && !planner.lane_change_restore_follow,
                "release={release} should not re-arm"
            );
        }
        Ok(())
    }
}
