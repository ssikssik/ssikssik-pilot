use super::{trajectory, Input, LongitudinalMpc, MpcSource, PlannerMode, TIMES};
use crate::{
    lane_change_gap::{CreditInput, Plan},
    lead::Lead,
    lead_obstacles::{cutout_relief, FollowGeometry},
    traffic_stop, Error,
};
use openpilot_control_policy::math::{clip, maximum};

pub(super) struct Obstacles {
    pub rows: [[f64; 4]; 13],
    pub columns: usize,
    pub lane_change_credit_active: bool,
}

pub(super) struct Lead0ReliefInput<'a> {
    pub cutout_enabled: bool,
    pub reset: bool,
    pub restore_follow: bool,
    pub ignore_lead_active: bool,
    pub lane_change_gap: &'a Plan,
    pub lead_one: &'a Lead,
    pub speed: f64,
    pub max_accel: f64,
    pub follow: f64,
    pub stop_distance: f64,
    pub ratio: f64,
}

pub(super) fn apply_lead0_relief(
    lead0_physical: &[f64; 13],
    cruise_obstacles: &[f64; 13],
    input: &Lead0ReliefInput<'_>,
) -> Result<([f64; 13], bool), Error> {
    if !(input.cutout_enabled && !input.reset && !input.restore_follow) {
        return Ok((*lead0_physical, false));
    }
    if input.ignore_lead_active {
        let obstacle =
            std::array::from_fn(|i| maximum(lead0_physical[i], cruise_obstacles[i] + 1.));
        return Ok((obstacle, true));
    }
    if input.lane_change_gap.active {
        let mut relief = [0.; 13];
        input.lane_change_gap.fill_credit(
            Some(input.lead_one),
            &TIMES,
            CreditInput {
                speed: input.speed,
                max_accel: input.max_accel,
                follow: input.follow,
                stop_distance: input.stop_distance,
                ratio: input.ratio,
            },
            &mut relief,
        )?;
        let credit_active = relief.iter().any(|&v| v > 0.);
        let obstacle = std::array::from_fn(|i| lead0_physical[i] + relief[i]);
        return Ok((obstacle, credit_active));
    }
    let relief = cutout_relief(
        input.lead_one,
        FollowGeometry {
            speed: input.speed,
            follow_time: input.follow,
            stop_distance: input.stop_distance,
        },
        &TIMES,
    );
    let obstacle = std::array::from_fn(|i| lead0_physical[i] + relief[i]);
    Ok((obstacle, false))
}

impl LongitudinalMpc {
    pub(super) fn obstacles(
        &mut self,
        input: &mut Input<'_>,
        mode: PlannerMode,
        cruise: f64,
        stop_x: f64,
        physical: &[[f64; 2]; 13],
        follow: f64,
    ) -> Result<Obstacles, Error> {
        let mut result = Obstacles {
            rows: [[0.; 4]; 13],
            columns: if mode == PlannerMode::Acc { 4 } else { 2 },
            lane_change_credit_active: false,
        };
        match mode {
            PlannerMode::Acc => {
                let mut integral = 0.;
                let mut previous = 0.;
                let cruise_obstacles: [f64; 13] = std::array::from_fn(|i| {
                    let lower = self.initial[1] + (TIMES[i] * self.cruise_minimum_accel * 1.05);
                    let upper = self.initial[1] + (TIMES[i] * self.maximum_accel * 1.05);
                    let speed = clip(cruise, lower, upper);
                    integral += (TIMES[i] - previous) * speed;
                    previous = TIMES[i];
                    integral
                        + trajectory::safe_distance(
                            speed,
                            follow,
                            input.carrot.comfort_brake,
                            input.carrot.config.stop_distance,
                        )
                });
                let adjustment = traffic_stop::distance_adjust(
                    input.carrot.config.traffic_stop_adjust,
                    self.initial[1],
                    input.carrot.traffic_stop_model_lead_offset,
                );
                let mut traffic =
                    traffic_stop::obstacle_distance(stop_x, cruise_obstacles[0], adjustment)?;
                // An ego stop endpoint, not a model endpoint or a measured lead:
                // cancel the standstill gap; it shares the e2e source column.
                if let Some(distance) = input
                    .tesla_stop_distance
                    .filter(|d| !input.reset && d.is_finite() && (0. ..255.).contains(d))
                {
                    traffic = traffic.min(distance + input.carrot.config.stop_distance);
                }
                let lead0_physical = std::array::from_fn(|i| physical[i][0]);
                let (lead0_follow, lane_change_credit_active) = apply_lead0_relief(
                    &lead0_physical,
                    &cruise_obstacles,
                    &Lead0ReliefInput {
                        cutout_enabled: input.cutout_enabled,
                        reset: input.reset,
                        restore_follow: input.carrot.lane_change_restore_follow,
                        ignore_lead_active: input.carrot.lane_change_ignore_lead_active,
                        lane_change_gap: &input.carrot.lane_change_gap,
                        lead_one: &input.radar.lead_one,
                        speed: self.initial[1],
                        max_accel: self.maximum_accel,
                        follow,
                        stop_distance: input.carrot.config.stop_distance,
                        ratio: input.carrot.config.lane_change_ratio,
                    },
                )?;
                result.lane_change_credit_active = lane_change_credit_active;
                for i in 0..13 {
                    result.rows[i] = [
                        lead0_follow[i],
                        physical[i][1],
                        cruise_obstacles[i],
                        traffic,
                    ];
                }
                self.source = [
                    MpcSource::Lead0,
                    MpcSource::Lead1,
                    MpcSource::Cruise,
                    MpcSource::E2e,
                ][trajectory::argmin(&result.rows[0])];
                if let Some(limit) = input.navigation_brake_limit(cruise, self.source) {
                    for row in &mut self.parameters {
                        row[0] = limit;
                    }
                }
                input.reference.x.fill(0.);
                input.reference.speed.fill(0.);
                input.reference.acceleration.fill(0.);
                input.reference.jerk.fill(0.);
                self.danger_factor = 0.8;
                for row in &mut self.parameters {
                    row[5] = self.danger_factor;
                }
            }
            PlannerMode::Blended => {
                for row in &mut self.parameters {
                    row[5] = 1.;
                }
                let origin = input.reference.x[0];
                let mut position = origin;
                for i in 0..13 {
                    result.rows[i][..2].copy_from_slice(&physical[i]);
                    let target = TIMES[i] * clip(cruise, self.initial[1] - 2., 1e3) + origin;
                    if i > 0 {
                        position += ((input.reference.speed[i] + input.reference.speed[i - 1])
                            / 2.)
                            * (TIMES[i] - TIMES[i - 1]);
                    }
                    if i == 1 {
                        self.source = if position < target {
                            MpcSource::E2e
                        } else {
                            MpcSource::Cruise
                        };
                    }
                    input.reference.x[i] = trajectory::numpy_min(&[position, target]);
                }
            }
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lane_change_gap::GapLead;

    fn sample_lead() -> Lead {
        Lead {
            status: true,
            radar: true,
            radar_track_id: 7,
            d_rel: 40.,
            v_lead: 20.,
            a_lead_k: 0.,
            cut_out_time: 0.8,
            cut_out_confidence: 1.0,
            ..Lead::default()
        }
    }

    #[test]
    fn ignore_lead_lifts_lead0_above_cruise_and_sets_credit_active() -> Result<(), Error> {
        let physical = [30.; 13];
        let mut cruise = [45.; 13];
        cruise[12] = 20.; // test max(lead0, cruise + 1.0) preserves larger lead0
        let lead = sample_lead();
        let plan = Plan::default();
        let (out, credit_active) = apply_lead0_relief(
            &physical,
            &cruise,
            &Lead0ReliefInput {
                cutout_enabled: true,
                reset: false,
                restore_follow: false,
                ignore_lead_active: true,
                lane_change_gap: &plan,
                lead_one: &lead,
                speed: 20.,
                max_accel: 0.8,
                follow: 1.2,
                stop_distance: 6.,
                ratio: 0.9,
            },
        )?;
        assert!(credit_active);
        assert_eq!(out[0], 46.);
        assert_eq!(out[12], 30.);
        Ok(())
    }

    #[test]
    fn restore_follow_vetoes_ignore_lead_gap_credit_and_cutout_relief() -> Result<(), Error> {
        let physical = [30.; 13];
        let cruise = [50.; 13];
        let lead = sample_lead();
        let target = Lead {
            radar_track_id: 9,
            d_rel: 120.,
            ..lead
        };
        let active_plan = Plan {
            active: true,
            primary_id: 7,
            targets: vec![GapLead::read(Some(&target)).unwrap()],
            clearance: 0.5,
            confidence: 1.0,
            fast: true,
            ..Plan::default()
        };

        // 1. restore_follow vetoes ignore_lead
        let (out, credit) = apply_lead0_relief(
            &physical,
            &cruise,
            &Lead0ReliefInput {
                cutout_enabled: true,
                reset: false,
                restore_follow: true,
                ignore_lead_active: true,
                lane_change_gap: &active_plan,
                lead_one: &lead,
                speed: 20.,
                max_accel: 0.8,
                follow: 1.2,
                stop_distance: 6.,
                ratio: 0.9,
            },
        )?;
        assert!(!credit);
        assert_eq!(out, physical);

        // 2. restore_follow vetoes lane_change_gap credit
        let (out, credit) = apply_lead0_relief(
            &physical,
            &cruise,
            &Lead0ReliefInput {
                cutout_enabled: true,
                reset: false,
                restore_follow: true,
                ignore_lead_active: false,
                lane_change_gap: &active_plan,
                lead_one: &lead,
                speed: 20.,
                max_accel: 0.8,
                follow: 1.2,
                stop_distance: 6.,
                ratio: 0.9,
            },
        )?;
        assert!(!credit);
        assert_eq!(out, physical);

        // 3. restore_follow vetoes cutout_relief when lane_change_gap is inactive
        let inactive = Plan::default();
        let (out_vetoed, credit_vetoed) = apply_lead0_relief(
            &physical,
            &cruise,
            &Lead0ReliefInput {
                cutout_enabled: true,
                reset: false,
                restore_follow: true,
                ignore_lead_active: false,
                lane_change_gap: &inactive,
                lead_one: &lead,
                speed: 20.,
                max_accel: 0.8,
                follow: 1.2,
                stop_distance: 6.,
                ratio: 0.9,
            },
        )?;
        assert!(!credit_vetoed);
        assert_eq!(out_vetoed, physical);

        // Without restore_follow, cutout_relief applies on later horizons (credit stays false)
        let (out_cutout, credit_cutout) = apply_lead0_relief(
            &physical,
            &cruise,
            &Lead0ReliefInput {
                cutout_enabled: true,
                reset: false,
                restore_follow: false,
                ignore_lead_active: false,
                lane_change_gap: &inactive,
                lead_one: &lead,
                speed: 20.,
                max_accel: 0.8,
                follow: 1.2,
                stop_distance: 6.,
                ratio: 0.9,
            },
        )?;
        assert!(!credit_cutout);
        assert!(out_cutout[12] > physical[12]);

        // Active fast plan without restore_follow applies credit and marks credit_active
        let (out_fast, credit_fast) = apply_lead0_relief(
            &physical,
            &cruise,
            &Lead0ReliefInput {
                cutout_enabled: true,
                reset: false,
                restore_follow: false,
                ignore_lead_active: false,
                lane_change_gap: &active_plan,
                lead_one: &lead,
                speed: 20.,
                max_accel: 0.8,
                follow: 1.2,
                stop_distance: 6.,
                ratio: 0.9,
            },
        )?;
        assert!(credit_fast);
        assert!(out_fast[12] > physical[12]);
        Ok(())
    }
}
