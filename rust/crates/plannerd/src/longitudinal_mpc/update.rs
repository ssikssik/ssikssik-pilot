use super::{trajectory, Input, LongitudinalMpc, MpcSource, PlannerMode, Weights, TIMES};
use crate::{
    lead_close_brake,
    lead_response::{self, ResponseInput},
    solver::{Field, Statistic},
    Error,
};
use openpilot_control_policy::math::{interp, maximum};

pub(super) const LC_BOOST_A_CHANGE_FACTOR: f64 = 0.15;
pub(super) const LC_BOOST_JERK_FACTOR: f64 = 0.35;
pub(super) const LC_BOOST_SPEED_ERROR: f64 = 0.5;
pub(super) const NAVI_DECEL_A_CHANGE_FACTOR: f64 = 0.15;
pub(super) const NAVI_DECEL_JERK_FACTOR: f64 = 0.35;
pub(super) const NAVI_DECEL_OBSTACLE_COST_FACTOR: f64 = 3.5;
pub(super) const NAVI_DECEL_SPEED_ERROR: f64 = 0.25;

#[derive(Clone, Copy, Debug)]
pub(super) struct NaviDecelBoostInput {
    pub mode: PlannerMode,
    pub reset: bool,
    pub lane_change_boost: bool,
    pub navi_decel_active: bool,
    pub source: MpcSource,
    pub speed_excess: f64,
}

pub(super) fn apply_navi_decel_boost(
    input: NaviDecelBoostInput,
    a_change_factor: f64,
    jerk_factor: f64,
    obstacle_cost_factor: f64,
) -> (bool, f64, f64, f64) {
    let active = input.mode == PlannerMode::Acc
        && !input.reset
        && !input.lane_change_boost
        && input.navi_decel_active
        && input.source == MpcSource::Cruise
        && input.speed_excess > NAVI_DECEL_SPEED_ERROR;
    if active {
        (
            true,
            a_change_factor.min(NAVI_DECEL_A_CHANGE_FACTOR),
            jerk_factor.min(NAVI_DECEL_JERK_FACTOR),
            obstacle_cost_factor.max(NAVI_DECEL_OBSTACLE_COST_FACTOR),
        )
    } else {
        (false, a_change_factor, jerk_factor, obstacle_cost_factor)
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LaneChangeBoostInput {
    pub mode: PlannerMode,
    pub cutout_enabled: bool,
    pub reset: bool,
    pub restore_follow: bool,
    pub accel_boost: bool,
    pub speed_error: f64,
    pub source: MpcSource,
    pub lane_change_credit_active: bool,
}

pub(super) fn apply_lane_change_boost(
    input: LaneChangeBoostInput,
    a_change_factor: f64,
    jerk_factor: f64,
) -> (bool, f64, f64) {
    let active = input.mode == PlannerMode::Acc
        && input.cutout_enabled
        && !input.reset
        && !input.restore_follow
        && input.accel_boost
        && input.speed_error > LC_BOOST_SPEED_ERROR
        && (input.source == MpcSource::Cruise || input.lane_change_credit_active);
    if active {
        (
            true,
            a_change_factor.min(LC_BOOST_A_CHANGE_FACTOR),
            jerk_factor.min(LC_BOOST_JERK_FACTOR),
        )
    } else {
        (false, a_change_factor, jerk_factor)
    }
}

fn reset_warning(status: i32, now: f64, last: &mut f64) -> Option<i32> {
    if status != 0 && now > *last + 5. {
        *last = now;
        Some(status)
    } else {
        None
    }
}

impl LongitudinalMpc {
    pub fn update(
        &mut self,
        mut input: Input<'_>,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        let speed = self.initial[1];
        let acceleration = self.initial[2];
        self.status = input.radar.lead_one.status || input.radar.lead_two.status;
        let mut following = input
            .carrot
            .following_time(input.personality, speed, acceleration)?;
        let stop_strength = input.carrot.config.stop_go_stop_strength.clamp(0, 10);
        let close_brake = self.mode == PlannerMode::Acc
            && input.carrot.config.stop_go_assist >= 1
            && stop_strength > 0;
        if !close_brake {
            self.close_extra = 0.;
        }
        following += self.close_extra;
        if input.t_follow_offset.is_finite() && input.t_follow_offset > 0.0 {
            following += input.t_follow_offset;
        }
        let (lead0, speed0) = trajectory::lead(&input.radar.lead_one, speed);
        let (lead1, speed1) = trajectory::lead(&input.radar.lead_two, speed);
        let brake = input.carrot.comfort_brake;
        let stop = input.carrot.config.stop_distance;
        self.base_desired_distances = [speed0, speed1].map(|lead_speed| {
            trajectory::scalar_desired_distance(speed, lead_speed, following, brake, stop)
        });
        let tesla_stop = input
            .tesla_stop_distance
            .is_some_and(|d| !input.reset && d.is_finite() && (0. ..255.).contains(&d));
        if tesla_stop {
            self.mode = PlannerMode::Acc;
        }
        let (mode, cruise, stop_x) = if self.mode == PlannerMode::Blended {
            (self.mode, input.cruise, 1000.)
        } else {
            (
                if tesla_stop {
                    PlannerMode::Acc
                } else {
                    input.carrot.mode
                },
                input.carrot.cruise_speed,
                input.carrot.stop_distance,
            )
        };
        let physical = std::array::from_fn(|i| {
            [
                lead0[i][0] + trajectory::stopped_equivalence(lead0[i][1]),
                lead1[i][0] + trajectory::stopped_equivalence(lead1[i][1]),
            ]
        });
        for row in &mut self.parameters {
            row[0] = if input.reset { acceleration } else { -4. };
            row[1] = maximum(
                0.,
                if input.reset {
                    acceleration
                } else {
                    self.maximum_accel
                },
            );
        }
        let obstacles = self.obstacles(&mut input, mode, cruise, stop_x, &physical, following)?;
        let lead_index = usize::from(self.source == MpcSource::Lead1);
        let response_lead = [&input.radar.lead_one, &input.radar.lead_two][lead_index];
        let response_input = ResponseInput {
            level: input.carrot.lead_response,
            enabled: mode == PlannerMode::Acc
                && input.response_enabled
                && input.track_frames[lead_index] >= 3,
            source: self.source,
            lead_status: response_lead.status
                && response_lead.radar
                && response_lead.radar_track_id >= 0,
            lead_acceleration: response_lead.a_lead_k,
            ego_acceleration: input.measured_acceleration,
            relative_speed: response_lead.v_rel,
            gap_margin: if response_lead.status {
                response_lead.d_rel - self.base_desired_distances[lead_index]
            } else {
                -1.
            },
            speed_error: cruise - speed,
        };
        let request = self.response_state.update(
            lead_response::request(response_input),
            self.dt,
            response_lead.radar_track_id,
        )?;
        // A stop anywhere ahead keeps its braking.
        let stop_ahead = obstacles
            .rows
            .iter()
            .any(|row| trajectory::argmin(row) == 3);
        self.release_strength = lead_response::release_strength(ResponseInput {
            enabled: response_input.enabled && !stop_ahead,
            ..response_input
        });
        let (release_a_change_factor, release_jerk_factor) = lead_response::apply_release(
            self.release_strength,
            request.a_change_cost_factor,
            request.jerk_cost_factor,
        );
        let (lane_change_boost, response_a_change_factor, response_jerk_factor) =
            apply_lane_change_boost(
                LaneChangeBoostInput {
                    mode,
                    cutout_enabled: input.cutout_enabled,
                    reset: input.reset,
                    restore_follow: input.carrot.lane_change_restore_follow,
                    accel_boost: input.carrot.lane_change_accel_boost,
                    speed_error: cruise - speed,
                    source: self.source,
                    lane_change_credit_active: obstacles.lane_change_credit_active,
                },
                release_a_change_factor,
                release_jerk_factor,
            );
        let base_obstacle_cost_factor = if close_brake {
            lead_close_brake::obstacle_cost_factor(self.close_extra)
        } else {
            1.0
        };
        let (
            navi_decel_boost,
            response_a_change_factor,
            response_jerk_factor,
            obstacle_cost_factor,
        ) = apply_navi_decel_boost(
            NaviDecelBoostInput {
                mode,
                reset: input.reset,
                lane_change_boost,
                navi_decel_active: input.carrot.navi_decel_active,
                source: self.source,
                speed_excess: speed - cruise,
            },
            response_a_change_factor,
            response_jerk_factor,
            base_obstacle_cost_factor,
        );
        self.lane_change_boost = lane_change_boost;
        self.navi_decel_boost = navi_decel_boost;
        self.response_active = request.active;
        self.response_level = if request.active { request.level } else { 0 };
        self.set_weights(Weights {
            previous_accel_constraint: input.previous_accel_constraint,
            jerk_factor: input.carrot.following.jerk_factor,
            change_cost_starting: input.change_cost_starting,
            change_cost_factor: if close_brake {
                response_a_change_factor.min(lead_close_brake::a_change_cost_factor_scaled(
                    speed,
                    &input.radar.lead_one,
                    super::A_CHANGE_COST,
                    stop_strength,
                ))
            } else {
                response_a_change_factor
            },
            jerk_cost_factor: response_jerk_factor,
            obstacle_cost_factor,
        })?;
        let (comfort_reliefs, queue_trial) = self.gaps(
            &input,
            mode,
            following,
            &[lead0, lead1],
            &physical,
            &obstacles,
        );
        for (index, row) in self.reference.iter_mut().enumerate() {
            row[1] = input.reference.x[index];
            row[2] = input.reference.speed[index];
            row[3] = input.reference.acceleration[index];
            row[5] = input.reference.jerk[index];
        }
        for stage in 0..12 {
            self.solver
                .set(stage, Field::Reference, &self.reference[stage])?;
        }
        self.solver
            .set(12, Field::Reference, &self.reference[12][..5])?;
        for (i, row) in self.parameters.iter_mut().enumerate() {
            row[2] = trajectory::numpy_min(&obstacles.rows[i][..obstacles.columns]);
            row[3] = self.previous_acceleration[i];
            row[4] = following;
            row[6] = brake;
            row[7] = stop;
        }
        self.following_time = following;
        if close_brake {
            let close_request = if input.carrot.lane_change_active {
                0.0
            } else {
                lead_close_brake::tf_extra_request_scaled(
                    speed,
                    &input.radar.lead_one,
                    self.base_desired_distances[0],
                    stop_strength,
                )
            };
            self.close_extra =
                lead_close_brake::ramp_extra(self.close_extra, close_request, self.dt);
        }
        let mut warning = self.run(clock)?;
        if comfort_reliefs.iter().flatten().any(|v| *v != 0.)
            && self.solution_status == 0
        {
            let reserve_ok = [lead0, lead1].iter().enumerate().all(|(index, lead)| {
                if !comfort_reliefs.iter().any(|row| row[index] != 0.) {
                    return true;
                }
                let gaps = std::array::from_fn(|i| lead[i][0] - self.x[i][0]);
                let danger = std::array::from_fn(|i| {
                    physical[i][index]
                        - self.x[i][0]
                        - self.parameters[i][5]
                            * trajectory::safe_distance(self.x[i][1], following, brake, stop)
                });
                if queue_trial {
                    return super::gaps::queue_path_has_reserve(&gaps, &danger, stop);
                }
                crate::braking_gap::has_reserve(&self.speed, &gaps, &danger, &TIMES, stop)
            });
            if !reserve_ok {
                for (row, relief) in self.gap_margins.iter_mut().zip(comfort_reliefs) {
                    for i in 0..2 {
                        row[i] += relief[i];
                    }
                }
                for state in &mut self.comfort_states {
                    state.relief = 0.;
                }
                // Admission used the preceding solution, not the just-computed trial.
                let predicted_speed = self.gap_predicted_speed;
                self.gap_reference(&predicted_speed, &obstacles);
                self.displayed_gap(&input, &physical, &obstacles);
                for stage in 0..12 {
                    self.solver
                        .set(stage, Field::Reference, &self.reference[stage])?;
                }
                self.solver
                    .set(12, Field::Reference, &self.reference[12][..5])?;
                let trial_times = self.times;
                warning = self.run(clock)?.or(warning);
                for (value, trial) in self.times.iter_mut().zip(trial_times) {
                    *value += trial;
                }
            }
        }
        if self.solution_status != 0 {
            return Ok(warning);
        }
        if mode == PlannerMode::Acc {
            self.predicted_danger_margin = 1000.;
            if input.radar.lead_one.status {
                let margins = TIMES
                    .iter()
                    .enumerate()
                    .filter(|(_, time)| **time > 0.2 && **time < 3.)
                    .map(|(i, _)| {
                        physical[i][0]
                            - self.x[i][0]
                            - self.danger_factor
                                * trajectory::safe_distance(self.x[i][1], following, brake, stop)
                    });
                self.predicted_danger_margin = trajectory::numpy_min_iter(margins);
            }
        }
        let crashed = TIMES
            .iter()
            .enumerate()
            .any(|(i, time)| *time < 5. && lead0[i][0] - self.x[i][0] < 0.25);
        self.crash_count = if crashed && input.radar.lead_one.model_prob > 0.9 {
            self.crash_count + 1
        } else {
            0
        };
        if self.mode == PlannerMode::Blended {
            let close = |index| {
                (0..13).any(|i| {
                    (physical[i][index]
                        - trajectory::safe_distance(self.x[i][1], following, brake, stop))
                        - self.x[i][0]
                        < 0.
                })
            };
            if close(0) {
                self.source = MpcSource::Lead0;
            }
            if close(1) && physical[0][1] - physical[0][0] != 0. {
                self.source = MpcSource::Lead1;
            }
        }
        Ok(warning)
    }

    pub fn run(&mut self, clock: &mut impl FnMut() -> f64) -> Result<Option<i32>, Error> {
        for stage in 0..13 {
            self.solver
                .set(stage, Field::Parameters, &self.parameters[stage])?;
        }
        self.solver.set(0, Field::LowerBound, &self.initial)?;
        self.solver.set(0, Field::UpperBound, &self.initial)?;
        self.solution_status = self.solver.solve();
        self.times = [
            Statistic::TotalTime,
            Statistic::QpTime,
            Statistic::LinearizationTime,
            Statistic::IntegratorTime,
        ]
        .map(|field| self.solver.statistic(field));
        // Preserve the failed solve's status and warning cooldown across
        // recovery. Coasting and publication both consume this status.
        let warning = reset_warning(self.solution_status, clock(), &mut self.last_warning);
        if self.solution_status != 0 {
            self.reset_solver()?;
            return Ok(warning);
        }
        for (stage, row) in self.x.iter_mut().enumerate() {
            self.solver.get(stage, Field::State, row)?;
        }
        for (stage, row) in self.u.iter_mut().enumerate() {
            self.solver.get(stage, Field::Control, row)?;
        }
        self.speed = self.x.map(|row| row[1]);
        self.acceleration = self.x.map(|row| row[2]);
        self.jerk = self.u.map(|row| row[0]);
        for (i, value) in self.previous_acceleration.iter_mut().enumerate() {
            *value = interp(TIMES[i] + self.dt, &TIMES, &self.acceleration)?;
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::{
        apply_lane_change_boost, apply_navi_decel_boost, reset_warning, LaneChangeBoostInput,
        MpcSource, NaviDecelBoostInput, PlannerMode, LC_BOOST_A_CHANGE_FACTOR,
        LC_BOOST_JERK_FACTOR, LC_BOOST_SPEED_ERROR, NAVI_DECEL_A_CHANGE_FACTOR,
        NAVI_DECEL_JERK_FACTOR, NAVI_DECEL_OBSTACLE_COST_FACTOR, NAVI_DECEL_SPEED_ERROR,
    };

    #[test]
    fn solver_status_and_warning_cooldown_are_independent() {
        let mut last = 0.;
        assert_eq!(reset_warning(4, 6., &mut last), Some(4));
        assert_eq!(reset_warning(1, 6.05, &mut last), None);
        assert_eq!(reset_warning(0, 10., &mut last), None);
        assert_eq!(reset_warning(3, 11., &mut last), None);
        assert_eq!(reset_warning(3, 11.05, &mut last), Some(3));
    }

    #[test]
    fn lane_change_boost_relaxes_weights_only_under_safe_cruise_or_credited_lead() {
        let base = LaneChangeBoostInput {
            mode: PlannerMode::Acc,
            cutout_enabled: true,
            reset: false,
            restore_follow: false,
            accel_boost: true,
            speed_error: LC_BOOST_SPEED_ERROR + 0.5,
            source: MpcSource::Cruise,
            lane_change_credit_active: false,
        };

        // Active on Cruise source -> caps factors at 0.15 / 0.35
        assert_eq!(
            apply_lane_change_boost(base, 1.0, 1.0),
            (true, LC_BOOST_A_CHANGE_FACTOR, LC_BOOST_JERK_FACTOR)
        );
        // Preserves even lower existing factors
        assert_eq!(apply_lane_change_boost(base, 0.10, 0.20), (true, 0.10, 0.20));

        // Active on Lead0 when lane_change_credit_active is true
        assert_eq!(
            apply_lane_change_boost(
                LaneChangeBoostInput {
                    source: MpcSource::Lead0,
                    lane_change_credit_active: true,
                    ..base
                },
                1.0,
                1.0
            ),
            (true, LC_BOOST_A_CHANGE_FACTOR, LC_BOOST_JERK_FACTOR)
        );

        // Inactive on Lead0 / Lead1 / E2e without credit, or when any veto/gate triggers
        for blocked in [
            LaneChangeBoostInput {
                source: MpcSource::Lead0,
                ..base
            },
            LaneChangeBoostInput {
                source: MpcSource::Lead1,
                ..base
            },
            LaneChangeBoostInput {
                source: MpcSource::E2e,
                ..base
            },
            LaneChangeBoostInput {
                mode: PlannerMode::Blended,
                ..base
            },
            LaneChangeBoostInput {
                cutout_enabled: false,
                ..base
            },
            LaneChangeBoostInput {
                reset: true,
                ..base
            },
            LaneChangeBoostInput {
                restore_follow: true,
                ..base
            },
            LaneChangeBoostInput {
                accel_boost: false,
                ..base
            },
            LaneChangeBoostInput {
                speed_error: LC_BOOST_SPEED_ERROR,
                ..base
            },
        ] {
            assert_eq!(apply_lane_change_boost(blocked, 0.8, 0.9), (false, 0.8, 0.9));
        }
    }

    #[test]
    fn navi_decel_boost_sharpens_cruise_tracking_only_while_slowing() {
        let base = NaviDecelBoostInput {
            mode: PlannerMode::Acc,
            reset: false,
            lane_change_boost: false,
            navi_decel_active: true,
            source: MpcSource::Cruise,
            speed_excess: NAVI_DECEL_SPEED_ERROR + 1.0,
        };
        assert_eq!(
            apply_navi_decel_boost(base, 1.0, 1.0, 1.0),
            (
                true,
                NAVI_DECEL_A_CHANGE_FACTOR,
                NAVI_DECEL_JERK_FACTOR,
                NAVI_DECEL_OBSTACLE_COST_FACTOR,
            )
        );
        // Preserves stricter a_change/jerk factors and larger existing obstacle weights.
        assert_eq!(
            apply_navi_decel_boost(base, 0.10, 0.20, 4.5),
            (true, 0.10, 0.20, 4.5)
        );
        for blocked in [
            NaviDecelBoostInput {
                mode: PlannerMode::Blended,
                ..base
            },
            NaviDecelBoostInput {
                reset: true,
                ..base
            },
            NaviDecelBoostInput {
                lane_change_boost: true,
                ..base
            },
            NaviDecelBoostInput {
                navi_decel_active: false,
                ..base
            },
            NaviDecelBoostInput {
                source: MpcSource::Lead0,
                ..base
            },
            NaviDecelBoostInput {
                source: MpcSource::Lead1,
                ..base
            },
            NaviDecelBoostInput {
                source: MpcSource::E2e,
                ..base
            },
            NaviDecelBoostInput {
                speed_excess: NAVI_DECEL_SPEED_ERROR,
                ..base
            },
        ] {
            assert_eq!(
                apply_navi_decel_boost(blocked, 0.8, 0.9, 1.2),
                (false, 0.8, 0.9, 1.2)
            );
        }
    }
}
