use super::{CarrotPlanner, Input, LongControlState, LongitudinalPlanner, Parameters};
use crate::{
    carrot::{TrafficState, XState},
    lead::Lead,
    lead2_predecel::{self, Lead2PreDecelInput},
    lead_obstacles, longitudinal_mpc,
    longitudinal_stop_profile::stopped_lead_profile,
    stop_go_assist,
    turn_accel::{self, TurnInput},
    types::{MpcSource, Personality, PlannerMode},
    Error,
};
use num_traits::ToPrimitive;
use openpilot_control_policy::math::{clip, maximum, minimum};

const CLOSING_MERGE_MIN_ACCEL: f64 = -0.25;
const CLOSING_MERGE_JERK_LIMIT: f64 = 0.75;

/// Matches `cruise.rs` `_gas_tok_timer` (0.4 s).
const GAS_TOK_HOLD_TIME_S: f64 = 0.40;

#[derive(Clone, Copy, Debug)]
struct GasTokHoldContext {
    base_reset: bool,
    longitudinal_control: bool,
    enabled: bool,
    mode: PlannerMode,
    gas_pressed: bool,
    brake_pressed: bool,
    standstill: bool,
    force_deceleration: bool,
    soft_hold_active: bool,
    v_cruise_initialized: bool,
    should_stop: bool,
    fcw: bool,
    dt: f64,
}

fn update_gas_tok_hold_step(
    ctx: GasTokHoldContext,
    gas_tok_hold_s: &mut f64,
    was_long_active: &mut bool,
) -> bool {
    let dt_valid = ctx.dt.is_finite() && ctx.dt > 0.0;
    let eligible = ctx.longitudinal_control
        && ctx.enabled
        && ctx.mode == PlannerMode::Acc
        && !ctx.brake_pressed
        && !ctx.standstill
        && !ctx.force_deceleration
        && !ctx.soft_hold_active
        && ctx.v_cruise_initialized
        && !ctx.should_stop
        && !ctx.fcw
        && dt_valid;
    if ctx.gas_pressed {
        if eligible && *was_long_active && *gas_tok_hold_s < GAS_TOK_HOLD_TIME_S - 1e-9 {
            *gas_tok_hold_s += ctx.dt;
            return false;
        }
        *was_long_active = false;
        return ctx.base_reset;
    }
    *gas_tok_hold_s = 0.0;
    *was_long_active = !ctx.base_reset && eligible;
    ctx.base_reset
}

#[derive(Clone, Copy, Debug)]
struct SmoothLeadStopContext<'a> {
    smooth_lead_stop_car: bool,
    longitudinal_control: bool,
    smooth_lead_stop_enabled: bool,
    mode: PlannerMode,
    source: MpcSource,
    solution_status: i32,
    reset: bool,
    force_deceleration: bool,
    fcw: bool,
    cutin_predecel_active: bool,
    lane_change_active: bool,
    prepare_control_active: bool,
    start_hold: bool,
    smooth_lead_checks: bool,
    lead_one: &'a Lead,
    lead_two: &'a Lead,
    lead_one_track_frames: u64,
    pitch_rad: Option<f64>,
    drive: bool,
    standstill: bool,
    brake_pressed: bool,
    gas_pressed: bool,
    v_ego: f64,
    a_ego: f64,
    target_acceleration: f64,
    should_stop: bool,
    stop_distance: f64,
    action_time: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct SmoothLeadStopOutput {
    track_id: i32,
    min_range: f64,
    accel: f64,
    jerk: f64,
}

fn evaluate_smooth_lead_stop(ctx: &SmoothLeadStopContext<'_>) -> Option<SmoothLeadStopOutput> {
    if !(ctx.smooth_lead_stop_car
        && ctx.longitudinal_control
        && ctx.smooth_lead_stop_enabled
        && ctx.mode == PlannerMode::Acc
        && ctx.source == MpcSource::Lead0
        && ctx.solution_status == 0
        && !ctx.reset
        && !ctx.force_deceleration
        && !ctx.fcw
        && !ctx.cutin_predecel_active
        && !ctx.lane_change_active
        && !ctx.prepare_control_active
        && !ctx.start_hold
        && ctx.smooth_lead_checks)
    {
        return None;
    }
    let lead_one = ctx.lead_one;
    let lead_two = ctx.lead_two;
    if !(lead_one.status
        && lead_one.radar
        && lead_one.radar_track_id >= 0
        && ctx.lead_one_track_frames >= 10
        && lead_one.v_lead.abs() <= 0.25
        && lead_one.a_lead_k.abs() <= 0.3
        && (lead_one.v_rel + ctx.v_ego).abs() <= 0.3
        && (!lead_two.status
            || lead_two.radar_track_id == lead_one.radar_track_id
            || lead_two.d_rel > lead_one.d_rel + 2.0)
        && ctx.pitch_rad.is_some_and(|p| p.abs() <= 0.025)
        && ctx.drive
        && !ctx.standstill
        && !ctx.brake_pressed
        && !ctx.gas_pressed
        && ctx.target_acceleration >= -2.0
        && ctx.stop_distance >= 3.2)
    {
        return None;
    }
    let distance = lead_one.d_rel - ctx.stop_distance - 0.35;
    let profile = stopped_lead_profile(ctx.v_ego, ctx.a_ego, distance, ctx.action_time)?;
    // Existing planner still owns a more urgent stop or appreciably stronger braking.
    let relief = if ctx.target_acceleration >= -1.0 {
        0.25
    } else {
        0.0
    };
    if profile.accel <= ctx.target_acceleration + relief
        && (!ctx.should_stop || profile.duration <= ctx.action_time + 1.0)
    {
        Some(SmoothLeadStopOutput {
            track_id: lead_one.radar_track_id,
            min_range: maximum(ctx.stop_distance, lead_one.d_rel - ctx.v_ego * 0.15 - 0.25),
            accel: profile.accel,
            jerk: profile.jerk,
        })
    } else {
        None
    }
}

#[derive(Clone, Copy, Debug)]
struct LaneChangeAccelContext {
    rise_mps3: f64,
    cap_mps2: f64,
    longitudinal_control: bool,
    mode: PlannerMode,
    source: MpcSource,
    reset: bool,
    gas_pressed: bool,
    brake_pressed: bool,
    should_stop: bool,
    fcw: bool,
    lane_change_closing: bool,
    lane_change_accel_boost: bool,
    lane_change_ignore_lead_active: bool,
    v_ego: f64,
    dt: f64,
    previous_a_target: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct LaneChangeAccelState {
    target_acceleration: f64,
    desired_acceleration: f64,
    target_speed: f64,
    target_jerk: f64,
    coasting_target: f64,
    releasing: bool,
}

fn apply_limit_lane_change_acceleration_step(
    ctx: LaneChangeAccelContext,
    state: &mut LaneChangeAccelState,
) {
    // Smooth positive acceleration only. A returning lead, cut-in or brake request must take effect immediately.
    if ctx.rise_mps3 <= 0.
        || !ctx.longitudinal_control
        || ctx.mode != PlannerMode::Acc
        || ctx.reset
        || ctx.gas_pressed
        || ctx.brake_pressed
        || ctx.should_stop
        || ctx.fcw
        || !ctx.dt.is_finite()
        || ctx.dt <= 0.0
        || !ctx.previous_a_target.is_finite()
    {
        state.releasing = false;
        return;
    }
    if ctx.lane_change_closing {
        // Cancel residual propulsion immediately. Ease into the same limited
        // deceleration as closing-merge coast while the full lead plan recovers.
        let ceiling = minimum(
            0.0,
            maximum(
                CLOSING_MERGE_MIN_ACCEL,
                ctx.previous_a_target - CLOSING_MERGE_JERK_LIMIT * ctx.dt,
            ),
        );
        if state.target_acceleration > ceiling {
            state.target_acceleration = ceiling;
            state.desired_acceleration = minimum(state.desired_acceleration, ceiling);
            state.target_speed = minimum(
                state.target_speed,
                maximum(0.0, ctx.v_ego + ceiling * ctx.dt),
            );
            state.target_jerk = minimum(
                state.target_jerk,
                (ceiling - ctx.previous_a_target) / ctx.dt,
            );
            state.coasting_target = 0.0;
        }
        state.releasing = true;
        return;
    }
    if !(ctx.lane_change_accel_boost || state.releasing) {
        return;
    }

    let previous_accel = maximum(0.0, ctx.previous_a_target);
    let mut ceiling = previous_accel + ctx.rise_mps3 * ctx.dt;
    if ctx.lane_change_ignore_lead_active && ctx.source == MpcSource::Cruise {
        // While the departing lead is still being ignored, hold back extra acceleration.
        // Preserve acceleration that was already established before the manoeuvre.
        ceiling = minimum(ceiling, maximum(previous_accel, ctx.cap_mps2));
    }
    state.releasing = state.target_acceleration > ceiling;
    if state.releasing {
        state.target_acceleration = ceiling;
        state.desired_acceleration = minimum(state.desired_acceleration, ceiling);
        state.target_speed = minimum(state.target_speed, ctx.v_ego + ceiling * ctx.dt);
        state.target_jerk = minimum(state.target_jerk, (ceiling - previous_accel) / ctx.dt);
    }
}

#[derive(Clone, Copy, Debug)]
struct ClosingMergeContext {
    enabled: bool,
    longitudinal_control: bool,
    mode: PlannerMode,
    closing_merge: bool,
    reset: bool,
    closing_merge_checks: bool,
    gas_pressed: bool,
    brake_pressed: bool,
    left_blinker: bool,
    right_blinker: bool,
    lane_change_active: bool,
    v_ego: f64,
    dt: f64,
    previous_a_target: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct ClosingMergeState {
    target_acceleration: f64,
    desired_acceleration: f64,
    target_speed: f64,
    target_jerk: f64,
    coasting_target: f64,
}

fn apply_closing_merge_coast_step(ctx: ClosingMergeContext, state: &mut ClosingMergeState) {
    if ctx.enabled
        && ctx.longitudinal_control
        && ctx.mode == PlannerMode::Acc
        && ctx.closing_merge
        && !ctx.reset
        && ctx.closing_merge_checks
        && !ctx.gas_pressed
        && !ctx.brake_pressed
        && !ctx.left_blinker
        && !ctx.right_blinker
        && !ctx.lane_change_active
        && ctx.dt.is_finite()
        && ctx.dt > 0.0
        && ctx.previous_a_target.is_finite()
    {
        // Ease off propulsion ahead of lead selection; keep any stronger request.
        let ceiling = maximum(
            CLOSING_MERGE_MIN_ACCEL,
            ctx.previous_a_target - CLOSING_MERGE_JERK_LIMIT * ctx.dt,
        );
        if state.target_acceleration > ceiling {
            state.target_acceleration = ceiling;
            state.desired_acceleration = minimum(state.desired_acceleration, ceiling);
            state.target_speed = minimum(
                state.target_speed,
                maximum(0.0, ctx.v_ego + ceiling * ctx.dt),
            );
            state.target_jerk = minimum(
                state.target_jerk,
                (ceiling - ctx.previous_a_target) / ctx.dt,
            );
            state.coasting_target = 0.0;
        }
    }
}

fn fresh_recovery_sample(stamp_ns: u64, now_ns: u64, speed: f64, accel: f64) -> bool {
    // A queued publication may be marked updated even after a scheduling delay.
    stamp_ns != 0
        && now_ns
            .checked_sub(stamp_ns)
            .is_some_and(|age| age < 100_000_000)
        && speed.is_finite()
        && speed > 0.
        && accel.is_finite()
}

impl LongitudinalPlanner {
    pub fn update(
        &mut self,
        input: &Input<'_>,
        carrot: &mut CarrotPlanner,
        parameters: &mut impl Parameters,
        wall_clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        self.update_with_signals(input, carrot, parameters, wall_clock, mono_clock, None)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update_with_signals(
        &mut self,
        input: &Input<'_>,
        carrot: &mut CarrotPlanner,
        parameters: &mut impl Parameters,
        wall_clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
        mut signals: Option<&mut (dyn crate::carrot::SignalSource + '_)>,
    ) -> Result<Option<i32>, Error> {
        let previous_a_target = self
            .transitions
            .unshaped
            .take()
            .unwrap_or(self.target_acceleration);
        if self.slow_params.refresh_if_due(self.dt, parameters)? {
            self.coasting_percent = self.slow_params.coasting_percent;
        }
        self.mpc.mode = if input.experimental {
            PlannerMode::Blended
        } else {
            PlannerMode::Acc
        };
        let car = input.carrot.car;
        let speed = car.v_ego;
        // Zero at speed requests a paddle stop. Keep invalid measurements
        // out of stateful planner inputs without synthesizing that request.
        let invalid_set_speed = !car.v_cruise.is_finite() || car.v_cruise < 0.;
        let invalid_cruise = invalid_set_speed || !car.v_clu_ratio.is_finite();
        let cruise_kph = if invalid_set_speed {
            (speed.max(0.) * 3.6).min(145.)
        } else {
            minimum(car.v_cruise, 145.)
        };
        self.cruise_kph = carrot.update_with_signals(
            &input.carrot,
            cruise_kph,
            self.mpc.mode,
            parameters,
            wall_clock,
            mono_clock,
            signals.as_deref_mut(),
        )?;
        self.mpc.mode = carrot.mode;
        let mut cruise = self.cruise_kph * (1. / 3.6);
        if car.v_clu_ratio.is_finite() && car.v_clu_ratio > 0.5 {
            self.cluster_ratio = car.v_clu_ratio;
            cruise *= car.v_clu_ratio;
        }
        if let Some(dash) = &mut self.tesla_dash {
            cruise = dash.update(
                car,
                input.car_updated_valid && input.tesla.can_valid && !input.tesla.sensors_invalid,
                mono_clock(),
                self.cruise_kph == cruise_kph,
                cruise,
            );
        }
        let reset = (if self.vehicle.longitudinal_control {
            input.control_state == LongControlState::Off
        } else {
            !input.enabled
        }) || car.v_cruise == 255.
            || carrot.soft_hold_active != 0;
        if let Some(stop) = &mut self.tesla_stop {
            let decision = stop.update(
                &input.tesla,
                input.boot_ns,
                input.enabled,
                !reset && input.long_active_checks,
            );
            if decision.fault {
                carrot.add_tesla_event(true, mono_clock);
            } else if decision.warn {
                carrot.add_tesla_event(false, mono_clock);
            }
            self.tesla_blended = self.mpc.mode == PlannerMode::Blended && decision.active;
            if decision.active {
                self.mpc.mode = PlannerMode::Acc;
            }
            self.stop_line_decision = Some(decision);
        } else if let Some(car) = input.noo.as_ref() {
            let enabled = parameters.integer("NooSignalStop")? == 1;
            let (decision, control) = self.noo_stop.tick(
                car,
                input.boot_ns,
                input.enabled,
                !reset && input.long_active_checks,
                enabled,
            );
            let active = control.as_ref().is_some_and(|d| d.active);
            self.tesla_blended = self.mpc.mode == PlannerMode::Blended && active;
            if active {
                self.mpc.mode = PlannerMode::Acc;
            }
            self.stop_line_decision = control;
            self.noo = Some((car.clone(), decision));
        } else {
            self.noo_stop = Default::default();
            self.noo = None;
            self.stop_line_decision = None;
            self.tesla_blended = false;
        }
        if reset
            || !self.vehicle.longitudinal_control
            || !input.long_active_checks
            || !input.long_active
            || self.mpc.mode != PlannerMode::Acc
            || input.force_deceleration
            || self.tesla_stop.is_some()
            || self
                .stop_line_decision
                .as_ref()
                .is_some_and(|d| d.active || d.warn || d.fault)
        {
            carrot.paint_stop.clear();
        }
        let tesla_stop_distance = self
            .stop_line_decision
            .as_ref()
            .filter(|d| d.active)
            .map(|d| maximum(0., d.distance - crate::tesla_traffic_stop::STOP_BUFFER))
            .or(carrot.paint_stop.target);
        // Keep the MPC warm across brief engaged gas taps (gas-tok speed steps).
        // Non-MPC safety/override guards continue to observe base `reset`.
        let mpc_reset = update_gas_tok_hold_step(
            GasTokHoldContext {
                base_reset: reset,
                longitudinal_control: self.vehicle.longitudinal_control,
                enabled: input.enabled,
                mode: self.mpc.mode,
                gas_pressed: car.gas_pressed,
                brake_pressed: car.brake_pressed,
                standstill: car.standstill,
                force_deceleration: input.force_deceleration,
                soft_hold_active: carrot.soft_hold_active != 0,
                v_cruise_initialized: car.v_cruise != 255.,
                should_stop: self.should_stop,
                fcw: self.fcw,
                dt: self.dt,
            },
            &mut self.gas_tok_hold_s,
            &mut self.was_long_active,
        );
        let previous_constraint = !(mpc_reset || car.standstill);
        if self.vehicle.profile.lane_change_rise_mps3 > 0. {
            carrot.protect_lane_change_follow(
                &input.carrot,
                self.vehicle.longitudinal_control
                    && self.mpc.mode == PlannerMode::Acc
                    && !reset
                    && input.long_active
                    && !car.gas_pressed
                    && !car.brake_pressed,
            );
        }
        let (limits, mut turn_limits) = if self.mpc.mode == PlannerMode::Acc {
            let limits = [-2., carrot.acceleration(speed)?];
            let future =
                turn_accel::future_curvature(input.carrot.model, input.desired_curvature, 1.)?;
            let turns = turn_accel::limit(
                &TurnInput {
                    speed,
                    curvature: future,
                    acceleration: limits,
                    lateral_maximum: 3.,
                    safety_ratio: 0.70,
                    minimum_speed: 0.1,
                    cruise_speed: Some(cruise),
                    current_curvature: input.curvature,
                },
                Some(input.carrot.model),
            )?;
            (limits, turns)
        } else {
            ([-4., 2.5], [-4., 2.5])
        };
        let turn_blocked = turn_limits[1] < limits[1] - 0.05;
        if mpc_reset {
            self.set_speed_filter(speed);
            self.desired_acceleration = clip(car.a_ego, limits[0], limits[1]);
            self.mpc
                .previous_acceleration
                .fill(self.desired_acceleration);
            self.reset_decel_timer = (2. / self.dt)
                .to_u64()
                .ok_or(Error::Contract("reset ramp duration"))?;
            self.reset_decel_start = self.desired_acceleration;
        } else if self.reset_decel_timer > 0 {
            let steps = (2. / self.dt)
                .to_u64()
                .ok_or(Error::Contract("reset ramp duration"))?
                .max(1);
            let time = clip(
                self.reset_decel_timer
                    .to_f64()
                    .ok_or(Error::Contract("reset ramp counter"))?
                    / steps.to_f64().ok_or(Error::Contract("reset ramp steps"))?,
                0.,
                1.,
            );
            self.reset_decel_timer -= 1;
            let soft = minimum(0., self.reset_decel_start - 0.05);
            let ramped = soft * time + turn_limits[0] * (1. - time);
            turn_limits[0] = maximum(turn_limits[0], minimum(0., ramped));
        }
        // A failed solve has zero trajectories. Re-anchor the next solve to
        // current motion instead of carrying accumulated positive speed error.
        if self.mpc.solution_status != 0
            && !mpc_reset
            && input.long_active_checks
            && input.car_updated_valid
            && input.tesla.can_valid
            && !input.tesla.sensors_invalid
            && input.tesla.drive
            && !car.standstill
            && !car.brake_pressed
            && !car.gas_pressed
            && !car.paddle_pause
            && !car.paddle_stop_active
            && fresh_recovery_sample(
                input.carrot.car_ns,
                input.transition_time.0,
                speed,
                car.a_ego,
            )
        {
            self.set_speed_filter(speed);
            self.desired_acceleration = car.a_ego.clamp(-4., 0.);
            self.mpc
                .previous_acceleration
                .fill(self.desired_acceleration);
        }
        let filtered = self.desired_speed.update(speed);
        self.set_speed_filter(maximum(0., filtered));
        let reference = Self::parse_model(input.carrot.model)?;
        if input.force_deceleration {
            cruise = 0.;
        }
        let cutin = if !reset && !car.gas_pressed {
            lead_obstacles::predecel_limit(&input.carrot.radar.lead_cut_in_risk)
        } else {
            None
        };
        self.lead2_predecel_decision = self.lead2_predecel.update(&Lead2PreDecelInput {
            enabled: self.slow_params.lead2_predecel_enabled,
            reset_state: reset || input.force_deceleration,
            dt: self.dt,
            v_ego: speed,
            a_ego: car.a_ego,
            gas_pressed: car.gas_pressed,
            blinker_active: car.left_blinker || car.right_blinker,
            lane_change_active: carrot.lane_change_active,
            lead_one: &input.carrot.radar.lead_one,
            live_tracks: input.live_tracks,
            live_tracks_ns: input.live_tracks_ns,
            model_x: &input.carrot.model.position.x,
            model_y: &input.carrot.model.position.y,
        });
        turn_limits[0] = minimum(turn_limits[0], self.desired_acceleration + 0.05);
        turn_limits[1] =
            lead_obstacles::apply_predecel(turn_limits[1], self.desired_acceleration, cutin);
        turn_limits[1] = lead2_predecel::apply_accel_limit(
            turn_limits[1],
            self.desired_acceleration,
            self.lead2_predecel_decision.accel_limit,
        );
        let observed = self.observe_tracks(
            input.carrot.radar,
            input.carrot.radar_ns,
            input.carrot.mode_checks && input.tesla.can_valid && !input.tesla.sensors_invalid,
        );
        let response_enabled = observed
            && !car.brake_pressed
            && carrot.lead_response > 0
            && !carrot.lane_change_active
            && !reset
            && !car.gas_pressed
            && !input.force_deceleration
            && turn_limits[1] > 0.
            && !self.should_stop;
        self.mpc.acceleration_limits(turn_limits[0], turn_limits[1]);
        self.mpc
            .current_state(self.desired_speed.value(), self.desired_acceleration)?;
        let change_cost_starting = carrot.config.change_cost_starting;
        let gap_enabled =
            !reset && !car.gas_pressed && !input.force_deceleration && !carrot.lane_change_active;
        let queue_enabled = input.queue_checks
            && carrot.lead_response == 5
            && input.carrot.personality == Personality::Aggressive
            && self.mpc.mode == PlannerMode::Acc
            && !reset
            && !input.force_deceleration
            && !carrot.lane_change_active
            && !self.fcw
            && self.mpc.solution_status == 0
            && carrot.soft_hold_active == 0
            && !input.carrot.radar.lead_two.status
            && !input.carrot.radar.lead_cut_in_risk.status
            && !input.carrot.radar.cut_in
            && cutin.is_none()
            && turn_limits[1] > 0.
            && carrot.stop_distance >= 1000.
            && carrot.cruise_speed > 0.
            && carrot.x_state == XState::Lead
            && !carrot.carrot_stay_stop
            && carrot.user_stop_distance < 0.
            && !carrot.prepare_control_active
            && !carrot.start_decision.as_ref().is_some_and(|d| d.hold)
            && !matches!(carrot.signal_observation_color, 1 | 3)
            && tesla_stop_distance.is_none();
        let rolling_relief = self.queue_follow.update(
            car,
            &input.carrot.radar.lead_one,
            crate::number::timestamp_seconds(input.carrot.radar_ns)?,
            carrot.config.stop_distance,
            queue_enabled,
            self.should_stop,
        );
        let warning = self.mpc.update(
            longitudinal_mpc::Input {
                carrot,
                radar: input.carrot.radar,
                reset: mpc_reset,
                cruise,
                force_deceleration: input.force_deceleration,
                // A substituted speed is never evidence for the additional navigation cost.
                navi_boundary_allowed: !invalid_cruise
                    && input.carrot.sensors_valid
                    && car.v_cruise > 0.
                    && car.v_cruise != 255.
                    && input.long_active
                    && !car.standstill
                    && !car.paddle_pause
                    && !car.paddle_stop_active,
                reference,
                personality: input.carrot.personality,
                previous_accel_constraint: previous_constraint,
                change_cost_starting,
                response_enabled,
                gap_enabled,
                track_frames: self.track_frames,
                measured_acceleration: car.a_ego,
                cutout_enabled: observed
                    && !reset
                    && !car.gas_pressed
                    && !car.brake_pressed
                    && !input.force_deceleration
                    && !self.should_stop,
                tesla_stop_distance,
                t_follow_offset: self.lead2_predecel_decision.t_follow_offset,
                rolling_relief,
            },
            mono_clock,
        )?;
        let action_time = self.targets(input, carrot, reset)?;
        if self.vehicle.profile.lead_margin && self.vehicle.longitudinal_control {
            let radar = input.carrot.radar;
            let eligible = input.lead_margin_checks
                && input.enabled
                && !input.experimental
                && input.long_active
                && input.tesla.can_valid
                && !input.tesla.sensors_invalid
                && input.tesla.drive
                && !input.tesla.door_open
                && !input.tesla.seatbelt_unlatched
                && car.soft_hold_active == 0
                && carrot.soft_hold_active == 0
                && !car.standstill
                && !car.left_blinker
                && !car.right_blinker
                && !car.gas_pressed
                && !car.brake_pressed
                && !car.parking_brake
                && !car.brake_hold_active
                && self.mpc.mode == PlannerMode::Acc
                && self.mpc.source == MpcSource::Lead0
                && self.mpc.solution_status == 0
                && !reset
                && self.reset_decel_timer == 0
                && !input.force_deceleration
                && !self.fcw
                && !self.should_stop
                && rolling_relief == 0.
                && !carrot.lane_change_active
                && !carrot.prepare_control_active
                && !carrot.start_decision.as_ref().is_some_and(|d| d.hold)
                && !radar.radar_fault
                && !radar.closing_merge
                && !radar.cut_in
                && !radar.lead_cut_in_risk.status
                && cutin.is_none()
                && self.lead2_predecel_decision.accel_limit.is_none();
            self.target_acceleration = self.lead_margin.step(
                if eligible { input.carrot.radar_ns } else { 0 },
                self.target_acceleration,
                &radar.lead_one,
                car.v_ego,
                self.mpc.desired_distance,
                turn_limits[0],
            );
        }
        if let Some(smooth) = evaluate_smooth_lead_stop(&SmoothLeadStopContext {
            smooth_lead_stop_car: self.vehicle.smooth_lead_stop_car,
            longitudinal_control: self.vehicle.longitudinal_control,
            smooth_lead_stop_enabled: self.slow_params.smooth_lead_stop_enabled,
            mode: self.mpc.mode,
            source: self.mpc.source,
            solution_status: self.mpc.solution_status,
            reset,
            force_deceleration: input.force_deceleration,
            fcw: self.fcw,
            cutin_predecel_active: cutin.is_some(),
            lane_change_active: carrot.lane_change_active,
            prepare_control_active: carrot.prepare_control_active
                || carrot.paint_stop.target.is_some(),
            start_hold: carrot.start_decision.as_ref().is_some_and(|d| d.hold),
            smooth_lead_checks: input.smooth_lead_checks,
            lead_one: &input.carrot.radar.lead_one,
            lead_two: &input.carrot.radar.lead_two,
            lead_one_track_frames: self.track_frames[0],
            pitch_rad: input.pitch_rad,
            drive: input.tesla.drive,
            standstill: car.standstill,
            brake_pressed: car.brake_pressed,
            gas_pressed: car.gas_pressed,
            v_ego: car.v_ego,
            a_ego: car.a_ego,
            target_acceleration: self.target_acceleration,
            should_stop: self.should_stop,
            stop_distance: carrot.config.stop_distance,
            action_time,
        }) {
            self.smooth_lead_stop = true;
            self.smooth_lead_track_id = smooth.track_id;
            self.smooth_lead_min_range = smooth.min_range;
            self.smooth_lead_accel = smooth.accel;
            self.smooth_lead_jerk = smooth.jerk;
        } else {
            self.smooth_lead_stop = false;
        }
        self.apply_stop_go_assist(input, carrot, reset, turn_limits[1], cruise, invalid_cruise);
        self.update_coasting(
            input,
            carrot,
            super::coasting::Conditions {
                cruise_kph,
                cruise,
                reset,
                turn_blocked,
                cutin,
            },
            mono_clock,
        );
        if let Some(decision) = self.stop_line_decision.clone().filter(|d| d.active) {
            self.coasting_target = 0.;
            self.coasting.reset();
            if decision.hold {
                self.should_stop = true;
                self.smooth_lead_stop = false;
                self.target_speed = 0.;
                self.target_acceleration = minimum(self.target_acceleration, 0.);
                self.desired_acceleration = minimum(self.desired_acceleration, 0.);
            }
        }
        if let Some(source) = signals {
            let now = mono_clock();
            let stop_line_blocks = self
                .stop_line_decision
                .as_ref()
                .is_some_and(|d| d.active || d.warn || d.fault);
            let mpc_blocked = reset
                || self.fcw
                || self.mpc.mode != PlannerMode::Acc
                || stop_line_blocks
                || self.mpc.solution_status != 0
                || self.mpc.source != MpcSource::Cruise
                || self.coasting_target > 0.;
            let signal_input = crate::signal::longitudinal::Input {
                now,
                dt: self.dt,
                prepare_active: carrot.prepare_decision.as_ref().is_some_and(|d| d.active),
                ease_entry: carrot
                    .prepare_decision
                    .as_ref()
                    .is_some_and(|d| d.ease_entry),
                ease_only: carrot
                    .prepare_decision
                    .as_ref()
                    .is_some_and(|d| d.ease_only),
                recovering: carrot
                    .prepare_decision
                    .as_ref()
                    .is_some_and(|d| d.recovering),
                control_active: carrot.prepare_control_active,
                hold: !crate::signal::start::departed_signal_stop(car.v_ego)
                    && carrot.start_decision.as_ref().is_some_and(|d| d.hold),
                reset,
                gas: car.gas_pressed,
                brake: car.brake_pressed,
                acc: self.mpc.mode == PlannerMode::Acc,
                lead_one: input.carrot.radar.lead_one.status,
                lead_two: input.carrot.radar.lead_two.status,
                lead_one_distance: input.carrot.radar.lead_one.d_rel,
                lead_two_distance: input.carrot.radar.lead_two.d_rel,
                soft_hold_active: car.soft_hold_active,
                ego_speed: car.v_ego,
                ego_accel: car.a_ego,
            };
            let mut output = crate::signal::longitudinal::Output {
                should_stop: self.should_stop,
                speed: self.target_speed,
                accel: self.target_acceleration,
                jerk: self.target_jerk,
                a_desired: self.desired_acceleration,
                coasting: self.coasting_target,
            };
            let should_stop = output.should_stop;
            let model_course = &mut self.model_course;
            let course_active = self.signal_constraints.apply_with_course(
                &signal_input,
                &mut output,
                |target, previous, elapsed, prepare_active| {
                    let Some(session) = model_course.as_mut() else {
                        return target;
                    };
                    let blocked = prepare_active
                        || mpc_blocked
                        || should_stop
                        || !(0. < elapsed && elapsed <= crate::signal::evidence::MAX_GAP_S);
                    source.course_limit(
                        session,
                        &input.carrot,
                        carrot,
                        target,
                        previous,
                        now,
                        blocked,
                    )
                },
            );
            self.model_course_active = course_active;
            self.should_stop = output.should_stop;
            self.target_speed = output.speed;
            self.target_acceleration = output.accel;
            self.target_jerk = output.jerk;
            self.desired_acceleration = output.a_desired;
            self.coasting_target = output.coasting;
        } else {
            self.model_course_active = false;
        }
        self.limit_lane_change_acceleration(input, carrot, previous_a_target, reset);
        self.apply_closing_merge_coast(input, carrot, previous_a_target, reset);
        if carrot.paint_stop.target.is_some() {
            self.coasting_target = 0.;
            self.coasting.reset();
            self.target_acceleration = minimum(self.target_acceleration, 0.);
            self.desired_acceleration = minimum(self.desired_acceleration, 0.);
            self.target_speed = minimum(self.target_speed, speed);
            if carrot.paint_stop.hold {
                self.smooth_lead_stop = false;
                self.should_stop = true;
                self.target_speed = 0.;
            }
        }
        if input.force_deceleration || invalid_cruise {
            self.target_acceleration = self.target_acceleration.min(0.);
            self.target_speed = self.target_speed.min(speed.max(0.));
            self.should_stop |= car.standstill && speed <= 0.1;
            self.coasting_target = 0.;
        }
        let (mono_ns, boot_ns) = input.transition_time;
        let transition_ns = self.transition_clock.sample(mono_ns, boot_ns);
        // Supplemental warnings must not bypass an acceleration cap or alter MPC history.
        if self.vehicle.profile.accel_transitions
            && self.vehicle.profile.propulsion_guard
            && self.vehicle.longitudinal_control
            && !self.vehicle.volkswagen_meb
            && carrot.lane_change_ignore_lead_active
            && carrot.lane_change_active
            && !reset
            && !mpc_reset
            && !input.force_deceleration
            && !invalid_cruise
            && !self.should_stop
            && self.mpc.solution_status == 0
            && self.mpc.mode == PlannerMode::Acc
            && input.enabled
            && input.long_active
            && input.long_active_checks
            && input.coasting_checks
            && input.carrot.lane_valid
            && input.carrot.sensors_valid
            && input.carrot.car_ns != 0
            && transition_ns
                .checked_sub(input.carrot.car_ns)
                .is_some_and(|age| age <= 100_000_000)
            && car.can_valid
            && car.drive
            && car.is_forward_driving()
            && !car.standstill
            && !car.gas_pressed
            && !car.brake_pressed
            && !car.regen_braking
            && !car.paddle_pause
            && !car.paddle_stop_active
            && !car.brake_hold_active
            && car.soft_hold_active == 0
        {
            self.mpc.fcw_boundary.observe(
                transition_ns,
                input.carrot.model_ns,
                input.carrot.radar_ns,
                input.carrot.radar,
                car.v_ego,
                self.mpc.crash_count,
            );
        } else {
            self.mpc.fcw_boundary = Default::default();
        }
        self.limit_transitions(
            input,
            carrot,
            transition_ns,
            reset
                || carrot.paint_stop.target.is_some()
                || self.stop_line_decision.as_ref().is_some_and(|d| d.active),
            // Keep a verified limit through a one-frame zero request. All
            // driver, freshness and stopping overrides still clear it.
            input.force_deceleration
                || invalid_cruise
                || cutin.is_some()
                || self.lead2_predecel_decision.accel_limit.is_some(),
        );
        Ok(warning)
    }

    fn limit_lane_change_acceleration(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        previous_a_target: f64,
        reset: bool,
    ) {
        let car = input.carrot.car;
        let mut state = LaneChangeAccelState {
            target_acceleration: self.target_acceleration,
            desired_acceleration: self.desired_acceleration,
            target_speed: self.target_speed,
            target_jerk: self.target_jerk,
            coasting_target: self.coasting_target,
            releasing: self.lane_change_accel_releasing,
        };
        apply_limit_lane_change_acceleration_step(
            LaneChangeAccelContext {
                rise_mps3: self.vehicle.profile.lane_change_rise_mps3,
                cap_mps2: self.vehicle.profile.ignored_lead_cap_mps2,
                longitudinal_control: self.vehicle.longitudinal_control,
                mode: self.mpc.mode,
                source: self.mpc.source,
                reset,
                gas_pressed: car.gas_pressed,
                brake_pressed: car.brake_pressed,
                should_stop: self.should_stop,
                fcw: self.fcw,
                lane_change_closing: carrot.lane_change_closing,
                lane_change_accel_boost: carrot.lane_change_accel_boost,
                lane_change_ignore_lead_active: carrot.lane_change_ignore_lead_active,
                v_ego: car.v_ego,
                dt: self.dt,
                previous_a_target,
            },
            &mut state,
        );
        self.target_acceleration = state.target_acceleration;
        self.desired_acceleration = state.desired_acceleration;
        self.target_speed = state.target_speed;
        self.target_jerk = state.target_jerk;
        self.coasting_target = state.coasting_target;
        self.lane_change_accel_releasing = state.releasing;
    }

    fn apply_closing_merge_coast(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        previous_a_target: f64,
        reset: bool,
    ) {
        let car = input.carrot.car;
        let mut state = ClosingMergeState {
            target_acceleration: self.target_acceleration,
            desired_acceleration: self.desired_acceleration,
            target_speed: self.target_speed,
            target_jerk: self.target_jerk,
            coasting_target: self.coasting_target,
        };
        apply_closing_merge_coast_step(
            ClosingMergeContext {
                enabled: self.vehicle.profile.closing_merge_coast,
                longitudinal_control: self.vehicle.longitudinal_control,
                mode: self.mpc.mode,
                closing_merge: input.carrot.radar.closing_merge,
                reset,
                closing_merge_checks: input.closing_merge_checks,
                gas_pressed: car.gas_pressed,
                brake_pressed: car.brake_pressed,
                left_blinker: car.left_blinker,
                right_blinker: car.right_blinker,
                lane_change_active: carrot.lane_change_active,
                v_ego: car.v_ego,
                dt: self.dt,
                previous_a_target,
            },
            &mut state,
        );
        self.target_acceleration = state.target_acceleration;
        self.desired_acceleration = state.desired_acceleration;
        self.target_speed = state.target_speed;
        self.target_jerk = state.target_jerk;
        self.coasting_target = state.coasting_target;
    }

    fn apply_stop_go_assist(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        reset: bool,
        accel_max: f64,
        v_cruise: f64,
        invalid_cruise: bool,
    ) {
        let car = input.carrot.car;
        self.since_standstill = if car.standstill {
            0.0
        } else {
            self.since_standstill + self.dt
        };
        let mode = carrot.config.stop_go_assist;
        if mode <= 0
            || reset
            || self.mpc.mode != PlannerMode::Acc
            || car.gas_pressed
            || car.brake_pressed
            || carrot.soft_hold_active != 0
            || carrot.lane_change_active
        {
            return;
        }
        let lead = &input.carrot.radar.lead_one;
        let allow_relax = !input.force_deceleration
            && !invalid_cruise
            && self.mpc.source == MpcSource::Lead0
            && !input.carrot.radar.lead_two.status;
        let stop_strength = carrot.config.stop_go_stop_strength.clamp(0, 10);
        let start_strength = carrot.config.stop_go_start_strength.clamp(0, 10);
        let mut a_target = self.target_acceleration;
        if mode >= 1 && stop_strength > 0 {
            a_target = stop_go_assist::stop_guard_scaled(
                a_target,
                car.v_ego,
                lead,
                carrot.config.stop_distance,
                stop_strength,
            );
        }
        if mode >= 3 && allow_relax {
            a_target = stop_go_assist::soft_stop(a_target, car.v_ego, lead);
        }
        if mode >= 2
            && start_strength > 0
            && allow_relax
            && v_cruise > car.v_ego
            && accel_max > 0.0
            && !matches!(carrot.x_state, XState::E2eStop | XState::E2eStopped)
            && carrot.traffic_state != TrafficState::Red
            // Neither may it cross a red stop line (Tesla CAN or the NOO model).
            && !self.stop_line_decision.as_ref().is_some_and(|d| d.active)
            && stop_go_assist::departure_go(
                car.v_ego,
                lead,
                self.since_standstill,
                self.track_frames[0] >= 3,
            )
        {
            self.should_stop = false;
            let cap = stop_go_assist::depart_accel(start_strength)
                .min(accel_max)
                .min((v_cruise - car.v_ego) / self.dt);
            a_target = a_target.max(cap);
        }
        if a_target != self.target_acceleration {
            let v_next = (car.v_ego + a_target * self.dt).max(0.0);
            if a_target < self.target_acceleration {
                self.target_speed = self.target_speed.min(v_next);
                self.desired_acceleration = self.desired_acceleration.min(a_target);
            } else {
                self.target_speed = self.target_speed.max(v_next);
                self.desired_acceleration = self.desired_acceleration.max(a_target);
            }
            self.target_acceleration = a_target;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recovery_uses_only_recent_car_state() {
        assert!(fresh_recovery_sample(1, 1, 10., -1.));
        assert!(!fresh_recovery_sample(0, 1, 10., -1.));
        assert!(!fresh_recovery_sample(2, 1, 10., -1.));
        assert!(fresh_recovery_sample(1, 100_000_000, 10., -1.));
        assert!(!fresh_recovery_sample(1, 100_000_001, 10., -1.));
        assert!(!fresh_recovery_sample(1, 1, 0., -1.));
        assert!(!fresh_recovery_sample(1, 1, f64::INFINITY, -1.));
        assert!(!fresh_recovery_sample(1, 1, 10., f64::NAN));
    }

    fn active_context() -> ClosingMergeContext {
        ClosingMergeContext {
            enabled: true,
            longitudinal_control: true,
            mode: PlannerMode::Acc,
            closing_merge: true,
            reset: false,
            closing_merge_checks: true,
            gas_pressed: false,
            brake_pressed: false,
            left_blinker: false,
            right_blinker: false,
            lane_change_active: false,
            v_ego: 28.0,
            dt: 0.05,
            previous_a_target: 0.0,
        }
    }

    fn initial_state(accel: f64) -> ClosingMergeState {
        ClosingMergeState {
            target_acceleration: accel,
            desired_acceleration: accel,
            target_speed: 29.0,
            target_jerk: 0.0,
            coasting_target: 25.0,
        }
    }

    #[test]
    fn closing_merge_coast_eases_propulsion_and_floors_at_min_accel() {
        let mut ctx = active_context();
        let mut state = initial_state(0.1);
        apply_closing_merge_coast_step(ctx, &mut state);
        assert!((state.target_acceleration - (-0.0375)).abs() < 1e-12);
        assert!((state.desired_acceleration - (-0.0375)).abs() < 1e-12);
        assert!((state.target_speed - (28.0 - 0.0375 * 0.05)).abs() < 1e-12);
        assert!((state.target_jerk - (-0.75)).abs() < 1e-12);
        assert_eq!(state.coasting_target, 0.0);

        // Second step hits the -0.25 m/s^2 floor and preserves stricter existing jerk.
        ctx.previous_a_target = -0.24;
        apply_closing_merge_coast_step(ctx, &mut state);
        assert!((state.target_acceleration - (-0.25)).abs() < 1e-12);
        assert!((state.desired_acceleration - (-0.25)).abs() < 1e-12);
        assert!((state.target_speed - (28.0 - 0.25 * 0.05)).abs() < 1e-12);
        assert!((state.target_jerk - (-0.75)).abs() < 1e-12);
        assert_eq!(state.coasting_target, 0.0);

        // Fresh jerk at the floor reflects (ceiling - previous) / dt = -0.2 m/s^3.
        let mut floor_state = ClosingMergeState {
            target_acceleration: 0.1,
            desired_acceleration: -0.5,
            target_speed: 27.0,
            target_jerk: 0.0,
            coasting_target: 12.0,
        };
        apply_closing_merge_coast_step(ctx, &mut floor_state);
        assert!((floor_state.target_acceleration - (-0.25)).abs() < 1e-12);
        assert_eq!(floor_state.desired_acceleration, -0.5);
        assert_eq!(floor_state.target_speed, 27.0);
        assert!((floor_state.target_jerk - (-0.2)).abs() < 1e-12);
        assert_eq!(floor_state.coasting_target, 0.0);
    }

    #[test]
    fn closing_merge_coast_preserves_stronger_braking_and_equal_ceiling() {
        let ctx = active_context();
        let exact_ceiling =
            (ctx.previous_a_target - CLOSING_MERGE_JERK_LIMIT * ctx.dt).max(CLOSING_MERGE_MIN_ACCEL);
        for accel in [-1.2, exact_ceiling] {
            let expected = initial_state(accel);
            let mut state = expected;
            apply_closing_merge_coast_step(ctx, &mut state);
            assert_eq!(state, expected);
        }
    }

    #[test]
    fn closing_merge_coast_noops_when_any_gate_fails() {
        let cases: &[(&str, fn(&mut ClosingMergeContext))] = &[
            ("not_ev4", |c| c.enabled = false),
            ("no_long_control", |c| c.longitudinal_control = false),
            ("blended_mode", |c| c.mode = PlannerMode::Blended),
            ("clear", |c| c.closing_merge = false),
            ("reset", |c| c.reset = true),
            ("checks_failed", |c| c.closing_merge_checks = false),
            ("gas_pressed", |c| c.gas_pressed = true),
            ("brake_pressed", |c| c.brake_pressed = true),
            ("left_blinker", |c| c.left_blinker = true),
            ("right_blinker", |c| c.right_blinker = true),
            ("lane_change_active", |c| c.lane_change_active = true),
            ("zero_dt", |c| c.dt = 0.0),
            ("negative_dt", |c| c.dt = -0.05),
            ("nan_dt", |c| c.dt = f64::NAN),
            ("inf_dt", |c| c.dt = f64::INFINITY),
            ("nan_prev", |c| c.previous_a_target = f64::NAN),
            ("inf_prev", |c| c.previous_a_target = f64::INFINITY),
            ("neg_inf_prev", |c| c.previous_a_target = f64::NEG_INFINITY),
        ];
        for &(name, mutate) in cases {
            let mut ctx = active_context();
            mutate(&mut ctx);
            let expected = initial_state(0.1);
            let mut state = expected;
            apply_closing_merge_coast_step(ctx, &mut state);
            assert_eq!(state, expected, "gate {name} should keep state unchanged");
        }
    }

    #[test]
    fn closing_merge_coast_floors_target_speed_at_zero_for_low_speed() {
        let mut ctx = active_context();
        ctx.v_ego = 0.005;
        ctx.previous_a_target = -0.24;
        let mut state = ClosingMergeState {
            target_acceleration: 0.1,
            desired_acceleration: 0.1,
            target_speed: 0.5,
            target_jerk: 0.0,
            coasting_target: 5.0,
        };
        apply_closing_merge_coast_step(ctx, &mut state);
        assert!((state.target_acceleration - (-0.25)).abs() < 1e-12);
        assert_eq!(state.target_speed, 0.0);
        assert_eq!(state.coasting_target, 0.0);
    }

    fn stopped_lead() -> Lead {
        Lead {
            status: true,
            radar: true,
            radar_track_id: 42,
            d_rel: 16.0,
            v_rel: -4.0,
            v_lead: 0.0,
            a_lead_k: 0.0,
            ..Lead::default()
        }
    }

    fn smooth_ctx<'a>(lead_one: &'a Lead, lead_two: &'a Lead) -> SmoothLeadStopContext<'a> {
        SmoothLeadStopContext {
            smooth_lead_stop_car: true,
            longitudinal_control: true,
            smooth_lead_stop_enabled: true,
            mode: PlannerMode::Acc,
            source: MpcSource::Lead0,
            solution_status: 0,
            reset: false,
            force_deceleration: false,
            fcw: false,
            cutin_predecel_active: false,
            lane_change_active: false,
            prepare_control_active: false,
            start_hold: false,
            smooth_lead_checks: true,
            lead_one,
            lead_two,
            lead_one_track_frames: 10,
            pitch_rad: Some(0.01),
            drive: true,
            standstill: false,
            brake_pressed: false,
            gas_pressed: false,
            v_ego: 4.0,
            a_ego: -0.4,
            target_acceleration: -0.6,
            should_stop: false,
            stop_distance: 5.0,
            action_time: 0.25,
        }
    }

    #[test]
    fn smooth_lead_stop_accepts_valid_stationary_approach_and_enforces_all_gates() {
        let l1 = stopped_lead();
        let l2 = Lead::default();
        let base = smooth_ctx(&l1, &l2);
        let out = evaluate_smooth_lead_stop(&base).expect("valid stationary lead should qualify");
        assert_eq!(out.track_id, 42);
        // min_range = max(5.0, 16.0 - 4.0 * 0.15 - 0.25) = 15.15
        assert!((out.min_range - 15.15).abs() < 1e-12);
        assert!((-2.0..=0.0).contains(&out.accel));
        assert!(out.jerk.abs() <= 1.5);

        // lead_two sharing track_id or > d_rel + 2.0 still passes; closer lead_two rejects
        let l2_same = Lead {
            status: true,
            radar_track_id: 42,
            d_rel: 16.5,
            ..Lead::default()
        };
        assert!(evaluate_smooth_lead_stop(&smooth_ctx(&l1, &l2_same)).is_some());
        let l2_far = Lead {
            status: true,
            radar_track_id: 99,
            d_rel: 18.5,
            ..Lead::default()
        };
        assert!(evaluate_smooth_lead_stop(&smooth_ctx(&l1, &l2_far)).is_some());
        let l2_close = Lead {
            status: true,
            radar_track_id: 99,
            d_rel: 18.0,
            ..Lead::default()
        };
        assert!(evaluate_smooth_lead_stop(&smooth_ctx(&l1, &l2_close)).is_none());

        // Test every boolean/numeric gate
        let gate_cases: &[(&str, fn(&mut SmoothLeadStopContext<'_>))] = &[
            ("not_smooth_car", |c| c.smooth_lead_stop_car = false),
            ("no_long_control", |c| c.longitudinal_control = false),
            ("param_disabled", |c| c.smooth_lead_stop_enabled = false),
            ("blended_mode", |c| c.mode = PlannerMode::Blended),
            ("cruise_source", |c| c.source = MpcSource::Cruise),
            ("bad_solver", |c| c.solution_status = 1),
            ("reset", |c| c.reset = true),
            ("force_decel", |c| c.force_deceleration = true),
            ("fcw", |c| c.fcw = true),
            ("cutin_active", |c| c.cutin_predecel_active = true),
            ("lane_change", |c| c.lane_change_active = true),
            ("prepare_active", |c| c.prepare_control_active = true),
            ("start_hold", |c| c.start_hold = true),
            ("checks_failed", |c| c.smooth_lead_checks = false),
            ("few_track_frames", |c| c.lead_one_track_frames = 9),
            ("missing_pitch", |c| c.pitch_rad = None),
            ("steep_pitch", |c| c.pitch_rad = Some(0.03)),
            ("not_drive", |c| c.drive = false),
            ("standstill", |c| c.standstill = true),
            ("brake_pressed", |c| c.brake_pressed = true),
            ("gas_pressed", |c| c.gas_pressed = true),
            ("hard_target_accel", |c| c.target_acceleration = -2.1),
            ("short_stop_distance", |c| c.stop_distance = 3.1),
            // Existing planner braking significantly harder (-1.5, relief=0.0 -> profile.accel > -1.5)
            ("stronger_planner_braking", |c| c.target_acceleration = -1.5),
            // Exceeds +0.25 relief bound (-0.8 + 0.25 = -0.55 < -0.4481)
            ("exceeds_relief", |c| c.target_acceleration = -0.8),
            // should_stop with long remaining duration (> action_time + 1.0)
            ("urgent_should_stop", |c| c.should_stop = true),
        ];
        for &(name, mutate) in gate_cases {
            let mut ctx = smooth_ctx(&l1, &l2);
            mutate(&mut ctx);
            assert!(
                evaluate_smooth_lead_stop(&ctx).is_none(),
                "gate {name} should block smooth_lead_stop"
            );
        }

        // Lead property rejections
        for (name, mut l1_bad) in [
            ("no_status", Lead { status: false, ..l1 }),
            ("vision_only", Lead { radar: false, ..l1 }),
            ("neg_track_id", Lead { radar_track_id: -1, ..l1 }),
            ("moving_v_lead", Lead { v_lead: 0.3, ..l1 }),
            ("accel_lead", Lead { a_lead_k: 0.35, ..l1 }),
            ("vrel_mismatch", Lead { v_rel: -3.5, ..l1 }),
        ] {
            l1_bad.d_rel = 16.0;
            assert!(
                evaluate_smooth_lead_stop(&smooth_ctx(&l1_bad, &l2)).is_none(),
                "lead gate {name} should block smooth_lead_stop"
            );
        }
    }

    fn lc_accel_ctx() -> LaneChangeAccelContext {
        LaneChangeAccelContext {
            rise_mps3: 0.9,
            cap_mps2: 0.8,
            longitudinal_control: true,
            mode: PlannerMode::Acc,
            source: MpcSource::Cruise,
            reset: false,
            gas_pressed: false,
            brake_pressed: false,
            should_stop: false,
            fcw: false,
            lane_change_closing: false,
            lane_change_accel_boost: true,
            lane_change_ignore_lead_active: true,
            v_ego: 24.0,
            dt: 0.05,
            previous_a_target: 0.0,
        }
    }

    fn step_lc_accel(
        ctx: &mut LaneChangeAccelContext,
        state: &mut LaneChangeAccelState,
        target: f64,
    ) -> f64 {
        ctx.previous_a_target = state.target_acceleration;
        state.target_acceleration = target;
        state.desired_acceleration = target;
        state.target_speed = ctx.v_ego + 0.2;
        state.target_jerk = 1.5;
        state.coasting_target = 10.0;
        apply_limit_lane_change_acceleration_step(*ctx, state);
        state.target_acceleration
    }

    #[test]
    fn custom_lane_change_profile_uses_its_own_rates_and_preserves_braking() {
        let mut ctx = lc_accel_ctx();
        ctx.rise_mps3 = 0.6;
        ctx.cap_mps2 = 0.4;
        let mut state = LaneChangeAccelState {
            target_acceleration: 0.0,
            desired_acceleration: 0.0,
            target_speed: 24.0,
            target_jerk: 0.0,
            coasting_target: 0.0,
            releasing: false,
        };
        assert!((step_lc_accel(&mut ctx, &mut state, 1.2) - 0.03).abs() < 1e-12);
        state.target_acceleration = 0.39;
        assert_eq!(step_lc_accel(&mut ctx, &mut state, 1.2), 0.4);
        assert_eq!(step_lc_accel(&mut ctx, &mut state, -1.5), -1.5);
    }

    #[test]
    fn lane_change_accel_caps_initial_rise_holds_ignored_ceiling_and_ramps_out() {
        let mut ctx = lc_accel_ctx();
        let mut state = LaneChangeAccelState {
            target_acceleration: 0.0,
            desired_acceleration: 0.0,
            target_speed: 24.0,
            target_jerk: 0.0,
            coasting_target: 0.0,
            releasing: false,
        };
        assert!((step_lc_accel(&mut ctx, &mut state, 1.2) - 0.045).abs() < 1e-12);
        assert!((state.desired_acceleration - 0.045).abs() < 1e-12);
        assert!((state.target_speed - 24.00225).abs() < 1e-12);
        assert!((state.target_jerk - 0.9).abs() < 1e-12);
        let mut target = 0.0;
        for _ in 0..30 {
            target = step_lc_accel(&mut ctx, &mut state, 1.2);
        }
        assert!((target - 0.8).abs() < 1e-12);
        ctx.lane_change_accel_boost = false;
        ctx.lane_change_ignore_lead_active = false;
        assert!((step_lc_accel(&mut ctx, &mut state, 1.2) - 0.845).abs() < 1e-12);
        for _ in 0..30 {
            target = step_lc_accel(&mut ctx, &mut state, 1.2);
        }
        assert!((target - 1.2).abs() < 1e-12);
        assert!(!state.releasing);
    }

    #[test]
    fn lane_change_accel_preserves_in_progress_reacquired_braking_and_closing_coast() {
        // Preserves acceleration already established before manoeuvre
        let mut ctx = lc_accel_ctx();
        let mut state = LaneChangeAccelState {
            target_acceleration: 0.95,
            desired_acceleration: 0.95,
            target_speed: 24.2,
            target_jerk: 1.5,
            coasting_target: 0.0,
            releasing: false,
        };
        assert!((step_lc_accel(&mut ctx, &mut state, 1.2) - 0.95).abs() < 1e-12);

        // Reacquired lead can reduce acceleration immediately
        let mut ctx = lc_accel_ctx();
        let mut state = LaneChangeAccelState {
            target_acceleration: 0.0,
            desired_acceleration: 0.0,
            target_speed: 24.0,
            target_jerk: 0.0,
            coasting_target: 0.0,
            releasing: false,
        };
        for _ in 0..30 {
            step_lc_accel(&mut ctx, &mut state, 1.2);
        }
        ctx.source = MpcSource::Lead0;
        ctx.lane_change_ignore_lead_active = false;
        assert_eq!(step_lc_accel(&mut ctx, &mut state, 0.1), 0.1);
        assert_eq!(step_lc_accel(&mut ctx, &mut state, -2.0), -2.0);
        assert!((step_lc_accel(&mut ctx, &mut state, 0.8) - 0.045).abs() < 1e-12);

        // Closing lead cancels positive target immediately, ramps to -0.25, preserves -1.8, then ramps out from 0.045
        let mut ctx = lc_accel_ctx();
        ctx.lane_change_accel_boost = false;
        ctx.lane_change_ignore_lead_active = false;
        ctx.lane_change_closing = true;
        ctx.source = MpcSource::Lead0;
        let mut state = LaneChangeAccelState {
            target_acceleration: 0.171,
            desired_acceleration: 0.171,
            target_speed: 24.2,
            target_jerk: 1.5,
            coasting_target: 10.0,
            releasing: false,
        };
        assert_eq!(step_lc_accel(&mut ctx, &mut state, 0.111), 0.0);
        assert_eq!(state.desired_acceleration, 0.0);
        assert_eq!(state.target_speed, ctx.v_ego);
        assert!(state.target_jerk < 0.0);
        assert_eq!(state.coasting_target, 0.0);
        assert!((step_lc_accel(&mut ctx, &mut state, 0.08) - (-0.0375)).abs() < 1e-12);
        let mut a = 0.0;
        for _ in 0..10 {
            a = step_lc_accel(&mut ctx, &mut state, 0.08);
        }
        assert!((a - (-0.25)).abs() < 1e-12);
        assert_eq!(step_lc_accel(&mut ctx, &mut state, -1.8), -1.8);
        ctx.lane_change_closing = false;
        assert!((step_lc_accel(&mut ctx, &mut state, 0.9) - 0.045).abs() < 1e-12);
    }

    #[test]
    fn lane_change_accel_bypasses_when_any_gate_fails() {
        for reason in ["reset", "gas", "brake", "stop", "fcw", "other_car", "inactive"] {
            let mut ctx = lc_accel_ctx();
            ctx.lane_change_closing = reason != "inactive";
            ctx.reset = reason == "reset";
            ctx.gas_pressed = reason == "gas";
            ctx.brake_pressed = reason == "brake";
            ctx.should_stop = reason == "stop";
            ctx.fcw = reason == "fcw";
            if reason == "other_car" {
                ctx.rise_mps3 = 0.;
            }
            let mut state = LaneChangeAccelState {
                target_acceleration: 0.0,
                desired_acceleration: 0.0,
                target_speed: 24.0,
                target_jerk: 0.0,
                coasting_target: 0.0,
                releasing: reason != "inactive",
            };
            if reason == "inactive" {
                ctx.lane_change_accel_boost = false;
                ctx.lane_change_ignore_lead_active = false;
            }
            assert_eq!(step_lc_accel(&mut ctx, &mut state, 0.9), 0.9, "reason {reason}");
            assert!(!state.releasing, "reason {reason}");
        }
    }

    fn gas_tok_ctx(base_reset: bool, gas_pressed: bool) -> GasTokHoldContext {
        GasTokHoldContext {
            base_reset,
            longitudinal_control: true,
            enabled: true,
            mode: PlannerMode::Acc,
            gas_pressed,
            brake_pressed: false,
            standstill: false,
            force_deceleration: false,
            soft_hold_active: false,
            v_cruise_initialized: true,
            should_stop: false,
            fcw: false,
            dt: 0.05,
        }
    }

    #[test]
    fn gas_tok_hold_preserves_mpc_across_brief_and_consecutive_engaged_taps() {
        let mut hold_s = 0.0;
        let mut was_active = false;
        assert!(!update_gas_tok_hold_step(
            gas_tok_ctx(false, false),
            &mut hold_s,
            &mut was_active
        ));
        assert!(was_active);
        assert_eq!(hold_s, 0.0);

        // Two-frame (0.10 s) gas tap keeps MPC warm even though base_reset=true
        assert!(!update_gas_tok_hold_step(
            gas_tok_ctx(true, true),
            &mut hold_s,
            &mut was_active
        ));
        assert!((hold_s - 0.05).abs() < 1e-12);
        assert!(!update_gas_tok_hold_step(
            gas_tok_ctx(true, true),
            &mut hold_s,
            &mut was_active
        ));
        assert!((hold_s - 0.10).abs() < 1e-12);

        // Release resets timer for subsequent taps
        assert!(!update_gas_tok_hold_step(
            gas_tok_ctx(false, false),
            &mut hold_s,
            &mut was_active
        ));
        assert_eq!(hold_s, 0.0);
        assert!(was_active);

        // Consecutive tap holds cleanly again
        assert!(!update_gas_tok_hold_step(
            gas_tok_ctx(true, true),
            &mut hold_s,
            &mut was_active
        ));
        assert!((hold_s - 0.05).abs() < 1e-12);
    }

    #[test]
    fn gas_tok_hold_expires_after_threshold_and_respects_all_safety_gates() {
        let mut hold_s = 0.0;
        let mut was_active = false;
        assert!(!update_gas_tok_hold_step(
            gas_tok_ctx(false, false),
            &mut hold_s,
            &mut was_active
        ));
        for frame in 0..8 {
            assert!(
                !update_gas_tok_hold_step(gas_tok_ctx(true, true), &mut hold_s, &mut was_active),
                "frame {frame} should still hold"
            );
        }
        assert!((hold_s - GAS_TOK_HOLD_TIME_S).abs() < 1e-12);
        // 9th frame (0.45 s) expires and triggers normal reset
        assert!(update_gas_tok_hold_step(
            gas_tok_ctx(true, true),
            &mut hold_s,
            &mut was_active
        ));
        assert!(!was_active);
        assert!(update_gas_tok_hold_step(
            gas_tok_ctx(true, true),
            &mut hold_s,
            &mut was_active
        ));

        // Disengaged start never holds
        let mut hold_s = 0.0;
        let mut was_active = false;
        assert!(update_gas_tok_hold_step(
            gas_tok_ctx(true, false),
            &mut hold_s,
            &mut was_active
        ));
        assert!(!was_active);
        assert!(update_gas_tok_hold_step(
            gas_tok_ctx(true, true),
            &mut hold_s,
            &mut was_active
        ));

        let gates: &[(&str, fn(&mut GasTokHoldContext))] = &[
            ("disabled", |c| c.enabled = false),
            ("no_long_control", |c| c.longitudinal_control = false),
            ("blended_mode", |c| c.mode = PlannerMode::Blended),
            ("brake_pressed", |c| c.brake_pressed = true),
            ("standstill", |c| c.standstill = true),
            ("force_decel", |c| c.force_deceleration = true),
            ("soft_hold", |c| c.soft_hold_active = true),
            ("v_cruise_uninit", |c| c.v_cruise_initialized = false),
            ("should_stop", |c| c.should_stop = true),
            ("fcw", |c| c.fcw = true),
            ("zero_dt", |c| c.dt = 0.0),
            ("neg_dt", |c| c.dt = -0.05),
            ("nan_dt", |c| c.dt = f64::NAN),
        ];
        for &(name, mutate) in gates {
            let mut hold_s = 0.0;
            let mut was_active = false;
            assert!(!update_gas_tok_hold_step(
                gas_tok_ctx(false, false),
                &mut hold_s,
                &mut was_active
            ));
            let mut ctx = gas_tok_ctx(true, true);
            mutate(&mut ctx);
            assert!(
                update_gas_tok_hold_step(ctx, &mut hold_s, &mut was_active),
                "gate {name} should force immediate reset"
            );
            assert!(!was_active, "gate {name} should clear was_long_active");
        }
    }
}
