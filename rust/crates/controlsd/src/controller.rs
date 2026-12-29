use crate::{
    centering::{Centering, Sample},
    config::Config,
    inputs::{Inputs, Pose},
    interface::ControlInterface,
    lateral::{Lateral, Log},
    longitudinal::{Handover, Longitudinal},
    parameters::Parameters,
    suspend::Suspend,
    Error,
};
use openpilot_control_policy::{
    drive::{self, Plan},
    math::{interp, maximum, smooth},
    pid::{Gain, Gains, Multiplicative, Pid, Step},
    vehicle::VehicleModel,
};
use openpilot_messaging::lead_entry::{Preview, CRAWL_LIMIT};

/// The laneless smoothing of the model's curvature in controlsd (carrot c4-v1).
/// `lagd` correlates against post-smoothing `controlsState.desiredCurvature`
/// (`fromControlsTarget = false`), matching `origin/main`; only older logs with
/// `fromControlsTarget = true` include this filter and must subtract it. Same
/// value as `openpilot_torqued::CONTROLS_LATERAL_SMOOTH_S`.
pub const LANELESS_SMOOTH_S: f64 = drive::LANELESS_CURVATURE_SMOOTH_TAU;

// Mirror resolve_vehicle_model_steer_ratio, including the manual override.
// Only the vehicle model changes. The independent vehicle limits still apply.
pub fn speed_ratio(base: f64, rate: f64, speed: f64) -> f64 {
    if !speed.is_finite() || !(50.0..=150.0).contains(&rate) || rate == 100.0 {
        return base;
    }
    let alpha = ((speed.abs() * 3.6 - 40.) / 110.).clamp(0., 1.);
    maximum(base * (1. + alpha * (rate * 0.01 - 1.)), 0.1)
}

/// The model's left/right turn and lane change probabilities (desire indices 1..=4).
fn keeping_lane(desire: &[f64]) -> bool {
    desire.get(1..5).is_some_and(|moves| {
        moves.iter().all(|p| (0.0..=1.0).contains(p)) && moves.iter().sum::<f64>() < 0.2
    })
}

// The rate limiter and smoothing must use the same starting point.
fn curvature_seed(previous: f64, measured: f64, starting: bool) -> f64 {
    if starting || !previous.is_finite() {
        measured
    } else {
        previous
    }
}

fn current_model(input: &Inputs) -> bool {
    let model = &input.model;
    input.model_checks && !model.jetlink_latched && model.desired_curvature.is_finite()
}

fn lateral_requested(
    config: &Config,
    cs: &crate::inputs::CarState,
    active: bool,
    always: bool,
    lat_active_last: bool,
) -> bool {
    let Some(mode) = config.ev4_always_lateral.as_ref() else {
        return active || always;
    };
    // Brake overrides a delayed cruise disengagement. It can only continue
    // steering that survived all lateral checks in the previous cycle.
    (active && !cs.brake)
        || (always
            && mode.permitted
            && (!cs.brake || lat_active_last)
            && cs.drive
            && cs.can_valid
            && !cs.can_timeout
            && !cs.regen_braking
            && (mode.keep_on_gas || !cs.gas))
}

// Both the indicator and the optional steering boost consume the cached
// model. An external adapter may own the lamp on a valid maneuver.
fn directed_lane_change(input: &Inputs) -> bool {
    let model = &input.model;
    input.selfdrive.current
        && current_model(input)
        && input.car.can_valid
        && !input.car.can_timeout
        && input.car.driving_gear
        && !input.vehicle_fault
        && model.lane_change
        && model.lane_left != model.lane_right
        && (model.assistant_route != "native" || !model.assistant_id.is_empty())
}

fn boost_starting(input: &Inputs) -> bool {
    input.model.lane_change_starting && !input.car.steering_pressed && directed_lane_change(input)
}

fn lane_signals(input: &Inputs, lateral: bool, reboot: bool) -> (bool, bool, &str) {
    let model = &input.model;
    let off = (false, false, "");
    if reboot || !directed_lane_change(input) {
        return off;
    }
    let id = match model.assistant_route.as_str() {
        "" | "ordinary" => "",
        "native" if lateral => model.assistant_id.as_str(),
        _ => return off,
    };
    (model.lane_left, model.lane_right, id)
}

// When liveDelay comes from post-smoothing desiredCurvature (`from_controls_target == false`),
// it already excludes laneless smoothing. Only older `from_controls_target == true` logs
// include that filter and subtract LANELESS_SMOOTH_S on non-MEB vehicles.
fn lane_timing(
    smooth: f64,
    setting: f64,
    live: f64,
    from_controls_target: bool,
    nominal: f64,
    meb: bool,
) -> (f64, f64) {
    let tau = if smooth.is_finite() && smooth > 0. {
        smooth * 0.01
    } else {
        0.
    };
    let delay = if setting.is_finite() && setting > 0. {
        setting * 0.01
    } else if !live.is_finite() || live < 0. {
        if nominal.is_finite() {
            maximum(nominal, 0.)
        } else {
            0.
        }
    } else if meb || !from_controls_target {
        live
    } else {
        maximum(live - LANELESS_SMOOTH_S, 0.)
    };
    (delay, tau)
}

fn early_route_turn_for(fingerprint: &str) -> Option<crate::early_route_turn::EarlyRouteTurn> {
    openpilot_drive_profiles::drive_profile(fingerprint)
        .early_route_turn
        .then(crate::early_route_turn::EarlyRouteTurn::default)
}

struct PathState<'a> {
    early_route_turn: &'a mut Option<crate::early_route_turn::EarlyRouteTurn>,
    ev4_path: &'a mut crate::ev4_path::Path,
    centering: &'a mut Centering,
    lane_change_boost: &'a mut crate::lane_change_boost::LaneChangeBoost,
    pocket_hold: &'a mut crate::pocket_hold::PocketHold,
    camera_offset: &'a mut crate::camera_offset::CameraOffsetCorrector,
    desired: &'a mut f64,
    target: &'a mut f64,
}

#[allow(clippy::too_many_arguments)]
fn step_lateral_path(
    config: &Config,
    state: PathState<'_>,
    input: &Inputs,
    params: &mut impl Parameters,
    live_roll: f64,
    measured_curvature: f64,
    lateral: bool,
    lane_ready: bool,
    requested: bool,
    parallax: Option<crate::carrot_cruise::ParallaxAction>,
) -> Result<(f64, bool), Error> {
    let cs = &input.car;
    let parallax_lat = parallax.filter(|action| action.uses_steering());
    let finite_target = parallax_lat
        .map(|action| action.curvature)
        .unwrap_or(input.model.desired_curvature)
        .is_finite();
    let model_current = current_model(input);
    let meb = config.meb();
    let narrow_curve = openpilot_drive_profiles::drive_profile(&config.fingerprint).narrow_curve;
    let model_curvature = if let Some(early) = state.early_route_turn.as_mut() {
        early.update(
            input,
            lateral && input.early_route_fresh,
            input.model_time as f64 * 1e-9,
        )
    } else {
        input.model.desired_curvature
    };
    if narrow_curve && !lateral {
        state.ev4_path.narrow.reset();
    }
    state.ev4_path.clear_cycle_clamp();
    let laneless_active =
        lateral && parallax_lat.is_none() && !meb && !requested && model_current && finite_target;
    let boundary = if laneless_active {
        state.ev4_path.update(input, params)?
    } else {
        0.
    };
    // (aim, smoothing time constant applied to it)
    let (aim, filter) = if !lateral || !finite_target {
        (measured_curvature, None)
    } else if let Some(action) = parallax_lat {
        let raw = crate::parallax_steering::target(input, action.curvature, *state.desired);
        let target = if model_current {
            crate::turn_guide::target(input, raw, params)
        } else {
            raw
        };
        (target, None)
    } else if lane_ready && (meb || requested) {
        let (delay, tau) = lane_timing(
            params.float("LatSmoothSec")?,
            params.float("SteerActuatorDelay")?,
            input.delay,
            input.delay_from_controls_target,
            config.steer_delay,
            meb,
        );
        let aim = drive::lag_adjusted(
            cs.speed,
            delay + tau,
            Plan {
                psis: &input.lateral.psis,
                curvatures: &input.lateral.curvatures,
                distances: &input.lateral.distances,
            },
        )?;
        (aim, Some(tau))
    } else if meb {
        let raw = input.model.desired_curvature;
        let target = if model_current {
            crate::turn_guide::target(input, raw, params)
        } else {
            raw
        };
        (target, None)
    } else if requested {
        (measured_curvature, None)
    } else if !model_current {
        // Do not amplify a stale request or learn lane geometry from it.
        (model_curvature, Some(LANELESS_SMOOTH_S))
    } else {
        let model = &input.model;
        let atc = input.carrot.turn_type.as_str();
        let atc_idle = matches!(atc, "" | "none" | "straight") || atc.ends_with(" prepare");
        let lane_keeping = !model.lane_change
            && !cs.steering_pressed
            && atc_idle
            && keeping_lane(&model.desire);
        let correction = state.centering.update(&Sample {
            strength: f64::from(params.integer("LanelessCentering")?) * 0.01,
            allowed: lane_keeping,
            speed: cs.speed,
            model_curvature: model.desired_curvature,
            lane_x: &model.lane_x,
            left_y: &model.left_y,
            right_y: &model.right_y,
            left_prob: model.left_prob,
            right_prob: model.right_prob,
            path_x: &model.path_x,
            path_y: &model.path_y,
        });
        let boost = state
            .lane_change_boost
            .update(&crate::lane_change_boost::Sample {
                gain: f64::from(params.integer("JetlinkLaneChangeBoost")?) * 0.01,
                speed: cs.speed,
                jetlink: model.jetlink,
                starting: boost_starting(input),
                model_curvature: model.desired_curvature,
                lane_x: &model.lane_x,
                left_y: &model.left_y,
                right_y: &model.right_y,
                left_prob: model.left_prob,
                right_prob: model.right_prob,
            });
        let pocket = state.pocket_hold.update(&crate::pocket_hold::Sample {
            strength: f64::from(params.integer("PocketLaneHold")?) * 0.01,
            allowed: lane_keeping
                // the pocket is where navigation wants the car
                && !atc.contains("left")
                && !atc.starts_with("uturn")
                && !cs.blinker,
            speed: cs.speed,
            model_curvature: model.desired_curvature,
            lane_x: &model.lane_x,
            left_y: &model.left_y,
            right_y: &model.right_y,
            outer_y: &model.outer_y,
            left_prob: model.left_prob,
            right_prob: model.right_prob,
            outer_prob: model.outer_prob,
            path_x: &model.path_x,
            path_y: &model.path_y,
        });
        let lane_changing = model.maneuver || model.lane_change || cs.blinker;
        let offset_kappa = state.camera_offset.update(input, lane_changing, params)?;
        let target = model_curvature + boundary + offset_kappa + correction + boost + pocket;
        let clear = cs.can_valid
            && !cs.can_timeout
            && boundary == 0.
            && offset_kappa == 0.
            && correction == 0.
            && boost == 0.
            && pocket == 0.
            && model_curvature == model.desired_curvature;
        let target = if clear {
            crate::turn_guide::target(input, target, params)
        } else {
            target
        };
        let growing = *state.desired * target > 0. && state.desired.abs() < target.abs();
        let damping = if narrow_curve {
            state.ev4_path.narrow.observe(input, clear, growing)
        } else {
            0.
        };
        let tau =
            drive::laneless_curvature_smooth_tau(cs.speed, target, *state.desired)? + damping;
        (target, Some(tau))
    };
    if narrow_curve && lateral && !laneless_active {
        state.ev4_path.narrow.observe(input, false, false);
    }
    *state.target = aim;
    let new = match filter {
        Some(tau) => smooth(aim, *state.desired, tau),
        None => aim,
    };
    if !lateral || parallax_lat.is_some() || requested || meb || !model_current {
        *state.centering = Centering::default();
        *state.lane_change_boost = crate::lane_change_boost::LaneChangeBoost::default();
        *state.pocket_hold = crate::pocket_hold::PocketHold::default();
    }
    let lat_limits = crate::ev4_path::limits(params)?;
    let (desired, curvature_limited) =
        drive::clip_curvature_with_limits(cs.speed, *state.desired, new, live_roll, lat_limits)?;
    *state.desired = desired;
    Ok((desired, curvature_limited))
}

pub struct Command {
    pub enabled: bool,
    pub lateral: bool,
    pub longitudinal: bool,
    pub parallax_active: bool,
    pub left: bool,
    pub right: bool,
    /// `carControl.assistantLaneSignalId` for a native voice indicator.
    pub assistant_id: String,
    pub accel: f32,
    pub target: f32,
    pub jerk: f32,
    pub curvature: f32,
    pub torque: f32,
    pub angle: f32,
    pub log: Log,
    pub errors: Vec<String>,
}
pub struct Controls {
    pub config: Config,
    pub interface: ControlInterface,
    pub vm: VehicleModel,
    pub longitudinal: Longitudinal,
    lead_entry: Option<Preview>,
    pub lateral: Lateral,
    pub(crate) ev4_path: crate::ev4_path::Path,
    pub(crate) early_route_turn: Option<crate::early_route_turn::EarlyRouteTurn>,
    pub suspend: Suspend,
    pub meb: Option<Pid>,
    pub curvature: f64,
    pub desired: f64,
    /// The curvature aimed at before controlsd's own smoothing
    /// (`controlsState.desiredCurvatureTarget`, lagd's input).
    pub target: f64,
    pub safety_limited: bool,
    pub last_published_torque: Option<f32>,
    pub lateral_startup: openpilot_control_policy::lateral_readiness::Gate,
    model_restart: crate::model_restart::ModelRestart,
    ev4_recovery: crate::ev4_recovery::Recovery,
    pub lateral_started: bool,
    lat_active_last: bool,
    px_selection: crate::parallax_steering::Selection,
    pub parallax_lat_active: bool,
    pub lane_lines: bool,
    /// carrot PR580 `lat_err_frames`: angle error above 3 deg in a row.
    pub lat_err_frames: u32,
    /// LanelessCentering's state (see `centering.rs`).
    pub centering: Centering,
    /// JetlinkLaneChangeBoost's state (see `lane_change_boost.rs`).
    pub lane_change_boost: crate::lane_change_boost::LaneChangeBoost,
    /// PocketLaneHold's state (see `pocket_hold.rs`).
    pub pocket_hold: crate::pocket_hold::PocketHold,
    /// CameraOffsetCorrector's state (see `camera_offset.rs`).
    pub camera_offset: crate::camera_offset::CameraOffsetCorrector,
    pub turn_speed: i32,
    pub calibration: [f64; 3],
    pub pose: Option<Pose>,
    pub physical_hold: crate::physical_hold::HoldReader,
}
impl Controls {
    pub fn new(
        config: Config,
        interface: ControlInterface,
        params: &mut impl Parameters,
    ) -> Result<Self, Error> {
        let mut meb = config.meb().then(|| {
            Pid::new(
                Gains {
                    p: Gain {
                        x: vec![10., 40.],
                        y: vec![0., 1.45],
                    },
                    i: Gain {
                        x: vec![10., 40.],
                        y: vec![0., 0.12],
                    },
                    d: Gain::constant(0.),
                    f: 1.,
                },
                [-0.2, 0.2],
            )
        });
        if let Some(pid) = &mut meb {
            pid.multiplicative = Some(Multiplicative {
                previous_override: false,
                factor: 1.,
                min_command: 1e-10,
                reduction_time: 1.,
            });
        }
        let turn_speed = params.integer("AutoTurnControlSpeedTurn")?;
        let longitudinal = Longitudinal::new(&config, params)?;
        let lead_entry = config.openpilot_long.then(|| Preview::new(true));
        let lateral = Lateral::new(&config, &interface, params)?;
        let vm = VehicleModel::new(config.physical.clone());
        let physical_hold = crate::physical_hold::HoldReader::new(&config);
        let early_route_turn = early_route_turn_for(&config.fingerprint);
        Ok(Self {
            config,
            interface,
            vm,
            longitudinal,
            lead_entry,
            lateral,
            suspend: Suspend::default(),
            meb,
            curvature: 0.,
            desired: 0.,
            target: 0.,
            safety_limited: false,
            last_published_torque: None,
            lateral_startup: Default::default(),
            model_restart: Default::default(),
            ev4_recovery: Default::default(),
            lateral_started: false,
            lat_active_last: false,
            px_selection: Default::default(),
            parallax_lat_active: false,
            lane_lines: false,
            lat_err_frames: 0,
            centering: Centering::default(),
            lane_change_boost: crate::lane_change_boost::LaneChangeBoost::default(),
            pocket_hold: crate::pocket_hold::PocketHold::default(),
            camera_offset: crate::camera_offset::CameraOffsetCorrector::default(),
            turn_speed,
            calibration: [0.; 3],
            pose: None,
            ev4_path: Default::default(),
            early_route_turn,
            physical_hold,
        })
    }
    pub fn control(
        &mut self,
        input: &Inputs,
        params: &mut impl Parameters,
    ) -> Result<Command, Error> {
        self.update_pose(input);
        let cs = &input.car;
        let startup = input.startup_inputs();
        let lane = startup.lane;
        let lateral_ready = self.lateral_startup.update(startup);
        let live = if lateral_ready {
            input.live
        } else {
            input.live.for_inactive(
                input.startup.services.live,
                self.config.physical.steer_ratio,
            )
        };
        let ratio = drive::steer_ratio(
            live.ratio,
            params.float("SteerRatioRate")?,
            params.float("CustomSR")?,
        );
        let ratio = speed_ratio(ratio, params.float("SteerRatioHighSpeedRate")?, cs.speed);
        self.vm.update_geometry(input.center_to_front_ratio);
        self.vm.update(maximum(live.stiffness, 0.1), ratio);
        let angle = (cs.steer_angle - live.offset).to_radians();
        self.curvature = -self.vm.curvature(angle, cs.speed, live.roll)?;
        if self.config.angle
            && matches!(self.config.tuning, crate::config::Tuning::Torque(_))
            && input.torque_checks
            && input.torque.use_params
        {
            return Err(Error::Contract(
                "angle controller cannot update torque tuning",
            ));
        }
        self.lateral.live(input);
        let jetlink_lost =
            input.model.jetlink_latched || (input.model.jetlink && !input.model_checks);
        let restarting = self.model_restart.update(
            lateral_ready,
            cs.park,
            input.now,
            input.model_time as f64 * 1e-9,
            input.model_checks,
        );
        let always = cs.driving_gear
            && params.boolean("AlwaysLateral")?
            && !jetlink_lost
            && !restarting;
        let below = cs.speed.abs() <= maximum(self.config.min_steer_speed, 0.3);
        let standstill = self.config.brand == "tesla" && self.config.standstill_steering;
        let lateral = input.selfdrive.current
            && lateral_requested(
                &self.config,
                cs,
                input.selfdrive.active,
                always,
                self.lat_active_last,
            )
            && cs.lat_enabled
            && !cs.fault_temporary
            && !cs.fault_permanent
            && ((cs.standstill && standstill) || (!cs.standstill && !below));
        // A confirmed controller fault also inhibits AlwaysLateral, even if
        // the last selfdriveState still reports enabled.
        let impact_reboot = params.boolean("ImpactDashcamReboot")?;
        // Inhibit the current cycle even if selfdriveState still carries the
        // last enabled state from before an unconfirmed shift.
        let gear_allowed = cs.drive
            || !openpilot_drive_profiles::drive_profile(&self.config.fingerprint)
                .require_drive_gear;
        let controls_allowed = !input.vehicle_fault && !impact_reboot && gear_allowed;
        let enabled = input.selfdrive.enabled && controls_allowed;
        // HyundaiExtFlags.EV4_GT is a manual profile, not a Panda flag.
        let recovered = self.config.fingerprint != "KIA_EV4"
            || self.config.ext_flags & (1 << 22) == 0
            || self.ev4_recovery.update(
                input.times.car,
                cs.speed,
                cs.steer_angle,
                cs.fault_temporary,
                cs.fault_permanent || !cs.can_valid || cs.can_timeout,
                cs.steering_pressed,
            );
        let lateral = self.suspend.update(cs, lateral, params)?
            && lateral_ready
            && controls_allowed
            && recovered;
        self.lat_active_last = lateral;
        let longitudinal = enabled && !input.override_long && self.config.openpilot_long;
        let long_active = longitudinal && !cs.paddle_pause;
        if !lateral {
            self.lateral.reset();
        }
        let starting = lateral && !self.lateral_started;
        self.desired = curvature_seed(self.desired, self.curvature, starting);
        self.lateral_started |= lateral;
        if !long_active {
            self.longitudinal.reset();
        }
        let limits = self.interface.identity.accel_limits(
            self.config.flags,
            cs.speed,
            cs.cruise * (1. / 3.6),
        )?;
        let parallax = crate::carrot_cruise::candidate(input, long_active, params)?;
        let entry = self.lead_entry.as_mut().and_then(|preview| {
            // A moving pedal override can supply measurements, never a command.
            let allowed = input.lead_entry.as_ref().is_some_and(|f| {
                let moving = f.speed >= CRAWL_LIMIT;
                (moving || (lateral && !self.config.pcm_cruise))
                    && (!enabled
                        || long_active
                        || (moving && (cs.gas || self.longitudinal.recent_gas_time > 0.90)))
                    && !cs.paddle_pause
                    && parallax.is_none()
                    && !f.cancelled
                    && f.activate >= 0
            });
            let entry = preview.update(input.lead_entry.as_ref(), input.now, allowed, long_active);
            entry.filter(|_| long_active)
        });
        let [accel, target, jerk] = self.longitudinal.update_with_handover(
            &self.config,
            params,
            long_active,
            input,
            limits,
            Handover { parallax, entry },
        )?;
        self.parallax_lat_active = self.px_selection.select(input, parallax, lateral);
        let model_current = current_model(input);
        let service = input.startup.services.lane;
        let lane_ready = lane.use_lane_lines && model_current && lane.ready(service);
        let requested = lane.use_lane_lines
            && input.carrot.turn_speed.abs() > f64::from(params.integer("UseLaneLineCurveSpeed")?);
        self.lane_lines = requested && lane_ready;
        let (desired, curvature_limited) = step_lateral_path(
            &self.config,
            PathState {
                early_route_turn: &mut self.early_route_turn,
                ev4_path: &mut self.ev4_path,
                centering: &mut self.centering,
                lane_change_boost: &mut self.lane_change_boost,
                pocket_hold: &mut self.pocket_hold,
                camera_offset: &mut self.camera_offset,
                desired: &mut self.desired,
                target: &mut self.target,
            },
            input,
            params,
            live.roll,
            self.curvature,
            lateral,
            lane_ready,
            requested,
            parallax.filter(|_| self.parallax_lat_active),
        )?;
        let mut curvature = desired;
        if let Some(pid) = &mut self.meb {
            if !lateral {
                pid.reset();
            } else {
                let compensation = -self.vm.roll(live.roll, cs.speed)?;
                let no_roll = -self.vm.curvature(angle, cs.speed, 0.)?;
                let mut actual = no_roll - compensation;
                if let Some(pose) = &self.pose {
                    if cs.speed > 5. {
                        actual = interp(
                            cs.speed,
                            &[2., 5.],
                            &[actual, pose.angular[2] / maximum(cs.speed, 0.1)],
                        )?;
                    }
                }
                let mut step = Step::new(desired - actual, cs.speed, desired - compensation);
                step.freeze = self.safety_limited || cs.speed < 5. || cs.steering_pressed;
                step.driver_override = cs.steering_pressed;
                curvature = pid.update(step)? + (cs.steer_curvature - no_roll);
            }
        }
        let (torque, angle, log) = self.lateral.update(
            &self.interface,
            params,
            crate::lateral::Request {
                config: &self.config,
                vm: &self.vm,
                input,
                live: &live,
                active: lateral,
                curvature: desired,
                limited: self.safety_limited,
                curvature_limited,
            },
        )?;
        let (left, right, assistant_id) = lane_signals(input, lateral, impact_reboot);
        let mut command = Command {
            enabled,
            lateral,
            longitudinal,
            parallax_active: parallax
                .is_some_and(|a| !a.decel_only() || self.longitudinal.parallax_trim > 0.),
            left,
            right,
            assistant_id: assistant_id.to_owned(),
            accel: accel as f32,
            target: target as f32,
            jerk: jerk as f32,
            curvature: curvature as f32,
            torque: torque as f32,
            angle: angle as f32,
            log,
            errors: Vec::new(),
        };
        crate::sanitize::apply(&mut command, self.longitudinal.state)?;
        Ok(command)
    }
}

#[cfg(test)]
mod tests {
    use super::{curvature_seed, keeping_lane, lane_signals, lane_timing, Inputs};
    use openpilot_control_policy::{drive::clip_curvature, math::smooth};

    #[test]
    fn ev4_always_lateral_checks_startup_permission_and_driver_inputs() {
        use super::{lateral_requested, Config};
        use crate::inputs::CarState;
        use openpilot_cereal::car_capnp::car_params;

        let always_lateral_allowed =
            |cfg: &Config, cs: &CarState| lateral_requested(cfg, cs, false, true, false);
        let config = |mode: u16, alternative| {
            let mut message = capnp::message::Builder::new_default();
            let mut cp = message.init_root::<car_params::Builder<'_>>();
            cp.set_car_fingerprint("KIA_EV4");
            cp.set_alternative_experience(alternative);
            let mut safety = cp.init_safety_configs(1).get(0);
            safety.set_safety_model(car_params::SafetyModel::HyundaiCanfd);
            safety.set_safety_param(189 | mode);
            Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap()
        };
        let mode = 8192 | 16384;
        let enabled = config(mode, 1);
        let mut cs = CarState {
            drive: true,
            can_valid: true,
            ..CarState::default()
        };
        assert!(always_lateral_allowed(&config(0, 1), &cs)); // recorded legacy mode
        assert!(!always_lateral_allowed(&config(8192, 1), &cs));
        assert!(!always_lateral_allowed(&config(16384, 1), &cs));
        assert!(always_lateral_allowed(&enabled, &cs));
        cs.gas = true;
        assert!(always_lateral_allowed(&enabled, &cs));
        assert!(!always_lateral_allowed(&config(mode, 0), &cs));
        cs.gas = false;
        cs.brake = true;
        let disabled = config(8192, 1);
        for active in [false, true] {
            assert!(lateral_requested(&enabled, &cs, active, true, true));
            assert!(!lateral_requested(&enabled, &cs, active, true, false));
            assert!(!lateral_requested(&enabled, &cs, active, false, true));
            assert!(!lateral_requested(&disabled, &cs, active, true, true));
            cs.can_timeout = true;
            assert!(!lateral_requested(&enabled, &cs, active, true, true));
            cs.can_timeout = false;
        }
        cs.brake = false;
        cs.regen_braking = true;
        assert!(!always_lateral_allowed(&enabled, &cs));
        cs.regen_braking = false;
        cs.drive = false;
        assert!(!always_lateral_allowed(&enabled, &cs));
        cs.drive = true;
        cs.can_valid = false;
        assert!(!always_lateral_allowed(&enabled, &cs));
        cs.can_valid = true;
        cs.can_timeout = true;
        assert!(!always_lateral_allowed(&enabled, &cs));
    }

    #[test]
    fn high_speed_steer_ratio_matches_custom_and_live_scaling() {
        for base in [13.7, 15.] {
            for (kph, scale) in [
                (0., 1.),
                (40., 1.),
                (95., 1.05),
                (-95., 1.05),
                (150., 1.1),
                (200., 1.1),
            ] {
                assert!((super::speed_ratio(base, 110., kph / 3.6) - base * scale).abs() < 1e-10);
            }
            for rate in [f64::NAN, f64::INFINITY, 0., 49., 100., 151.] {
                assert_eq!(super::speed_ratio(base, rate, 40.), base);
            }
            assert_eq!(super::speed_ratio(base, 50., f64::NAN), base);
        }
        assert_eq!(super::speed_ratio(0.1, 50., 50.), 0.1);
    }

    #[test]
    fn invalid_curvature_history_recovers_from_measurement_under_the_rate_limit() {
        let actual = 0.005;
        for previous in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let seed = curvature_seed(previous, actual, false);
            assert_eq!(seed, actual);
            let request = smooth(0.02, seed, 0.1);
            let (next, limited) = clip_curvature(20., seed, request, 0.).unwrap();
            // As in drive_helpers.py, the flag covers acceleration and absolute
            // curvature saturation. Rate limiting alone does not set it.
            assert!(!limited);
            assert_eq!(next, actual + (5. / 400.) * 0.01);
            assert!(next > actual && next < request);
            let (capped, limited) = clip_curvature(20., 0.02, 0.02, 0.).unwrap();
            assert_eq!(capped, 4.5 / 400.);
            assert!(limited);
            assert_eq!(curvature_seed(next, actual, false), next);
            assert_eq!(curvature_seed(next, actual, true), actual);
        }
    }

    #[test]
    fn boost_requires_a_directed_maneuver_even_with_an_external_indicator() {
        use super::boost_starting;

        let mut input = Inputs::default();
        input.selfdrive.current = true;
        input.car.can_valid = true;
        input.car.driving_gear = true;
        input.model_checks = true;
        input.model.jetlink = true;
        input.model.lane_change = true;
        input.model.lane_change_starting = true;
        input.model.assistant_route = "external".into();
        assert!(!boost_starting(&input));
        input.model.lane_left = true;
        assert!(boost_starting(&input));
        assert_eq!(lane_signals(&input, true, false), (false, false, ""));
        input.model.lane_right = true;
        assert!(!boost_starting(&input));
        input.model.lane_left = false;
        input.car.steering_pressed = true;
        assert!(!boost_starting(&input));
        input.car.steering_pressed = false;
        input.car.can_timeout = true;
        assert!(!boost_starting(&input));
        input.car.can_timeout = false;
        input.model.assistant_route = "native".into();
        assert!(!boost_starting(&input));
        input.model.assistant_id = "request".into();
        assert!(boost_starting(&input));
        input.model.lane_change_starting = false;
        assert!(!boost_starting(&input));
    }

    #[test]
    fn a_cached_signal_and_its_request_expire_together() {
        let mut input = Inputs::default();
        input.selfdrive.current = true;
        input.car.can_valid = true;
        input.model_checks = true;
        input.model.lane_change = true;
        input.model.lane_left = true;
        let off = (false, false, "");
        let left = (true, false, "");
        assert_eq!(lane_signals(&input, true, false), off);
        input.car.driving_gear = true;
        assert_eq!(lane_signals(&input, true, false), left);
        input.model.lane_right = true;
        assert_eq!(lane_signals(&input, true, false), off);
        input.model.lane_left = false;
        input.model.assistant_route = "ordinary".into();
        let ordinary = (false, true, "");
        assert_eq!(lane_signals(&input, true, false), ordinary);
        input.model.assistant_route = "native".into();
        assert_eq!(lane_signals(&input, true, false), off);
        input.model.assistant_id = "request".into();
        let right = (false, true, "request");
        assert_eq!(lane_signals(&input, true, false), right);
        assert_eq!(lane_signals(&input, false, false), off);
        assert_eq!(lane_signals(&input, true, true), off);
        input.model_checks = false;
        assert_eq!(lane_signals(&input, true, false), off);
        input.model_checks = true;
        input.model.jetlink_latched = true;
        assert_eq!(lane_signals(&input, true, false), off);
        input.model.jetlink_latched = false;
        input.car.can_timeout = true;
        assert_eq!(lane_signals(&input, true, false), off);
        input.car.can_timeout = false;
        assert_eq!(lane_signals(&input, true, false), right);
        input.vehicle_fault = true;
        assert_eq!(lane_signals(&input, true, false), off);
        input.vehicle_fault = false;
        input.model.desired_curvature = f64::NAN;
        assert_eq!(lane_signals(&input, true, false), off);
    }

    #[test]
    fn lane_timing_uses_actuator_units_and_ignores_bad_overrides() {
        let live = 0.25;
        let nominal = 0.16;
        assert_eq!(lane_timing(15., 30., live, false, nominal, false), (0.3, 0.15));
        assert_eq!(lane_timing(0., 0., live, false, nominal, true), (0.25, 0.));
        assert_eq!(lane_timing(0., 0., live, true, nominal, true), (0.25, 0.));
        // Post-smoothing liveDelay (from_controls_target == false) uses raw lateralDelay.
        assert_eq!(lane_timing(0., f64::NAN, live, false, nominal, false), (0.25, 0.));
        // Legacy pre-smoothing liveDelay (from_controls_target == true) subtracts LANELESS_SMOOTH_S.
        assert_eq!(lane_timing(0., f64::NAN, live, true, nominal, false), (0.15, 0.));
        assert_eq!(lane_timing(0., 0., 0.05, true, nominal, false), (0., 0.));
        let missing = lane_timing(f64::INFINITY, -2., f64::NAN, false, nominal, false);
        assert_eq!(missing, (nominal, 0.));
    }

    #[test]
    fn lane_corrections_require_a_complete_quiet_maneuver_prediction() {
        assert!(keeping_lane(&[0.9, 0.05, 0.05, 0., 0.]));
        assert!(!keeping_lane(&[0.8, 0., 0.1, 0., 0.1]));
        assert!(!keeping_lane(&[1., 0., 0., 0.]));
        assert!(!keeping_lane(&[1., f64::NAN, 0., 0., 0.]));
        assert!(!keeping_lane(&[1., -0.2, 0.3, 0., 0.]));
    }

    #[derive(Default)]
    struct TestParams(std::collections::BTreeMap<&'static str, String>);

    impl crate::parameters::Parameters for TestParams {
        fn integer(&mut self, key: &'static str) -> Result<i32, crate::Error> {
            Ok(self
                .0
                .get(key)
                .and_then(|v| v.trim().parse().ok())
                .unwrap_or(0))
        }
        fn float(&mut self, key: &'static str) -> Result<f64, crate::Error> {
            Ok(self
                .0
                .get(key)
                .and_then(|v| v.trim().parse().ok())
                .unwrap_or(0.))
        }
        fn boolean(&mut self, key: &'static str) -> Result<bool, crate::Error> {
            Ok(self
                .0
                .get(key)
                .is_some_and(|v| matches!(v.trim(), "1" | "true" | "True")))
        }
        fn string(&mut self, key: &'static str) -> Result<Option<String>, crate::Error> {
            Ok(self.0.get(key).cloned())
        }
        fn put_integer(&mut self, key: &'static str, value: i32) -> Result<(), crate::Error> {
            self.0.insert(key, value.to_string());
            Ok(())
        }
        fn put_boolean(&mut self, key: &'static str, value: bool) -> Result<(), crate::Error> {
            self.0
                .insert(key, if value { "1" } else { "0" }.into());
            Ok(())
        }
    }

    fn test_config(fingerprint: &str, brand: &str, flags: u32) -> super::Config {
        use openpilot_cereal::car_capnp::car_params;
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_car_fingerprint(fingerprint);
        cp.set_brand(brand);
        cp.set_flags(flags);
        super::Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap()
    }

    struct Harness {
        config: super::Config,
        early_route_turn: Option<crate::early_route_turn::EarlyRouteTurn>,
        ev4_path: crate::ev4_path::Path,
        centering: crate::centering::Centering,
        lane_change_boost: crate::lane_change_boost::LaneChangeBoost,
        pocket_hold: crate::pocket_hold::PocketHold,
        camera_offset: crate::camera_offset::CameraOffsetCorrector,
        desired: f64,
        target: f64,
    }

    impl Harness {
        fn new(fingerprint: &str, brand: &str, flags: u32) -> Self {
            let config = test_config(fingerprint, brand, flags);
            let early_route_turn = super::early_route_turn_for(&config.fingerprint);
            Self {
                config,
                early_route_turn,
                ev4_path: Default::default(),
                centering: Default::default(),
                lane_change_boost: Default::default(),
                pocket_hold: Default::default(),
                camera_offset: Default::default(),
                desired: 0.,
                target: 0.,
            }
        }

        fn step(
            &mut self,
            input: &Inputs,
            params: &mut TestParams,
            lateral: bool,
        ) -> (f64, bool) {
            self.step_with_parallax(input, params, lateral, None)
        }

        fn step_with_parallax(
            &mut self,
            input: &Inputs,
            params: &mut TestParams,
            lateral: bool,
            parallax: Option<crate::carrot_cruise::ParallaxAction>,
        ) -> (f64, bool) {
            super::step_lateral_path(
                &self.config,
                super::PathState {
                    early_route_turn: &mut self.early_route_turn,
                    ev4_path: &mut self.ev4_path,
                    centering: &mut self.centering,
                    lane_change_boost: &mut self.lane_change_boost,
                    pocket_hold: &mut self.pocket_hold,
                    camera_offset: &mut self.camera_offset,
                    desired: &mut self.desired,
                    target: &mut self.target,
                },
                input,
                params,
                0.,
                0.,
                lateral,
                false,
                false,
                parallax,
            )
            .unwrap()
        }
    }

    #[test]
    fn early_route_turn_is_only_ev4_clamps_target_and_disables_curve_eligibility() {
        assert!(super::early_route_turn_for("KIA_EV4").is_some());
        assert!(super::early_route_turn_for("KIA_EV6").is_none());
        assert!(super::early_route_turn_for("VOLKSWAGEN_ID4").is_none());

        let mut ev4 = Harness::new("KIA_EV4", "hyundai", 0);
        let mut ev6 = Harness::new("KIA_EV6", "hyundai", 0);
        let mut params = TestParams::default();
        params.0.insert("ClampEnable", "0".into());

        let mut s = Inputs::default();
        s.model_checks = true;
        s.early_route_fresh = true;
        s.car.can_valid = true;
        s.car.drive = true;
        s.car.speed = 9.;
        s.car.navi_turn_info = 2;
        s.car.navi_turn_distance = 54.;
        s.car.navi_turn_display_type = 0x43;
        s.carrot.vehicle_navi_atc_active = true;
        s.carrot.turn_info = 2;
        s.carrot.turn_distance = 54.;
        s.carrot.turn_type = "atc right".into();
        s.radar.lead.status = true;
        s.radar.lead.distance = 14.;
        s.radar.lead.speed = 9.;
        s.model.desired_curvature = 0.025;
        s.model.lane_lines_len = 4;
        s.model.lane_probs_len = 4;
        s.model.lane_x = vec![0., 10., 20., 30.];
        s.model.left_y = vec![-1.8; 4];
        s.model.right_x = vec![0., 10., 20., 30.];
        s.model.right_y = vec![1.8; 4];
        s.model.left_prob = 0.94;
        s.model.right_prob = 0.51;
        s.model.path_x = (0..17).map(f64::from).collect();
        s.model.path_y = vec![0.; 16];
        s.model.path_y.push(3.);
        s.model.path_t = (0..17).map(|i| 2.5 * f64::from(i) / 16.).collect();
        s.model_time = 9_950_000_000;
        s.now = 10.0;

        for _ in 0..100 {
            ev4.step(&s, &mut params, true);
            ev6.step(&s, &mut params, true);
        }
        assert!((ev4.target - 0.0025).abs() < 1e-12);
        assert!((ev4.desired - 0.0025).abs() < 1e-4);
        assert!((ev6.target - 0.025).abs() < 1e-12);
        assert!((ev6.desired - 0.025).abs() < 1e-4);

        // When early_route_turn holds a clamped curvature across an unmarked narrow
        // bend, model_curvature != desired_curvature must keep narrow_curve inactive.
        let mut with_ert = Harness::new("KIA_EV4", "hyundai", 0);
        let mut without_ert = Harness::new("KIA_EV4", "hyundai", 0);
        with_ert.step(&s, &mut params, true);

        let mut n_in = s;
        n_in.narrow_clear = true;
        n_in.model.desired_curvature = 0.02;
        n_in.model.left_prob = 0.1;
        n_in.model.right_prob = 0.1;
        n_in.model.road_edges_len = 2;
        n_in.model.road_edge_stds_len = 2;
        let x = vec![1., 5., 10.];
        n_in.model.path_x = x.clone();
        n_in.model.path_y = vec![0., 0.3, 0.6];
        n_in.model.edges = [-1.8, 1.8].map(|y| Some((x.clone(), vec![y, y, y + 0.2], 0.3)));
        for i in 0..12 {
            n_in.now = 10.0 + 0.05 * f64::from(i);
            n_in.model.eof = n_in.now;
            n_in.model_time = (n_in.now * 1e9).round() as u64;
            with_ert.step(&n_in, &mut params, true);
            let mut plain = Inputs::default();
            plain.model_checks = true;
            plain.narrow_clear = true;
            plain.car.can_valid = true;
            plain.car.drive = true;
            plain.car.speed = 9.;
            plain.now = n_in.now;
            plain.model.eof = n_in.model.eof;
            plain.model.desired_curvature = 0.02;
            plain.model.lane_probs_len = 4;
            plain.model.left_prob = 0.1;
            plain.model.right_prob = 0.1;
            plain.model.road_edges_len = 2;
            plain.model.road_edge_stds_len = 2;
            plain.model.path_x = n_in.model.path_x.clone();
            plain.model.path_y = n_in.model.path_y.clone();
            plain.model.edges = n_in.model.edges.clone();
            without_ert.step(&plain, &mut params, true);
        }
        assert!((with_ert.target - 0.0025).abs() < 1e-12);
        // Probe the next frame with eligible=true: with_ert was never primed (0.0),
        // while without_ert was already active across the 12 frames (> 0.0).
        n_in.now += 0.05;
        n_in.model.eof = n_in.now;
        n_in.model_time = (n_in.now * 1e9).round() as u64;
        assert_eq!(with_ert.ev4_path.narrow.observe(&n_in, true, true), 0.);
        assert!(without_ert.ev4_path.narrow.observe(&n_in, true, true) > 0.);
    }

    #[test]
    fn non_meb_vehicles_run_clamp_and_lat_limits_while_meb_skips_clamp() {
        let mut ev6 = Harness::new("KIA_EV6", "hyundai", 0);
        let mut meb = Harness::new("VOLKSWAGEN_ID4", "volkswagen", 16);
        let mut params = TestParams::default();
        params.0.insert("LatAccelMaxLow", "20".into()); // 2.0 m/s^2 cap

        let mut s = Inputs::default();
        s.model_checks = true;
        s.car.can_valid = true;
        s.car.drive = true;
        s.car.speed = 15.;
        s.model.desired_curvature = 0.0;
        s.model.path_x = vec![0., 30.];
        s.model.path_y = vec![0.; 2];
        s.model.lane_x = s.model.path_x.clone();
        s.model.left_y = vec![-1.; 2];
        s.model.left_prob = 0.6;

        // Tick 0 initializes clamp slew.
        s.now = 10.0;
        ev6.step(&s, &mut params, true);
        meb.step(&s, &mut params, true);

        // Tick 1: EV6 gets non-zero clamp correction; MEB skips clamp.
        s.now = 10.10;
        s.model.desired_curvature = 0.002;
        ev6.step(&s, &mut params, true);
        meb.step(&s, &mut params, true);
        assert!(ev6.target > 0.002, "non-MEB should add clamp correction");
        assert_eq!(meb.target, 0.002);

        // Both EV6 and MEB honor LatAccelMaxLow = 2.0 m/s^2 (2.0 / 225 = 0.008889).
        s.now = 10.11;
        s.model.desired_curvature = 0.05;
        ev6.desired = 0.02;
        meb.desired = 0.02;
        let (ev6_d, ev6_lim) = ev6.step(&s, &mut params, true);
        let (meb_d, meb_lim) = meb.step(&s, &mut params, true);
        let cap = 2.0 / (15. * 15.);
        assert!(ev6_lim && (ev6_d - cap).abs() < 1e-12);
        assert!(meb_lim && (meb_d - cap).abs() < 1e-12);
    }

    #[test]
    fn brief_inactive_gap_preserves_clamp_state_and_clears_cycle_timestamp() {
        let mut ev4 = Harness::new("KIA_EV4", "hyundai", 0);
        let mut params = TestParams::default();

        let mut s = Inputs::default();
        s.model_checks = true;
        s.car.can_valid = true;
        s.car.drive = true;
        s.car.speed = 15.;
        s.model.path_x = vec![0., 30.];
        s.model.path_y = vec![0.; 2];
        s.model.lane_x = s.model.path_x.clone();
        s.model.left_y = vec![-1.; 2];
        s.model.left_prob = 0.6;

        s.now = 10.0;
        ev4.step(&s, &mut params, true);
        s.now = 10.10;
        ev4.step(&s, &mut params, true);
        assert!((ev4.target - 0.001).abs() < 1e-12);
        assert_eq!(ev4.ev4_path.cycle_clamp, Some(10.10));

        // Inactive tick clears cycle_clamp, but keeps clamp state.
        s.now = 10.20;
        ev4.step(&s, &mut params, false);
        assert_eq!(ev4.ev4_path.cycle_clamp, None);

        // Resuming within 0.5 s slews smoothly from 0.001 -> 0.002.
        s.now = 10.35;
        ev4.step(&s, &mut params, true);
        assert!((ev4.target - 0.002).abs() < 1e-12);
        assert_eq!(ev4.ev4_path.cycle_clamp, Some(10.35));
    }

    #[test]
    fn camera_offset_applies_on_non_meb_and_suppresses_narrow_curve() {
        // A legacy centering setting must not add curvature, even with a sustained path offset.
        let mut ev6 = Harness::new("KIA_EV6", "hyundai", 0);
        let mut meb = Harness::new("VOLKSWAGEN_ID4", "volkswagen", 16);
        let mut params = TestParams::default();
        params.0.insert("ClampEnable", "0".into());
        params.0.insert("LaneCenterEnable", "1".into());
        params.0.insert("CameraOffset", "30".into());

        let mut s = Inputs::default();
        s.model_checks = true;
        s.car.can_valid = true;
        s.car.drive = true;
        s.car.speed = 15.;
        s.model.desired_curvature = 0.001;
        s.model.lane_lines_len = 4;
        s.model.lane_probs_len = 4;
        s.model.lane_x = vec![0., 40.];
        s.model.left_y = vec![-1.7, -1.7];
        s.model.right_x = vec![0., 40.];
        s.model.right_y = vec![1.7, 1.7];
        s.model.far_left_prob = 0.0;
        s.model.left_prob = 0.9;
        s.model.right_prob = 0.9;
        s.model.path_x = vec![0., 40.];
        s.model.path_y = vec![-0.4, -0.4];
        for i in 0..40u32 {
            s.now = 10.0 + 0.05 * f64::from(i);
            s.model.eof_ns = (s.now * 1e9).round() as u64;
            s.model.eof = s.now;
            ev6.step(&s, &mut params, true);
            meb.step(&s, &mut params, true);
        }
        assert!(ev6.camera_offset.last_correction > 0.);
        assert!((ev6.target - (0.001 + ev6.camera_offset.last_correction)).abs() < 1e-12);
        assert_eq!(meb.target, 0.001);
        assert_eq!(meb.camera_offset.last_correction, 0.);

        // Verify narrow_curve is also suppressed when offset_kappa != 0 during gate hold.
        let mut with_offset = Harness::new("KIA_EV4", "hyundai", 0);
        let mut without_offset = Harness::new("KIA_EV4", "hyundai", 0);
        let mut p_on = TestParams::default();
        p_on.0.insert("ClampEnable", "0".into());
        p_on.0.insert("CameraOffset", "30".into());
        let mut p_off = TestParams::default();
        p_off.0.insert("ClampEnable", "0".into());
        p_off.0.insert("CameraOffset", "0".into());

        let x = vec![1., 5., 10.];
        let mut n_in = Inputs::default();
        n_in.model_checks = true;
        n_in.narrow_clear = true;
        n_in.car.can_valid = true;
        n_in.car.drive = true;
        n_in.car.speed = 9.;
        n_in.model.desired_curvature = 0.02;
        n_in.model.lane_probs_len = 4;
        n_in.model.far_left_prob = 0.0;
        n_in.model.left_prob = 0.9;
        n_in.model.right_prob = 0.9;
        n_in.model.road_edges_len = 2;
        n_in.model.road_edge_stds_len = 2;
        n_in.model.path_x = x.clone();
        n_in.model.path_y = vec![0., 0.3, 0.6];
        n_in.model.edges = [-1.8, 1.8].map(|y| Some((x.clone(), vec![y, y, y + 0.2], 0.3)));
        for i in 0..25u32 {
            n_in.now = 8.75 + 0.05 * f64::from(i);
            n_in.model.eof = n_in.now;
            n_in.model.eof_ns = (n_in.now * 1e9).round() as u64;
            with_offset.step(&n_in, &mut p_on, true);
            without_offset.step(&n_in, &mut p_off, true);
        }
        assert!(with_offset.camera_offset.last_correction > 0.);
        n_in.model.left_prob = 0.1;
        n_in.model.right_prob = 0.1;
        for i in 0..12u32 {
            n_in.now = 10.0 + 0.05 * f64::from(i);
            n_in.model.eof = n_in.now;
            n_in.model.eof_ns = (n_in.now * 1e9).round() as u64;
            with_offset.step(&n_in, &mut p_on, true);
            without_offset.step(&n_in, &mut p_off, true);
        }
        assert!(with_offset.camera_offset.last_correction > 0.);
        // Probe the next frame with eligible=true: with_offset was suppressed by
        // offset_kappa != 0 (0.0), while without_offset stayed active (> 0.0).
        n_in.now += 0.05;
        n_in.model.eof = n_in.now;
        n_in.model.eof_ns = (n_in.now * 1e9).round() as u64;
        assert_eq!(with_offset.ev4_path.narrow.observe(&n_in, true, true), 0.);
        assert!(without_offset.ev4_path.narrow.observe(&n_in, true, true) > 0.);
    }

    #[test]
    fn hipass_only_reduces_the_selected_request_and_rechecks_driver_and_nav() {
        for px in [false, true] {
            for case in [
                "assist",
                "monitor",
                "stale_car",
                "no_nav",
                "stale_nav",
                "ahead",
                "jump",
                "driver",
                "lane",
                "gas",
                "blind",
                "brake",
                "direction",
                "bad_frame",
                "inactive",
                "fast",
                "signal",
                "reverse",
                "can",
                "opposite",
            ] {
                for sign in [-1., 1.] {
                    let mut s = Inputs::default();
                    s.now = 10.;
                    s.model_checks = true;
                    s.startup.services.boundary.checks = true;
                    s.times.car = if case == "stale_car" {
                        9_800_000_000
                    } else {
                        9_950_000_000
                    };
                    s.times.nav = if case == "stale_nav" {
                        9_600_000_000
                    } else {
                        9_900_000_000
                    };
                    s.model.eof_ns = if case == "bad_frame" {
                        9_700_000_000
                    } else {
                        9_940_000_000
                    };
                    s.carrot.turn_info = if case == "no_nav" { -1 } else { 6 };
                    s.carrot.turn_distance = match case {
                        "ahead" => 101.,
                        "jump" => 75.,
                        _ => 99.,
                    };
                    s.car.can_valid = case != "can";
                    s.car.drive = case != "reverse";
                    s.car.hipass_clear = case != "blind";
                    s.car.steering_pressed = case == "driver";
                    s.car.gas = case == "gas";
                    s.car.brake = case == "brake";
                    s.car.speed = if case == "fast" { 25. } else { 12. };
                    s.car.blinker = case == "signal";
                    s.model.maneuver = case == "direction";
                    s.model.lane_change = case == "lane";
                    s.model.desired_curvature = sign * 0.005;
                    s.model.hipass = Some(crate::inputs::HiPassGuide {
                        center_y: sign * 0.02,
                        error: sign * if case == "opposite" { -0.2 } else { 0.2 },
                        distance: 100,
                        support: 9,
                    });
                    let mut params = TestParams::default();
                    params.0.insert("ClampEnable", "0".into());
                    params.0.insert(
                        "HiPassGuide",
                        if case == "monitor" { "1" } else { "2" }.into(),
                    );
                    let para = px.then_some(crate::carrot_cruise::ParallaxAction {
                        mode: 2,
                        section: 0,
                        curvature: sign * 0.006,
                        acceleration: 0.,
                        should_stop: false,
                    });
                    for (brand, fingerprint, flags) in [
                        ("hyundai", "KIA_EV4", 0),
                        ("hyundai", "KIA_EV6", 0),
                        ("volkswagen", "VOLKSWAGEN_ID4", 16),
                        ("other", "UNLISTED", 0),
                    ] {
                        let mut h = Harness::new(fingerprint, brand, flags);
                        h.step_with_parallax(&s, &mut params, case != "inactive", para);
                        let raw = sign * if px { 0.006 } else { 0.005 };
                        let expected = match case {
                            "inactive" => 0.,
                            "assist" => raw * 0.92,
                            _ => raw,
                        };
                        assert!(
                            (h.target - expected).abs() < 1e-10,
                            "{case} {px} {fingerprint}: {} != {expected}",
                            h.target
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn turn_guide_reduces_only_the_selected_request_across_brands() {
        for px in [false, true] {
            for case in [
                "assist",
                "monitor",
                "driver",
                "old_car",
                "old_frame",
                "override",
                "no_permission",
                "gear",
                "can",
                "direction",
                "change",
                "no_model",
                "fast",
            ] {
                let mut s = Inputs::default();
                s.now = 10.;
                s.model_checks = case != "no_model";
                s.startup.services.boundary.checks = true;
                s.times.car = if case == "old_car" {
                    9_850_000_000
                } else {
                    9_950_000_000
                };
                s.model.eof_ns = if case == "old_frame" {
                    9_850_000_000
                } else {
                    9_940_000_000
                };
                s.car.can_valid = case != "can";
                s.car.drive = case != "gear";
                s.car.steer_angle = 80.;
                s.car.steering_pressed = case == "driver";
                s.car.speed = if case == "fast" { 9. } else { 5. };
                s.car.blinker = true;
                s.car.turn_guide_clear = case != "no_permission";
                s.car.brake = case == "override";
                s.model.desired_curvature = -0.05;
                s.model.turn_sign = if case == "direction" { 1 } else { -1 };
                s.model.lane_change = case == "change";
                s.model.maneuver = true;
                s.model.turn_guide = Some(crate::inputs::TurnGuide {
                    curvature: -1.92 / (64. + 0.96 * 0.96),
                    support: 10,
                });
                let mut params = TestParams::default();
                params.0.insert("ClampEnable", "0".into());
                params.0.insert(
                    "WideTurnGuide",
                    if case == "monitor" {
                        "1".into()
                    } else {
                        "2".into()
                    },
                );
                let para = px.then_some(crate::carrot_cruise::ParallaxAction {
                    mode: 2,
                    section: 0,
                    curvature: -0.06,
                    acceleration: 0.,
                    should_stop: false,
                });
                for (brand, fingerprint, flags) in [
                    ("hyundai", "KIA_EV4", 0),
                    ("hyundai", "KIA_EV6", 0),
                    ("hyundai", "GENESIS_GV80", 0),
                    ("toyota", "TOYOTA_PRIUS", 0),
                    ("tesla", "TESLA_MODEL_Y", 0),
                    ("volkswagen", "VOLKSWAGEN_ID4", 16),
                    ("other", "UNLISTED", 0),
                ] {
                    let mut h = Harness::new(fingerprint, brand, flags);
                    h.step_with_parallax(&s, &mut params, true, para);
                    let raw = if px { -0.06 } else { -0.05 };
                    let expected = raw + if case == "assist" { 0.004 } else { 0. };
                    assert!(
                        (h.target - expected).abs() < 1e-10,
                        "{fingerprint} {px} {case}: {} != {expected}",
                        h.target
                    );
                    assert_eq!(s.model.desired_curvature, -0.05);
                }
            }
        }
    }

    #[test]
    fn turn_guide_never_adds_or_reverses_left_steering_and_respects_both_caps() {
        let mut s = Inputs::default();
        s.now = 10.;
        s.times.car = 9_950_000_000;
        s.model.eof_ns = 9_940_000_000;
        s.startup.services.boundary.checks = true;
        s.car.can_valid = true;
        s.car.drive = true;
        s.car.steer_angle = 80.;
        s.car.turn_guide_clear = true;
        s.model.turn_sign = -1;
        let mut params = TestParams::default();
        params.0.insert("WideTurnGuide", "2".into());
        for speed in [2.5, 4., 5., 7., 8.3] {
            s.car.speed = speed;
            for raw in [
                -0.074, -0.05, -0.035, -0.031, -0.014, -0.006, 0., 0.008, 0.045,
            ] {
                for support in [3, 4, 5, 9, 255] {
                    s.model.turn_guide = Some(crate::inputs::TurnGuide {
                        curvature: -1.92 / (64. + 0.96 * 0.96),
                        support,
                    });
                    let result = crate::turn_guide::target(&s, raw, &mut params);
                    if raw >= -0.032 || support < 4 {
                        assert_eq!(result, raw);
                    } else {
                        assert!(raw < result && result <= raw * 0.9 + 1e-9);
                        assert!(
                            result - raw <= 0.0040001 && (result - raw) * speed * speed <= 0.120001
                        );
                        if support == 4 && raw == -0.05 && speed == 5. {
                            assert!((result - raw - 0.004 / 6.).abs() < 1e-10);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn parallax_mode2_overrides_curvature_without_smoothing_and_keeps_clip_limits() {
        let mut h = Harness::new("KIA_EV4", "hyundai", 0);
        let mut params = TestParams::default();
        params.0.insert("LatAccelMaxLow", "20".into()); // 2.0 m/s^2 cap
        params.0.insert("LanelessCentering", "100".into());

        let mut s = Inputs::default();
        s.model_checks = true;
        s.car.can_valid = true;
        s.car.drive = true;
        s.car.speed = 15.;
        s.model.desired_curvature = 0.001;
        s.model.path_x = vec![0., 30.];
        s.model.path_y = vec![0.; 2];
        s.model.lane_x = s.model.path_x.clone();
        s.model.left_y = vec![-1.; 2];
        s.model.left_prob = 0.6;
        s.now = 10.0;
        h.step(&s, &mut params, true);

        // Mode 1 leaves the normal laneless path and clamp intact.
        s.now = 10.10;
        s.model.desired_curvature = 0.002;
        let mode1 = crate::carrot_cruise::ParallaxAction {
            section: 0,
            mode: 1,
            acceleration: -0.5,
            curvature: 0.005,
            should_stop: false,
        };
        h.step_with_parallax(&s, &mut params, true, Some(mode1));
        assert!(h.target > 0.002, "mode 1 keeps clamp correction");

        // Mode 2 switches directly to parallax curvature without smoothing, clears
        // cycle_clamp, and still passes through clip_curvature_with_limits.
        s.now = 10.11;
        let mode2 = crate::carrot_cruise::ParallaxAction {
            section: 0,
            mode: 2,
            acceleration: -0.5,
            curvature: 0.05,
            should_stop: false,
        };
        h.desired = 0.02;
        let (desired, limited) = h.step_with_parallax(&s, &mut params, true, Some(mode2));
        let cap = 2.0 / (15. * 15.);
        assert_eq!(h.target, 0.05);
        assert!(limited && (desired - cap).abs() < 1e-12);
        assert_eq!(h.ev4_path.cycle_clamp, None);

        // Small Mode 2 curvature below limits is applied directly with no laneless smoothing.
        h.desired = 0.002;
        let mode2_small = crate::carrot_cruise::ParallaxAction {
            section: 0,
            mode: 2,
            acceleration: -0.5,
            curvature: 0.0021,
            should_stop: false,
        };
        let (desired_small, limited_small) =
            h.step_with_parallax(&s, &mut params, true, Some(mode2_small));
        assert!(!limited_small);
        assert_eq!(h.target, 0.0021);
        assert!((desired_small - 0.0021).abs() < 1e-12);
    }
}
