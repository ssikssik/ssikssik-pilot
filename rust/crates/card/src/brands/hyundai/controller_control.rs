use super::{
    authority::{handover_policy, AngleAuthority, AuthorityInput},
    controller_settings::Settings,
    flags as f,
    limits::{self, AngleInput},
    state::State,
    Error,
};
use num_traits::ToPrimitive;
use openpilot_cereal::car_capnp::car_control;

pub struct Command {
    pub torque: f64,
    pub request: bool,
    pub angle: f64,
    pub authority: f64,
    pub accel: f64,
    pub stopping: bool,
    pub speed: f64,
    pub sys_state: f64,
    pub lane_warning: [f64; 2],
}

#[derive(Default)]
pub struct Steering {
    pub torque: f64,
    pub angle: f64,
    count: i32,
    pass_recovery: super::pass_recovery::Recovery,
    smoother: super::shudder::Smoother,
    damper: super::shudder::Damper,
    pub authority: AngleAuthority,
    active_carrot: i16,
    haptic_end: i64,
    pub blink: bool,
    pub handover: super::steering_handover::SteeringHandover,
    pub model_clock: super::steering_handover::ModelFreshness,
    pub logs: Vec<crate::core::VehicleLog>,
}

impl Steering {
    pub fn update(
        &mut self,
        input: (
            car_control::Reader<'_>,
            &State,
            &super::controller_model::Model,
            u64,
        ),
        settings: &Settings,
        frame: u32,
    ) -> Result<Command, Error> {
        let (cc, state, model, now_ns) = input;
        let y_std = model.y_std;
        let cs = state
            .out
            .get_root_as_reader::<openpilot_cereal::car_capnp::car_state::Reader<'_>>()?;
        let actuators = cc.get_actuators()?;
        let hud = cc.get_hud_control()?;
        let lat = cc.get_lat_active();
        let requested_torque = f64::from(actuators.get_torque()) * settings.limits.max;
        if !requested_torque.is_finite() {
            return Err(Error::Numeric);
        }
        let torque = if lat {
            settings.limits.driver_limit(
                requested_torque.round_ties_even(),
                self.torque,
                f64::from(cs.get_steering_torque()),
            )
        } else {
            0.
        };
        let request = limits::fault_avoidance(
            f64::from(cs.get_steering_angle_deg()).abs() >= 85.,
            lat,
            &mut self.count,
            settings.max_angle_frames,
        );
        let request = if state.config.flags & f::ANGLE_CONTROL != 0 {
            lat
        } else {
            request
        };
        let ev4 = state.config.candidate == "KIA_EV4";
        let profile = openpilot_drive_profiles::drive_profile(&state.config.candidate);
        let mitigate = profile.hyundai_angle_damping
            && lat
            && settings.ev4_shudder
            && state.config.flags & f::ANGLE_CONTROL != 0;
        let speed = f64::from(cs.get_v_ego_raw());
        let desired = f64::from(actuators.get_steering_angle_deg());
        let desired = if profile.hyundai_angle_damping {
            self.smoother.update_profile(
                desired,
                speed,
                mitigate,
                ev4 && state.config.ext_flags & f::ext::EV4_GT != 0,
            )?
        } else {
            desired
        };
        let (desired, pass_cap) = self.pass_recovery.update(
            now_ns,
            profile.hyundai_pass_recovery && lat,
            model.pass_phase,
            f64::from(cs.get_steering_angle_deg()),
            if cs.get_steering_pressed() {
                f64::from(cs.get_steering_torque())
            } else {
                0.
            },
            desired,
        );
        let angle = limits::angle_limit(AngleInput {
            ev4,
            desired,
            previous: self.angle,
            speed: f64::from(cs.get_v_ego_raw()),
            measured: f64::from(cs.get_steering_angle_deg()),
            active: lat,
            wheelbase: state.config.wheelbase,
            ratio: state.config.steer_ratio,
            max_angle: 175.,
            y_std,
        })?;
        let healthy = self.model_clock.update(model.frame_id, y_std, now_ns)
            && cs.get_can_valid()
            && !cs.get_steer_fault_temporary()
            && !cs.get_steer_fault_permanent();
        let measured = f64::from(cs.get_steering_angle_deg());
        let target_error = f64::from(actuators.get_steering_angle_deg()) - measured;
        let command_error = angle - measured;
        let (mode, assist_request) = handover_policy(
            profile.hyundai_steering_release_only,
            target_error,
            command_error,
        );
        let mut authority = self.authority.update(AuthorityInput {
            active: lat,
            pressed: cs.get_steering_pressed(),
            torque: f64::from(cs.get_steering_torque()),
            threshold: settings.limits.threshold,
            y_std,
            request: if healthy && state.config.flags & f::ANGLE_CONTROL != 0 {
                assist_request
            } else {
                0.
            },
        })?;
        if state.config.flags & f::ANGLE_CONTROL != 0 {
            let previous = self.handover.state;
            authority = self.handover.update(super::steering_handover::Input {
                mode,
                now: now_ns.to_f64().ok_or(Error::Numeric)? * 1e-9,
                baseline: authority,
                minimum: 25.,
                maximum: 250.,
                driver: f64::from(cs.get_steering_torque()),
                threshold: settings.limits.threshold,
                pressed: cs.get_steering_pressed(),
                assisting: self.authority.bypasses_handover(),
                target_error,
                command_error,
                speed: f64::from(cs.get_v_ego_raw()),
                wheelbase: state.config.wheelbase,
                steer_ratio: state.config.steer_ratio,
                active: lat,
                valid: healthy,
            });
            if self.authority.bypasses_handover() {
                self.authority.max_torque = authority;
            }
            if should_log_handover(previous, self.handover.state, frame) {
                self.logs.push(crate::core::VehicleLog {
                    level: crate::query::DiagnosticLevel::Info,
                    message: format!("SteeringHandover mode={mode} state={} effort={:.3} error={:.3} legacy={:.1} cap={:.1}",
                        self.handover.state.as_str(), self.handover.effort.unwrap_or(0.),
                        self.handover.error, self.authority.max_torque, authority),
                });
            }
        }
        if profile.hyundai_angle_damping {
            let cap = self.damper.update(
                f64::from(cs.get_steering_torque()),
                speed,
                mitigate && !cs.get_steering_pressed(),
            )?;
            // A mitigation cap must never restore authority lost during handover.
            authority = authority.min(cap);
        }
        if profile.hyundai_pass_recovery {
            authority = authority.min(pass_cap);
        }
        self.torque = torque;
        self.angle = angle;
        let lanes = [hud.get_left_lane_visible(), hud.get_right_lane_visible()];
        let sys_state = if lanes == [true, true] {
            if cc.get_enabled() {
                3.
            } else {
                4.
            }
        } else if lanes[0] {
            5.
        } else if lanes[1] {
            6.
        } else {
            1.
        };
        let depart = if matches!(
            state.config.candidate.as_str(),
            "GENESIS_G90" | "GENESIS_G80"
        ) {
            1.
        } else {
            2.
        };
        let mut lane_warning = [
            if hud.get_left_lane_depart() {
                depart
            } else {
                0.
            },
            if hud.get_right_lane_depart() {
                depart
            } else {
                0.
            },
        ];
        let active = hud.get_active_carrot() == 3 && self.active_carrot != 3;
        self.active_carrot = hud.get_active_carrot();
        let frame64 = i64::from(frame);
        if active && self.haptic_end < 0 {
            self.haptic_end = frame64 + 800;
        } else if !active {
            self.haptic_end = -1;
        }
        if (0..800).contains(&(self.haptic_end - frame64)) && settings.haptic > 0 {
            let time = (frame64 - (self.haptic_end - 800))
                .to_f64()
                .ok_or(Error::Numeric)?
                * 0.01;
            if [(0., 0.5), (1., 1.5), (5., 5.5), (6., 6.5), (7.5, 8.)]
                .iter()
                .any(|(start, end)| *start <= time && time < *end)
            {
                lane_warning = [f64::from(settings.haptic); 2];
            }
        }
        if frame64 >= self.haptic_end {
            self.haptic_end = -1;
        }
        if frame.is_multiple_of(100) {
            self.blink = true;
        } else if frame % 100 == 50 {
            self.blink = false;
        }
        Ok(Command {
            torque,
            request,
            angle,
            authority,
            accel: limits::controller_acceleration(
                f64::from(actuators.get_accel()),
                state.config.flags,
            ),
            stopping: actuators.get_long_control_state()?
                == car_control::actuators::LongControlState::Stopping,
            speed: f64::from(hud.get_set_speed()) * if state.metric { 3.6 } else { 1. / 0.44704 },
            sys_state,
            lane_warning,
        })
    }
}

fn should_log_handover(
    previous: super::steering_handover::State,
    current: super::steering_handover::State,
    frame: u32,
) -> bool {
    previous != current
        || (current != super::steering_handover::State::Waiting && frame.is_multiple_of(100))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::{bus::CanBus, config::CarConfig, limits::TorqueLimits, state::CanSetup};
    use capnp::message::Builder;
    use openpilot_cereal::car_capnp::car_control::h_u_d_control::VisualAlert;
    use openpilot_params::Params;
    use std::path::Path;

    #[test]
    fn lkas_sys_state_ignores_visual_alert_warning_matching_python() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_kia_generic.dbc");
        let cfg = CarConfig {
            candidate: "HYUNDAI_SONATA".into(),
            flags: 0,
            ext_flags: 0,
            bsm: false,
            longitudinal: false,
            pcm: true,
            wheel_speed_factor: 1.,
            wheelbase: 2.84,
            steer_ratio: 13.27,
            bus: CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            kick: false,
            kick_no_lever: false,
            kick_alt_stalk: false,
            kick_no_stock: false,
            classic_cgw: false,
        };
        let state = State::new(
            cfg,
            params,
            CanSetup {
                path: &path,
                fingerprints: &[],
                now_ns: 0,
            },
        )
        .unwrap();
        let settings = Settings::new(TorqueLimits::new("HYUNDAI_SONATA", 0), &state.settings).unwrap();
        let mut steering = Steering::default();
        let model = super::super::controller_model::Model::default();

        // SteerRequired with no lanes visible -> sys_state must be 1 (not 3).
        let mut cc_no_lanes = Builder::new_default();
        {
            let mut cc = cc_no_lanes.init_root::<car_control::Builder>();
            cc.set_enabled(false);
            let mut hud = cc.init_hud_control();
            hud.set_visual_alert(VisualAlert::SteerRequired);
        }
        let cmd = steering
            .update(
                (cc_no_lanes.get_root_as_reader().unwrap(), &state, &model, 0),
                &settings,
                10,
            )
            .unwrap();
        assert_eq!(cmd.sys_state, 1.);

        // SteerRequired with both lanes visible while disengaged -> sys_state must be 4 (not 3).
        let mut cc_both = Builder::new_default();
        {
            let mut cc = cc_both.init_root::<car_control::Builder>();
            cc.set_enabled(false);
            let mut hud = cc.init_hud_control();
            hud.set_visual_alert(VisualAlert::SteerRequired);
            hud.set_left_lane_visible(true);
            hud.set_right_lane_visible(true);
        }
        let cmd = steering
            .update(
                (cc_both.get_root_as_reader().unwrap(), &state, &model, 0),
                &settings,
                11,
            )
            .unwrap();
        assert_eq!(cmd.sys_state, 4.);
    }

    #[test]
    fn steering_handover_skips_idle_waiting_periodic_logs_and_keeps_transitions_and_active_1hz() {
        use super::super::steering_handover::State as H;
        // Idle waiting must never emit periodic 1 Hz Info spam.
        assert!(!should_log_handover(H::Waiting, H::Waiting, 0));
        assert!(!should_log_handover(H::Waiting, H::Waiting, 100));
        assert!(!should_log_handover(H::Waiting, H::Waiting, 200));
        assert!(!should_log_handover(H::Waiting, H::Waiting, 42));
        // Any transition into or out of waiting is always emitted.
        assert!(should_log_handover(H::Waiting, H::Capture, 17));
        assert!(should_log_handover(H::Recover, H::Waiting, 17));
        assert!(should_log_handover(H::Returning, H::Waiting, 100));
        assert!(should_log_handover(H::Capture, H::Offering, 33));
        // Active non-waiting states emit at 1 Hz (frame % 100 == 0), not intermediate frames.
        for active in [
            H::Blocked,
            H::Capture,
            H::Recover,
            H::Offering,
            H::Withdrawing,
            H::Returning,
        ] {
            assert!(should_log_handover(active, active, 0));
            assert!(should_log_handover(active, active, 100));
            assert!(!should_log_handover(active, active, 50));
        }
    }
}
