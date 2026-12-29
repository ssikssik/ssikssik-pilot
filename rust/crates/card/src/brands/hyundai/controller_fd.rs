use super::{
    canfd_acc::{self, AccInput, SccState},
    canfd_buttons::{self, ForwardInput},
    canfd_cluster::{self, ClusterInput, ClusterMessages},
    canfd_maintenance,
    canfd_steering::{self, SteeringInput, SteeringMessages},
    cluster_extras,
    controller::Controller,
    controller_control::Command,
    controller_hud,
    controller_model::Model,
    flags as f, lead,
    state::State,
    wire::Values,
    Error,
};
use openpilot_can::Frame;
use openpilot_cereal::{
    car_capnp::{car_control, car_state},
    log_capnp::{model_data_v2, radar_state},
};
use std::collections::BTreeMap;

pub fn messages(
    c: &mut Controller,
    input: (
        car_control::Reader<'_>,
        &State,
        Option<model_data_v2::Reader<'_>>,
        Option<radar_state::Reader<'_>>,
        u64,
    ),
    context: (&Command, &Model, &BTreeMap<&str, Values>, bool, Option<bool>),
) -> Result<Vec<Frame>, Error> {
    let (cc, state, raw_model, raw_radar, now_ns) = input;
    let (command, model, captures, spas_owns_steering, panda_controls_allowed) = context;
    let config = &state.config;
    let camera = config.flags & f::CAMERA_SCC != 0;
    let hda2 = config.flags & f::HDA2 != 0;
    let extras = {
        let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
        let set_kph = f64::from(cs.get_v_cruise_cluster());
        let button = !cs.get_button_events()?.is_empty();
        c.cluster
            .extras
            .observe(c.frame, set_kph, cc.get_enabled(), button);
        cluster_extras::ExtrasInput {
            display: c.ccnc_keys.0,
            probe: cluster_extras::Probe::from_debug(c.settings.debug),
            nav: model.nav,
            v_ego_kph: f64::from(cs.get_v_ego_cluster()) * 3.6,
            set_kph,
            cruise: cc.get_enabled(),
            fcw: cc.get_hud_control()?.get_visual_alert()?
                == car_control::h_u_d_control::VisualAlert::Fcw,
            lane_y: model.lane_pair,
            lane_probs: model.lane_probs,
            lane_change: matches!(model.desire, 3 | 4),
            second_lead: cluster_extras::second_lead(&model.leads, (&model.x, &model.y))?,
        }
    };
    let steering = SteeringInput {
        bus: config.bus,
        flags: config.flags,
        frame: c.frame,
        enabled: cc.get_enabled(),
        lat_active: command.request,
        cc_lat_active: cc.get_lat_active() && !spas_owns_steering,
        longitudinal: config.longitudinal,
        torque: command.torque,
        angle: command.angle,
        max_torque: command.authority,
        angle_control: config.flags & f::ANGLE_CONTROL != 0,
    };
    let mut result = if camera {
        canfd_steering::camera_steering(
            &mut c.writer,
            &steering,
            &SteeringMessages {
                mdps: captures.get("mdps").cloned(),
                touch: captures.get("steer_touch_2af").cloned(),
                lfa: captures.get("lfa").cloned(),
                lfa_alt: captures.get("lfa_alt").cloned(),
                adrv_161: captures.get("adrv_0x161").cloned(),
            },
        )?
    } else {
        canfd_steering::steering(&mut c.writer, &steering)?
    };
    if c.frame.is_multiple_of(5) && hda2 && !camera {
        result.extend(canfd_maintenance::suppress_lfa(
            &mut c.writer,
            config.bus,
            (captures.get("cam_0x362"), captures.get("cam_0x2a4")),
        )?);
    }
    if c.frame.is_multiple_of(5) && (!hda2 || config.longitudinal || camera) {
        result.extend(canfd_cluster::lfa_cluster(
            &mut c.writer,
            config.bus,
            captures.get("lfahda_cluster"),
            [cc.get_long_active(), cc.get_lat_active()],
            &canfd_cluster::LfaClusterAlert {
                dm_alert: if captures.get("adrv_0x161").is_none()
                    || (camera && !config.longitudinal)
                {
                    cc.get_hud_control()?.get_driver_monitoring_alert()
                } else {
                    0
                },
                suppress: camera
                    && matches!(
                        config.candidate.as_str(),
                        "GENESIS_GV70_1ST_GEN" | "KIA_SORENTO_HEV_4TH_GEN"
                    ),
                lfa: captures.get("lfa"),
                mdps: captures.get("mdps"),
                scc: captures.get("scc_control"),
                auto_set: c.cluster.extras.auto_set(&extras, state.metric),
            },
        )?);
        if !camera {
            result.extend(canfd_cluster::lfa_icon(
                &mut c.writer,
                config.bus,
                captures.get("adrv_0x161"),
                [
                    cc.get_lat_active(),
                    state
                        .out
                        .get_root_as_reader::<car_state::Reader<'_>>()?
                        .get_lat_enabled(),
                ],
                cc.get_hud_control()?.get_driver_monitoring_alert(),
            )?);
        }
    }
    if hda2 && config.flags & f::ENABLE_BLINKERS != 0 {
        result.extend(canfd_maintenance::spas_with_template(
            &mut c.writer,
            config.bus,
            [cc.get_left_blinker(), cc.get_right_blinker()],
            state.spas2.as_ref(),
        )?);
    } else if !c.kick_configured && c.aprk.should_run(config.flags) {
        let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
        result.extend(c.aprk.update(
            &mut c.writer,
            super::aprk_blinkers::UpdateContext {
                frame: c.frame,
                candidate: &config.candidate,
                flags: config.flags,
                bus: config.bus,
                steer_threshold: c.settings.limits.threshold,
                angle_max: 175.0,
                rx: &state.aprk_rx,
                has_adrv_1ea: captures.contains_key("adrv_0x1ea"),
                spas2_template: state.spas2.as_ref(),
                cc,
                cs,
                model: raw_model,
                kick_output_ready: false,
                panda_controls_allowed,
            },
        )?);
    }
    if let Some(frame) = c.reverse_bvm.update(
        &state.bvm_stock,
        c.settings.reverse_side,
        config.bus.ecan,
        state.out.get_root_as_reader::<car_state::Reader<'_>>()?,
        now_ns,
    )? {
        result.push(frame);
    }
    if matches!(c.settings.camera, 2 | 3) {
        c.buttons.toggle(cc, state)?;
    }
    if config.longitudinal {
        let lateral = c.lateral.update(&model.leads, (&model.x, &model.y))?;
        c.jerk((cc, state), command)?;
        if c.frame.is_multiple_of(100) {
            c.lane_check = super::parameters::setting_int(&state.settings, "LaneLineCheck")?;
            c.ccnc_keys = (
                super::parameters::setting_int(&state.settings, "CcncClusterDisplay")? > 0,
                super::parameters::setting_int(&state.settings, "CcncTrafficBackground")? > 0,
            );
            c.front_radar_side = u8::try_from(
                super::parameters::setting_int(&state.settings, "CcncFrontRadarSide")?.clamp(0, 2),
            )
            .map_err(|_| Error::Numeric)?;
        }
        let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
        let blink_hold = if c.frame.is_multiple_of(5) && captures.get("adrv_0x1ea").is_some() {
            // The lane-change lamp hold is not started or kept while the
            // cruise CANCEL latch is set; an explicit lever request still is.
            let hold_desire = if cs.get_cruise_cancel_state() {
                0
            } else {
                model.desire
            };
            let hold = c
                .blink_hold
                .update(hold_desire, model.lane_pair, model.blinker_hold);
            // An external physical hold wins (hyundaicanfd.py `external_hold`).
            match c.external_hold {
                1 => 0,
                2 => 3,
                3 => 4,
                _ => hold,
            }
        } else {
            0
        };
        let lane_change_double = raw_model
            .and_then(|m| m.get_meta().ok())
            .is_some_and(|meta| meta.get_lane_change_double());
        let hazard_mode = if c.frame.is_multiple_of(5) && captures.contains_key("adrv_0x1ea") {
            super::parameters::setting_int(&state.settings, "CanfdHazardTest")?
        } else {
            0
        };
        let latest = state
            .inputs
            .pt
            .last_update
            .max(state.inputs.cam.last_update);
        let hud_1ea_fresh = state.inputs.message_fresh(
            super::parser_inputs::Channel::Cam,
            "ADRV_0x1ea",
            32,
            latest,
            250_000_000,
        );
        let camera_hud_fresh = hud_1ea_fresh
            && state.inputs.message_fresh(
                super::parser_inputs::Channel::Cam,
                "SCC_CONTROL",
                32,
                latest,
                150_000_000,
            )
            && state.inputs.message_fresh(
                super::parser_inputs::Channel::Cam,
                "LFAHDA_CLUSTER",
                16,
                latest,
                250_000_000,
            )
            && state.inputs.message_fresh(
                super::parser_inputs::Channel::Cam,
                "CCNC_0x162",
                32,
                latest,
                250_000_000,
            )
            && state.inputs.message_fresh(
                super::parser_inputs::Channel::Pt,
                "CRUISE_BUTTONS_ALT2",
                16,
                latest,
                150_000_000,
            );
        let ev4_side_display = config.candidate == "KIA_EV4";
        let ev4_rear_display = if ev4_side_display {
            state.rear_objects.display_targets(latest)
        } else {
            [None, None]
        };
        let cluster = ClusterInput {
            bus: config.bus,
            flags: config.flags,
            hud: controller_hud::input(
                (cc, state, model),
                (&c.settings, command, c.frame, c.lane_check, c.ccnc_keys),
            )?,
            main_mode: state.main_mode,
            acc_mode: state.acc_mode,
            speed: f64::from(cs.get_v_ego()),
            stopping: command.stopping,
            interlock: cs.get_brake_hold_active() || cs.get_parking_brake(),
            button_name: config.button_message(),
            lane_changing: blink_hold,
            scc_main_ready: cs.get_can_valid()
                && cs.get_gear_shifter()? == car_state::GearShifter::Drive
                && !cs.get_brake_pressed(),
            can_timeout: cs.get_can_timeout(),
            motorway: cs.get_navi_motorway(),
            gas_pressed: cs.get_gas_pressed() || cc.get_cruise_control()?.get_override(),
            regen_braking: cs.get_regen_braking(),
            paddle_hold: state.paddle_hold > 0,
            model_present: raw_model.is_some(),
            hud_1ea_fresh,
            camera_hud_fresh,
            now_ns: (now_ns > 0).then_some(now_ns),
            can_now_ns: Some(latest),
            corner_radar: c.settings.corner,
            debug: c.settings.debug,
            leads: &model.leads,
            path: (&model.x, &model.y),
            hud_lateral: Some(lateral),
            lane_warnings: [command.lane_warning[0] != 0., command.lane_warning[1] != 0.],
            set_kph: f64::from(cs.get_v_cruise_cluster()),
            v_ego_cluster: f64::from(cs.get_v_ego_cluster()),
            metric: state.metric,
            front_radar_side: c.front_radar_side,
            side_leads: model.sides,
            extras: &extras,
            tunnel: cs.get_navi_tunnel(),
            lane_change_double,
            hazard_mode,
            ev4_side_display,
            ev4_rear_display,
        };
        let source = ClusterMessages {
            lfahda: captures.get("lfahda_cluster"),
            adrv161: captures.get("adrv_0x161"),
            adrv200: captures.get("adrv_0x200"),
            adrv1ea: captures.get("adrv_0x1ea"),
            ccnc162: captures.get("ccnc_0x162"),
            buttons: captures.get("cruise_buttons_msg"),
            buttons_alt2: captures.get("cruise_buttons_alt2"),
            scc: captures.get("scc_control"),
        };
        result.extend(canfd_cluster::messages(
            &mut c.writer,
            &mut c.cluster,
            &cluster,
            &source,
        )?);
        result.extend(if hda2 {
            canfd_maintenance::adrv(&mut c.writer, (config.bus, config.flags, c.frame))?
        } else {
            canfd_maintenance::fca_warning(&mut c.writer, (config.bus, config.flags, c.frame))?
        });
        if camera && config.candidate == "KIA_EV4" {
            c.ev4_pedals.observe(
                f64::from(cs.get_v_ego()),
                cs.get_can_valid() && !cs.get_can_timeout(),
                cs.get_gas_pressed(),
                cs.get_brake_pressed(),
            );
        }
        if c.frame.is_multiple_of(2) {
            if let Some(stopping) = &mut c.stopping {
                stopping.ev4_motion = state.ev4_stop_motion;
            }
            if camera {
                if let Some(restart) = &mut c.ev4_lead_restart {
                    if c.jerk.carrot_cruise != 0 || state.stock_adopt.pending {
                        restart.reset();
                    } else {
                        c.jerk.jerk_u = restart.upper_limit(
                            super::ev4_lead_restart::RestartInput {
                                cs,
                                cc,
                                radar: raw_radar,
                                plan: state.ev4_departure_plan,
                                motion: state.ev4_stop_motion,
                                soft_hold: state.soft_hold,
                                paddle: state.paddle,
                                paddle_hold: state.paddle_hold,
                                has_scc_control: captures.contains_key("scc_control"),
                                scc_hold: state.scc_hold,
                                now_ns,
                                previous: c.value_last,
                                upper: c.jerk.jerk_u,
                            },
                        )?;
                    }
                }
            }
            let wheel = cs.get_wheel_speeds()?;
            let cruise = cs.get_cruise_state()?;
            let scc = SccState {
                original: captures.get("scc_control"),
                alt2_buttons: captures.get("cruise_buttons_alt2"),
                cruise_cancelled: cs.get_cruise_cancel_state(),
                wheels: [
                    wheel.get_fl(),
                    wheel.get_fr(),
                    wheel.get_rl(),
                    wheel.get_rr(),
                ]
                .map(f64::from),
                v_ego: f64::from(cs.get_v_ego()),
                v_ego_raw: f64::from(cs.get_v_ego_raw()),
                a_ego: f64::from(cs.get_a_ego()),
                brake: cs.get_brake_pressed(),
                gas: cs.get_gas_pressed(),
                regen_braking: cs.get_regen_braking(),
                brake_hold: cs.get_brake_hold_active(),
                parking_brake: cs.get_parking_brake(),
                can_valid: cs.get_can_valid(),
                can_timeout: cs.get_can_timeout(),
                drive: cs.get_gear_shifter()? == car_state::GearShifter::Drive,
                available: cruise.get_available(),
                standstill: cs.get_standstill(),
                paddle: if state.paddle_hold > 0 {
                    state.paddle.max(1)
                } else {
                    state.paddle
                },
                soft_hold: state.soft_hold != 0,
                scc_hold: state.scc_hold,
            };
            let i = AccInput {
                bus: config.bus.ecan,
                enabled: cc.get_enabled(),
                accel_last: c.accel_last,
                value_last: c.value_last,
                accel: command.accel,
                stopping: command.stopping,
                gas_override: cc.get_cruise_control()?.get_override(),
                set_speed: command.speed,
                gap: f64::from(cc.get_hud_control()?.get_lead_distance_bars()),
                jerk_u: c.jerk.jerk_u,
                jerk_l: c.jerk.jerk_l,
                carrot_cruise: c.jerk.carrot_cruise,
                carrot_accel: c.jerk.carrot_accel,
                lead: lead::scc_fields(&model.leads, (&model.x, &model.y), Some(lateral))?,
                signal_stop_object: cc.get_hud_control()?.get_signal_stop_object(),
                has_lead: model.leads.iter().any(|lead| lead.status),
                ev4_alt2: c.ev4_safety.alt2,
                ev4_keep_on_gas: c.ev4_safety.keep_on_gas,
            };
            if camera {
                // Restart hand-over (stock_adopt): send nothing, so panda
                // keeps forwarding the camera's cruising SCC until we engage.
                if !state.stock_adopt.pending {
                    let (frame, value) = canfd_acc::camera_acc(
                        &mut c.writer,
                        &scc,
                        c.stopping.as_mut(),
                        &i,
                        &mut c.ev4_pedals,
                    )?;
                    c.value_last = value;
                    if let Some(frame) = frame {
                        result.push(frame);
                    }
                }
                result.extend(canfd_maintenance::tcs(
                    &mut c.writer,
                    config.bus,
                    captures.get("tcs"),
                )?);
            } else {
                let (frame, value) = canfd_acc::acc(&mut c.writer, &scc, c.stopping.as_mut(), &i)?;
                c.value_last = value;
                result.push(frame);
                c.accel_last = command.accel;
            }
        }
    } else if c.settings.camera == 3 {
        let button = c.buttons.spam((cc, state), &c.settings, c.frame)?;
        result.extend(canfd_buttons::forward(
            &mut c.writer,
            ForwardInput {
                bus: config.bus,
                frame: c.frame,
                message: config.button_message(),
                button: f64::from(button),
                main_trigger: c.buttons.main_trigger,
                lfa_trigger: c.buttons.lfa_trigger,
            },
            captures.get("cruise_buttons_msg"),
        )?);
    } else {
        result.extend(c.buttons.messages(
            &mut c.writer,
            (cc, state),
            (&c.settings, c.frame, captures),
        )?);
    }
    Ok(result)
}
