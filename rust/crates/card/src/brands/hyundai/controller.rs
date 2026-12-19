use super::{
    controller_buttons::Buttons,
    controller_control::Steering,
    controller_model::Model,
    controller_settings::Settings,
    flags as f,
    jerk::{CruiseInput, HyundaiJerk, JerkInput},
    lead::LeadLateralFilter,
    limits::TorqueLimits,
    state::State,
    state_fields::float32,
    stopping::CanfdStopping,
    wire::{CanWriter, Values},
    Error,
};
use crate::core::{ApplyInput, ApplyOutput};
use capnp::message::Builder;
use openpilot_can::Frame;
use openpilot_cereal::car_capnp::{car_control, car_params, car_state};
use std::collections::BTreeMap;

const EV4_ANGLE_CONT_TIMEOUT_NS: u64 = 100_000_000;
const EV4_MOVING_THRESHOLD_MS: f64 = 0.11;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ev4Safety {
    pub alt2: bool,
    pub always_lateral: bool,
    pub keep_on_gas: bool,
    pub panda_index: usize,
}

impl Ev4Safety {
    pub fn from_params_bytes(bytes: &[u8]) -> Result<Self, Error> {
        let message = capnp::serialize::read_message(
            &mut std::io::Cursor::new(bytes),
            capnp::message::ReaderOptions::new(),
        )?;
        let cp = message.get_root::<car_params::Reader<'_>>()?;
        if cp.get_passive() || cp.get_flags() & f::CANFD == 0 {
            return Ok(Self::default());
        }
        let configs = cp.get_safety_configs()?;
        for (index, cfg) in configs.iter().enumerate() {
            if matches!(
                cfg.get_safety_model(),
                Ok(car_params::SafetyModel::HyundaiCanfd)
            ) && cfg.get_safety_param() & f::safety::CANFD_EV4_ALT2 != 0
            {
                return Ok(Self {
                    alt2: true,
                    always_lateral: cfg.get_safety_param() & f::safety::CANFD_EV4_ALWAYS_LATERAL
                        != 0,
                    keep_on_gas: cp.get_alternative_experience() & 1 != 0,
                    panda_index: index,
                });
            }
        }
        let panda_index = configs
            .iter()
            .position(|cfg| {
                matches!(
                    cfg.get_safety_model(),
                    Ok(car_params::SafetyModel::HyundaiCanfd)
                )
            })
            .unwrap_or(0);
        Ok(Self {
            panda_index,
            ..Self::default()
        })
    }
}

fn panda_controls_allowed(
    subscribers: Option<&openpilot_messaging::state::State>,
    index: usize,
) -> Option<bool> {
    let topic = subscribers?.topic("pandaStates").ok()?;
    if !topic.valid || !topic.alive {
        return None;
    }
    match topic.event().ok()?.which().ok()? {
        openpilot_cereal::log_capnp::event::Which::PandaStates(Ok(list)) => {
            let idx = u32::try_from(index).ok()?;
            (idx < list.len()).then(|| list.get(idx).get_controls_allowed())
        }
        _ => None,
    }
}

fn ev4_vehicle_moving(cs: car_state::Reader<'_>) -> Result<bool, Error> {
    if cs.get_standstill() {
        return Ok(false);
    }
    let wheels = cs.get_wheel_speeds()?;
    let speeds = [
        f64::from(wheels.get_fl()).abs(),
        f64::from(wheels.get_fr()).abs(),
        f64::from(wheels.get_rl()).abs(),
        f64::from(wheels.get_rr()).abs(),
    ];
    if speeds.iter().any(|&w| w > 0.0) {
        Ok(speeds.into_iter().fold(0.0_f64, f64::max) > EV4_MOVING_THRESHOLD_MS)
    } else {
        Ok(f64::from(cs.get_v_ego_raw()).abs() > EV4_MOVING_THRESHOLD_MS)
    }
}

pub struct Controller {
    lane_reader: openpilot_ssikssik::lane_input::LaneReader,
    lane_enabled: bool,
    pub frame: u32,
    pub writer: CanWriter,
    /// carrot `hudControl.physicalBlinkerHold`: 0 none, 1 release, 2 left, 3 right.
    pub external_hold: u8,
    pub settings: Settings,
    pub steering: Steering,
    pub buttons: Buttons,
    pub jerk: HyundaiJerk,
    pub lateral: LeadLateralFilter,
    pub blink_hold: super::blink_hold::BlinkHold,
    /// carrot `create_ccnc_messages` state (PR580: camera sync, CCNC display).
    pub cluster: super::canfd_cluster::ClusterState,
    /// CcncClusterDisplay / CcncTrafficBackground, read every second.
    pub ccnc_keys: (bool, bool),
    /// CcncFrontRadarSide, read every second.
    pub front_radar_side: u8,
    pub stopping: Option<CanfdStopping>,
    pub ev4_lead_restart: Option<super::ev4_lead_restart::Ev4LeadRestart>,
    /// Frame of the last standstill; None until one is seen (no departure boost right after start-up).
    pub standstill_frame: Option<u32>,
    pub accel_last: f64,
    pub value_last: f64,
    pub lkas_active: bool,
    pub lane_check: i32,
    pub steering_template_ready: bool,
    /// True when the carrot-wip KickOutput lease (`safetyParam & 32768`) owns CAN-FD SPAS.
    pub kick_configured: bool,
    pub aprk: super::aprk_blinkers::AprkBlinkers,
    pub ev4_park_dtc: super::aprk_blinkers::Ev4ParkDtcClear,
    /// Comma Pedal command source on configured cars (carrot `PedalInterceptor`).
    pub pedal: Option<super::pedal::Interceptor>,
    pub ev4_safety: Ev4Safety,
    pub ev4_angle_last_ns: Option<u64>,
    pub ev4_lateral_cancelled: bool,
}

impl Controller {
    pub fn new(state: &State) -> Result<Self, Error> {
        Ok(Self {
            lane_reader: Default::default(),
            lane_enabled: false,
            frame: 0,
            external_hold: 0,
            writer: CanWriter::from_dbc(std::sync::Arc::clone(&state.inputs.pt.dbc)),
            pedal: super::pedal::configured(&state.config.candidate, state.config.flags)
                .zip(state.inputs.pedal.as_ref())
                .map(|(profile, parser)| {
                    super::pedal::Interceptor::new(std::sync::Arc::clone(&parser.dbc), profile)
                }),
            settings: Settings::new(
                TorqueLimits::new(&state.config.candidate, state.config.flags),
                &state.settings,
            )?,
            steering: Steering::default(),
            buttons: Buttons::default(),
            jerk: HyundaiJerk::default(),
            lateral: LeadLateralFilter::default(),
            blink_hold: super::blink_hold::BlinkHold::default(),
            cluster: super::canfd_cluster::ClusterState::default(),
            ccnc_keys: (false, false),
            front_radar_side: 0,
            stopping: if state.config.flags & f::CANFD != 0 && state.config.longitudinal {
                Some(CanfdStopping::default())
            } else {
                None
            },
            ev4_lead_restart: None,
            standstill_frame: None,
            accel_last: 0.,
            value_last: 0.,
            lkas_active: false,
            lane_check: 0,
            steering_template_ready: false,
            kick_configured: false,
            aprk: super::aprk_blinkers::AprkBlinkers::default(),
            ev4_park_dtc: super::aprk_blinkers::Ev4ParkDtcClear::new(
                &state.config.candidate,
                state.config.flags,
            ),
            ev4_safety: Ev4Safety::default(),
            ev4_angle_last_ns: None,
            ev4_lateral_cancelled: false,
        })
    }

    pub fn city_request(&self) -> u64 {
        self.aprk.city_request()
    }

    pub fn blinker_side(&self) -> u8 {
        self.aprk.blinker_side()
    }

    pub fn remote_blinker(&self) -> u8 {
        self.aprk.remote_blinker()
    }

    pub fn set_remote_blinker(&mut self, value: u8) {
        self.aprk.set_remote_blinker(value);
    }

    pub fn jerk(
        &mut self,
        input: (car_control::Reader<'_>, &State),
        command: &super::controller_control::Command,
    ) -> Result<(), Error> {
        let (cc, state) = input;
        let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
        let actuator = cc.get_actuators()?;
        let hud = cc.get_hud_control()?;
        self.jerk.make(JerkInput {
            canfd: state.config.flags & f::CANFD != 0,
            state: actuator.get_long_control_state()?,
            accel: command.accel,
            measured_accel: f64::from(cs.get_a_ego()),
            actuator_jerk: f64::from(actuator.get_jerk()),
            brake: cs.get_brake_pressed(),
            gas: cs.get_gas_pressed(),
        })?;
        if cs.get_standstill() {
            self.standstill_frame = Some(self.frame);
        }
        if state.config.flags & f::CANFD != 0
            && self.settings.stop_go_assist >= 2
            && self.settings.stop_go_start_strength > 0
            && command.accel > 0.
            && f64::from(cs.get_v_ego()) < 3.
            && self
                .standstill_frame
                .is_some_and(|frame| f64::from(self.frame.saturating_sub(frame)) * 0.01 < 3.)
        {
            let depart_jerk =
                1.0 + 0.4 * f64::from(self.settings.stop_go_start_strength.clamp(1, 10));
            self.jerk.jerk_u = self.jerk.jerk_u.max(depart_jerk);
        }
        self.jerk.check_cruise(CruiseInput {
            decel: super::settings_float::read(&state.settings, "CarrotCruiseDecel")?,
            atc_decel: super::settings_float::read(&state.settings, "CarrotCruiseAtcDecel")?,
            atc_distance: f64::from(hud.get_atc_distance()),
            carrot_cruise: i32::from(cs.get_carrot_cruise()),
            override_active: cc.get_cruise_control()?.get_override(),
            long_active: cc.get_long_active(),
            parallax_active: actuator.get_parallax_active(),
            soft_hold: state.soft_hold != 0,
            stopping: command.stopping,
            speed: f64::from(cs.get_v_ego()),
            target_accel: f64::from(actuator.get_a_target()),
            accel: command.accel,
            measured_accel: f64::from(cs.get_a_ego()),
        });
        Ok(())
    }

    pub(crate) fn ev4_angle_allowed(
        &mut self,
        cc: car_control::Reader<'_>,
        cs: car_state::Reader<'_>,
        panda_allowed: Option<bool>,
        now_ns: u64,
    ) -> Result<bool, Error> {
        let vehicle_moving = ev4_vehicle_moving(cs)?;
        let motion_inhibited = cs.get_gear_shifter()? != car_state::GearShifter::Drive
            || cs.get_regen_braking()
            || (cs.get_gas_pressed() && !self.ev4_safety.keep_on_gas);
        let inputs_fresh = cs.get_can_valid() && !cs.get_can_timeout();
        let ev4_ready = !motion_inhibited && inputs_fresh && !cs.get_brake_pressed();
        use car_state::button_event::Type as Button;
        for event in cs.get_button_events()?.iter() {
            let Ok(kind) = event.get_type() else {
                continue;
            };
            // CANCEL ends cruise only, as on origin/main; MAIN also ends
            // always-on steering.
            if event.get_pressed() && kind == Button::MainCruise {
                self.ev4_lateral_cancelled = true;
            } else if !event.get_pressed()
                && ev4_ready
                && matches!(
                    kind,
                    Button::AccelCruise | Button::DecelCruise | Button::LfaButton
                )
            {
                self.ev4_lateral_cancelled = false;
            }
        }
        if panda_allowed == Some(true) {
            self.ev4_lateral_cancelled = false;
        }
        let angle_fresh = self.ev4_angle_last_ns.is_some_and(|last| {
            now_ns
                .checked_sub(last)
                .is_some_and(|dt| dt < EV4_ANGLE_CONT_TIMEOUT_NS)
        });
        if !vehicle_moving || motion_inhibited || !inputs_fresh {
            self.ev4_angle_last_ns = None;
        }
        let permitted = if cs.get_brake_pressed() {
            let brake_cont =
                self.ev4_safety.always_lateral && !self.ev4_lateral_cancelled && angle_fresh;
            if !brake_cont {
                self.ev4_angle_last_ns = None;
            }
            brake_cont
        } else {
            let controls_ok = panda_allowed.unwrap_or(cc.get_enabled());
            controls_ok || (self.ev4_safety.always_lateral && !self.ev4_lateral_cancelled)
        };
        Ok(permitted && vehicle_moving && !motion_inhibited && inputs_fresh)
    }

    pub fn apply(
        &mut self,
        state: &mut State,
        input: ApplyInput<'_>,
    ) -> Result<ApplyOutput, Error> {
        let panda_allowed = panda_controls_allowed(input.subscribers, self.ev4_safety.panda_index);
        let mut suppress_lat = false;
        if !self.steering_template_ready
            && state.config.flags & f::CANFD != 0
            && state.config.flags & f::CAMERA_SCC != 0
        {
            let key = if state.config.flags & f::ANGLE_CONTROL != 0 {
                "lfa_alt"
            } else {
                "lfa"
            };
            self.steering_template_ready = state.inputs.captured(key)?.is_some();
            if !self.steering_template_ready && input.control.get_lat_active() {
                suppress_lat = true;
            }
        }
        if !suppress_lat
            && input.control.get_lat_active()
            && state.config.candidate == "HYUNDAI_IONIQ_5_PE"
            && park_assist_active(state)?
        {
            suppress_lat = true;
        }
        if self.ev4_safety.alt2 {
            let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
            let ev4_angle_ok =
                self.ev4_angle_allowed(input.control, cs, panda_allowed, input.now_ns)?;
            if !suppress_lat && input.control.get_lat_active() && !ev4_angle_ok {
                suppress_lat = true;
            }
        }
        let mut guarded_control = Builder::new_default();
        let cc = if suppress_lat {
            guarded_control.set_root(input.control)?;
            guarded_control
                .get_root::<car_control::Builder<'_>>()?
                .set_lat_active(false);
            guarded_control.get_root_as_reader::<car_control::Reader<'_>>()?
        } else {
            input.control
        };
        if self.frame.is_multiple_of(50) {
            self.settings.refresh(&state.settings)?;
        }
        if self.frame % 50 == 25 || self.frame == 0 {
            if let Some(stopping) = &mut self.stopping {
                let stop_go_assist =
                    super::parameters::setting_int(&state.settings, "StopGoLongAssist")?;
                stopping.unheld_brake = stop_go_assist >= 1;
                stopping.final_taper = state.settings.get_bool("SmoothFinalStop")?;
                if state.config.candidate == "KIA_EV4" && state.config.flags & f::CAMERA_SCC != 0 {
                    let lead_accel_response =
                        super::parameters::setting_int(&state.settings, "LeadAccelResponse")?;
                    if stop_go_assist < 2 && lead_accel_response >= 3 {
                        self.ev4_lead_restart
                            .get_or_insert_with(super::ev4_lead_restart::Ev4LeadRestart::default);
                    } else {
                        self.ev4_lead_restart = None;
                    }
                }
            }
        }
        if state.config.flags & f::CANFD != 0 {
            self.aprk
                .refresh(self.frame, &state.config.candidate, &state.settings)?;
        }
        if let Some(stopping) = &mut self.stopping {
            stopping.smooth_lead = matches!(
                state.config.candidate.as_str(),
                "KIA_EV4" | "KIA_K8_HEV_1ST_GEN"
            ) && cc.get_actuators()?.get_smooth_lead_stop();
        }
        self.settings
            .lane_change(cc.get_hud_control()?.get_model_desire());
        self.settings
            .limits
            .apply_classic_limits(state.config.flags);
        let mut model = Model::read(input.model, input.radar)?;
        if self.frame.is_multiple_of(100) {
            self.lane_enabled =
                openpilot_ssikssik::peripherals::hda1_ccnc("hyundai", state.config.flags)
                    && openpilot_ssikssik::peripherals::lane_rate(&state.settings)? > 0;
            if !self.lane_enabled {
                self.cluster.display.clear_paint();
                self.lane_reader = Default::default();
            }
        }
        if self.lane_enabled {
            model.markings = Some(
                input
                    .subscribers
                    .map(|bus| self.lane_reader.read(bus, input.monotonic_ns))
                    .unwrap_or_default(),
            );
        }
        model.nav = input.subscribers.and_then(|subscribers| {
            super::cluster_extras::NavLimit::read(
                subscribers,
                num_traits::ToPrimitive::to_f64(&input.now_ns).unwrap_or(0.) * 1e-9,
            )
        });
        let mut command = self.steering.update(
            (cc, state, &model, input.now_ns),
            &self.settings,
            self.frame,
        )?;
        let captures: BTreeMap<&str, Values> = state
            .inputs
            .captures
            .keys()
            .map(|key| {
                Ok((
                    *key,
                    state
                        .inputs
                        .captured(key)?
                        .ok_or_else(|| Error::Signal((*key).into()))?,
                ))
            })
            .collect::<Result<_, Error>>()?;
        let mut can = Vec::new();
        if self.frame.is_multiple_of(100)
            && state.config.flags & f::CAMERA_SCC == 0
            && state.config.longitudinal
            && self.pedal.is_none()
        {
            let (address, bus) = if state.config.flags & f::HDA2 != 0 {
                (0x730, state.config.bus.ecan)
            } else {
                (
                    0x7d0,
                    if state.config.flags & f::CANFD != 0 {
                        state.config.bus.ecan
                    } else {
                        0
                    },
                )
            };
            can.push(Frame {
                address,
                bus,
                data: vec![2, 0x3e, 0x80, 0, 0, 0, 0, 0],
            });
            if state.config.flags & f::ENABLE_BLINKERS != 0 {
                can.push(Frame {
                    address: 0x7b1,
                    bus: state.config.bus.ecan,
                    data: vec![2, 0x3e, 0x80, 0, 0, 0, 0, 0],
                });
            }
        }
        if state.config.flags & f::CANFD != 0 {
            let spas_owns_steering = {
                let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
                let mdps_spas_mode = state
                    .inputs
                    .pt
                    .raw
                    .get(&0xEA)
                    .and_then(|raw| raw.get(5))
                    .map(|&byte| byte & 0x07);
                self.aprk.update_spas_assist(
                    self.frame,
                    state.config.flags,
                    cc,
                    cs,
                    mdps_spas_mode,
                    panda_allowed,
                )?
            };
            if spas_owns_steering {
                command.request = false;
                command.authority = 0.;
            }
            if cc.get_enabled() && self.frame.is_multiple_of(2) {
                state.stock_adopt.engaged();
            }
            let fd_messages = super::controller_fd::messages(
                self,
                (cc, state, input.model, input.radar, input.now_ns),
                (
                    &command,
                    &model,
                    &captures,
                    spas_owns_steering,
                    panda_allowed,
                ),
            )?;
            if self.ev4_safety.alt2 {
                if fd_messages.iter().any(|frame| {
                    frame.address == 0xCB
                        && frame
                            .data
                            .get(3)
                            .is_some_and(|&byte| ((byte >> 4) & 3) == 2)
                }) {
                    self.ev4_angle_last_ns = Some(input.now_ns);
                } else {
                    self.ev4_angle_last_ns = None;
                }
            }
            can.extend(fd_messages);
            let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
            can.extend(
                self.ev4_park_dtc
                    .update(self.frame, state.config.bus, cc, cs)?,
            );
        } else {
            can.extend(super::controller_legacy::messages(
                self,
                (cc, state),
                (&command, &captures),
            )?);
        }
        let mut actuators = Builder::new_default();
        actuators.set_root(cc.get_actuators()?)?;
        let mut output = actuators.get_root::<car_control::actuators::Builder<'_>>()?;
        output.set_torque(float32(command.torque / self.settings.limits.max)?);
        output.set_torque_output_can(float32(if state.config.flags & f::ANGLE_CONTROL != 0 {
            command.authority
        } else {
            command.torque
        })?);
        let [angle, acceleration] = super::limits::actuator_values(command.angle, command.accel)?;
        output.set_steering_angle_deg(angle);
        output.set_stop_object_active(
            self.stopping
                .as_ref()
                .is_some_and(|stopping| stopping.stop_object_active),
        );
        output.set_accel(acceleration);
        self.frame += 1;
        Ok(ApplyOutput { actuators, can })
    }
}

const PARK_ASSIST_VALUE63: f64 = 15.;
const PARK_ASSIST_MAX_KPH: f64 = 10.;

/// Stock parking assist steering (`LFA.VALUE63 == 15` below 10 km/h): stand
/// aside on verified yield cars (`HYUNDAI_IONIQ_5_PE`).
pub(super) fn park_assist_active(state: &State) -> Result<bool, Error> {
    let Some(lfa) = state.inputs.captured("lfa")? else {
        return Ok(false);
    };
    let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
    Ok(lfa_park_assist_active(&lfa, f64::from(cs.get_v_ego_raw())))
}

fn lfa_park_assist_active(lfa: &Values, v_ego_raw: f64) -> bool {
    lfa.get("VALUE63").copied().unwrap_or(0.) == PARK_ASSIST_VALUE63
        && v_ego_raw * 3.6 < PARK_ASSIST_MAX_KPH
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::wire::values;

    #[test]
    fn park_assist_active_matches_value63_and_speed_limit() {
        let active = values(&[("VALUE63", 15.)]);
        let inactive = values(&[("VALUE63", 14.)]);
        assert!(lfa_park_assist_active(&active, 9.9 / 3.6));
        assert!(!lfa_park_assist_active(&active, 10.0 / 3.6));
        assert!(!lfa_park_assist_active(&inactive, 0.0));
        assert!(!lfa_park_assist_active(&Values::new(), 0.0));
    }

    #[test]
    fn ev4_angle_gate_enforces_brake_continuation_and_synchronous_revocation() {
        use crate::brands::hyundai::{bus::CanBus, config::CarConfig, state::CanSetup};
        use openpilot_params::Params;
        use std::path::Path;

        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "KIA_EV4".into(),
            flags: f::CANFD | f::HDA2 | f::CAMERA_SCC | f::ANGLE_CONTROL | f::ALT_BUTTONS | f::EV,
            ext_flags: 0,
            bsm: false,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.82,
            steer_ratio: 14.3,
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
        let mut ctrl = Controller::new(&state).unwrap();
        ctrl.ev4_safety = Ev4Safety {
            alt2: true,
            always_lateral: true,
            keep_on_gas: true,
            panda_index: 0,
        };

        let make_cc = |enabled: bool| {
            let mut msg = Builder::new_default();
            {
                let mut cc = msg.init_root::<car_control::Builder<'_>>();
                cc.set_enabled(enabled);
                cc.set_lat_active(true);
            }
            msg
        };
        let make_cs = |v_kph: f32, brake: bool, standstill: bool, gear: car_state::GearShifter| {
            let mut msg = Builder::new_default();
            {
                let mut cs = msg.init_root::<car_state::Builder<'_>>();
                cs.set_can_valid(true);
                cs.set_gear_shifter(gear);
                cs.set_v_ego_raw(v_kph / 3.6);
                cs.set_brake_pressed(brake);
                cs.set_standstill(standstill);
                let mut wheels = cs.init_wheel_speeds();
                wheels.set_fl(v_kph / 3.6);
                wheels.set_fr(v_kph / 3.6);
                wheels.set_rl(v_kph / 3.6);
                wheels.set_rr(v_kph / 3.6);
            }
            msg
        };

        let cc_always = make_cc(false);
        // Braking at v=2.8 kph with no prior active 0xCB -> NOT allowed.
        let cs_brk = make_cs(2.8, true, false, car_state::GearShifter::Drive);
        assert!(!ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_brk.get_root_as_reader().unwrap(),
                Some(false),
                10_000_000,
            )
            .unwrap());

        // Moving without brake under AlwaysLateral -> allowed; record active 0xCB.
        let cs_go = make_cs(2.8, false, false, car_state::GearShifter::Drive);
        assert!(ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_go.get_root_as_reader().unwrap(),
                Some(false),
                20_000_000,
            )
            .unwrap());
        ctrl.ev4_angle_last_ns = Some(20_000_000);

        // Fresh brake continuation (<100ms) -> allowed.
        assert!(ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_brk.get_root_as_reader().unwrap(),
                Some(false),
                30_000_000,
            )
            .unwrap());
        ctrl.ev4_angle_last_ns = Some(30_000_000);

        // Gap >= 100ms while braking -> revoked and cannot resurrect while braking.
        assert!(!ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_brk.get_root_as_reader().unwrap(),
                Some(false),
                140_000_000,
            )
            .unwrap());
        assert!(ctrl.ev4_angle_last_ns.is_none());

        // Standstill or non-drive gear revokes immediately.
        ctrl.ev4_angle_last_ns = Some(150_000_000);
        let cs_stop = make_cs(0.0, true, true, car_state::GearShifter::Drive);
        assert!(!ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_stop.get_root_as_reader().unwrap(),
                Some(false),
                160_000_000,
            )
            .unwrap());
        assert!(ctrl.ev4_angle_last_ns.is_none());

        let cs_neutral = make_cs(5.0, false, false, car_state::GearShifter::Neutral);
        assert!(!ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_neutral.get_root_as_reader().unwrap(),
                Some(false),
                170_000_000,
            )
            .unwrap());

        // Gas press while moving keeps lateral steering when keep_on_gas=true,
        // and inhibits lateral steering only when keep_on_gas=false.
        let mut cs_gas = make_cs(30.0, false, false, car_state::GearShifter::Drive);
        cs_gas
            .get_root::<car_state::Builder<'_>>()
            .unwrap()
            .set_gas_pressed(true);
        ctrl.ev4_safety.keep_on_gas = true;
        assert!(ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_gas.get_root_as_reader().unwrap(),
                Some(false),
                180_000_000,
            )
            .unwrap());
        ctrl.ev4_safety.keep_on_gas = false;
        assert!(!ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_gas.get_root_as_reader().unwrap(),
                Some(false),
                190_000_000,
            )
            .unwrap());

        // origin/main parity: CANCEL ends cruise only; MAIN also ends steering.
        let with_button = |kind: car_state::button_event::Type| {
            let mut msg = make_cs(30.0, false, false, car_state::GearShifter::Drive);
            let mut event = msg
                .get_root::<car_state::Builder<'_>>()
                .unwrap()
                .init_button_events(1)
                .get(0);
            event.set_type(kind);
            event.set_pressed(true);
            msg
        };
        let cs_cancel = with_button(car_state::button_event::Type::Cancel);
        assert!(ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_cancel.get_root_as_reader().unwrap(),
                Some(false),
                200_000_000,
            )
            .unwrap());
        assert!(!ctrl.ev4_lateral_cancelled);
        let cs_main = with_button(car_state::button_event::Type::MainCruise);
        assert!(!ctrl
            .ev4_angle_allowed(
                cc_always.get_root_as_reader().unwrap(),
                cs_main.get_root_as_reader().unwrap(),
                Some(false),
                210_000_000,
            )
            .unwrap());
        assert!(ctrl.ev4_lateral_cancelled);
    }
}
