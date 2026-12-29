use super::{
    bus::{contains, Fingerprints},
    config::CarConfig,
    flags as f,
    limits::TorqueLimits,
    monitor::Monitor,
    navigation::Navigation,
    parameters::setting_int,
    parser_inputs::{Channel, Inputs},
    Error,
};
use crate::state_helpers::{Blinkers, SpeedFilter, SteeringPressed};
use capnp::message::{Builder, HeapAllocator};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};
use openpilot_params::Params;
use std::{
    collections::{BTreeMap, VecDeque},
    path::Path,
};

pub struct Capabilities {
    pub lfa_button: bool,
    pub alt_cruise_button: bool,
    pub alt_lfa_button: bool,
    pub gear: bool,
    pub alt_gear: bool,
    pub tpms: bool,
    pub local_time: bool,
}

pub struct CanSetup<'a> {
    pub path: &'a Path,
    pub fingerprints: &'a Fingerprints,
    pub now_ns: u64,
}

pub struct State {
    pub config: CarConfig,
    pub settings: Params,
    pub inputs: Inputs,
    pub monitor: Monitor,
    pub navigation: Navigation,
    stock_can: Option<Box<super::stock_can::Profile>>,
    pub(super) rear_objects: super::ev4_rear_objects::RearObjects,
    pub(super) ev4_driving: openpilot_can::ev4_driving::Ev4DrivingSignals,
    pub(super) ev4_vgear_step: i16,
    pub vehicle_gps: super::vehicle_gps::VehicleGps,
    /// Optional GV80 ACAN `0x241..0x24F` / `0x279..0x287` corner-radar blindspot supplement.
    pub gv80_radar: Option<(
        openpilot_can::parser::Parser,
        super::gv80_radar::Gv80CornerRadar,
    )>,
    pub navigation_policy: super::navigation::policy::Policy,
    pub navigation_config: super::navigation::policy::Config,
    pub navigation_long_press: bool,
    pub soft_hold: i16,
    pub speedcam_engaged: bool,
    pub speedcam_v_cruise: f64,
    pub speedcam_gas_tok_consumed: bool,
    pub out: Builder<HeapAllocator>,
    pub metric: bool,
    pub main_enabled: bool,
    pub manual_main_off: bool,
    pub gear_shifter: GearShifter,
    pub limits: TorqueLimits,
    pub speed_filter: SpeedFilter,
    pub cluster_filter: SpeedFilter,
    pub blinkers: Blinkers,
    pub steering_pressed: SteeringPressed,
    pub steering_touch: super::steering_touch::SteeringTouch,
    pub stalks: super::stalks::Stalks,
    pub cluster_speed: f64,
    pub cluster_counter: u32,
    pub cluster_seen: bool,
    pub cruise_buttons: VecDeque<u8>,
    pub main_buttons: VecDeque<u8>,
    pub(super) alt2_buttons: super::fd_buttons::Alt2Buttons,
    pub paddle: u8,
    /// `ModeLimiterSync`: the MODE switch's stock limiter also turns cruise main off (classic CAN).
    pub limiter: Option<super::legacy_buttons::Limiter>,
    /// Guided fork on cars that never send an explicit turn. None unless
    /// `VehicleNaviRouteDrive` is on and the car uses the 8-byte messages.
    pub fork: Option<super::navigation::fork::ForkReceiver>,
    /// Stock `0x400` side-view frames for the reverse view request.
    pub bvm_stock: super::bvm::Stock,
    /// Frames a released paddle still counts as held (carrot `paddle_hold_frames`).
    pub paddle_hold: u8,
    /// carrot PR580 restart hand-over (`_update_stock_adopt`).
    pub stock_adopt: super::stock_adopt::StockAdopt,
    pub buttons_counter: f64,
    pub main_mode: bool,
    pub acc_mode: f64,
    pub lfa_icon: f64,
    pub bsm_channel: Option<Channel>,
    /// carrot 51058773 `SteeringRateSign`: 0x125 rate direction from the angle.
    pub steering_rate_sign: super::canfd_signals::SteeringRateSign,
    pub trailer_connected: bool,
    pub trailer_count: u32,
    pub avh_latched: bool,
    pub avh_grace: u32,
    pub scc_hold: bool,
    pub ev4_stop_motion: Option<super::canfd_signals::Ev4StopMotion>,
    pub ev4_departure_plan: Option<super::ev4_lead_restart::DeparturePlan>,
    pub(super) casper_scc: super::casper_scc::CasperSccMonitor,
    /// Comma Pedal sensor state and OEM cruise blocking (Ray EV adapter).
    pub pedal: super::pedal::State,
    pub pedal_cruise_blocked: bool,
    pub gear_values: BTreeMap<i64, String>,
    pub capabilities: Capabilities,
    pub aprk_rx: super::aprk_blinkers::AprkRxState,
    /// GV80 live SPAS2 signal map used as template for SPAS2 blinker output (`carstate.py`: `self.spas2`).
    pub spas2: Option<super::wire::Values>,
    /// Deferred non-blocking parameter writes drained by `card` after `init`/`apply`.
    pub param_writes: Vec<(String, Vec<u8>)>,
    pub time_zone: Option<&'static str>,
    pub zone: Option<super::local_time::Zone>,
    controls_ready_cache: Option<(bool, u64)>,
    fork_checked: bool,
}

impl State {
    pub fn new(config: CarConfig, settings: Params, can: CanSetup<'_>) -> Result<Self, Error> {
        let CanSetup {
            path,
            fingerprints,
            now_ns,
        } = can;
        let mut inputs = Inputs::new(path, &config, now_ns)?;
        super::diagnostics::constructor(&mut inputs, config.flags & f::CANFD != 0);
        let monitor = Monitor::new(&config, &settings)?;
        let mut navigation = Navigation::new(&config, &settings)?;
        let main_enabled = setting_int(&settings, "AutoEngage")? == 2;
        let (gear_message, gear_signal) = if config.flags & f::CANFD != 0 {
            (config.gear_message(), "GEAR")
        } else if config.flags & (f::HYBRID | f::EV) != 0 {
            ("ELECT_GEAR", "Elect_Gear_Shifter")
        } else if config.flags & f::CLUSTER_GEARS != 0 {
            ("CLU15", "CF_Clu_Gear")
        } else if config.flags & f::TCU_GEARS != 0 {
            ("TCU12", "CUR_GR")
        } else if config.flags & f::FCEV != 0 {
            ("EMS20", "HYDROGEN_GEAR_SHIFTER")
        } else {
            ("LVR12", "CF_Lvr_Gear")
        };
        let address = inputs.pt.dbc.message(gear_message)?.address;
        let gear_values = inputs
            .pt
            .dbc
            .definitions()?
            .get(&address)
            .and_then(|signals| signals.get(gear_signal))
            .cloned()
            .ok_or_else(|| Error::Signal(gear_signal.into()))?;
        let capabilities = Capabilities {
            lfa_button: contains(fingerprints, 0, 0x391),
            alt_cruise_button: contains(fingerprints, 0, 0x3ef),
            alt_lfa_button: contains(fingerprints, 0, 0x416),
            gear: contains(fingerprints, config.bus.ecan, 69),
            alt_gear: contains(fingerprints, config.bus.ecan, 64),
            tpms: contains(fingerprints, config.bus.ecan, 0x3a0),
            local_time: contains(fingerprints, config.bus.ecan, 1264),
        };
        let limiter = (config.longitudinal
            && !capabilities.alt_cruise_button
            && setting_int(&settings, "ModeLimiterSync")? == 1)
            .then(super::legacy_buttons::Limiter::default);
        let limits = TorqueLimits::new(&config.candidate, config.flags);
        let mut out = Builder::new_default();
        out.init_root::<car_state::Builder>();
        let navigation_config =
            super::navigation::policy::Config::read(&settings, &mut navigation.camera_policy)?;
        let stock_adopt = super::stock_adopt::StockAdopt::new(
            config.flags & f::CANFD != 0
                && config.flags & f::CAMERA_SCC != 0
                && config.longitudinal,
        );
        let gv80_radar = if config.candidate == "GENESIS_GV80"
            && config.flags & f::CANFD != 0
            && config.ext_flags & f::ext::CORNER_241 != 0
            && matches!(setting_int(&settings, "EnableCornerRadar")?, 1 | 2)
        {
            super::gv80_radar::open_parser(path, config.bus.acan, now_ns)?
                .map(|parser| (parser, super::gv80_radar::Gv80CornerRadar::default()))
        } else {
            None
        };
        let stock_can = if config.candidate == "KIA_K8_HEV_PE" {
            Some(Box::new(super::stock_can::Profile::new(
                &inputs.pt.dbc,
                config.bus,
            )))
        } else {
            None
        };
        Ok(Self {
            config,
            settings,
            stock_can,
            inputs,
            monitor,
            navigation_config,
            navigation,
            rear_objects: Default::default(),
            ev4_driving: Default::default(),
            ev4_vgear_step: 0,
            vehicle_gps: super::vehicle_gps::VehicleGps::default(),
            gv80_radar,
            navigation_policy: super::navigation::policy::Policy::default(),
            navigation_long_press: false,
            soft_hold: 0,
            speedcam_engaged: false,
            speedcam_v_cruise: 0.,
            speedcam_gas_tok_consumed: false,
            out,
            metric: false,
            main_enabled,
            manual_main_off: false,
            gear_shifter: GearShifter::Drive,
            limits,
            speed_filter: SpeedFilter::new()?,
            cluster_filter: SpeedFilter::new()?,
            blinkers: Blinkers::default(),
            steering_pressed: SteeringPressed::default(),
            steering_touch: super::steering_touch::SteeringTouch::default(),
            stalks: super::stalks::Stalks::default(),
            cluster_speed: 0.,
            cluster_counter: 20,
            cluster_seen: false,
            cruise_buttons: VecDeque::from([0; 8]),
            main_buttons: VecDeque::from([0; 8]),
            alt2_buttons: Default::default(),
            paddle: 0,
            limiter,
            fork: None,
            bvm_stock: Default::default(),
            paddle_hold: 0,
            stock_adopt,
            buttons_counter: 0.,
            main_mode: false,
            acc_mode: 0.,
            lfa_icon: 0.,
            bsm_channel: None,
            steering_rate_sign: super::canfd_signals::SteeringRateSign::default(),
            trailer_connected: false,
            trailer_count: 0,
            avh_latched: false,
            avh_grace: 0,
            scc_hold: false,
            ev4_stop_motion: None,
            ev4_departure_plan: None,
            casper_scc: Default::default(),
            pedal: super::pedal::State::default(),
            pedal_cruise_blocked: true,
            gear_values,
            capabilities,
            aprk_rx: Default::default(),
            spas2: None,
            param_writes: Vec::new(),
            time_zone: None,
            zone: None,
            controls_ready_cache: None,
            fork_checked: false,
        })
    }

    pub(super) fn update_fork(
        &mut self,
        packets: &[Packet],
        mut ret: car_state::Builder<'_>,
    ) -> Result<(), Error> {
        let navigation = &self.navigation;
        if self.config.flags & f::CANFD == 0 || navigation.wrapped || navigation.ev4 {
            return Ok(());
        }
        if navigation.params_counter == 0 || !self.fork_checked {
            self.fork_checked = true;
            if !self.settings.get_bool("VehicleNaviRouteDrive")? {
                self.fork = None;
            } else if self.fork.is_none() {
                self.fork = Some(Default::default());
            }
        }
        let Some(fork) = &mut self.fork else {
            return Ok(());
        };
        let guided = fork.update(
            packets,
            &super::navigation::fork::Context {
                bus: self.config.bus.ecan,
                now: self.inputs.pt.last_update,
                distance: navigation.total_distance,
                route: navigation.non_ev4.turn.implicit_route(),
                curve_path: navigation.curve.path_index,
            },
            ret.reborrow_as_reader(),
        )?;
        if let Some((side, distance)) = guided {
            ret.set_vehicle_navi_adasis_fork_side(side);
            ret.set_vehicle_navi_adasis_fork_distance(super::state_fields::float32(distance)?);
        }
        Ok(())
    }

    pub fn commit(&mut self, reader: car_state::Reader<'_>) -> Result<(), Error> {
        crate::core::replace_root::<car_state::Owned>(&mut self.out, reader)?;
        Ok(())
    }

    pub fn update(
        &mut self,
        packets: &[Packet],
        now: u64,
    ) -> Result<Builder<HeapAllocator>, Error> {
        if let Some(profile) = &mut self.stock_can {
            profile.begin_cycle();
            self.inputs.update_observed(packets, |ts, frame, decoded| {
                profile.observe(now, ts, frame, decoded);
            })?;
        } else {
            self.inputs.update(packets)?;
        }
        if self.config.candidate == "KIA_EV4" {
            self.rear_objects.update(packets);
            self.ev4_driving.update(packets);
        }
        if let Some((parser, _)) = &mut self.gv80_radar {
            parser.update(packets)?;
        }
        if self.config.flags & f::CANFD != 0 {
            self.bvm_stock.observe(packets, self.config.bus.ecan);
            let controls_ready = match self.controls_ready_cache {
                Some((cached, checked_ns)) if now.saturating_sub(checked_ns) < 100_000_000 => {
                    cached
                }
                _ => {
                    let ready = self.settings.get_bool("ControlsReady").unwrap_or(false);
                    self.controls_ready_cache = Some((ready, now));
                    ready
                }
            };
            self.aprk_rx.observe(
                packets,
                self.config.bus,
                self.inputs.pt.last_update,
                controls_ready,
            );
        }
        self.monitor
            .update(&mut self.inputs, &self.config, &self.settings, now)?;
        let mut message = Builder::new_default();
        let mut ret = message.init_root::<car_state::Builder>();
        if self.config.flags & f::CANFD != 0 {
            super::state_canfd::update(self, ret.reborrow(), now)?;
            if openpilot_drive_profiles::drive_profile(&self.config.candidate).hyundai_stop_motion {
                let latest = self.inputs.pt.last_update.max(self.inputs.cam.last_update);
                self.ev4_stop_motion = if ret.reborrow_as_reader().get_v_ego_raw() < 1.0 {
                    super::canfd_signals::ev4_stop_motion(&self.inputs, latest)
                } else {
                    None
                };
            }
        } else {
            super::state_legacy::update(self, ret.reborrow(), now)?;
        }
        let [valid, timeout] = self.inputs.validity();
        ret.set_can_valid(valid);
        ret.set_can_timeout(timeout);
        self.update_fork(packets, ret.reborrow())?;
        if let Some(profile) = &mut self.stock_can {
            profile.publish(now, ret.reborrow());
        }
        if super::vehicle_gps::supports_any(&self.inputs.pt.dbc) {
            let speed = f64::from(ret.reborrow_as_reader().get_v_ego_raw());
            let reverse = ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Reverse;
            self.vehicle_gps
                .update_parser(&self.inputs.pt, speed, reverse)
                .write(ret.reborrow().init_vehicle_gps());
        }
        let mut cluster = ret.reborrow_as_reader().get_v_ego_cluster();
        if cluster == 0. && !self.cluster_seen {
            cluster = ret.reborrow_as_reader().get_v_ego();
        } else {
            self.cluster_seen = true;
        }
        ret.set_v_ego_cluster(cluster);
        let mut cruise = ret.reborrow().get_cruise_state()?;
        if cruise.reborrow_as_reader().get_speed_cluster() == 0. {
            let speed = cruise.reborrow_as_reader().get_speed();
            cruise.set_speed_cluster(speed);
        }
        let enabled = crate::state_helpers::button_enable(
            self.config.pcm,
            ret.reborrow_as_reader().get_button_events()?,
        )?;
        ret.set_button_enable(enabled);
        self.commit(ret.into_reader())?;
        Ok(message)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::bus::CanBus;

    fn gv80_config(candidate: &str, ext_flags: u32) -> CarConfig {
        CarConfig {
            candidate: candidate.into(),
            flags: f::CANFD,
            ext_flags,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.955,
            steer_ratio: 14.5,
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
        }
    }

    #[test]
    fn gv80_corner_radar_241_initializes_only_when_gv80_ext_flag_and_param_enabled() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        for (candidate, ext_flags, param, expected) in [
            ("GENESIS_GV80", f::ext::CORNER_241, "1", true),
            ("GENESIS_GV80", f::ext::CORNER_241, "2", true),
            ("GENESIS_GV80", f::ext::CORNER_241, "0", false),
            ("GENESIS_GV80", f::ext::CORNER_241, "3", false),
            ("GENESIS_GV80", 0, "1", false),
            ("GENESIS_GV80_PE", f::ext::CORNER_241, "1", false),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let params = Params::open(dir.path(), "d").unwrap();
            params.put("EnableCornerRadar", param.as_bytes()).unwrap();
            let state = State::new(
                gv80_config(candidate, ext_flags),
                params,
                CanSetup {
                    path: &path,
                    fingerprints: &[],
                    now_ns: 0,
                },
            )
            .unwrap();
            assert_eq!(
                state.gv80_radar.is_some(),
                expected,
                "candidate={candidate} ext_flags={ext_flags} param={param}"
            );
            if let Some((parser, _)) = &state.gv80_radar {
                assert_eq!(parser.bus, 1);
                assert_eq!(parser.states.len(), 30);
                assert!(parser.states[&0x241].enforce_size);
                assert!(parser.states[&0x279].enforce_size);
            }
        }
    }
}
