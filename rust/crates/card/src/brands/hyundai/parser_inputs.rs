use super::{config::CarConfig, flags as f, wire::Values, Error};
use openpilot_can::{
    dbc::Dbc,
    parser::{Decoded, Parser},
    Frame, Packet,
};
use std::{collections::BTreeMap, path::Path, sync::Arc};

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Channel {
    Pt,
    Cam,
    Alt,
}

pub struct Inputs {
    pub diagnostics: super::diagnostics::Diagnostics,
    pub pt: Parser,
    pub cam: Parser,
    pub alt: Option<Parser>,
    /// Dedicated 24-byte ECAN `0x2A3` TBT parser for non-EV4/PV5 CAN-FD cars
    /// (`carstate.py`: `vehicle_navi_tbt_parser`), separate from 32-byte `CAM_0x2a3`.
    pub navi_tbt: Option<Parser>,
    /// Comma Pedal sensor parser (`Bus.party`), only on configured cars.
    pub pedal: Option<Parser>,
    pub captures: BTreeMap<&'static str, (Channel, &'static str)>,
    /// Per message: the frame timestamp it was built from and its signal map.
    pub(crate) values_cache:
        std::cell::RefCell<std::collections::HashMap<(u8, u32), (u64, Values)>>,
}

impl Inputs {
    pub fn new(path: &Path, config: &CarConfig, now: u64) -> Result<Self, Error> {
        let dbc = Arc::new(Dbc::load(path)?);
        let fd = config.flags & f::CANFD != 0;
        let pt_dbc = if fd {
            load_pt_dbc(path, &config.candidate, &dbc)?
        } else {
            Arc::clone(&dbc)
        };
        let mut pt = Parser::new(
            Arc::clone(&pt_dbc),
            if fd { config.bus.ecan } else { 0 },
            now,
        );
        let mut alt = if fd {
            Some(Parser::new(Arc::clone(&dbc), config.bus.acan, now))
        } else {
            None
        };
        let wrapped_or_ev4 = config.candidate == "KIA_PV5"
            || openpilot_drive_profiles::drive_profile(&config.candidate).hyundai_wrapped_nav;
        if fd {
            let names = if wrapped_or_ev4 {
                &[
                    "CANFD_HDA_INFO_364",
                    "CANFD_NAVI_POSITION_363",
                    "CANFD_NAVI_SEGMENT_099",
                    "CANFD_NAVI_TBT_2A3",
                    "CANFD_NAVI_PROFILE_093",
                    "CANFD_NAVI_PROSHORT_094",
                    "CANFD_NAVI_RAMP_098",
                    "CANFD_NAVI_STUB_09A",
                    "NEW_MSG_4B8",
                ][..]
            } else {
                &[
                    "HDA_INFO_4A3",
                    "NEW_MSG_4B4",
                    "NEW_MSG_4B9",
                    "NEW_MSG_4BE",
                    "NEW_MSG_4B5",
                    "NEW_MSG_4DE",
                    // GV80 head units send the PROLONG profile on 0x4B8 (carrot a76e989f).
                    "NEW_MSG_4B8",
                    "NEW_MSG_4BA",
                    "NEW_MSG_4B7",
                    "NEW_MSG_4B0",
                    "NEW_MSG_4BF",
                ][..]
            };
            // Stock-navigation inputs are optional: a DBC without one (an older
            // installed rust/bin/radarcan-dbc) must not stop card. Readers already
            // treat an unregistered message as absent.
            for name in names {
                if pt_dbc.names.contains_key(*name) {
                    pt.add(name, Some(f64::NAN), false, now)?;
                }
            }
            if config.candidate == "GENESIS_GV80_PE" && pt_dbc.names.contains_key("NEW_MSG_4DC") {
                pt.add("NEW_MSG_4DC", Some(f64::NAN), false, now)?;
            }
            if wrapped_or_ev4 {
                // Validate route, turn and liveness frame sizes before they enter all_values.
                for address in [0x09A, 0x099, 0x363, 0x364] {
                    if let Some(state) = pt.states.get_mut(&address) {
                        state.enforce_size = true;
                    }
                }
            } else {
                for address in [0x4BF, 0x4B9, 0x4B4, 0x4A3] {
                    if let Some(state) = pt.states.get_mut(&address) {
                        state.enforce_size = true;
                    }
                }
                if config.candidate == "GENESIS_GV80" {
                    if let Some(state) = pt.states.get_mut(&0x4B5) {
                        state.enforce_size = true;
                    }
                }
                if config.candidate == "GENESIS_GV80_PE" {
                    if let Some(state) = pt.states.get_mut(&0x4DC) {
                        state.enforce_size = true;
                    }
                }
            }
            if config.candidate == "KIA_EV4" {
                if config.bus.ecan == 0 && pt_dbc.names.get("EV4_RX_205") == Some(&0x205) {
                    pt.add("EV4_RX_205", Some(f64::NAN), false, now)?;
                }
                for name in [
                    "EV4_DISPLAY_POWER_ESTIMATE",
                    "EV4_DRIVE_MOTOR_ESTIMATE",
                    "EV4_REAR_DRIVE_MOTOR_ESTIMATE",
                ] {
                    pt.add(name, Some(f64::NAN), true, now)?;
                }
            }
            if wrapped_or_ev4 || config.candidate == "GENESIS_GV80_PE" {
                if let Some(parser) = &mut alt {
                    if dbc.names.contains_key("CANFD_NAVI_STATUS_380") {
                        parser.add("CANFD_NAVI_STATUS_380", Some(f64::NAN), false, now)?;
                    }
                }
            }
            if config.candidate == "GENESIS_GV80" && pt_dbc.names.contains_key("SPAS2") {
                pt.add("SPAS2", Some(f64::NAN), false, now)?;
            }
            if config.flags & f::ALT_BUTTONS == 0 {
                pt.add("CRUISE_BUTTONS", Some(50.), false, now)?;
            }
            if config.ext_flags & f::ext::EV_MODE_230 != 0 {
                pt.add("HCU_STATUS_230", Some(f64::NAN), true, now)?;
            }
        } else {
            pt.add("EMS21", Some(f64::NAN), false, now)?;
        }
        super::vehicle_gps::register(&mut pt, now)?;
        let pedal = match super::pedal::configured(&config.candidate, config.flags) {
            Some(profile) => {
                // Register the configured OEM CC input at its actual receive rate.
                pt.add(profile.cruise_ready.0, Some(10.), false, now)?;
                let dbc = Arc::new(Dbc::load(&path.with_file_name("pedal_interceptor.dbc"))?);
                let mut parser = Parser::new(dbc, super::pedal::BUS, now);
                parser.add("GAS_SENSOR", Some(super::pedal::RX_FREQUENCY), false, now)?;
                Some(parser)
            }
            None => None,
        };
        let navi_tbt = if fd && !wrapped_or_ev4 {
            let tbt_path = path.with_file_name("hyundai_canfd_navi_tbt_24.dbc");
            if tbt_path.exists() {
                let tbt_dbc = Arc::new(Dbc::load(&tbt_path)?);
                let mut parser = Parser::new(tbt_dbc, config.bus.ecan, now);
                if parser.dbc.names.contains_key("CANFD_NAVI_TBT_2A3") {
                    parser.add("CANFD_NAVI_TBT_2A3", Some(f64::NAN), false, now)?;
                    parser.set_enforce_size(true);
                }
                Some(parser)
            } else {
                None
            }
        } else {
            None
        };
        Ok(Self {
            diagnostics: super::diagnostics::Diagnostics::default(),
            pt,
            cam: Parser::new(dbc, if fd { config.bus.cam } else { 2 }, now),
            alt,
            navi_tbt,
            pedal,
            captures: BTreeMap::new(),
            values_cache: Default::default(),
        })
    }

    pub fn parser(&self, channel: Channel) -> Result<&Parser, Error> {
        match channel {
            Channel::Pt => Ok(&self.pt),
            Channel::Cam => Ok(&self.cam),
            Channel::Alt => self
                .alt
                .as_ref()
                .ok_or_else(|| Error::Signal("alt CAN parser".into())),
        }
    }

    pub fn parser_mut(&mut self, channel: Channel) -> Result<&mut Parser, Error> {
        match channel {
            Channel::Pt => Ok(&mut self.pt),
            Channel::Cam => Ok(&mut self.cam),
            Channel::Alt => self
                .alt
                .as_mut()
                .ok_or_else(|| Error::Signal("alt CAN parser".into())),
        }
    }

    /// EV4 stock ADAS_DRV ECU retransmits identical frames (dc=0) followed by
    /// dc=+2 across camera-bus messages (`carstate.py`: `cam_ignore_counter`).
    /// Detected from EV4's exclusive PT registration so external test `Inputs`
    /// struct literals stay unchanged.
    fn cam_ignore_counter(&self) -> bool {
        self.pt
            .dbc
            .names
            .get("EV4_DISPLAY_POWER_ESTIMATE")
            .is_some_and(|address| self.pt.states.contains_key(address))
    }

    pub fn update(&mut self, packets: &[Packet]) -> Result<(), Error> {
        self.update_observed(packets, |_, _, _| {})
    }

    // Observe each physical bus once. Pedal and TBT are secondary parsers
    // and may share a bus with PT/Alt.
    pub(super) fn update_observed(
        &mut self,
        packets: &[Packet],
        mut observe: impl FnMut(u64, &Frame, Option<Decoded<'_>>),
    ) -> Result<(), Error> {
        self.diagnostics.seen((&self.pt, Channel::Pt), packets)?;
        self.pt.update_observed(packets, &mut observe)?;
        self.diagnostics.retain_warnings(&mut self.pt);
        if self.cam_ignore_counter() {
            for state in self.cam.states.values_mut() {
                state.ignore_counter = true;
                state.counter_fail = 0;
            }
        }
        self.diagnostics.seen((&self.cam, Channel::Cam), packets)?;
        self.cam.update_observed(packets, &mut observe)?;
        self.diagnostics.retain_warnings(&mut self.cam);
        if let Some(alt) = &mut self.alt {
            self.diagnostics.seen((alt, Channel::Alt), packets)?;
            alt.update_observed(packets, &mut observe)?;
            self.diagnostics.retain_warnings(alt);
        }
        if let Some(navi_tbt) = &mut self.navi_tbt {
            navi_tbt.update(packets)?;
            self.diagnostics.retain_warnings(navi_tbt);
        }
        if let Some(pedal) = &mut self.pedal {
            pedal.update(packets)?;
            self.diagnostics.retain_warnings(pedal);
        }
        Ok(())
    }

    pub fn signal(
        &mut self,
        channel: Channel,
        name: &str,
        signal: &str,
        now: u64,
    ) -> Result<f64, Error> {
        let ignore_counter = channel == Channel::Cam && self.cam_ignore_counter();
        let parser = self.parser_mut(channel)?;
        if ignore_counter {
            let address = parser.dbc.message(name)?.address;
            if !parser.states.contains_key(&address) {
                parser.add_address(address, None, true, now)?;
            }
        }
        Ok(parser.signal_lazy(name, signal, now)?)
    }

    pub fn all(
        &mut self,
        channel: Channel,
        name: &str,
        signal: &str,
        now: u64,
    ) -> Result<Vec<f64>, Error> {
        let ignore_counter = channel == Channel::Cam && self.cam_ignore_counter();
        let parser = self.parser_mut(channel)?;
        if ignore_counter {
            let address = parser.dbc.message(name)?.address;
            if !parser.states.contains_key(&address) {
                parser.add_address(address, None, true, now)?;
            }
        }
        parser.signal_lazy(name, signal, now)?;
        let message = parser.dbc.message(name)?;
        let index = message
            .signals
            .iter()
            .position(|s| s.name == signal)
            .ok_or_else(|| Error::Signal(signal.into()))?;
        parser
            .states
            .get(&message.address)
            .and_then(|state| state.all_values.get(index))
            .cloned()
            .ok_or(Error::Numeric)
    }

    /// Built once per received frame; later calls in the same cycle share the keys.
    pub fn values(&self, channel: Channel, name: &str) -> Result<Values, Error> {
        let parser = self.parser(channel)?;
        let message = parser.dbc.message(name)?;
        let state = parser
            .states
            .get(&message.address)
            .ok_or_else(|| Error::Signal(name.into()))?;
        let stamp = state.timestamps.back().copied().unwrap_or(0);
        let key = (channel as u8, message.address);
        let mut cache = self.values_cache.borrow_mut();
        if let Some((cached, values)) = cache.get_mut(&key) {
            if *cached == stamp {
                return Ok(values.clone());
            }
            // A new frame of the same message: refresh values, keep the shared names.
            for (signal, value) in message.signals.iter().zip(&state.values) {
                if let Some(slot) = values.get_mut(signal.name.as_str()) {
                    *slot = *value;
                }
            }
            *cached = stamp;
            return Ok(values.clone());
        }
        let values: Values = message
            .signals
            .iter()
            .zip(&state.values)
            .map(|(signal, value)| (std::sync::Arc::from(signal.name.as_str()), *value))
            .collect();
        cache.insert(key, (stamp, values.clone()));
        Ok(values)
    }

    /// Receive time (ns) of the frame a capture was last built from; 0 when
    /// unknown (carrot `lane_line_time`: all four lane fields share it).
    pub fn captured_stamp(&self, key: &str) -> u64 {
        let Some((channel, name)) = self.captures.get(key) else {
            return 0;
        };
        let Ok(parser) = self.parser(*channel) else {
            return 0;
        };
        parser
            .dbc
            .names
            .get(*name)
            .and_then(|address| parser.states.get(address))
            .and_then(|state| state.timestamps.back().copied())
            .unwrap_or(0)
    }

    /// The last frame time of `name` on `channel` (0 when never received).
    pub fn stamp(&self, channel: Channel, name: &str) -> u64 {
        let Ok(parser) = self.parser(channel) else {
            return 0;
        };
        parser
            .dbc
            .names
            .get(name)
            .and_then(|address| parser.states.get(address))
            .and_then(|state| state.timestamps.back().copied())
            .unwrap_or(0)
    }

    /// carrot `rear_gap._fresh`: no bus timeout, a frame of the expected size
    /// received within `max_age` ns of `now`.
    pub fn message_fresh(
        &self,
        channel: Channel,
        name: &str,
        size: usize,
        now: u64,
        max_age: u64,
    ) -> bool {
        let Ok(parser) = self.parser(channel) else {
            return false;
        };
        let Some(&address) = parser.dbc.names.get(name) else {
            return false;
        };
        let stamp = parser
            .states
            .get(&address)
            .and_then(|state| state.timestamps.back().copied())
            .unwrap_or(0);
        !parser.bus_timeout()
            && stamp > 0
            && now >= stamp
            && now - stamp <= max_age
            && parser
                .raw
                .get(&address)
                .is_some_and(|data| data.len() == size)
    }

    pub fn captured(&self, key: &str) -> Result<Option<Values>, Error> {
        self.captures
            .get(key)
            .map(|(channel, name)| self.values(*channel, name))
            .transpose()
    }

    pub fn capture(
        &mut self,
        input: (Channel, &'static str, &'static str),
        ignore_counter: bool,
        now: u64,
    ) -> Result<bool, Error> {
        let (channel, name, key) = input;
        let ignore_counter =
            ignore_counter || (channel == Channel::Cam && self.cam_ignore_counter());
        let parser = self.parser_mut(channel)?;
        let Some(address) = parser.dbc.names.get(name).copied() else {
            self.diagnostics.prints.push(format!("{name} not in DBC"));
            return Ok(false);
        };
        if parser.seen_addresses.contains(&address) && !parser.states.contains_key(&address) {
            parser.add(name, None, ignore_counter, now)?;
        } else if ignore_counter {
            if let Some(state) = parser.states.get_mut(&address) {
                state.ignore_counter = true;
                state.counter_fail = 0;
            }
        }
        if parser.states.contains_key(&address) {
            self.captures.insert(key, (channel, name));
            Ok(true)
        } else {
            Ok(false)
        }
    }

    pub fn validity(&mut self) -> [bool; 2] {
        let mut valid = self.pt.can_valid();
        self.diagnostics.retain_warnings(&mut self.pt);
        if valid {
            valid = self.cam.can_valid();
            self.diagnostics.retain_warnings(&mut self.cam);
        }
        if let Some(alt) = &mut self.alt {
            if valid {
                valid = alt.can_valid();
                self.diagnostics.retain_warnings(alt);
            }
        }
        let timeout = self.pt.bus_timeout()
            || self.cam.bus_timeout()
            || self.alt.as_ref().is_some_and(Parser::bus_timeout);
        [valid, timeout]
    }
}

/// Overlay EV4/PV5 receive-only powertrain navigation DBCs when present alongside
/// the main DBC, keeping camera/alt parsers on the base DBC.
fn load_pt_dbc(path: &Path, candidate: &str, base: &Arc<Dbc>) -> Result<Arc<Dbc>, Error> {
    let wrapped = openpilot_drive_profiles::drive_profile(candidate).hyundai_wrapped_nav;
    let overlay_name = match candidate {
        _ if wrapped || candidate == "KIA_PV5" => Some("hyundai_canfd_navi_tbt_24.dbc"),
        "GENESIS_GV80_PE" => Some("hyundai_canfd_gv80_pe.dbc"),
        _ => None,
    };
    let overlay_path = overlay_name.map(|name| path.with_file_name(name));
    let rx_path = path.with_file_name("kia_ev4_navi_rx.dbc");
    let has_overlay = overlay_path.as_ref().is_some_and(|p| p.exists());
    let has_rx = candidate == "KIA_EV4" && rx_path.exists();
    if !has_overlay && !has_rx {
        return Ok(Arc::clone(base));
    }
    let mut dbc = Dbc::load(path)?;
    if let Some(overlay_path) = overlay_path.filter(|p| p.exists()) {
        let overlay = Dbc::parse(&dbc.name, &std::fs::read_to_string(&overlay_path)?)?;
        let replaced: std::collections::BTreeSet<u32> = overlay.messages.keys().copied().collect();
        for (address, message) in overlay.messages {
            if let Some(previous) = dbc.messages.get(&address) {
                dbc.names.remove(&previous.name);
            }
            dbc.names.insert(message.name.clone(), address);
            dbc.messages.insert(address, message);
        }
        dbc.definitions
            .retain(|def| !replaced.contains(&def.address));
        dbc.definitions.extend(overlay.definitions);
    }
    if has_rx {
        let rx = Dbc::parse("kia_ev4_navi_rx", &std::fs::read_to_string(&rx_path)?)?;
        for (address, extra) in rx.messages {
            if let Some(target) = dbc.messages.get_mut(&address) {
                if target.name == extra.name && target.size == extra.size {
                    for signal in extra.signals {
                        if !target.signals.iter().any(|s| s.name == signal.name) {
                            target.signals.push(signal);
                        }
                    }
                }
            }
        }
    }
    Ok(Arc::new(dbc))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn canfd(candidate: &str) -> CarConfig {
        CarConfig {
            candidate: candidate.into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.756,
            steer_ratio: 16.,
            bus: super::super::bus::CanBus {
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
    fn current_ev4_and_pv5_dbc_register_navigation_once() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        for candidate in ["KIA_EV4", "KIA_PV5"] {
            let inputs = Inputs::new(&path, &canfd(candidate), 0).unwrap();
            for address in [0x93, 0x94, 0x98, 0x99, 0x9a, 0x2a3, 0x363, 0x364] {
                assert!(
                    inputs.pt.states.contains_key(&address),
                    "{candidate} {address:#x}"
                );
            }
            for address in [0x9a, 0x99, 0x363, 0x364] {
                assert!(inputs.pt.states[&address].enforce_size);
            }
            assert_eq!(inputs.pt.dbc.messages[&0x2a3].size, 24);
            assert_eq!(inputs.cam.dbc.messages[&0x2a3].size, 32);
            assert!(
                inputs
                    .alt
                    .as_ref()
                    .unwrap()
                    .states
                    .contains_key(&0x380),
                "{candidate} missing CANFD_NAVI_STATUS_380 on alt"
            );
            let has_rx = inputs.pt.dbc.messages[&0x363]
                .signals
                .iter()
                .any(|s| s.name == "POS_PATH_INDEX_RAW");
            assert_eq!(has_rx, candidate == "KIA_EV4");
            assert!(
                !inputs.cam.dbc.messages[&0x363]
                    .signals
                    .iter()
                    .any(|s| s.name == "POS_PATH_INDEX_RAW")
            );
        }
    }

    #[test]
    fn ev4_tbt_overlay_decodes_logged_24_byte_frame_with_canfd_checksum() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut inputs = Inputs::new(&path, &canfd("KIA_EV4"), 0).unwrap();
        let data = vec![
            0x7d, 0x39, 0x62, 0x00, 0x00, 0x00, 0x00, 0x00, 0xb2, 0x00, 0x00, 0x00, 0x38, 0x00,
            0xf1, 0x30, 0x31, 0x16, 0x38, 0x00, 0x03, 0x00, 0x00, 0x00,
        ];
        inputs
            .update(&[Packet {
                mono_time: 1_000_000_000,
                frames: vec![openpilot_can::Frame {
                    address: 0x2a3,
                    bus: 0,
                    data,
                }],
            }])
            .unwrap();
        let v = inputs.values(Channel::Pt, "CANFD_NAVI_TBT_2A3").unwrap();
        assert_eq!(v["TBT_DISPLAY_TYPE"], f64::from(0xb2));
        assert_eq!(v["TBT_DISTANCE_TURN_POINT"], 56.);
        assert_eq!(v["TBT_SCALE"], 1.);
        assert_eq!(v["TBT_DIST_DECIMAL"], 3.);
        assert_eq!(v["TBT_NEXT_DISTANCE"], 3.);
        assert_eq!(v["TBT_NEXT_SCALE"], 1.);
        assert_eq!(v["TBT_NEXT_DIST_DECIMAL"], 6.);
    }

    /// Devices run card with the installed rust/bin/radarcan-dbc, which can be
    /// older than the checkout (2026-12-08 Tucson: no NEW_MSG_4B7, card looped).
    #[test]
    fn older_dbc_without_new_stock_navigation_messages_still_starts() {
        let current = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let source = std::fs::read_to_string(&current).unwrap();
        let dropped = [
            "NEW_MSG_4B7",
            "NEW_MSG_4B0",
            "NEW_MSG_4BF",
            "CANFD_NAVI_PROSHORT_094",
            "CANFD_NAVI_RAMP_098",
            "CANFD_NAVI_STUB_09A",
        ];
        let mut skip = false;
        let mut older = String::new();
        for line in source.lines() {
            let trimmed = line.trim_start();
            if trimmed.starts_with("BO_ ") {
                skip = dropped
                    .iter()
                    .any(|name| trimmed.contains(&format!(" {name}:")));
            } else if !trimmed.starts_with("SG_ ") && !trimmed.is_empty() {
                skip = false;
            }
            if !skip {
                older.push_str(line);
                older.push('\n');
            }
        }
        let directory = tempfile::tempdir().unwrap();
        let path = directory.path().join("hyundai_canfd_generated.dbc");
        std::fs::write(&path, older).unwrap();
        for candidate in ["HYUNDAI_TUCSON_4TH_GEN", "KIA_EV4"] {
            let inputs = Inputs::new(&path, &canfd(candidate), 0).unwrap();
            assert!(!inputs.pt.states.contains_key(&0x4B7), "{candidate}");
        }
        let inputs = Inputs::new(&current, &canfd("HYUNDAI_TUCSON_4TH_GEN"), 0).unwrap();
        assert!(inputs.pt.states.contains_key(&0x4BA));
        assert!(inputs.pt.states.contains_key(&0x4B7));
    }

    #[test]
    fn ev4_cam_parser_ignores_retransmit_counter_bursts_unlike_other_cars() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        for candidate in ["KIA_EV4", "KIA_PV5"] {
            let ev4 = candidate == "KIA_EV4";
            let mut inputs = Inputs::new(&path, &canfd(candidate), 1_000_000_000).unwrap();
            inputs.cam.controls_ready = true;
            let mut packer = openpilot_can::packer::Packer::new(Arc::clone(&inputs.cam.dbc));
            let scc_addr = inputs.cam.dbc.names["SCC_CONTROL"];
            let lfa_addr = inputs.cam.dbc.names["LFA_ALT"];
            let bsm_addr = inputs.cam.dbc.names["BLINDSPOTS_REAR_CORNERS"];

            // Observe addresses on bus 2 so capture() registers SCC_CONTROL.
            let seed = Packet {
                mono_time: 1_000_000_000,
                frames: vec![
                    openpilot_can::Frame {
                        address: scc_addr,
                        bus: 2,
                        data: packer.pack("SCC_CONTROL", &[("COUNTER", 0.)], None).unwrap(),
                    },
                    openpilot_can::Frame {
                        address: lfa_addr,
                        bus: 2,
                        data: packer.pack("LFA_ALT", &[("COUNTER", 0.)], None).unwrap(),
                    },
                ],
            };
            inputs.update(&[seed]).unwrap();
            assert!(inputs
                .capture((Channel::Cam, "SCC_CONTROL", "scc_control"), false, 1_000_000_000)
                .unwrap());
            // Mirror monitor::discover_camera_templates adding LFA_ALT directly to inputs.cam.
            inputs.cam.add("LFA_ALT", None, false, 1_000_000_000).unwrap();
            let _ = inputs
                .signal(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", "LEFT_BLOCKED", 1_000_000_000)
                .unwrap();
            assert_eq!(inputs.cam.states[&scc_addr].ignore_counter, ev4);
            assert_eq!(inputs.cam.states[&bsm_addr].ignore_counter, ev4);

            // Repeated EV4 ADAS_DRV burst: dc=0 followed by dc=+2 trips MAX_BAD_COUNTER=5.
            let burst = [1u8, 1, 3, 3, 5, 5, 7, 7];
            for (idx, &counter) in burst.iter().enumerate() {
                let now = 1_000_000_000 + (idx as u64 + 1) * 10_000_000;
                let packet = Packet {
                    mono_time: now,
                    frames: vec![
                        openpilot_can::Frame {
                            address: scc_addr,
                            bus: 2,
                            data: packer
                                .pack("SCC_CONTROL", &[("COUNTER", f64::from(counter))], None)
                                .unwrap(),
                        },
                        openpilot_can::Frame {
                            address: lfa_addr,
                            bus: 2,
                            data: packer
                                .pack("LFA_ALT", &[("COUNTER", f64::from(counter))], None)
                                .unwrap(),
                        },
                    ],
                };
                inputs.update(&[packet]).unwrap();
            }

            assert_eq!(inputs.cam.states[&lfa_addr].ignore_counter, ev4);
            assert!(!inputs.cam.states[&scc_addr].ignore_checksum);
            assert!(!inputs.cam.states[&lfa_addr].ignore_checksum);
            if ev4 {
                assert_eq!(inputs.cam.states[&scc_addr].counter_fail, 0);
                assert_eq!(inputs.cam.states[&lfa_addr].counter_fail, 0);
                assert!(inputs.cam.can_valid());
                assert_eq!(inputs.cam.signal("SCC_CONTROL", "COUNTER").unwrap(), 7.);
                assert_eq!(inputs.cam.signal("LFA_ALT", "COUNTER").unwrap(), 7.);

                // Checksum validation still rejects corrupted frames on EV4 cam bus.
                let mut corrupt = packer
                    .pack("SCC_CONTROL", &[("COUNTER", 9.)], None)
                    .unwrap();
                corrupt[0] ^= 1;
                inputs
                    .update(&[Packet {
                        mono_time: 1_090_000_000,
                        frames: vec![openpilot_can::Frame {
                            address: scc_addr,
                            bus: 2,
                            data: corrupt,
                        }],
                    }])
                    .unwrap();
                assert_eq!(inputs.cam.signal("SCC_CONTROL", "COUNTER").unwrap(), 7.);
            } else {
                assert_eq!(inputs.cam.states[&scc_addr].counter_fail, 5);
                assert_eq!(inputs.cam.states[&lfa_addr].counter_fail, 5);
                assert!(!inputs.cam.can_valid());
            }
        }
    }

    #[test]
    fn capture_with_ignore_counter_resets_prior_counter_fail() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut inputs = Inputs::new(&path, &canfd("KIA_EV6"), 1_000_000_000).unwrap();
        inputs.cam.controls_ready = true;
        let addr = inputs.cam.dbc.names["SCC_CONTROL"];
        let mut packer = openpilot_can::packer::Packer::new(Arc::clone(&inputs.cam.dbc));
        inputs
            .update(&[Packet {
                mono_time: 1_000_000_000,
                frames: vec![openpilot_can::Frame {
                    address: addr,
                    bus: 2,
                    data: packer.pack("SCC_CONTROL", &[("COUNTER", 0.)], None).unwrap(),
                }],
            }])
            .unwrap();
        assert!(inputs
            .capture((Channel::Cam, "SCC_CONTROL", "scc_control"), false, 1_000_000_000)
            .unwrap());
        inputs.cam.states.get_mut(&addr).unwrap().counter_fail = 5;
        assert!(!inputs.cam.can_valid());

        assert!(inputs
            .capture((Channel::Cam, "SCC_CONTROL", "scc_control"), true, 1_050_000_000)
            .unwrap());
        assert!(inputs.cam.states[&addr].ignore_counter);
        assert_eq!(inputs.cam.states[&addr].counter_fail, 0);
        assert!(inputs.cam.can_valid());
    }

    #[test]
    fn genesis_gv80_registers_spas2_template_on_pt() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let inputs = Inputs::new(&path, &canfd("GENESIS_GV80"), 0).unwrap();
        let spas2_addr = inputs.pt.dbc.names["SPAS2"];
        assert!(inputs.pt.states.contains_key(&spas2_addr));
        assert!(inputs.pt.states[&spas2_addr].ignore_alive);
    }

    #[test]
    fn genesis_gv80_pe_registers_overlay_gnss_ramp_and_alt_status() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let inputs = Inputs::new(&path, &canfd("GENESIS_GV80_PE"), 0).unwrap();
        for addr in [0x2d2, 0x2d3, 0x4dc] {
            assert!(
                inputs.pt.states.contains_key(&addr),
                "GENESIS_GV80_PE missing {addr:#x} on pt"
            );
            assert!(
                inputs.pt.states[&addr].enforce_size,
                "GENESIS_GV80_PE {addr:#x} must enforce_size"
            );
        }
        assert!(inputs.pt.states.contains_key(&0x206));
        assert!(inputs.pt.states.contains_key(&0x374));
        assert!(
            inputs
                .alt
                .as_ref()
                .unwrap()
                .states
                .contains_key(&0x380),
            "GENESIS_GV80_PE missing CANFD_NAVI_STATUS_380 on alt"
        );
        // Non-PE GV80 must NOT load the PE overlay 0x2D2/0x2D3/0x4DC.
        let gv80 = Inputs::new(&path, &canfd("GENESIS_GV80"), 0).unwrap();
        for addr in [0x2d2, 0x2d3, 0x4dc] {
            assert!(!gv80.pt.states.contains_key(&addr));
        }
        assert!(gv80.pt.states[&0x4b5].enforce_size);
    }
}
