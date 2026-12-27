use super::{
    bus::Fingerprints,
    config::CarConfig,
    controller::Controller,
    flags as f,
    state::{CanSetup, State},
    Error,
};
use capnp::message::{Builder, HeapAllocator};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::car_state;
use openpilot_params::Params;
use std::{
    collections::VecDeque,
    fs,
    path::{Path, PathBuf},
};

pub struct Setup<'a> {
    pub params_bytes: &'a [u8],
    pub dbc_root: &'a Path,
    pub settings: Params,
    pub fingerprints: &'a Fingerprints,
    pub now_ns: u64,
}

pub struct Hyundai {
    pub state: State,
    pub controller: Controller,
    pub spas: super::spas_signals::SpasSignals,
    spas_logged: (String, f64),
    pub kick: super::kick::Kick,
    kick_logged: &'static str,
    /// `ClassicCgwBlinker` (classic CAN only, opt-in test switch).
    pub cgw: super::cgw_kick::CgwKick,
    cgw_logged: (&'static str, u8),
    /// Recent matching EV4 SPAS2 city pre-signal `(send_ns, request)` (`card._city_signal_sent`).
    city_signal_sent: (u64, u64),
    crossing_lamp: CrossingLamp,
    /// Bluetooth `'blinker'` journal reader (`card.py`: `remote_blinker`).
    remote_blinker: RemoteBlinkerSource,
}

impl Hyundai {
    pub fn new(setup: Setup<'_>) -> Result<Self, Error> {
        let config = CarConfig::decode(setup.params_bytes, &setup.settings)?;
        let path = setup.dbc_root.join(if config.flags & f::CANFD != 0 {
            "hyundai_canfd_generated.dbc"
        } else {
            "hyundai_kia_generic.dbc"
        });
        let state = State::new(
            config,
            setup.settings,
            CanSetup {
                path: &path,
                fingerprints: setup.fingerprints,
                now_ns: setup.now_ns,
            },
        )?;
        let mut controller = Controller::new(&state)?;
        controller.ev4_safety = super::controller::Ev4Safety::from_params_bytes(setup.params_bytes)?;
        let spas = super::spas_signals::SpasSignals::new(
            state.config.flags & f::CANFD_SPAS_BLINKERS != 0,
            state.config.bus.ecan,
            &state.config.candidate,
        );
        let mut kick = super::kick::Kick::new(
            state.config.kick && state.config.flags & f::CANFD != 0,
            state.config.bus,
        );
        controller.kick_configured = kick.configured;
        kick.no_lever = state.config.kick_no_lever;
        if state.config.kick_alt_stalk {
            kick.stalk_address = super::spas::ALT_STALK;
        }
        kick.no_stock = state.config.kick_no_stock;
        let cgw = super::cgw_kick::CgwKick::new(
            state.config.classic_cgw && state.config.flags & f::CANFD == 0,
        );
        Ok(Self {
            state,
            controller,
            spas,
            spas_logged: (String::new(), 0.),
            kick,
            kick_logged: "idle",
            cgw,
            cgw_logged: ("idle", 0),
            city_signal_sent: (0, 0),
            crossing_lamp: CrossingLamp::default(),
            remote_blinker: RemoteBlinkerSource::LiveDefault(setup.now_ns as f64 * 1e-9),
        })
    }

    pub fn apply_prepared_params(&mut self, params_bytes: &[u8]) -> Result<(), Error> {
        self.controller.ev4_safety = super::controller::Ev4Safety::from_params_bytes(params_bytes)?;
        Ok(())
    }

    pub fn update(
        &mut self,
        packets: &[Packet],
        now_ns: u64,
    ) -> Result<Builder<HeapAllocator>, Error> {
        if self.state.config.candidate == "KIA_EV4" {
            self.state.ev4_departure_plan = None;
        }
        let mut message = self.state.update(packets, now_ns)?;
        if self.state.config.candidate == "KIA_EV4" {
            let mut cs = message.get_root::<car_state::Builder<'_>>()?;
            if let Some(request) = city_signal_sent_request(
                self.city_signal_sent,
                now_ns,
                cs.reborrow_as_reader().get_can_valid(),
                self.controller.city_request(),
            ) {
                cs.set_city_signal_sent_request(request);
                self.state.commit(cs.into_reader())?;
            }
        }
        let now = now_ns as f64 * 1e-9;
        self.spas.observe(packets, now);
        if self.kick.configured {
            self.kick.refresh(&self.state.settings, now);
            self.kick
                .observe(packets, message.get_root::<car_state::Builder<'_>>()?, now);
        }
        if self.cgw.configured {
            self.cgw.refresh(&self.state.settings, now);
            self.cgw.observe(packets, now);
        }
        if self.crossing_lamp.direction != 0 {
            self.crossing_lamp
                .observe(message.get_root::<car_state::Builder<'_>>()?, now_ns);
        }
        Ok(message)
    }
    pub fn apply(&mut self, input: super::ApplyInput<'_>) -> Result<super::ApplyOutput, Error> {
        let mut spas_sends = Vec::new();
        if self.spas.enabled {
            if let Some(subscribers) = input.subscribers {
                let now = input.now_ns as f64 * 1e-9;
                let cs = self
                    .state
                    .out
                    .get_root_as_reader::<car_state::Reader<'_>>()?;
                spas_sends = self.spas.update(super::spas_signals::Inputs {
                    cs,
                    subscribers,
                    settings: &self.state.settings,
                    now,
                    initialized: input.initialized,
                    controller_frame: u64::from(self.controller.frame),
                    writer: &mut self.controller.writer,
                    bus: self.state.config.bus,
                })?;
                // carrot card.py: CC.hudControl.physicalBlinkerHold = hold_value.
                self.controller.external_hold = self.spas.hold_value;
                self.log_spas(cs_blinkers(&self.state)?, now);
            }
        }
        if !self.spas.enabled {
            // controlsd's physical-hold.json lease (B1 path, carrot physical.py).
            self.controller.external_hold =
                input.control.get_hud_control()?.get_physical_blinker_hold();
        }
        let now = input.now_ns as f64 * 1e-9;
        let sub_now = input.monotonic_ns as f64 * 1e-9;
        if self.kick.configured {
            // carrot card.py `kick_valid` (t.receive_time uses monotonic_ns, not replay now_ns).
            let fresh = |name: &str| topic_fresh(input.subscribers, name, sub_now, 0.2);
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            let valid = cs.get_can_valid()
                && !input.impact_reboot
                && input.model.is_some()
                && fresh("carControl")
                && fresh("modelV2");
            self.kick.update(valid, now);
            // carrot 5ab1b474d: the model lane phase only while the kick inputs
            // are valid.
            let lane = input
                .model
                .filter(|_| valid)
                .and_then(|model| {
                    use openpilot_cereal::log_capnp::{LaneChangeDirection, LaneChangeState};
                    let meta = model.get_meta().ok()?;
                    let phase = match meta.get_lane_change_state().ok()? {
                        LaneChangeState::Off => "off",
                        LaneChangeState::PreLaneChange => "preLaneChange",
                        LaneChangeState::LaneChangeStarting => "laneChangeStarting",
                        LaneChangeState::LaneChangeFinishing => "laneChangeFinishing",
                    };
                    let direction = match meta.get_lane_change_direction().ok()? {
                        LaneChangeDirection::Left => "left",
                        LaneChangeDirection::Right => "right",
                        LaneChangeDirection::None => "none",
                    };
                    Some(super::bluetooth_tap::LaneState { phase, direction })
                })
                .unwrap_or(super::bluetooth_tap::LaneState::UNKNOWN);
            let lateral_active = input.control.get_lat_active();
            match input.subscribers {
                Some(subs) => {
                    self.kick.request(
                        cs,
                        now,
                        input.initialized,
                        subs,
                        &self.state.settings,
                        lane,
                        lateral_active,
                    )?;
                }
                None => self.kick.direction = 0,
            }
            // The SPAS lease path owns APRK when it is on; an idle state
            // still gives the ECU back after the Kick was switched off.
            if self.kick.test_status != self.kick_logged {
                self.kick_logged = self.kick.test_status;
                self.state.inputs.diagnostics.logs.push(crate::core::VehicleLog {
                    level: crate::query::DiagnosticLevel::Info,
                    message: format!(
                        "hyundai_kick_test status={} direction={} output_ready={} no_lever={}",
                        self.kick.test_status,
                        self.kick.direction,
                        self.kick.output_ready,
                        self.kick.no_lever
                    ),
                });
            }
            if self.state.config.flags & f::CANFD_SPAS_BLINKERS == 0 && self.kick.aprk_running() {
                spas_sends.extend(self.kick.aprk_blinkers(
                    &mut self.controller.writer,
                    cs,
                    self.controller.frame,
                )?);
            }
        }
        if self.cgw.configured {
            let fresh = |name: &str| topic_fresh(input.subscribers, name, sub_now, 0.2);
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            let valid = cs.get_can_valid()
                && !input.impact_reboot
                && input.model.is_some()
                && fresh("carControl")
                && fresh("modelV2");
            self.cgw.update(valid, now);
            match input.subscribers {
                Some(subs) => {
                    self.cgw
                        .request(cs, now, input.initialized, subs, &self.state.settings)?;
                }
                None => self.cgw.direction = 0,
            }
        }
        let engaged = input.control.get_enabled();
        let lat_active = input.control.get_lat_active();
        let send_ns = input.monotonic_ns;
        let crossing_ns = input.now_ns; // Same clock as update(), including replay.
        if self.state.config.candidate == "KIA_EV4" {
            if let Some(subscribers) = input.subscribers {
                let cs = self
                    .state
                    .out
                    .get_root_as_reader::<car_state::Reader<'_>>()?;
                let sub_now = input.monotonic_ns as f64 * 1e-9;
                self.state.ev4_departure_plan =
                    if cs.get_standstill() && input.control.get_long_active() {
                        super::ev4_lead_restart::restart_plan(subscribers, sub_now)
                    } else {
                        None
                    };
            }
        }
        let isolation_mask = input
            .model
            .and_then(|model| model.get_meta().ok())
            .map(|meta| meta.get_indicator_isolation_mask());
        self.poll_remote_blinker_for_apply(input.subscribers.is_some(), send_ns as f64 * 1e-9)?;
        let mut output = self.controller.apply(&mut self.state, input)?;
        if !spas_sends.is_empty() {
            spas_sends.append(&mut output.can);
            output.can = spas_sends;
        }
        if self.kick.configured {
            output.can = self
                .kick
                .isolate(std::mem::take(&mut output.can), isolation_mask, now);
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            self.kick.feedback(cs, now, &output.can);
        }
        if self.cgw.configured {
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            let frames = self
                .cgw
                .frames(cs, engaged, isolation_mask, now, &self.state.settings);
            self.cgw.feedback(now, &frames);
            output.can.extend(frames);
            self.log_cgw();
        }
        let side = self.controller.blinker_side();
        if self.controller.aprk.driver_crossing_pulse()
            && matches!(side, 3 | 4)
            && matching_spas2_sent(&output.can, self.state.config.bus.ecan, side)
        {
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            self.crossing_lamp.sent(side - 2, cs, crossing_ns);
        }
        let request = self.controller.city_request();
        if request != 0 && lat_active {
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            if cs.get_can_valid()
                && matching_spas2_sent(
                    &output.can,
                    self.state.config.bus.ecan,
                    self.controller.blinker_side(),
                )
            {
                self.city_signal_sent = (send_ns, request);
            }
        }
        Ok(output)
    }
    /// One line per status or side change, so a drive or parked test can be
    /// read back from the rlog.
    fn log_cgw(&mut self) {
        let c = &self.cgw;
        if (c.status, c.direction) != self.cgw_logged {
            self.state
                .inputs
                .diagnostics
                .logs
                .push(crate::core::VehicleLog {
                    level: crate::query::DiagnosticLevel::Info,
                    message: format!(
                        "hyundai_classic_cgw status={} direction={} sent={} test={} lamp_sent={}",
                        c.status, c.direction, c.sent, c.test_value, c.lamp_sent
                    ),
                });
            self.cgw_logged = (c.status, c.direction);
        }
    }
    /// carrot card.py `cloudlog.event('hyundai_spas', ...)`: on every status
    /// change, and once a second while a session or a parked trial runs.
    fn log_spas(&mut self, blinkers: (bool, bool), now: f64) {
        let s = &self.spas;
        let running = s.session.state != super::spas::State::Idle
            || (s.test_direct && s.test_request.is_some());
        if s.status != self.spas_logged.0 || (running && now >= self.spas_logged.1) {
            self.state.inputs.diagnostics.logs.push(crate::core::VehicleLog {
                level: crate::query::DiagnosticLevel::Info,
                message: format!(
                    "hyundai_spas state={} reason={} request={:?} direction={:?} left={} right={} hold={} trial={} trial_status={} restored_ack={} stock_resumed={}",
                    s.session.state.name(),
                    s.session.reason,
                    s.session.request(),
                    s.session.direction(),
                    blinkers.0,
                    blinkers.1,
                    s.hold_value,
                    s.test_setting,
                    s.status,
                    s.session.restore_ack,
                    s.session.stock_resumed,
                ),
            });
            self.spas_logged = (s.status.clone(), now + 1.);
        }
    }
    pub fn init(&mut self, io: &mut impl crate::firmware_query::StartupIo) -> Result<(), Error> {
        super::startup::init(&mut self.state, io)
    }
    pub fn deinit(&mut self, _io: &mut impl crate::firmware_query::StartupIo) -> Result<(), Error> {
        Ok(())
    }
    pub fn set_soft_hold(&mut self, active: i16) {
        self.state.soft_hold = active;
    }
    pub fn remote_blinker(&self) -> u8 {
        self.controller.remote_blinker()
    }
    pub fn set_remote_blinker(&mut self, value: u8) {
        self.controller.set_remote_blinker(value);
    }
    /// Override or disable the Bluetooth `'blinker'` journal root.
    /// Pass `Some(dir)` for an isolated root in tests/harnesses or `None` to disable.
    pub fn set_remote_blinker_root(&mut self, root: Option<&Path>, started: f64) {
        self.remote_blinker = match root {
            Some(root) => RemoteBlinkerSource::Custom(RemoteBlinkerReader::new(root, started)),
            None => RemoteBlinkerSource::Disabled,
        };
    }
    /// Poll a configured Bluetooth `'blinker'` journal once at `now_s` (monotonic seconds).
    pub fn poll_remote_blinker(&mut self, now_s: f64) -> Result<(), Error> {
        self.poll_remote_blinker_for_apply(false, now_s)
    }
    fn poll_remote_blinker_for_apply(
        &mut self,
        has_subscribers: bool,
        now_s: f64,
    ) -> Result<(), Error> {
        let action = match &mut self.remote_blinker {
            RemoteBlinkerSource::LiveDefault(started) if has_subscribers => {
                let root = std::env::var_os("CARROT_COMMAND_ROOT")
                    .filter(|value| !value.is_empty())
                    .map(PathBuf::from)
                    .unwrap_or_else(|| PathBuf::from(openpilot_blink::remote::RUNTIME));
                let mut reader = RemoteBlinkerReader::new(&root, *started);
                let action = reader.read(now_s);
                self.remote_blinker = RemoteBlinkerSource::Live(reader);
                action
            }
            RemoteBlinkerSource::Live(reader) if has_subscribers => reader.read(now_s),
            RemoteBlinkerSource::Custom(reader) => reader.read(now_s),
            RemoteBlinkerSource::LiveDefault(_)
            | RemoteBlinkerSource::Live(_)
            | RemoteBlinkerSource::Disabled => None,
        };
        if let Some(action) = action {
            apply_remote_blinker_action(action, &mut self.controller, &self.state.settings)?;
        }
        Ok(())
    }
    pub fn commit_state(&mut self, state: car_state::Reader<'_>) -> Result<(), Error> {
        self.state.commit(state)
    }
    pub fn take_param_writes(&mut self) -> Vec<(String, Vec<u8>)> {
        std::mem::take(&mut self.state.param_writes)
    }
    pub fn take_diagnostics(&mut self) -> Vec<String> {
        let mut lines = std::mem::take(&mut self.state.inputs.diagnostics.prints);
        lines.append(&mut self.controller.buttons.diagnostics);
        lines
    }
    pub fn take_logs(&mut self) -> Vec<crate::core::VehicleLog> {
        let mut logs = std::mem::take(&mut self.state.inputs.diagnostics.logs);
        logs.append(&mut self.controller.steering.logs);
        logs
    }
    pub fn take_warnings(&mut self) -> Vec<String> {
        let mut warnings = std::mem::take(&mut self.state.inputs.diagnostics.warnings);
        if let Some(stopping) = &mut self.controller.stopping {
            warnings.append(&mut stopping.warnings);
        }
        warnings
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RemoteBlinkerAction {
    Left,
    Right,
    Hazard,
    HazardFast,
}

#[cfg(unix)]
type FileStamp = (u64, u64, i64, i64, u64);
#[cfg(not(unix))]
type FileStamp = (Option<std::time::SystemTime>, u64);

fn file_stamp(path: &Path) -> Option<FileStamp> {
    let meta = fs::metadata(path).ok()?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        Some((
            meta.dev(),
            meta.ino(),
            meta.mtime(),
            meta.mtime_nsec(),
            meta.len(),
        ))
    }
    #[cfg(not(unix))]
    {
        Some((meta.modified().ok(), meta.len()))
    }
}

/// Port of `openpilot.selfdrive.ssikssik.bluetooth.model.CommandReader('blinker')`.
struct RemoteBlinkerReader {
    path: PathBuf,
    learning_path: PathBuf,
    cancelled_path: PathBuf,
    started: f64,
    seen: VecDeque<String>,
    last_check: Option<f64>,
    stamp: Option<FileStamp>,
}

impl RemoteBlinkerReader {
    fn new(root: &Path, started: f64) -> Self {
        Self {
            path: root.join("blinker.json"),
            learning_path: root.join("learn.json"),
            cancelled_path: root.join("cancelled.json"),
            started,
            seen: VecDeque::with_capacity(128),
            last_check: None,
            stamp: None,
        }
    }

    fn read(&mut self, now: f64) -> Option<RemoteBlinkerAction> {
        self.read_with(now, read_json)
    }

    fn read_with(
        &mut self,
        now: f64,
        mut load: impl FnMut(&Path) -> Option<serde_json::Value>,
    ) -> Option<RemoteBlinkerAction> {
        if !now.is_finite() {
            return None;
        }
        if self.last_check.is_some_and(|prev| now - prev < 0.02) {
            return None;
        }
        self.last_check = Some(now);
        let stamp = file_stamp(&self.path)?;
        if self.stamp == Some(stamp) {
            return None;
        }
        self.stamp = None;
        let payload = load(&self.path)?;
        if !payload.is_object() {
            return None;
        }
        let messages: &[serde_json::Value] = match payload.get("events") {
            Some(serde_json::Value::Array(values)) => values.as_slice(),
            Some(_) => return None,
            None => std::slice::from_ref(&payload),
        };
        let mut auxiliary: Option<(Option<serde_json::Value>, Option<serde_json::Value>)> = None;
        for message in messages.iter().skip(messages.len().saturating_sub(64)) {
            if let Some(action) = self.consume(message, now, &mut auxiliary, &mut load) {
                return Some(action);
            }
        }
        self.stamp = Some(stamp);
        None
    }

    fn consume(
        &mut self,
        message: &serde_json::Value,
        now: f64,
        auxiliary: &mut Option<(Option<serde_json::Value>, Option<serde_json::Value>)>,
        load: &mut impl FnMut(&Path) -> Option<serde_json::Value>,
    ) -> Option<RemoteBlinkerAction> {
        let object = message.as_object()?;
        let id = object.get("id")?.as_str()?;
        if self.seen.iter().any(|seen| seen.as_str() == id) {
            return None;
        }
        if self.seen.len() == 128 {
            self.seen.pop_front();
        }
        self.seen.push_back(id.to_owned());
        let created = match object.get("time") {
            Some(value) => json_number(value)?,
            None => 0.0,
        };
        if !(self.started <= created && created <= now) || now - created > 0.4 {
            return None;
        }
        // Most polls are empty or already consumed. Never reuse permission
        // information across polls, even for repeated presses from one device.
        let (learning, cancelled) = auxiliary
            .get_or_insert_with(|| (load(&self.learning_path), load(&self.cancelled_path)));
        let address = object.get("address");
        let cutoff = cancelled
            .as_ref()
            .and_then(serde_json::Value::as_object)
            .and_then(|map| {
                address
                    .and_then(serde_json::Value::as_str)
                    .and_then(|key| map.get(key))
            })
            .and_then(json_number)
            .unwrap_or(0.0);
        if created <= cutoff {
            return None;
        }
        if learning.as_ref().is_some_and(|learning| {
            learning.is_object()
                && same_address(learning.get("address"), address)
                && learning
                    .get("until")
                    .and_then(json_number)
                    .is_some_and(|until| until > now)
        }) {
            return None;
        }
        match object.get("action").and_then(serde_json::Value::as_str)? {
            "blinkerLeft" => Some(RemoteBlinkerAction::Left),
            "blinkerRight" => Some(RemoteBlinkerAction::Right),
            "hazard" => Some(RemoteBlinkerAction::Hazard),
            "hazardFast" => Some(RemoteBlinkerAction::HazardFast),
            _ => None,
        }
    }
}

enum RemoteBlinkerSource {
    /// Live runtime: lazily open `/dev/shm/carrot-bluetooth` (or `CARROT_COMMAND_ROOT`)
    /// on the first live `apply` (`input.subscribers.is_some()`). Offline replay passes
    /// `subscribers: None` and never touches `/dev/shm`.
    LiveDefault(f64),
    /// Active reader opened for live runtime; only polls when `input.subscribers.is_some()`.
    Live(RemoteBlinkerReader),
    /// Explicit isolated reader (tests/harnesses).
    Custom(RemoteBlinkerReader),
    /// Explicitly disabled.
    Disabled,
}

fn apply_remote_blinker_action(
    action: RemoteBlinkerAction,
    controller: &mut Controller,
    settings: &Params,
) -> Result<(), Error> {
    match action {
        RemoteBlinkerAction::Left => controller.set_remote_blinker(3),
        RemoteBlinkerAction::Right => controller.set_remote_blinker(4),
        RemoteBlinkerAction::Hazard => toggle_canfd_hazard_test(settings, 1)?,
        RemoteBlinkerAction::HazardFast => toggle_canfd_hazard_test(settings, 2)?,
    }
    Ok(())
}

fn toggle_canfd_hazard_test(settings: &Params, mode: i32) -> Result<(), Error> {
    let current = super::parameters::setting_int(settings, "CanfdHazardTest")?;
    let next = if current == mode { 0 } else { mode };
    settings.put("CanfdHazardTest", next.to_string().as_bytes())?;
    Ok(())
}

fn read_json(path: &Path) -> Option<serde_json::Value> {
    fs::read_to_string(path)
        .ok()
        .and_then(|text| serde_json::from_str(&text).ok())
}

fn json_number(value: &serde_json::Value) -> Option<f64> {
    match value {
        serde_json::Value::Number(number) => number.as_f64().filter(|v| v.is_finite()),
        serde_json::Value::Bool(flag) => Some(f64::from(u8::from(*flag))),
        _ => None,
    }
}

fn same_address(
    left: Option<&serde_json::Value>,
    right: Option<&serde_json::Value>,
) -> bool {
    match (left, right) {
        (None | Some(serde_json::Value::Null), None | Some(serde_json::Value::Null)) => true,
        (Some(serde_json::Value::String(l)), Some(serde_json::Value::String(r))) => l == r,
        _ => left
            .and_then(json_number)
            .zip(right.and_then(json_number))
            .is_some_and(|(l, r)| l == r),
    }
}

fn cs_blinkers(state: &State) -> Result<(bool, bool), Error> {
    let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
    Ok((cs.get_left_blinker(), cs.get_right_blinker()))
}

const CITY_SIGNAL_SENT_MAX_AGE_NS: u64 = 150_000_000;

fn topic_fresh(
    subscribers: Option<&openpilot_messaging::state::State>,
    name: &str,
    monotonic_s: f64,
    max_age_s: f64,
) -> bool {
    subscribers.is_some_and(|subs| {
        subs.topic(name).is_ok_and(|t| {
            t.valid && t.alive && (0. ..max_age_s).contains(&(monotonic_s - t.receive_time))
        })
    })
}

/// Only tag final, matching steering-triggered SPAS2 frames. The physical
/// lever is authoritative; its counter also catches a press during a dark phase.
#[derive(Default)]
struct CrossingLamp {
    direction: u8,
    count: u8,
    last_ns: u64,
}

impl CrossingLamp {
    fn count(&self, cs: car_state::Reader<'_>) -> u8 {
        if self.direction == 1 {
            cs.get_left_blinker_stalk_count()
        } else {
            cs.get_right_blinker_stalk_count()
        }
    }

    fn sent(&mut self, direction: u8, cs: car_state::Reader<'_>, now_ns: u64) {
        self.direction = direction;
        self.count = self.count(cs);
        self.last_ns = now_ns;
    }

    fn observe(&mut self, mut cs: car_state::Builder<'_>, now_ns: u64) {
        let car = cs.reborrow_as_reader();
        let valid = car.get_can_valid() && !car.get_can_timeout();
        if valid && self.count(car) != self.count {
            self.direction = 0;
            return;
        }
        let lit = if self.direction == 1 {
            car.get_left_blinker()
        } else {
            car.get_right_blinker()
        };
        // A blink's dark phase or missing CAN does not end ownership. Keep
        // tracking after the toggle is switched off until the physical tail ends.
        if lit || !valid {
            self.last_ns = now_ns;
        } else if now_ns.saturating_sub(self.last_ns) > 1_000_000_000 {
            self.direction = 0;
            return;
        }
        cs.set_auto_turn_signal_direction(self.direction);
        cs.set_auto_turn_signal_status("driver_crossing");
    }
}

fn matching_spas2_sent(frames: &[openpilot_can::Frame], ecan: u8, blinker_side: u8) -> bool {
    frames.iter().any(|frame| {
        frame.address == 0x16A
            && frame.bus == ecan
            && frame.data.len() == 32
            && (frame.data[16] >> 5) == blinker_side
    })
}

fn city_signal_sent_request(
    sent: (u64, u64),
    now_ns: u64,
    can_valid: bool,
    current_request: u64,
) -> Option<u64> {
    let (stamp, request) = sent;
    (request != 0
        && can_valid
        && now_ns >= stamp
        && now_ns - stamp < CITY_SIGNAL_SENT_MAX_AGE_NS
        && request == current_request)
        .then_some(request)
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_can::Frame;

    #[test]
    fn topic_fresh_uses_monotonic_clock_domain_not_replay_now_ns() {
        let mut state = openpilot_messaging::state::State::new(
            &["carControl"],
            openpilot_messaging::state::Options::default(),
        )
        .unwrap();
        let mut event = capnp::message::Builder::new_default();
        {
            let mut root = event.init_root::<openpilot_cereal::log_capnp::event::Builder<'_>>();
            root.set_valid(true);
            root.set_log_mono_time(1_000_000_000);
            let _ = root.init_car_control();
        }
        let bytes = capnp::serialize::write_message_to_words(&event);
        state
            .update_with_clock(&[bytes], || 100.0)
            .unwrap();
        // Replay/boottime clock (e.g. 500.0) diverges from receive_time (100.0),
        // while monotonic_s (100.05) stays within the 0.2 s freshness window.
        assert!(topic_fresh(Some(&state), "carControl", 100.05, 0.2));
        assert!(!topic_fresh(Some(&state), "carControl", 500.0, 0.2));
        assert!(!topic_fresh(Some(&state), "carControl", 100.25, 0.2));
    }

    #[test]
    fn steering_lamp_tail_honours_only_same_side_stalk_and_valid_dark_interval() {
        let mut msg = Builder::new_default();
        let mut cs = msg.init_root::<car_state::Builder>();
        let mut tag = CrossingLamp::default();
        tag.sent(2, cs.reborrow_as_reader(), 0);
        cs.set_right_blinker(true);
        tag.observe(cs.reborrow(), 300_000_000);
        assert_eq!(cs.reborrow_as_reader().get_auto_turn_signal_direction(), 2);
        let status = cs.reborrow_as_reader().get_auto_turn_signal_status().unwrap();
        assert_eq!(status.to_str().unwrap(), "driver_crossing");
        cs.set_right_blinker(false);
        cs.set_left_blinker_stalk_count(1);
        cs.set_can_valid(true);
        tag.observe(cs.reborrow(), 1_300_000_000);
        assert_eq!(tag.direction, 2);
        cs.set_can_valid(false);
        tag.observe(cs.reborrow(), 1_400_000_000);
        assert_eq!(tag.direction, 2);
        cs.set_can_valid(true);
        tag.observe(cs.reborrow(), 1_500_000_000);
        assert_eq!(tag.direction, 2);
        tag.observe(cs.reborrow(), 2_510_000_000);
        assert_eq!(tag.direction, 0);
        tag.sent(2, cs.reborrow_as_reader(), 3_000_000_000);
        cs.set_right_blinker_stalk_count(1);
        tag.observe(cs.reborrow(), 3_010_000_000);
        assert_eq!(tag.direction, 0);
    }

    #[test]
    fn city_signal_sent_matches_final_spas2_packet_and_freshness_window() {
        let mut data = vec![0u8; 32];
        data[16] = 4 << 5; // right blinker (side = 4)
        let frame = Frame {
            address: 0x16A,
            bus: 0,
            data,
        };
        assert!(matching_spas2_sent(&[frame.clone()], 0, 4));
        assert!(!matching_spas2_sent(&[frame.clone()], 0, 3));
        assert!(!matching_spas2_sent(&[frame.clone()], 1, 4));
        let mut short = frame;
        short.data.pop();
        assert!(!matching_spas2_sent(&[short], 0, 4));

        let sent = (1_000_000_000_u64, 42_u64);
        assert_eq!(
            city_signal_sent_request(sent, 1_149_999_999, true, 42),
            Some(42)
        );
        assert_eq!(
            city_signal_sent_request(sent, 1_150_000_000, true, 42),
            None
        );
        assert_eq!(city_signal_sent_request(sent, 999_999_999, true, 42), None);
        assert_eq!(
            city_signal_sent_request(sent, 1_010_000_000, false, 42),
            None
        );
        assert_eq!(
            city_signal_sent_request(sent, 1_010_000_000, true, 99),
            None
        );
        assert_eq!(
            city_signal_sent_request((1_000_000_000, 0), 1_010_000_000, true, 0),
            None
        );
    }

    fn test_hyundai_ev4(params_dir: &Path) -> Hyundai {
        let settings = Params::open(params_dir, "d").unwrap();
        let params_msg = Hyundai::parameters(super::super::ParamsInput {
            candidate: "KIA_EV4",
            fingerprints: &[],
            firmware: &[],
            alpha_long: false,
            is_release: false,
            settings: &settings,
        })
        .unwrap();
        let params_bytes = capnp::serialize::write_message_to_words(&params_msg);
        let dbc_root =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../opendbc_repo/opendbc/dbc");
        Hyundai::new(Setup {
            params_bytes: &params_bytes,
            dbc_root: &dbc_root,
            settings: Params::open(params_dir, "d").unwrap(),
            fingerprints: &[],
            now_ns: 9_000_000_000,
        })
        .unwrap()
    }

    fn write_blinker_json(dir: &Path, seq: u32, body: &str) {
        let tmp = dir.join(format!("blinker.{seq}.tmp"));
        fs::write(&tmp, body).unwrap();
        fs::rename(&tmp, dir.join("blinker.json")).unwrap();
    }

    #[test]
    fn remote_blinker_actions_update_controller_and_toggle_canfd_hazard_test() {
        let params_dir = tempfile::tempdir().unwrap();
        let cmd_dir = tempfile::tempdir().unwrap();
        let mut hyundai = test_hyundai_ev4(params_dir.path());
        hyundai.set_remote_blinker_root(Some(cmd_dir.path()), 9.0);
        let hazard = |h: &Hyundai| {
            super::super::parameters::setting_int(&h.state.settings, "CanfdHazardTest").unwrap()
        };

        // blinkerLeft -> 3, blinkerRight -> 4, CanfdHazardTest stays 0.
        write_blinker_json(
            cmd_dir.path(),
            1,
            r#"{"events": [
                {"id": "e1", "time": 10.0, "action": "blinkerLeft"},
                {"id": "e2", "time": 10.0, "action": "blinkerRight"}
            ]}"#,
        );
        hyundai.poll_remote_blinker(10.05).unwrap();
        assert_eq!(hyundai.remote_blinker(), 3);
        assert_eq!(hazard(&hyundai), 0);

        hyundai.poll_remote_blinker(10.08).unwrap();
        assert_eq!(hyundai.remote_blinker(), 4);
        assert_eq!(hazard(&hyundai), 0);
        hyundai.set_remote_blinker(0);

        // hazard toggle: 0 -> 1 -> (idle poll stays 1) -> 0.
        write_blinker_json(
            cmd_dir.path(),
            2,
            r#"{"events": [{"id": "h1", "time": 11.0, "action": "hazard"}]}"#,
        );
        hyundai.poll_remote_blinker(11.05).unwrap();
        assert_eq!(hazard(&hyundai), 1);
        assert_eq!(hyundai.remote_blinker(), 0);
        hyundai.poll_remote_blinker(11.10).unwrap();
        assert_eq!(hazard(&hyundai), 1);

        write_blinker_json(
            cmd_dir.path(),
            3,
            r#"{"events": [{"id": "h2", "time": 11.2, "action": "hazard"}]}"#,
        );
        hyundai.poll_remote_blinker(11.25).unwrap();
        assert_eq!(hazard(&hyundai), 0);

        // hazardFast toggle: 0 -> 2 -> 0.
        write_blinker_json(
            cmd_dir.path(),
            4,
            r#"{"events": [
                {"id": "f1", "time": 12.0, "action": "hazardFast"},
                {"id": "f2", "time": 12.0, "action": "hazardFast"}
            ]}"#,
        );
        hyundai.poll_remote_blinker(12.05).unwrap();
        assert_eq!(hazard(&hyundai), 2);
        hyundai.poll_remote_blinker(12.08).unwrap();
        assert_eq!(hazard(&hyundai), 0);

        // Switch hazard -> hazardFast -> hazard -> hazard (0 -> 1 -> 2 -> 1 -> 0).
        write_blinker_json(
            cmd_dir.path(),
            5,
            r#"{"events": [
                {"id": "s1", "time": 13.0, "action": "hazard"},
                {"id": "s2", "time": 13.0, "action": "hazardFast"},
                {"id": "s3", "time": 13.0, "action": "hazard"},
                {"id": "s4", "time": 13.0, "action": "hazard"}
            ]}"#,
        );
        hyundai.poll_remote_blinker(13.05).unwrap();
        assert_eq!(hazard(&hyundai), 1);
        hyundai.poll_remote_blinker(13.08).unwrap();
        assert_eq!(hazard(&hyundai), 2);
        hyundai.poll_remote_blinker(13.11).unwrap();
        assert_eq!(hazard(&hyundai), 1);
        hyundai.poll_remote_blinker(13.14).unwrap();
        assert_eq!(hazard(&hyundai), 0);
    }

    #[test]
    fn remote_blinker_reader_filters_startup_expired_cancelled_and_learning() {
        let dir = tempfile::tempdir().unwrap();
        let mac = "AA:BB:CC:DD:EE:FF";
        fs::write(dir.path().join("cancelled.json"), format!(r#"{{"{mac}": 10.05}}"#)).unwrap();
        fs::write(
            dir.path().join("learn.json"),
            r#"{"address": "11:22:33:44:55:66", "until": 10.5}"#,
        )
        .unwrap();
        write_blinker_json(
            dir.path(),
            1,
            &format!(
                r#"{{"events": [
                    {{"id": "startup", "time": 8.9, "action": "blinkerLeft"}},
                    {{"id": "expired", "time": 9.5, "action": "blinkerLeft"}},
                    {{"id": "cancelled", "time": 10.05, "address": "{mac}", "action": "blinkerLeft"}},
                    {{"id": "learning", "time": 10.1, "address": "11:22:33:44:55:66", "action": "blinkerRight"}},
                    {{"id": "good1", "time": 10.1, "address": "{mac}", "action": "blinkerLeft"}},
                    {{"id": "good2", "time": 10.1, "address": "{mac}", "action": "hazardFast"}}
                ]}}"#
            ),
        );
        let mut reader = RemoteBlinkerReader::new(dir.path(), 9.0);
        assert_eq!(reader.read(10.2), Some(RemoteBlinkerAction::Left));
        // Inside 20 ms throttle window, returns None.
        assert_eq!(reader.read(10.21), None);
        assert_eq!(reader.read(10.23), Some(RemoteBlinkerAction::HazardFast));
        // Exhausted: duplicate IDs never fire again.
        assert_eq!(reader.read(10.26), None);
    }

    #[test]
    fn remote_blinker_reader_skips_auxiliary_reads_when_idle_or_expired() {
        let dir = tempfile::tempdir().unwrap();
        let mut reader = RemoteBlinkerReader::new(dir.path(), 10.0);
        let mut reads = Vec::new();
        let poll = |reader: &mut RemoteBlinkerReader, now: f64, reads: &mut Vec<String>| {
            reader.read_with(now, |path| {
                reads.push(path.file_name().unwrap().to_string_lossy().into_owned());
                read_json(path)
            })
        };

        // Empty journal: only blinker.json is read.
        write_blinker_json(dir.path(), 1, r#"{"events": []}"#);
        assert_eq!(poll(&mut reader, 10.0, &mut reads), None);
        assert_eq!(reads, vec!["blinker.json"]);

        // Expired command: still skips learn.json and cancelled.json.
        write_blinker_json(
            dir.path(),
            2,
            r#"{"events": [{"id": "old", "time": 10.0, "address": "pad", "action": "blinkerLeft"}]}"#,
        );
        assert_eq!(poll(&mut reader, 10.5, &mut reads), None);
        assert_eq!(reads, vec!["blinker.json", "blinker.json"]);

        // Fresh command: loads learn.json and cancelled.json lazily once for this poll.
        write_blinker_json(
            dir.path(),
            3,
            r#"{"events": [{"id": "fresh1", "time": 11.0, "address": "pad", "action": "blinkerLeft"}]}"#,
        );
        assert_eq!(
            poll(&mut reader, 11.1, &mut reads),
            Some(RemoteBlinkerAction::Left)
        );
        assert_eq!(
            &reads[reads.len() - 3..],
            &["blinker.json", "learn.json", "cancelled.json"]
        );

        // Next poll sees only already-consumed IDs -> skips auxiliary reads.
        reads.clear();
        assert_eq!(poll(&mut reader, 11.15, &mut reads), None);
        assert_eq!(reads, vec!["blinker.json"]);

        // New fresh command rechecks cancelled.json/learn.json (never cached across polls).
        write_blinker_json(
            dir.path(),
            4,
            r#"{"events": [{"id": "fresh2", "time": 11.2, "address": "pad", "action": "blinkerRight"}]}"#,
        );
        fs::write(dir.path().join("cancelled.json"), r#"{"pad": 11.21}"#).unwrap();
        assert_eq!(poll(&mut reader, 11.25, &mut reads), None);
        assert_eq!(
            &reads[reads.len() - 3..],
            &["blinker.json", "learn.json", "cancelled.json"]
        );

        // Clearing cancelled.json cannot replay the consumed command, and skips auxiliary reads.
        reads.clear();
        fs::write(dir.path().join("cancelled.json"), "{}").unwrap();
        assert_eq!(poll(&mut reader, 11.30, &mut reads), None);
        assert!(reads.is_empty());

        // Multiple fresh unseen events in one poll load auxiliary files at most once.
        write_blinker_json(
            dir.path(),
            5,
            r#"{"events": [
                {"id": "bad_action", "time": 11.35, "address": "pad", "action": "unknown"},
                {"id": "fresh3", "time": 11.35, "address": "pad", "action": "blinkerRight"}
            ]}"#,
        );
        assert_eq!(
            poll(&mut reader, 11.40, &mut reads),
            Some(RemoteBlinkerAction::Right)
        );
        assert_eq!(reads, vec!["blinker.json", "learn.json", "cancelled.json"]);
    }

    #[test]
    fn offline_apply_without_subscribers_never_opens_live_remote_blinker() {
        let params_dir = tempfile::tempdir().unwrap();
        let mut hyundai = test_hyundai_ev4(params_dir.path());
        assert!(matches!(
            hyundai.remote_blinker,
            RemoteBlinkerSource::LiveDefault(_)
        ));
        hyundai.poll_remote_blinker_for_apply(false, 10.1).unwrap();
        assert!(matches!(
            hyundai.remote_blinker,
            RemoteBlinkerSource::LiveDefault(_)
        ));
        assert_eq!(hyundai.remote_blinker(), 0);
        assert_eq!(
            super::super::parameters::setting_int(&hyundai.state.settings, "CanfdHazardTest")
                .unwrap(),
            0
        );

        hyundai.set_remote_blinker_root(None, 9.0);
        assert!(matches!(
            hyundai.remote_blinker,
            RemoteBlinkerSource::Disabled
        ));
        hyundai.poll_remote_blinker_for_apply(true, 10.2).unwrap();
        assert_eq!(hyundai.remote_blinker(), 0);
    }

    #[test]
    fn repeated_ev4_update_and_commit_keeps_cached_state_arena_bounded() {
        let params_dir = tempfile::tempdir().unwrap();
        let mut hyundai = test_hyundai_ev4(params_dir.path());
        let first_msg = hyundai.update(&[], 10_000_000_000).unwrap();
        hyundai
            .commit_state(
                first_msg
                    .get_root_as_reader::<car_state::Reader<'_>>()
                    .unwrap(),
            )
            .unwrap();
        let initial_bytes: usize = hyundai
            .state
            .out
            .get_segments_for_output()
            .iter()
            .map(|segment| segment.len())
            .sum();

        for tick in 1..500u64 {
            let now_ns = 10_000_000_000 + tick * 10_000_000;
            let message = hyundai.update(&[], now_ns).unwrap();
            let reader = message.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
            hyundai.commit_state(reader).unwrap();
        }
        let segments = hyundai.state.out.get_segments_for_output();
        let bytes: usize = segments.iter().map(|segment| segment.len()).sum();
        assert_eq!(segments.len(), 1);
        assert_eq!(bytes, initial_bytes);
        assert!(bytes < 2048, "unexpected Hyundai state.out arena growth: {bytes} bytes");
    }

    #[test]
    fn ev4_safety_refreshes_keep_on_gas_and_passive_after_startup_prepare() {
        let params_dir = tempfile::tempdir().unwrap();
        let settings = Params::open(params_dir.path(), "d").unwrap();
        settings.put_bool("AlwaysLateral", true).unwrap();
        settings.put_bool("OpenpilotEnabledToggle", true).unwrap();
        settings.put_bool("DisengageOnAccelerator", false).unwrap();

        // Exercise the ALT2 refresh path with the required camera harness and CAN-FD topology.
        settings.put("HyundaiCameraSCC", b"1").unwrap();
        settings.put_bool("CanfdHDA2", true).unwrap();
        let fingerprints = [
            (0, vec![(0x35, 32), (0x10b, 16), (0x1aa, 16)]),
            (1, vec![(0x110, 32)]),
            (2, vec![(0xcb, 24)]),
        ];
        let make_raw_cp = || {
            Hyundai::parameters(super::super::ParamsInput {
                candidate: "KIA_EV4",
                fingerprints: &fingerprints,
                firmware: &[],
                alpha_long: false,
                is_release: false,
                settings: &settings,
            })
            .unwrap()
        };
        let raw_cp = make_raw_cp();
        let raw_bytes = capnp::serialize::write_message_to_words(&raw_cp);
        let dbc_root =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../opendbc_repo/opendbc/dbc");
        let mut hyundai = Hyundai::new(Setup {
            params_bytes: &raw_bytes,
            dbc_root: &dbc_root,
            settings: Params::open(params_dir.path(), "d").unwrap(),
            fingerprints: &fingerprints,
            now_ns: 9_000_000_000,
        })
        .unwrap();

        // Raw CarParams before startup::prepare has alternativeExperience == 0.
        assert!(hyundai.controller.ev4_safety.alt2);
        assert!(hyundai.controller.ev4_safety.always_lateral);
        assert!(!hyundai.controller.ev4_safety.keep_on_gas);

        let identification = crate::identification::Identification {
            candidate: "KIA_EV4".into(),
            observed: Vec::new(),
            vin: "00000000000000000".into(),
            firmware: Vec::new(),
            source: crate::identification::FingerprintSource::Can,
            exact_match: true,
            cached: false,
            vin_rx_address: None,
            vin_rx_bus: None,
            ecu_responses: Vec::new(),
            fw_query_time: 0.0,
            packets: 0,
        };

        // DisengageOnAccelerator=false -> startup::prepare sets bit 0 -> keep_on_gas=true.
        let prepared =
            crate::startup::prepare(&settings, &identification, raw_cp, true, None).unwrap();
        hyundai.apply_prepared_params(&prepared.bytes).unwrap();
        assert!(hyundai.controller.ev4_safety.alt2);
        assert!(hyundai.controller.ev4_safety.always_lateral);
        assert!(hyundai.controller.ev4_safety.keep_on_gas);

        // DisengageOnAccelerator=true -> keep_on_gas=false.
        settings.put_bool("DisengageOnAccelerator", true).unwrap();
        let prepared_disengage =
            crate::startup::prepare(&settings, &identification, make_raw_cp(), true, None).unwrap();
        hyundai
            .apply_prepared_params(&prepared_disengage.bytes)
            .unwrap();
        assert!(hyundai.controller.ev4_safety.alt2);
        assert!(!hyundai.controller.ev4_safety.keep_on_gas);

        // OpenpilotEnabledToggle=false (passive) -> alt2=false.
        settings.put_bool("OpenpilotEnabledToggle", false).unwrap();
        let prepared_passive =
            crate::startup::prepare(&settings, &identification, make_raw_cp(), true, None).unwrap();
        hyundai
            .apply_prepared_params(&prepared_passive.bytes)
            .unwrap();
        assert!(!hyundai.controller.ev4_safety.alt2);
    }
}
