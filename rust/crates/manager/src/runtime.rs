use crate::{
    lifecycle::{ExitAction, Input, Runtime},
    processes::Processes,
    Error,
};
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{event, panda_state::PandaType},
};
use openpilot_logging::{
    log_site,
    producer::Logger,
    record::{Level, Record},
};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::{Options, Poll},
};
use openpilot_process_supervision::ProcessState;
use std::{
    io::Write,
    path::{Path, PathBuf},
    time::Duration,
};

const PARK_FRESH_NS: u64 = 250_000_000;
const PARK_DWELL_NS: u64 = 500_000_000;
/// Manager polls deviceState at ~2 Hz (500 ms). Allow normal poll jitter
/// between consecutive stationary observations while resetting on stalled gaps.
const PARK_POLL_GAP_NS: u64 = 1_500_000_000;
/// `openpilot.jetlink_park.TTL` = 0.5 s for `/dev/shm/ssikssik-jetlink-park`.
const PARK_SHM_TTL_NS: u64 = 500_000_000;
const PARK_SHM_FILE: &str = "ssikssik-jetlink-park";
const PARK_REQUEST_SHM_FILE: &str = "ssikssik-jetlink-request";

#[derive(Clone, Copy, Debug, Default)]
pub struct ParkWindow {
    since: Option<u64>,
    last_stationary: Option<u64>,
}

impl ParkWindow {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn update(&mut self, now_ns: u64, stamps: [u64; 3], stationary: bool) -> bool {
        if !stationary
            || stamps
                .iter()
                .any(|&stamp| stamp == 0 || stamp > now_ns || now_ns - stamp >= PARK_FRESH_NS)
        {
            self.reset();
            return false;
        }
        let continuous = self
            .last_stationary
            .is_some_and(|last| now_ns >= last && now_ns - last < PARK_POLL_GAP_NS)
            && self.since.is_some_and(|start| now_ns >= start);
        if !continuous {
            self.since = Some(now_ns);
        }
        self.last_stationary = Some(now_ns);
        self.since
            .is_some_and(|start| now_ns.saturating_sub(start) >= PARK_DWELL_NS)
    }

    pub fn observe_state(
        &mut self,
        state: &openpilot_messaging::state::State,
        now_ns: u64,
    ) -> bool {
        let Ok(car) = state.topic("carState") else {
            self.reset();
            return false;
        };
        let Ok(control) = state.topic("carControl") else {
            self.reset();
            return false;
        };
        let Ok(sd) = state.topic("selfdriveState") else {
            self.reset();
            return false;
        };
        let stamps = [car.log_mono_time, control.log_mono_time, sd.log_mono_time];
        let stationary = (|| {
            if !(car.valid && control.valid && sd.valid) {
                return None;
            }
            let event::CarState(Ok(car)) = car.event().ok()?.which().ok()? else {
                return None;
            };
            let event::CarControl(Ok(control)) = control.event().ok()?.which().ok()? else {
                return None;
            };
            let event::SelfdriveState(Ok(sd)) = sd.event().ok()?.which().ok()? else {
                return None;
            };
            let engaged = control.get_enabled()
                || control.get_lat_active()
                || control.get_long_active()
                || sd.get_enabled()
                || sd.get_active();
            Some(
                car.get_can_valid()
                    && car.get_gear_shifter() == Ok(car_state::GearShifter::Park)
                    && car.get_standstill()
                    && f64::from(car.get_v_ego()).abs() < 0.1
                    && !engaged,
            )
        })()
        .unwrap_or(false);
        self.update(now_ns, stamps, stationary)
    }
}

/// Only reporting and destructive board actions remain installation-owned.
pub trait ExitBoundary {
    fn capture_exception(&mut self, error: &Error) -> Result<(), Error>;
    fn exit(&mut self, action: ExitAction) -> Result<(), Error>;
}
pub struct NativeRuntime<B> {
    pub params: openpilot_params::Params,
    pub bt2: openpilot_manager_catalog::Bt2Schedule,
    pub usb: openpilot_ssikssik::UsbAvailability,
    pub drive_model: openpilot_ssikssik::DriveSelection,
    pub internal_model: Option<crate::internal_model::Switch>,
    pub park_window: ParkWindow,
    pub park_shm_root: PathBuf,
    pub memory_params_root: PathBuf,
    pub processes: Processes,
    pub subscriber: SubMaster,
    pub publisher: PubMaster,
    pub update_status: openpilot_checkout_status::UpdateStatus,
    pub watchdog_path: PathBuf,
    pub logger: Logger,
    pub boundary: B,
    pub signals: crate::signals::Signals,
    pub loop_time: Duration,
    pub xiaoge_startup: crate::xiaoge_startup::Gate,
}

pub fn subscriptions(isolated: bool) -> Result<(SubMaster, PubMaster), Error> {
    let options = Options {
        poll: Poll::One("deviceState".into()),
        ..Options::default()
    };
    let services = &[
        "deviceState",
        "carParams",
        "pandaStates",
        "selfdriveState",
        "modelV2",
        "carState",
        "carControl",
    ];
    Ok(if isolated {
        (
            SubMaster::isolated(services, options)?,
            PubMaster::isolated(&["managerState"])?,
        )
    } else {
        (
            SubMaster::for_runtime(services, options)?,
            PubMaster::for_runtime(&["managerState"])?,
        )
    })
}
fn monotonic() -> Duration {
    let time = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    Duration::new(
        u64::try_from(time.tv_sec).unwrap_or(0),
        u32::try_from(time.tv_nsec).unwrap_or(0),
    )
}
impl<B: ExitBoundary> NativeRuntime<B> {
    fn not_car(&self) -> Result<bool, Error> {
        match self.subscriber.state.topic("carParams")?.event()?.which()? {
            event::CarParams(value) => Ok(value?.get_not_car()),
            _ => Err(Error::Contract("carParams has wrong event union")),
        }
    }

    fn ignition(&self) -> Result<bool, Error> {
        let mut ignition = false;
        match self
            .subscriber
            .state
            .topic("pandaStates")?
            .event()?
            .which()?
        {
            event::PandaStates(values) => {
                for value in values? {
                    if value.get_panda_type()? != PandaType::Unknown
                        && (value.get_ignition_line() || value.get_ignition_can())
                    {
                        ignition = true;
                    }
                }
            }
            _ => return Err(Error::Contract("pandaStates has wrong event union")),
        }
        Ok(ignition)
    }

    /// Move to the internal model saved in the web: any time the car is off, and
    /// in Park only while that model drives alone. Returns whether modeld has to
    /// restart. controlsd holds AlwaysLateral until the new model has run a while.
    fn switch_internal_model(&mut self, started: bool, parked: bool) -> bool {
        let Some(switch) = &self.internal_model else {
            return false;
        };
        let state = &self.subscriber.state;
        // The first pass after a manager start has not seen deviceState yet.
        let known = state
            .topic("deviceState")
            .is_ok_and(|device| device.updated && device.valid);
        let allowed = if started {
            parked && internal_model_alone(state, &self.params)
        } else {
            // Onroad processes can also stop with the ignition on, even in D. No
            // panda report yet, as after a manager restart, is not a car that is off.
            panda_ignition_off(state)
        };
        if !known || !allowed {
            return false;
        }
        match switch.apply() {
            Ok(changed) => started && changed,
            Err(error) => {
                let _ = self.logger.emit(
                    log_site!(),
                    Record::text(Level::Error, "Could not apply the internal model".into())
                        .with_exception(error.to_string()),
                );
                false
            }
        }
    }
}

/// Reported by at least one known panda with ignition off. Without a fresh
/// report, as after a manager restart in D, ignition is unknown rather than off.
fn panda_ignition_off(state: &openpilot_messaging::state::State) -> bool {
    let Ok(topic) = state.topic("pandaStates") else {
        return false;
    };
    if !topic.alive || !topic.valid {
        return false;
    }
    let Ok(event) = topic.event() else {
        return false;
    };
    let Ok(event::PandaStates(Ok(pandas))) = event.which() else {
        return false;
    };
    let mut reported = false;
    for panda in pandas {
        let Ok(kind) = panda.get_panda_type() else {
            return false;
        };
        if kind == PandaType::Unknown {
            continue;
        }
        if panda.get_ignition_line() || panda.get_ignition_can() {
            return false;
        }
        reported = true;
    }
    reported
}

/// modeld publishes from the comma's own model: no eGPU, and no Jetson answering.
fn internal_model_alone(
    state: &openpilot_messaging::state::State,
    params: &openpilot_params::Params,
) -> bool {
    let external = ["UsbGpuActive", "UsbGpuLoading"]
        .iter()
        .any(|key| params.get_bool(key).unwrap_or(true));
    let Ok(topic) = state.topic("modelV2") else {
        return false;
    };
    let internal = || match topic.event().ok()?.which().ok()? {
        event::ModelV2(Ok(model)) => Some(!model.get_jetlink_big()),
        _ => None,
    };
    !external && topic.valid && topic.alive && internal() == Some(true)
}

impl<B: ExitBoundary> Runtime for NativeRuntime<B> {
    fn stop_monitoring(&mut self) -> Result<(), Error> {
        self.processes.stop_named("dmonitoringd")
    }

    fn memory_params_root(&self) -> &Path {
        &self.memory_params_root
    }

    fn xiaoge_ready(&mut self, started: bool, controls_ready: bool) -> Result<bool, Error> {
        use openpilot_cereal::car_capnp::car_params::SafetyModel;
        if !started {
            self.xiaoge_startup.reset();
            return Ok(false);
        }
        if self.xiaoge_startup.ready() {
            return Ok(true);
        }
        let state = &self.subscriber.state;
        let services = [
            "deviceState",
            "selfdriveState",
            "modelV2",
            "carState",
            "pandaStates",
        ];
        let mut times = [0; 5];
        for (time, service) in times.iter_mut().zip(services) {
            *time = state.topic(service)?.event()?.get_log_mono_time();
        }
        if self.xiaoge_startup.needs_initial_messages() {
            return Ok(self.xiaoge_startup.update(
                true,
                &crate::xiaoge_startup::Snapshot {
                    times,
                    valid: false,
                    safety_ready: false,
                    engageable: false,
                    can_valid: false,
                    can_timeout: false,
                },
                controls_ready,
                self.loop_time.as_secs_f64(),
            ));
        }
        let event::CarParams(cp) = state.topic("carParams")?.event()?.which()? else {
            return Err(Error::Contract("wrong carParams union"));
        };
        let configs = cp?.get_safety_configs()?;
        let event::PandaStates(pandas) = state.topic("pandaStates")?.event()?.which()? else {
            return Err(Error::Contract("wrong pandaStates union"));
        };
        let pandas = pandas?;
        let mut safety_ready = !configs.is_empty() && pandas.len() >= configs.len();
        for (i, panda) in pandas.iter().enumerate() {
            if !safety_ready {
                break;
            }
            let model = panda.get_safety_model()?;
            safety_ready = if (i as u32) < configs.len() {
                let config = configs.get(i as u32);
                model == config.get_safety_model()?
                    && panda.get_safety_param() == config.get_safety_param()
            } else {
                matches!(model, SafetyModel::Silent | SafetyModel::NoOutput)
            };
        }
        let event::SelfdriveState(selfdrive) = state.topic("selfdriveState")?.event()?.which()?
        else {
            return Err(Error::Contract("wrong selfdriveState union"));
        };
        let event::CarState(car) = state.topic("carState")?.event()?.which()? else {
            return Err(Error::Contract("wrong carState union"));
        };
        let car = car?;
        Ok(self.xiaoge_startup.update(
            started,
            &crate::xiaoge_startup::Snapshot {
                times,
                valid: state.all_checks(&services)?,
                safety_ready,
                engageable: selfdrive?.get_engageable(),
                can_valid: car.get_can_valid(),
                can_timeout: car.get_can_timeout(),
            },
            controls_ready,
            self.loop_time.as_secs_f64(),
        ))
    }
    fn start(&mut self) -> Result<(), Error> {
        crate::diagnostics::start(&mut self.logger)
    }
    fn cleanup_finished(&mut self) -> Result<(), Error> {
        crate::diagnostics::cleanup_finished(&mut self.logger)
    }

    fn poll(&mut self) -> Result<Input, Error> {
        if self.signals.requested() {
            return Err(Error::Interrupted);
        }
        self.subscriber.update(Duration::from_millis(1000))?;
        self.loop_time = monotonic();
        if self.signals.requested() {
            return Err(Error::Interrupted);
        }
        let started = match self
            .subscriber
            .state
            .topic("deviceState")?
            .event()?
            .which()?
        {
            event::DeviceState(value) => value?.get_started(),
            _ => return Err(Error::Contract("deviceState has wrong event union")),
        };
        Ok(Input {
            started,
            ignition: self.ignition()?,
            not_car: self.not_car()?,
            device_checks: self.subscriber.state.all_checks(&["deviceState"])?,
        })
    }
    fn initial_not_car(&self) -> Result<bool, Error> {
        self.not_car()
    }
    fn ensure_running(
        &mut self,
        started: bool,
        not_car: bool,
        ignore: &[String],
    ) -> Result<(), Error> {
        let hda1_ccnc = match self.subscriber.state.topic("carParams")?.event()?.which()? {
            event::CarParams(value) => {
                let cp = value?;
                openpilot_manager_catalog::hda1_ccnc(
                    cp.get_brand()?.to_str().unwrap_or_default(),
                    cp.get_flags(),
                )
            }
            _ => return Err(Error::Contract("carParams has wrong event union")),
        };
        let enabled = self.processes.entries.iter().any(|e| {
            e.descriptor.name == "jetlinkd" && e.descriptor.enabled && e.process.is_some()
        }) && self.params.get_bool(openpilot_ssikssik::USB)?;
        let available = enabled
            && self
                .usb
                .available(std::path::Path::new("/sys/bus/usb/devices"));
        let now_ns = u64::try_from(self.loop_time.as_nanos()).unwrap_or(u64::MAX);
        // The shared stamp outlives a shift out of Park by up to 500 ms. Stop modeld
        // only on what the car reports now.
        let parked_now = if started {
            self.park_window
                .observe_state(&self.subscriber.state, now_ns)
        } else {
            self.park_window.reset();
            false
        };
        let parked = parked_now || (started && shm_in_park(&self.park_shm_root, now_ns));
        // Record confirmed transitions even while a USB GPU owns the port.
        let promoted = update_drive_model(
            &mut self.drive_model,
            &self.params,
            self.subscriber.state.topic("deviceState")?,
            started,
            parked,
            &current_boot_id(),
            &mut self.logger,
        );
        if promoted && parked {
            request_park_service(&self.park_shm_root, now_ns);
        }
        let restart_model = self.switch_internal_model(started, parked_now);
        let mut bt2_due = false;
        if let Some(entry) = self
            .processes
            .entries
            .iter_mut()
            .find(|e| e.descriptor.name == "ssikssik_bt2" && e.descriptor.enabled)
        {
            if let Some(process) = &mut entry.process {
                let running = process.has_process() && process.exit_code()?.is_none();
                bt2_due = self.bt2.due(
                    monotonic().as_millis() as u64,
                    started,
                    running,
                    !started && !running && openpilot_ssikssik::peripherals::bt2_waiting(),
                );
            }
        }
        // Left out for one pass, the old process stops. The next pass starts the new model.
        let mut ignore = ignore.to_vec();
        if restart_model {
            ignore.push("modeld".into());
        }
        self.processes.ensure(
            openpilot_manager_catalog::State {
                started,
                not_car,
                hda1_ccnc,
                bt2_due,
                jetlink_available: available,
            },
            &mut self.params,
            &mut openpilot_manager_catalog::SystemGpsPaths,
            &ignore,
        )
    }
    fn states(&mut self) -> Result<Vec<ProcessState>, Error> {
        self.processes.states()
    }
    fn publish(&mut self, states: &[ProcessState]) -> Result<(), Error> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time(
            u64::try_from(monotonic().as_nanos())
                .map_err(|_| Error::Contract("monotonic clock overflow"))?,
        );
        let mut manager = event.init_manager_state();
        let mut processes = manager.reborrow().init_processes(
            u32::try_from(states.len()).map_err(|_| Error::Contract("too many processes"))?,
        );
        for (index, state) in states.iter().enumerate() {
            state.write(
                processes.reborrow().get(
                    u32::try_from(index).map_err(|_| Error::Contract("process index overflow"))?,
                ),
            );
        }
        manager.set_reboot_required(self.update_status.update(self.loop_time.as_secs_f64()));
        self.publisher.send(
            "managerState",
            &capnp::serialize::write_message_to_words(&message),
        )?;
        Ok(())
    }
    fn watchdog(&mut self) -> Result<(), Error> {
        let parent = self
            .watchdog_path
            .parent()
            .ok_or(Error::Contract("watchdog has no parent"))?;
        let mut temporary = tempfile::NamedTempFile::new_in(parent)?;
        write!(temporary, "{}", monotonic().as_secs_f64())?;
        temporary
            .persist(&self.watchdog_path)
            .map_err(|error| error.error)?;
        Ok(())
    }
    fn timestamp(&mut self) -> String {
        chrono::Local::now()
            .format("%Y-%m-%d %H:%M:%S%.6f")
            .to_string()
    }
    fn log_running(&mut self, states: &[ProcessState], print: bool) -> Result<(), Error> {
        let text = states
            .iter()
            .filter(|state| state.pid != 0)
            .map(|state| {
                format!(
                    "\x1b[{}m{}\x1b[0m",
                    if state.running { 32 } else { 31 },
                    state.name
                )
            })
            .collect::<Vec<_>>()
            .join(" ");
        if print {
            println!("{text}");
        }
        self.logger
            .emit(log_site!(), Record::text(Level::Debug, text))?;
        Ok(())
    }
    fn warning(&mut self, message: &str) -> Result<(), Error> {
        self.logger
            .emit(log_site!(), Record::text(Level::Warning, message.into()))?;
        Ok(())
    }
    fn stop(&mut self, block: bool) -> Result<(), Error> {
        self.processes.stop(block)
    }
    fn capture_exception(&mut self, error: &Error) -> Result<(), Error> {
        self.boundary.capture_exception(error)
    }
    fn exit(&mut self, action: ExitAction) -> Result<(), Error> {
        self.boundary.exit(action)
    }
}

fn current_boot_id() -> String {
    std::fs::read_to_string("/proc/sys/kernel/random/boot_id")
        .map(|s| s.trim().to_string())
        .unwrap_or_else(|_| "desktop".into())
}

fn read_shm_timestamp(path: &Path) -> u64 {
    std::fs::read_to_string(path)
        .ok()
        .and_then(|text| text.trim().parse::<u64>().ok())
        .unwrap_or(0)
}

fn shm_in_park(root: &Path, now_ns: u64) -> bool {
    let stamp = read_shm_timestamp(&root.join(PARK_SHM_FILE));
    stamp > 0 && now_ns >= stamp && now_ns - stamp < PARK_SHM_TTL_NS
}

fn request_park_service(root: &Path, now_ns: u64) -> bool {
    if !shm_in_park(root, now_ns) {
        return false;
    }
    let Ok(mut temporary) = tempfile::NamedTempFile::new_in(root) else {
        return false;
    };
    if write!(temporary, "{now_ns}").is_err() {
        return false;
    }
    temporary.persist(root.join(PARK_REQUEST_SHM_FILE)).is_ok()
}

fn log_drive_model_error(logger: &mut Logger, error: &dyn std::fmt::Display) {
    let _ = logger.emit(
        log_site!(),
        Record::text(
            Level::Error,
            "Could not apply the requested Jetlink model".into(),
        )
        .with_exception(error.to_string()),
    );
}

fn update_drive_model(
    selection: &mut openpilot_ssikssik::DriveSelection,
    params: &openpilot_params::Params,
    device: &openpilot_messaging::state::Topic,
    started: bool,
    parked: bool,
    current_boot: &str,
    logger: &mut Logger,
) -> bool {
    // Startup passes a synthetic offroad state before the first poll. It
    // must not consume a pending model or mark the current drive as new.
    if !device.updated || !device.valid {
        return false;
    }
    match selection.update_with_boot_and_parked(params, started, current_boot, parked) {
        Ok(true) => true,
        Ok(false) => {
            if params.get_bool(openpilot_ssikssik::USB).unwrap_or(false) {
                match params.get(openpilot_ssikssik::NEXT) {
                    Ok(Some(bytes)) if !bytes.is_empty() => {
                        if let Err(error) = serde_json::from_slice::<serde_json::Value>(&bytes) {
                            log_drive_model_error(logger, &error);
                        }
                    }
                    Ok(_) => {}
                    Err(error) => log_drive_model_error(logger, &error),
                }
            }
            false
        }
        Err(error) => {
            log_drive_model_error(logger, &error);
            false
        }
    }
}

#[cfg(test)]
mod drive_model_tests {
    use super::*;
    use openpilot_logging::producer::Factory;
    use openpilot_messaging::state::State;
    use openpilot_ssikssik::{model, schedule, selected, DriveSelection, NEXT, USB};

    fn test_logger(dir: &Path) -> Result<Logger, Error> {
        Ok(Factory::new(format!("ipc://{}/log.sock", dir.display()))?.logger())
    }

    fn packet(valid: bool, started: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(valid);
        event.set_log_mono_time(1_000_000_000);
        event.init_device_state().set_started(started);
        capnp::serialize::write_message_to_words(&message)
    }

    fn car_state_packet(
        stamp: u64,
        valid: bool,
        can_valid: bool,
        gear: car_state::GearShifter,
        standstill: bool,
        v_ego: f32,
    ) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(valid);
        event.set_log_mono_time(stamp);
        let mut cs = event.init_car_state();
        cs.set_can_valid(can_valid);
        cs.set_gear_shifter(gear);
        cs.set_standstill(standstill);
        cs.set_v_ego(v_ego);
        capnp::serialize::write_message_to_words(&message)
    }

    fn car_control_packet(stamp: u64, valid: bool, enabled: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(valid);
        event.set_log_mono_time(stamp);
        let mut cc = event.init_car_control();
        cc.set_enabled(enabled);
        cc.set_lat_active(false);
        cc.set_long_active(false);
        capnp::serialize::write_message_to_words(&message)
    }

    fn selfdrive_state_packet(stamp: u64, valid: bool, enabled: bool, active: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(valid);
        event.set_log_mono_time(stamp);
        let mut sd = event.init_selfdrive_state();
        sd.set_enabled(enabled);
        sd.set_active(active);
        capnp::serialize::write_message_to_words(&message)
    }

    #[test]
    fn same_boot_restart_waits_for_a_real_offroad_sample() -> Result<(), Error> {
        let dir = tempfile::tempdir()?;
        let params = openpilot_params::Params::open(dir.path(), "d")?;
        params.put_bool(USB, true)?;
        params.put_bool("IsOnroad", true)?;
        let old = selected(&params)?;
        let target = "n16-kr-t6w5";
        assert_ne!(old, model(target));
        assert!(schedule(&params, target)?);
        let pending = params.get(NEXT)?;
        let mut selection = DriveSelection::default();
        let mut state = State::new(&["deviceState"], Options::default())?;
        let boot = current_boot_id();
        let mut logger = test_logger(dir.path())?;
        let mut step = |state: &State, started| -> Result<bool, Error> {
            Ok(update_drive_model(
                &mut selection,
                &params,
                state.topic("deviceState")?,
                started,
                false,
                &boot,
                &mut logger,
            ))
        };
        // Startup launches offroad services before polling deviceState.
        assert!(!step(&state, false)?);
        state.update(1., &[packet(false, false)])?;
        assert!(!step(&state, false)?);
        state.update(2., &[packet(true, true)])?;
        assert!(!step(&state, true)?);
        state.update(3., &[])?;
        assert!(!step(&state, true)?);
        assert_eq!(selected(&params)?, old);
        assert_eq!(params.get(NEXT)?, pending);
        params.put_bool("IsOnroad", false)?;
        params.put_bool("IsOffroad", true)?;
        state.update(4., &[packet(true, false)])?;
        assert!(step(&state, false)?);
        assert_eq!(selected(&params)?, model(target));
        // A timeout must not reuse a prior offroad sample for a new request.
        assert!(schedule(&params, "default")?);
        state.update(5., &[])?;
        assert!(!step(&state, false)?);
        assert_eq!(selected(&params)?, model(target));
        state.update(6., &[packet(true, false)])?;
        assert!(step(&state, false)?);
        assert_eq!(selected(&params)?, old);
        Ok(())
    }

    #[test]
    fn started_parked_window_promotes_model_and_triggers_park_request() -> Result<(), Error> {
        let dir = tempfile::tempdir()?;
        let params = openpilot_params::Params::open(dir.path(), "d")?;
        params.put_bool(USB, true)?;
        params.put_bool("IsOnroad", true)?;
        let old = selected(&params)?;
        let target = "n16-kr-t6w5";
        assert_ne!(old, model(target));
        assert!(schedule(&params, target)?);

        let mut selection = DriveSelection::default();
        let mut park_window = ParkWindow::default();
        let mut state = State::new(
            &["deviceState", "carState", "carControl", "selfdriveState"],
            Options::default(),
        )?;
        let boot = current_boot_id();
        let mut logger = test_logger(dir.path())?;

        // Driving in D: never parked, pending selection stays unpromoted.
        let t1: u64 = 1_000_000_000;
        state.update(
            1.0,
            &[
                packet(true, true),
                car_state_packet(t1 - 10_000_000, true, true, car_state::GearShifter::Drive, false, 5.0),
                car_control_packet(t1 - 10_000_000, true, false),
                selfdrive_state_packet(t1 - 10_000_000, true, false, false),
            ],
        )?;
        let parked = park_window.observe_state(&state, t1);
        assert!(!parked);
        assert!(!update_drive_model(
            &mut selection,
            &params,
            state.topic("deviceState")?,
            true,
            parked,
            &boot,
            &mut logger,
        ));
        assert_eq!(selected(&params)?, old);

        // First stationary P sample: dwell not yet satisfied (0 < 500 ms).
        let t2: u64 = 2_000_000_000;
        state.update(
            2.0,
            &[
                packet(true, true),
                car_state_packet(t2 - 10_000_000, true, true, car_state::GearShifter::Park, true, 0.0),
                car_control_packet(t2 - 10_000_000, true, false),
                selfdrive_state_packet(t2 - 10_000_000, true, false, false),
            ],
        )?;
        assert!(!park_window.observe_state(&state, t2));
        assert!(!update_drive_model(
            &mut selection,
            &params,
            state.topic("deviceState")?,
            true,
            false,
            &boot,
            &mut logger,
        ));
        assert_eq!(selected(&params)?, old);

        // Next 2 Hz tick (500 ms later), still stationary P and disengaged -> parked!
        let t3: u64 = 2_500_000_000;
        state.update(
            2.5,
            &[
                packet(true, true),
                car_state_packet(t3 - 10_000_000, true, true, car_state::GearShifter::Park, true, 0.0),
                car_control_packet(t3 - 10_000_000, true, false),
                selfdrive_state_packet(t3 - 10_000_000, true, false, false),
            ],
        )?;
        let parked = park_window.observe_state(&state, t3);
        assert!(parked);
        let promoted = update_drive_model(
            &mut selection,
            &params,
            state.topic("deviceState")?,
            true,
            parked,
            &boot,
            &mut logger,
        );
        assert!(promoted);
        assert_eq!(selected(&params)?, model(target));

        // Park-service request mirrors Python jetlink_park.request(): written only when shm park is fresh.
        let shm_dir = dir.path().join("shm");
        std::fs::create_dir(&shm_dir)?;
        assert!(!request_park_service(&shm_dir, t3));
        assert!(!shm_dir.join(PARK_REQUEST_SHM_FILE).exists());

        std::fs::write(shm_dir.join(PARK_SHM_FILE), (t3 - 100_000_000).to_string())?;
        assert!(shm_in_park(&shm_dir, t3));
        assert!(request_park_service(&shm_dir, t3));
        assert_eq!(read_shm_timestamp(&shm_dir.join(PARK_REQUEST_SHM_FILE)), t3);

        // Stale park stamp expires after 500 ms TTL.
        assert!(!shm_in_park(&shm_dir, t3 + PARK_SHM_TTL_NS));

        // Engaged controls immediately clear the park window.
        let t4: u64 = 3_000_000_000;
        state.update(
            3.0,
            &[
                packet(true, true),
                car_state_packet(t4 - 10_000_000, true, true, car_state::GearShifter::Park, true, 0.0),
                car_control_packet(t4 - 10_000_000, true, true),
                selfdrive_state_packet(t4 - 10_000_000, true, false, false),
            ],
        )?;
        assert!(!park_window.observe_state(&state, t4));
        Ok(())
    }

    #[test]
    fn malformed_or_unreadable_next_is_nonfatal_and_recovers() -> Result<(), Error> {
        let dir = tempfile::tempdir()?;
        let params = openpilot_params::Params::open(dir.path(), "d")?;
        params.put_bool(USB, true)?;
        params.put_bool("IsOffroad", true)?;
        let old = selected(&params)?;
        let mut selection = DriveSelection::default();
        let mut state = State::new(&["deviceState"], Options::default())?;
        let boot = current_boot_id();
        let mut logger = test_logger(dir.path())?;

        // Malformed JSON in NEXT must be caught/logged and must not crash or alter ACTIVE.
        params.put(NEXT, b"{not valid json")?;
        assert!(serde_json::from_slice::<serde_json::Value>(&params.get(NEXT)?.unwrap()).is_err());
        state.update(1.0, &[packet(true, false)])?;
        assert!(!update_drive_model(
            &mut selection,
            &params,
            state.topic("deviceState")?,
            false,
            false,
            &boot,
            &mut logger,
        ));
        assert_eq!(selected(&params)?, old);

        // Unreadable NEXT (I/O error: directory at key path) must also be non-fatal.
        let io_dir = tempfile::tempdir()?;
        let io_params = openpilot_params::Params::open(io_dir.path(), "d")?;
        io_params.put_bool(USB, true)?;
        std::fs::create_dir(io_params.directory().join(NEXT))?;
        assert!(io_params.get(NEXT).is_err());
        let mut io_selection = DriveSelection::default();
        assert!(!update_drive_model(
            &mut io_selection,
            &io_params,
            state.topic("deviceState")?,
            false,
            false,
            &boot,
            &mut logger,
        ));

        // Subsequent valid request still promotes normally on the same DriveSelection.
        let target = "n16-kr-t6w5";
        assert!(schedule(&params, target)?);
        state.update(2.0, &[packet(true, false)])?;
        assert!(update_drive_model(
            &mut selection,
            &params,
            state.topic("deviceState")?,
            false,
            false,
            &boot,
            &mut logger,
        ));
        assert_eq!(selected(&params)?, model(target));
        Ok(())
    }

    fn panda_states_packet(valid: bool, pandas: &[(PandaType, bool, bool)]) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(valid);
        event.set_log_mono_time(1_000_000_000);
        let mut list = event.init_panda_states(pandas.len() as u32);
        for (index, (kind, line, can)) in pandas.iter().enumerate() {
            let mut item = list.reborrow().get(index as u32);
            item.set_panda_type(*kind);
            item.set_ignition_line(*line);
            item.set_ignition_can(*can);
        }
        capnp::serialize::write_message_to_words(&message)
    }

    fn model_v2_packet(valid: bool, jetlink_big: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(valid);
        event.set_log_mono_time(1_000_000_000);
        event.init_model_v2().set_jetlink_big(jetlink_big);
        capnp::serialize::write_message_to_words(&message)
    }

    #[test]
    fn internal_model_gates_require_confirmed_off_or_internal_alone() -> Result<(), Error> {
        let dir = tempfile::tempdir()?;
        let params = openpilot_params::Params::open(dir.path(), "d")?;
        let mut state = State::new(&["pandaStates", "modelV2"], Options::default())?;

        // No panda report yet is not ignition off.
        assert!(!panda_ignition_off(&state));
        state.update(1.0, &[panda_states_packet(true, &[])])?;
        assert!(!panda_ignition_off(&state));
        state.update(2.0, &[panda_states_packet(true, &[(PandaType::Unknown, false, false)])])?;
        assert!(!panda_ignition_off(&state));
        state.update(3.0, &[panda_states_packet(false, &[(PandaType::Tres, false, false)])])?;
        assert!(!panda_ignition_off(&state));
        state.update(4.0, &[panda_states_packet(true, &[(PandaType::Tres, true, false)])])?;
        assert!(!panda_ignition_off(&state));
        state.update(5.0, &[panda_states_packet(true, &[(PandaType::Tres, false, true)])])?;
        assert!(!panda_ignition_off(&state));
        state.update(
            6.0,
            &[panda_states_packet(
                true,
                &[
                    (PandaType::Unknown, false, false),
                    (PandaType::Tres, false, false),
                ],
            )],
        )?;
        assert!(panda_ignition_off(&state));

        // Internal model alone requires alive/valid non-JetLink modelV2 and no active/loading eGPU.
        assert!(!internal_model_alone(&state, &params));
        state.update(7.0, &[model_v2_packet(true, false)])?;
        assert!(internal_model_alone(&state, &params));
        state.update(8.0, &[model_v2_packet(true, true)])?;
        assert!(!internal_model_alone(&state, &params));
        state.update(9.0, &[model_v2_packet(false, false)])?;
        assert!(!internal_model_alone(&state, &params));
        state.update(10.0, &[model_v2_packet(true, false)])?;
        params.put_bool("UsbGpuActive", true)?;
        assert!(!internal_model_alone(&state, &params));
        params.put_bool("UsbGpuActive", false)?;
        params.put_bool("UsbGpuLoading", true)?;
        assert!(!internal_model_alone(&state, &params));
        params.put_bool("UsbGpuLoading", false)?;
        assert!(internal_model_alone(&state, &params));
        Ok(())
    }
}
