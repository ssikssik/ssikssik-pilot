mod input_health;
mod platform;
use crate::{
    daemon::{Radar, SERVICES},
    load_shed::LoadShed,
    wire, Error,
};
use num_traits::ToPrimitive;
use openpilot_logging::{
    log_site,
    producer::{Factory, Logger},
    record::{Level, Record},
    runtime::RuntimeDiagnostics,
    Fields, Number,
};
use openpilot_messaging::runtime::{PubMaster, SubMaster};
use openpilot_params::Params;
use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::Duration,
};
fn raw(params: &Params, key: &str) -> Result<Vec<u8>, Error> {
    match params.get(key) {
        Ok(value) => Ok(value.unwrap_or_default()),
        Err(openpilot_params::Error::Io(_)) => Ok(Vec::new()),
        Err(error) => Err(error.into()),
    }
}
fn integer(params: &Params, key: &str) -> Result<i32, Error> {
    openpilot_beepd::integer(&raw(params, key)?)
        .map_err(|error| Error::Parameter(error.to_string()))
}
fn seconds(clock: rustix::time::ClockId) -> f64 {
    let now = rustix::time::clock_gettime(clock);
    now.tv_sec as f64 + now.tv_nsec as f64 / 1e9
}
fn monotonic() -> f64 {
    seconds(rustix::time::ClockId::Monotonic)
}
fn stamp() -> Result<u64, Error> {
    (monotonic() * 1e9)
        .to_u64()
        .ok_or(Error::Contract("event timestamp range"))
}

fn log_inputs(
    health: &mut input_health::InputHealth,
    subscriber: &SubMaster,
    logger: &mut Logger,
    now: f64,
) {
    if let Some(message) = health.observe(&subscriber.state, now) {
        let level = if health.service_fault() {
            Level::Error
        } else {
            Level::Info
        };
        // Never turn a diagnostic transport failure into a radar failure.
        let _ = logger.emit_ipc(log_site!(), Record::text(level, message));
    }
}

pub fn run(frames: Option<u64>) -> Result<(), Error> {
    platform::configure()?;
    let stop = Arc::new(AtomicBool::new(false));
    let post_params = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register_conditional_default(
        signal_hook::consts::SIGTERM,
        Arc::clone(&post_params),
    )?;
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;
    let params = Params::for_runtime()?;
    let mut logger = Factory::for_runtime()?.logger();
    logger.emit(
        log_site!(),
        Record::text(Level::Info, "dPath radard is waiting for CarParams".into()),
    )?;
    let bytes = loop {
        if stop.load(Ordering::SeqCst) {
            return Err(Error::Signal(signal_hook::consts::SIGINT));
        }
        let bytes = raw(&params, "CarParams")?;
        if !bytes.is_empty() {
            break bytes;
        }
        thread::sleep(Duration::from_millis(100));
    };
    post_params.store(true, Ordering::SeqCst);
    logger.emit(
        log_site!(),
        Record::text(Level::Info, "dPath radard got CarParams".into()),
    )?;
    let poll_mode = integer(&params, "EnableRadarTracks")?;
    let mut subscriber =
        SubMaster::for_runtime(&SERVICES, wire::subscriptions(&bytes, poll_mode)?)?;
    let mut publisher = PubMaster::for_runtime(&["radarState"])?;
    let config = wire::configuration(&bytes, poll_mode, integer(&params, "EnableCornerRadar")?)?;
    let mut radar = Radar::new(config);
    let mut load_shed = LoadShed::new(integer(&params, "RadarCutInLoadShed")? > 0);
    let mut diagnostics = RuntimeDiagnostics::new(
        "radard",
        openpilot_logging::runtime::DEFAULT_DAEMON_INTERVAL_S,
    );
    let mut health = input_health::InputHealth::default();
    let mut count = 0u64;
    while !stop.load(Ordering::SeqCst) {
        subscriber.update(Duration::from_millis(100))?;
        let model = subscriber.state.topic("modelV2")?;
        if !model.updated {
            if model.seen {
                log_inputs(&mut health, &subscriber, &mut logger, monotonic());
            }
            continue;
        }
        let started = monotonic();
        let cpu_started = seconds(rustix::time::ClockId::ThreadCPUTime);
        if let Some(bytes) = radar.process(&subscriber.state, stamp()?)? {
            publisher.send("radarState", &bytes)?;
            if load_shed.update(monotonic()) {
                radar.controller.cutin_load_shed = load_shed.active;
                logger.emit(
                    log_site!(),
                    Record::text(
                        Level::Info,
                        format!(
                            "radard cut-in load shed active={} hz={:.1}",
                            load_shed.active, load_shed.hz
                        ),
                    ),
                )?;
            }
        }
        log_inputs(&mut health, &subscriber, &mut logger, started);
        let tracks = subscriber.state.topic("liveTracks")?;
        let receipt = if tracks.seen {
            tracks.receive_time
        } else {
            started
        };
        diagnostics.record(
            &mut logger,
            log_site!(),
            [
                (
                    "work_ms".into(),
                    Number::Float((monotonic() - started) * 1000.),
                ),
                (
                    "thread_cpu_ms".into(),
                    Number::Float(
                        (seconds(rustix::time::ClockId::ThreadCPUTime) - cpu_started) * 1000.,
                    ),
                ),
                (
                    "model_age_ms".into(),
                    Number::Float(
                        (started - subscriber.state.topic("modelV2")?.log_mono_time as f64 * 1e-9)
                            * 1000.,
                    ),
                ),
                (
                    "tracks_age_ms".into(),
                    Number::Float((started - tracks.log_mono_time as f64 * 1e-9) * 1000.),
                ),
                (
                    "tracks_read_to_model_ms".into(),
                    Number::Float((started - receipt) * 1000.),
                ),
                (
                    "tracks_publish_to_read_ms".into(),
                    Number::Float(if tracks.seen {
                        (receipt - tracks.log_mono_time as f64 * 1e-9) * 1000.
                    } else {
                        -1.
                    }),
                ),
            ],
            Fields::default(),
        )?;
        count = count
            .checked_add(1)
            .ok_or(Error::Contract("radard frame count overflow"))?;
        if frames.is_some_and(|limit| count >= limit) {
            return Ok(());
        }
    }
    Err(Error::Signal(signal_hook::consts::SIGINT))
}
