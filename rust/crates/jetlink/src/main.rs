use openpilot_jetlink::{
    ffs::{self, FfsTransport, Session},
    lifecycle::{self, Dormancy, DormancyAction, DormancyInput, PresenceHold, RpsSteerer},
    mobile::{
        self,
        backend::{Cancel, MobileBackend, Options as BackendOptions},
        cable::MobileCable,
        config::Mode as TransportMode,
    },
    owner::{GadgetOwner, Server},
    recovery::{self, Action, Recovery},
    Error,
};
use openpilot_params::Params;
use openpilot_runtime_core::jetlink_power::{self, InputPower};
use std::{
    env,
    fs::{self, OpenOptions},
    io::{Read, Seek, SeekFrom},
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};
#[derive(Debug, thiserror::Error)]
enum EntryError {
    #[error("{0}")]
    Arguments(&'static str),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Params(#[from] openpilot_params::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Parse(#[from] std::num::ParseIntError),
    #[error(transparent)]
    Jetlink(#[from] Error),
}

/// Runs the root cut helper; Ok(true) when the zero-current vote was applied.
fn cut_input() -> std::io::Result<bool> {
    usb_helper(&["--usb-power"])
}

/// Runs the root draw-restore helper; Ok(true) when USB_ICL was released on an empty port.
fn restore_input() -> std::io::Result<bool> {
    usb_helper(&["--usb-power-restore"])
}

const SC7_OPT_IN: &str = "/data/etc/ssikssik-sc7/usb-v1";
const SC7_ALLOW: &str = "/dev/shm/ssikssik-sc7-allow";
const SC7_WAKE: &str = "/dev/shm/ssikssik-sc7-wake";

fn sc7_ready(status: &serde_json::Value, speed: &str) -> bool {
    let peer = &status["peer"];
    speed == "super-speed"
        && status["state"] == "ready"
        && peer["device"] == "Orin-sm87"
        && peer["backend"] == "trt"
        && peer["protocol"] == 3
        && peer["sleep_after"].as_f64() == Some(lifecycle::DORMANT_HOLD_S)
}

// These hints are local to the owner and never authorize suspend on their own.
// A positive decision also requires a challenge signed by the vehicle monitor.
fn sc7_hint(path: &Path, now_ns: u64) -> bool {
    use std::os::unix::fs::OpenOptionsExt;
    let Ok(file) = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(path)
    else {
        return false;
    };
    if !file.metadata().is_ok_and(|meta| {
        meta.is_file()
            && meta.uid() == rustix::process::geteuid().as_raw()
            && meta.mode() & 0o022 == 0
            && (1..=20).contains(&meta.len())
    }) {
        return false;
    }
    let mut value = String::new();
    file.take(21).read_to_string(&mut value).is_ok()
        && value.bytes().all(|b| b.is_ascii_digit())
        && value
            .parse::<u64>()
            .ok()
            .and_then(|at| now_ns.checked_sub(at))
            .is_some_and(|age| age < 900_000_000)
}

fn parked(params: &Params) -> bool {
    openpilot_jetlink::park::in_park()
        || (params.get("IsOffroad").ok().flatten().as_deref() == Some(b"1")
            && params.get("IsOnroad").ok().flatten().as_deref() == Some(b"0"))
}

fn usb_helper(args: &[&str]) -> std::io::Result<bool> {
    let mut command = if rustix::process::geteuid().is_root() {
        Command::new(env::current_exe()?)
    } else {
        let mut command = Command::new("sudo");
        command.arg("-n").arg(env::current_exe()?);
        command
    };
    let mut child = command.args(args).stdin(Stdio::null()).spawn()?;
    let until = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(status) = child.try_wait()? {
            return match status.code() {
                Some(0) => Ok(true),
                Some(3) => Ok(false),
                _ => Err(std::io::Error::other("USB helper failed")),
            };
        }
        if Instant::now() >= until {
            child.kill()?;
            child.wait()?;
            return Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                "USB helper exceeded 5s",
            ));
        }
        thread::sleep(Duration::from_millis(5));
    }
}

const EP0_BUSY_RETRY: Duration = Duration::from_secs(1);
const GADGET_HELD_RETRY: Duration = Duration::from_secs(2);
const GADGET_SETUP_BACKOFF: Duration = Duration::from_secs(60);
const TUNE_RETRY_BACKOFF: Duration = Duration::from_secs(10);
const SHUTDOWN_HOST_WAIT: Duration = Duration::from_secs(15);

fn is_unsupported_usb_speed(detail: &str) -> bool {
    detail.contains("unsupported USB speed")
}

#[allow(clippy::too_many_arguments)]
fn should_restart_phy_for_speed(
    agnos: bool,
    lost: bool,
    attached: bool,
    model_switch: bool,
    selected_tcp: bool,
    dormant: bool,
    already_restarted: bool,
    detail: &str,
    is_parked: bool,
) -> bool {
    agnos
        && lost
        && attached
        && !model_switch
        && !selected_tcp
        && !dormant
        && !already_restarted
        && is_parked
        && is_unsupported_usb_speed(detail)
}

fn is_ep0_busy_detail(detail: &str) -> bool {
    detail.contains(ffs::EP0_BUSY) || detail.contains("Device or resource busy")
}

fn is_controller_held(detail: &str) -> bool {
    detail.contains("already owns the controller")
        || detail.contains("already holds the device controller")
        || detail.contains("[adb-handoff:")
}

fn setup_backoff(detail: &str) -> Duration {
    if is_ep0_busy_detail(detail) {
        EP0_BUSY_RETRY
    } else if is_controller_held(detail) {
        GADGET_HELD_RETRY
    } else {
        GADGET_SETUP_BACKOFF
    }
}

fn should_fallback_to_usb(
    transport_mode: TransportMode,
    effective_transport: TransportMode,
    has_link: bool,
    detail: &str,
) -> bool {
    transport_mode == TransportMode::Auto
        && effective_transport.composite()
        && !has_link
        && !is_controller_held(detail)
        && !is_ep0_busy_detail(detail)
}

fn link_disabled(params: &Params, usb_devices: &Path) -> bool {
    openpilot_jetlink::gadget::egpu_present(usb_devices).unwrap_or(false)
        || !params.get_bool(openpilot_ssikssik::USB).unwrap_or(false)
}

fn step_port_recovery(
    recovery: &mut Recovery,
    now: f64,
    dormant: bool,
    connected: bool,
    mut is_parked: impl FnMut() -> bool,
    observe: impl FnOnce(bool) -> recovery::Cable,
    mut apply: impl FnMut(Action) -> bool,
) {
    let cable = observe(!connected && !dormant && is_parked());
    recovery.step(now, cable, |action| {
        if matches!(action, Action::Retry | Action::Restart) && (dormant || !is_parked()) {
            return false;
        }
        apply(action)
    });
}

fn gadget_ready(gadget: &Path, mount: &Path, composite: bool) -> bool {
    if !mount.join("ep0").exists() || !gadget.join("configs/c.1/ffs.jetlink").is_symlink() {
        return false;
    }
    if gadget.join("configs/c.1/ncm.jetlink").is_symlink() != composite {
        return false;
    }
    let euid = rustix::process::geteuid();
    fs::metadata(gadget.join("UDC"))
        .is_ok_and(|meta| euid.is_root() || meta.uid() == euid.as_raw())
}

#[allow(clippy::too_many_arguments)]
fn should_switch_orin_model(
    offroad: bool,
    in_park: bool,
    selected_tcp: bool,
    ready: bool,
    peer: &serde_json::Value,
    loaded_sha: Option<&str>,
    requested_model: Option<&str>,
    park_servicing: bool,
) -> bool {
    if (!offroad && !in_park)
        || selected_tcp
        || !ready
        || !openpilot_jetlink::physical::legacy_usb_peer(peer)
    {
        return false;
    }
    matches!(
        (loaded_sha, requested_model),
        (Some(loaded), Some(requested)) if loaded != requested
    ) || (in_park && park_servicing)
}
fn setup_plain_gadget() -> Result<(), Error> {
    let mut output = tempfile::tempfile()?;
    let mut child = Command::new("sudo")
        .arg("-n")
        .arg(env::current_exe()?)
        .arg("--setup-gadget")
        .stdin(Stdio::null())
        .stdout(output.try_clone()?)
        .stderr(output.try_clone()?)
        .spawn()?;
    let until = Instant::now() + Duration::from_secs(15);
    loop {
        if let Some(status) = child.try_wait()? {
            return if status.success() {
                Ok(())
            } else {
                output.seek(SeekFrom::Start(0))?;
                let mut detail = String::new();
                output.take(4096).read_to_string(&mut detail)?;
                Err(Error::Native(format!(
                    "gadget setup failed: {}",
                    detail.trim()
                )))
            };
        }
        if Instant::now() >= until {
            child.kill()?;
            child.wait()?;
            return Err(Error::Deadline);
        }
        thread::sleep(Duration::from_millis(20));
    }
}

fn needs_ncm_teardown(gadget: &Path, state_dir: &Path) -> bool {
    gadget.join("configs/c.1/ncm.jetlink").is_symlink()
        || state_dir.join("interface").exists()
        || state_dir.join("dnsmasq.pid").exists()
}

fn setup_gadget(mode: TransportMode) -> Result<(), Error> {
    let gadget = Path::new(openpilot_jetlink::gadget::GADGET);
    let mount = Path::new(openpilot_jetlink::gadget::FFS_MOUNT);
    if gadget_ready(gadget, mount, mode.composite()) {
        return Ok(());
    }
    if mode.composite() {
        return mobile::root("gadget");
    }
    if needs_ncm_teardown(gadget, Path::new("/dev/shm/jetlink-mobile")) {
        mobile::root("--teardown")?;
    }
    setup_plain_gadget()
}

/// Sends a one-shot graceful Jetson shutdown RPC over USB FunctionFS when
/// `/dev/shm/jetlink-shutdown` is queued (`owner.py:781-797`, `provision.py:shutdown_jetson`).
fn handle_jetson_shutdown(
    reason: &str,
    mode: TransportMode,
    version: openpilot_jetlink::wire::Version,
    stop: &AtomicBool,
) {
    eprintln!("jetlink: graceful Jetson shutdown requested ({reason})");
    if mode == TransportMode::Ios
        || openpilot_jetlink::gadget::egpu_present(Path::new("/sys/bus/usb/devices"))
            .unwrap_or(false)
    {
        return;
    }
    if let Err(error) = setup_gadget(mode) {
        eprintln!("jetlink shutdown gadget setup: {error}");
        return;
    }
    let session = match Session::open(
        Path::new(openpilot_jetlink::gadget::FFS_MOUNT),
        Path::new(openpilot_jetlink::gadget::GADGET),
        Path::new("/sys/class/udc"),
    ) {
        Ok(session) => session,
        Err(error) => {
            eprintln!("jetlink shutdown session open: {error}");
            return;
        }
    };
    let deadline = Instant::now() + SHUTDOWN_HOST_WAIT;
    let mut configured = false;
    while !stop.load(Ordering::Acquire) && Instant::now() < deadline {
        match session.configured() {
            Ok(true) => {
                configured = true;
                break;
            }
            Ok(false) => {
                let _ = session.check_stalled_enumeration();
                thread::sleep(Duration::from_millis(50));
            }
            Err(error) => {
                eprintln!("jetlink shutdown state check: {error}");
                break;
            }
        }
    }
    if configured {
        let transport = FfsTransport::with_version(Arc::clone(&session), version);
        match openpilot_jetlink::client::shutdown_over_transport(
            transport,
            reason,
            Duration::from_secs(5),
        ) {
            Ok(reply) => eprintln!("jetlink: Jetson shutdown acknowledged: {reply}"),
            Err(error) => eprintln!("jetlink: Jetson shutdown RPC failed: {error}"),
        }
    } else {
        eprintln!("jetlink: Jetson did not enumerate for shutdown request ({reason})");
    }
    let _ = session.teardown();
}
struct Link {
    wifi: Option<openpilot_jetlink::wifi::Service>,
    session: Arc<Session>,
    cable: Option<Arc<MobileCable>>,
    server: Option<Server>,
    cancel: Option<Arc<Cancel>>,
    hello: Arc<AtomicBool>,
    hello_attempted: Arc<AtomicBool>,
    tcp: Arc<AtomicBool>,
    status: Arc<Mutex<serde_json::Value>>,
}
#[derive(Clone, Debug, PartialEq)]
struct RetryContext {
    detail: String,
    peer: Option<serde_json::Value>,
}
impl Link {
    fn spawn(&mut self, socket: &Path, mut options: BackendOptions) -> Result<(), Error> {
        match fs::remove_file(socket) {
            Ok(()) => {}
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => return Err(error.into()),
        }
        options.status = Arc::clone(&self.status);
        let mut backend =
            MobileBackend::new(Arc::clone(&self.session), self.cable.clone(), options);
        backend.wifi = self.wifi.clone();
        self.hello = Arc::clone(&backend.hello_complete);
        self.hello_attempted = Arc::clone(&backend.hello_attempted);
        self.tcp = Arc::clone(&backend.selected_tcp);
        self.cancel = Some(Arc::clone(&backend.cancel));
        self.server = Some(Server::spawn(backend, socket)?);
        Ok(())
    }
    fn stop_inference(&mut self) -> Result<(), Error> {
        if let Some(cancel) = &self.cancel {
            cancel.cancel()?;
        }
        if let Some(server) = &mut self.server {
            server.stop(Duration::from_secs(2))?;
        }
        self.server = None;
        self.cancel = None;
        Ok(())
    }
    fn teardown(&mut self) -> Result<(), Error> {
        if let Some(cancel) = &self.cancel {
            cancel.cancel()?;
        }
        if let Some(cable) = &self.cable {
            cable.close()?;
        }
        // Unbind UDC first so blocked ep1/ep2 I/O wakes with ESHUTDOWN, join
        // the worker so ep1/ep2 close cleanly, and only then release ep0.
        self.session.begin_teardown()?;
        let stop_result = self.stop_inference();
        let finish_result = self.session.finish_teardown();
        self.cable = None;
        stop_result?;
        finish_result
    }
}
fn publish_link(
    socket: &Path,
    link: Option<&Link>,
    configured: TransportMode,
    state: &str,
    detail: &str,
) -> Result<(), Error> {
    publish_link_with_peer(socket, link, None, configured, state, detail)
}

fn publish_link_with_peer(
    socket: &Path,
    link: Option<&Link>,
    preserved_peer: Option<&serde_json::Value>,
    configured: TransportMode,
    state: &str,
    detail: &str,
) -> Result<(), Error> {
    let mut value = link
        .and_then(|link| link.status.lock().ok().map(|value| value.clone()))
        .unwrap_or_else(|| serde_json::json!({}));
    if value.get("peer").is_none_or(serde_json::Value::is_null) {
        if let Some(peer) = preserved_peer.filter(|peer| peer.is_object()) {
            value["peer"] = peer.clone();
        }
    }
    let transport = if link.is_some_and(|link| link.tcp.load(Ordering::Acquire)) {
        "ios"
    } else {
        match configured {
            TransportMode::Ios => "ios",
            TransportMode::Android => "android",
            TransportMode::Auto
                if openpilot_jetlink::peer::classify(&value["peer"], "usb")
                    == Some(openpilot_jetlink::peer::Kind::Android) =>
            {
                "android"
            }
            _ => "usb",
        }
    };
    let configured = match configured {
        TransportMode::Auto => "auto",
        TransportMode::Usb => "usb",
        TransportMode::Android => "android",
        TransportMode::Ios => "ios",
    };
    let state = if state == "connecting" && value["state"] == "updating" {
        "updating"
    } else if state == "connecting" && value["state"] == "loading" {
        "loading"
    } else {
        state
    };
    value["state"] = serde_json::json!(state);
    if value.get("model").is_none() {
        value["model"] = serde_json::json!("App selection");
    }
    value["updated"] = serde_json::json!(openpilot_jetlink::now_ns() as f64 / 1e9);
    value["transport"] = serde_json::json!(transport);
    value["configured_transport"] = serde_json::json!(configured);
    value["error"] = serde_json::json!(detail);
    if !matches!(state, "connecting" | "loading" | "updating") {
        value
            .as_object_mut()
            .ok_or(Error::Contract("link status object"))?
            .remove("preparation");
    }
    openpilot_jetlink::status::write(&socket.with_file_name("carrot-jetlink.json"), &value)?;
    Ok(())
}
fn options(
    mode: TransportMode,
    admission_mode: TransportMode,
    version: openpilot_jetlink::wire::Version,
    grace: Duration,
    cache: &Path,
    legacy: bool,
) -> BackendOptions {
    BackendOptions {
        mode,
        admission_mode,
        version,
        grace,
        cache: cache.to_owned(),
        legacy,
        status: Arc::new(Mutex::new(serde_json::json!({}))),
    }
}

fn run() -> Result<(), EntryError> {
    let helper_args = env::args().skip(1).collect::<Vec<_>>();
    if helper_args.len() == 3 && helper_args[0] == "--recover-cable" {
        if !rustix::process::geteuid().is_root() {
            return Err(EntryError::Arguments("USB recovery requires root"));
        }
        recovery::apply(&helper_args[1], helper_args[2].parse()?)?;
        return Ok(());
    }
    if helper_args == ["--tune-apply"] {
        let report = openpilot_jetlink::tuning::apply_device()?;
        for err in &report.errors {
            eprintln!("jetlink tuning: {err}");
        }
        std::process::exit(if report.ok() || report.applied > 0 { 0 } else { 1 });
    }
    if helper_args == ["--tune-restore"] {
        let report = openpilot_jetlink::tuning::restore_device()?;
        for err in &report.errors {
            eprintln!("jetlink tuning restore: {err}");
        }
        std::process::exit(if report.ok() || report.applied > 0 { 0 } else { 1 });
    }
    if helper_args == ["--usb-power"] {
        if !rustix::process::geteuid().is_root() {
            return Err(EntryError::Arguments(
                "USB input-current helper requires root",
            ));
        }
        let cut = jetlink_power::cut_input(
            Path::new(jetlink_power::POWER_ROLE),
            Path::new(jetlink_power::VOTER),
        )?;
        std::process::exit(if cut == jetlink_power::Cut::Applied {
            0
        } else {
            3
        });
    }
    if helper_args == ["--usb-power-restore"] {
        if !rustix::process::geteuid().is_root() {
            return Err(EntryError::Arguments(
                "USB input-current restore helper requires root",
            ));
        }
        let restored = recovery::restore_usb_draw(
            Path::new(jetlink_power::POWER_ROLE),
            Path::new(jetlink_power::VOTER),
        )?;
        std::process::exit(if restored { 0 } else { 3 });
    }
    if helper_args == ["--wifi-publisher"] {
        return Err(EntryError::Arguments("legacy Wi-Fi provisioning disabled"));
    }
    if helper_args.len() == 2 && helper_args[0] == "--mobile-root" {
        openpilot_jetlink::mobile::helper(&helper_args[1])?;
        return Ok(());
    }
    if env::args().skip(1).collect::<Vec<_>>() == ["--setup-gadget"] {
        openpilot_jetlink::gadget::provision_device()?;
        return Ok(());
    }
    let mut args = env::args().skip(1);
    let mut socket = PathBuf::from("/dev/shm/carrot-jetlink.sock");
    let mut iterations = None;
    match args.next().as_deref() {
        Some("--run") => {}
        _ => {
            return Err(EntryError::Arguments(
                "usage: jetlinkd-rs --run [--socket PATH] [--iterations N]",
            ))
        }
    }
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--socket" => {
                socket = args
                    .next()
                    .ok_or(EntryError::Arguments("missing socket"))?
                    .into()
            }
            "--iterations" => {
                iterations = Some(
                    args.next()
                        .ok_or(EntryError::Arguments("missing iterations"))?
                        .parse::<usize>()?,
                )
            }
            _ => return Err(EntryError::Arguments("unknown option")),
        }
    }
    let lock_path = socket.with_extension("owner.lock");
    let lock = OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .open(lock_path)?;
    rustix::fs::flock(&lock, rustix::fs::FlockOperation::NonBlockingLockExclusive)
        .map_err(std::io::Error::from)?;
    let params = Arc::new(Params::for_runtime()?);
    // In P, stopped and disengaged counts as parked for a model pick (`park`).
    openpilot_jetlink::park::spawn();
    // Carrot's auxiliary vision: xiaoge asks here for its camera models to run
    // on the App. Without the socket xiaoge keeps running them on the CPU.
    if let Err(error) = openpilot_jetlink::aux::serve_local(
        openpilot_jetlink::aux::shared(),
        Path::new(openpilot_jetlink::aux::SOCKET),
    ) {
        eprintln!("jetlink aux socket: {error}");
    }
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;
    let legacy_native = match env::var("JETLINK_MODEL_CONTRACT").as_deref() {
        Err(env::VarError::NotPresent) | Ok("app") => false,
        Ok("native-cinque-v3") => true,
        _ => {
            return Err(EntryError::Arguments(
                "JETLINK_MODEL_CONTRACT must be app or native-cinque-v3",
            ))
        }
    };
    let protocol_setting = env::var("JETLINK_PROTOCOL").unwrap_or_else(|_| "auto".into());
    let mut protocol =
        openpilot_jetlink::protocol_choice::ProtocolChoice::parse(if legacy_native {
            "2"
        } else {
            &protocol_setting
        })?;
    let cache = env::var_os("JETLINK_MODEL_CACHE")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/data/jetlink"));
    // ssikssik-pilot exposes USB Jetlink (`SsikssikJetlinkUSB`, matching
    // `openpilot/jetlink_adapter.py:83` and `jetlink/comma/gadget.py`). Default
    // to plain FunctionFS USB. The optional external display needs an NCM
    // side channel alongside bulk. Never rebind a running model session
    // on a HUD toggle, and honor explicit phone/transport settings.
    let transport_mode = if legacy_native {
        TransportMode::Usb
    } else {
        // Failure to read an optional HUD key must never block JetLink.
        let enabled = |key| params.get(key).is_ok_and(|v| v.as_deref() == Some(b"1"));
        let display = enabled("ClusterHudOutput")
            && enabled("ClusterHud")
            && params
                .get("ExternalHudEnabled")
                .is_ok_and(|v| v.as_deref() != Some(b"0"));
        TransportMode::device_with_default(if display {
            TransportMode::Auto
        } else {
            TransportMode::Usb
        })?
    };
    if matches!(transport_mode, TransportMode::Ios | TransportMode::Android) {
        if protocol_setting == "2" {
            return Err(EntryError::Arguments(
                "Phone Jetlink mode requires protocol3",
            ));
        }
        protocol = openpilot_jetlink::protocol_choice::ProtocolChoice::parse("3")?;
    }
    // The process lock above covers this adjacent, owner-only socket too.
    let wifi =
        if !legacy_native && matches!(transport_mode, TransportMode::Auto | TransportMode::Usb) {
            openpilot_jetlink::wifi::Service::bind(
                &socket.with_extension("wifi.sock"),
                (*params).clone(),
            )
            .map_err(|_| eprintln!("Jetlink Wi-Fi approval unavailable"))
            .ok()
        } else {
            None
        };
    let mut effective_transport = transport_mode;
    let mut reconnect_at = Instant::now();
    let mut owner = GadgetOwner::default();
    let mut input_power = InputPower::default();
    let clock = Instant::now();
    let mut recovery = Recovery::default();
    let mut rps = RpsSteerer::default();
    let shutdown_path = Path::new(lifecycle::SHUTDOWN_REQUEST_PATH);
    let starts_path = Path::new(lifecycle::STARTS_PATH);
    let server_path = Path::new(lifecycle::SERVER_PATH);
    // Never replay a stale power-off queued by a previous run (`jetlink_adapter.py:145`).
    lifecycle::finish_shutdown(shutdown_path);
    lifecycle::set_dormant_marker(Path::new(lifecycle::DORMANT_PATH), false);
    let mut born = if iterations.is_none() {
        let started = openpilot_jetlink::now_ns() as f64 / 1e9;
        let (wait, died) = lifecycle::note_start(starts_path, started);
        if wait > 0.0 {
            let detail = format!(
                "Backing off after crash loop ({died} times in {:.0} min), waiting {wait:.0} s",
                lifecycle::CRASH_WINDOW_S / 60.0
            );
            eprintln!("jetlink: {detail}");
            let until = Instant::now() + Duration::from_secs_f64(wait);
            let _ = publish_link(&socket, None, transport_mode, "blocked", &detail);
            while !stop.load(Ordering::Acquire) && Instant::now() < until {
                if lifecycle::pending_shutdown(shutdown_path).is_some() {
                    eprintln!("jetlink: power-off request ends crash-loop backoff");
                    break;
                }
                let remaining = until.saturating_duration_since(Instant::now());
                thread::sleep(Duration::from_millis(500).min(remaining));
                let _ = publish_link(&socket, None, transport_mode, "blocked", &detail);
            }
        }
        Some(started)
    } else {
        None
    };
    let mut presence = PresenceHold::default();
    let mut dormancy = Dormancy::default();
    let agnos = Path::new("/AGNOS").is_file();
    let usb_park = agnos
        && matches!(transport_mode, TransportMode::Usb | TransportMode::Auto)
        && Path::new(SC7_OPT_IN).is_file();
    let mut sc7_retry = Instant::now();
    let mut persisted_server = lifecycle::read_server_record(server_path);
    let mut server_sleeps = lifecycle::persisted_server_sleeps(server_path);
    let mut tuned = false;
    let mut tune_retry_at = Instant::now();
    let mut draw_restored = false;
    let mut tuning_restored = false;
    let mut link: Option<Link> = None;
    let mut usb_probes = 0usize;
    let mut speed_phy_restarted = false;
    let mut grace = Duration::from_secs(5);
    let mut failed = false;
    let mut failure_detail = String::new();
    let mut retrying: Option<RetryContext> = None;
    let mut count = 0;
    while !stop.load(Ordering::Acquire) {
        let now = clock.elapsed().as_secs_f64();
        let usb_devices = Path::new("/sys/bus/usb/devices");
        if link_disabled(&params, usb_devices) {
            retrying = None;
            speed_phy_restarted = false;
            tune_retry_at = Instant::now();
            if owner.enabled() {
                if let Some(current) = link.as_mut() {
                    owner.disable(|| current.teardown())?;
                }
                link = None;
                rps.reset();
                presence.clear();
            }
            lifecycle::set_dormant_marker(Path::new(lifecycle::DORMANT_PATH), false);
            if agnos {
                recovery.release_on_shutdown(|action| {
                    let stamp = openpilot_jetlink::now_ns();
                    usb_helper(&["--recover-cable", action.name(), &stamp.to_string()])
                        .unwrap_or_else(|err| {
                            eprintln!("Jetlink USB {action:?}: {err}");
                            false
                        })
                });
                if !draw_restored && restore_input().unwrap_or(false) {
                    draw_restored = true;
                    input_power = InputPower::default();
                }
                if tuned || !tuning_restored {
                    match usb_helper(&["--tune-restore"]) {
                        Ok(_) => {
                            tuned = false;
                            tuning_restored = true;
                        }
                        Err(err) => eprintln!("Jetlink kernel tuning restore: {err}"),
                    }
                }
            }
            params.put(
                "JetlinkStatus",
                &serde_json::to_vec(&serde_json::json!({"phase":"OFF","detail":"","generation":""}))?,
            )?;
            publish_link(&socket, None, transport_mode, "waiting", "")?;
            count += 1;
            if iterations == Some(count) {
                break;
            }
            thread::sleep(Duration::from_millis(500));
            continue;
        }
        draw_restored = false;
        tuning_restored = false;
        // Carrot: no setting gates the link; a USB host attaching starts it.
        if agnos {
            input_power.step(
                now,
                fs::read_to_string(jetlink_power::POWER_ROLE)
                    .ok()
                    .as_deref()
                    .map(str::trim),
                cut_input,
            );
            // Apply UDC compliance modes (`Y/Y`) and VM sysctls before the first
            // Sink-attach / role-hold edge, matching `owner.py:659`.
            if !tuned && Instant::now() >= tune_retry_at {
                tuning_restored = false;
                match usb_helper(&["--tune-apply"]) {
                    Ok(true) => tuned = true,
                    Ok(false) => {
                        tune_retry_at = Instant::now() + TUNE_RETRY_BACKOFF;
                    }
                    Err(err) => {
                        eprintln!("Jetlink kernel tuning apply: {err}");
                        tune_retry_at = Instant::now() + TUNE_RETRY_BACKOFF;
                    }
                }
            }
        }
        if let Some(peer) = link
            .as_ref()
            .and_then(|peer| peer.status.lock().ok().map(|s| s["peer"].clone()))
            .filter(serde_json::Value::is_object)
        {
            if peer.get("sleep_after").is_some() {
                server_sleeps = lifecycle::server_sleeps(peer.get("sleep_after"));
                if persisted_server.as_ref() != Some(&peer) {
                    lifecycle::write_server_record(server_path, &peer);
                    persisted_server = Some(peer);
                }
            }
        }
        let offroad = params.get("IsOffroad").ok().flatten().as_deref() == Some(b"1")
            && params.get("IsOnroad").ok().flatten().as_deref() == Some(b"0");
        let in_park = openpilot_jetlink::park::in_park();
        let active_client = link
            .as_ref()
            .and_then(|peer| peer.server.as_ref())
            .is_some_and(Server::has_client);
        let selected_model = openpilot_ssikssik::catalog::selected_with_additions(&params, None)
            .ok()
            .flatten()
            .map(|entry| entry.sha);
        let ios_composite = transport_mode == TransportMode::Ios
            || (effective_transport.composite()
                && link
                    .as_ref()
                    .is_some_and(|peer| peer.tcp.load(Ordering::Acquire)));
        let shutdown_requested = lifecycle::shutdown_requested(shutdown_path);
        // A reversed Jetson cannot wake a released gadget. Wake the owner
        // first; the ordinary parked retry still needs fresh identification.
        let jetson_wake = agnos
            && dormancy.is_dormant()
            && offroad
            && !active_client
            && !shutdown_requested
            && !ios_composite
            && matches!(transport_mode, TransportMode::Usb | TransportMode::Auto)
            && params.get_bool(openpilot_ssikssik::USB).unwrap_or(false)
            && ((usb_park && sc7_hint(Path::new(SC7_WAKE), openpilot_jetlink::now_ns()))
                || recovery.take_jetson_wake(|| recovery::observe(offroad, false)));
        // An opt-in NOO installation can span a camera build and a 120 s
        // benchmark. Keep the USB lease alive while the parked owner polls.
        // This is not a driving client and must not block shutdown below.
        let helper_installing = link.as_ref().is_some_and(|peer| {
            peer.status
                .lock()
                .is_ok_and(|s| s["state"] == "loading" && s["preparation"]["stage"] == "noo-v8")
        }) || openpilot_jetlink::client::jetpack::stay_awake();
        let action = dormancy.step(
            now,
            DormancyInput {
                offroad,
                in_park,
                ios_composite,
                server_sleeps,
                active_client: active_client || helper_installing,
                jetson_wake,
                shutdown_requested,
                model_selection: selected_model.as_deref(),
            },
        );
        let action = if usb_park && action == DormancyAction::GoDormant {
            let allowed = || {
                let stamp = openpilot_jetlink::now_ns();
                sc7_hint(Path::new(SC7_ALLOW), stamp)
                    && !sc7_hint(Path::new(SC7_WAKE), stamp)
                    && !stop.load(Ordering::Acquire)
                    && Path::new(SC7_OPT_IN).is_file()
                    && !lifecycle::shutdown_requested(shutdown_path)
                    && params.get_bool(openpilot_ssikssik::USB).unwrap_or(false)
                    && params.get("IsOffroad").ok().flatten().as_deref() == Some(b"1")
                    && params.get("IsOnroad").ok().flatten().as_deref() == Some(b"0")
                    && params.get("IsEngaged").ok().flatten().as_deref() == Some(b"0")
                    && link.as_ref().is_some_and(|l| {
                        l.server.as_ref().is_some_and(|s| !s.has_client())
                            && !l.tcp.load(Ordering::Acquire)
                            && l.session.configured().unwrap_or(false)
                            && l.session.speed().is_ok_and(|speed| {
                                l.status.lock().is_ok_and(|s| sc7_ready(&s, &speed))
                            })
                    })
            };
            if Instant::now() >= sc7_retry
                && allowed()
                && {
                    sc7_retry = Instant::now() + Duration::from_secs(10);
                    openpilot_jetlink::sc7::approve()
                }
                && allowed()
                // The door monitor needs the owner's PID to request a wake.
                && lifecycle::set_dormant_marker(Path::new(lifecycle::DORMANT_PATH), true)
            {
                eprintln!("jetlink: paired USB park acknowledged");
                action
            } else {
                dormancy.defer_suspend();
                DormancyAction::None
            }
        } else {
            action
        };
        match action {
            DormancyAction::GoDormant => {
                retrying = None;
                if !usb_park {
                    lifecycle::set_dormant_marker(Path::new(lifecycle::DORMANT_PATH), true);
                }
                if owner.enabled() {
                    if let Some(current) = link.as_mut() {
                        owner.disable(|| current.teardown())?;
                    }
                    link = None;
                    rps.reset();
                }
                presence.clear();
            }
            DormancyAction::Wake => {
                lifecycle::set_dormant_marker(Path::new(lifecycle::DORMANT_PATH), false);
                recovery.on_wake();
                speed_phy_restarted = false;
                reconnect_at = Instant::now();
                failed = false;
            }
            DormancyAction::None => {}
        }
        if !active_client {
            if let Some(reason) = lifecycle::pending_shutdown(shutdown_path) {
                if owner.enabled() {
                    if let Some(current) = link.as_mut() {
                        owner.disable(|| current.teardown())?;
                    }
                    link = None;
                    rps.reset();
                }
                lifecycle::set_dormant_marker(Path::new(lifecycle::DORMANT_PATH), false);
                handle_jetson_shutdown(&reason, effective_transport, protocol.version, &stop);
                lifecycle::finish_shutdown(shutdown_path);
                reconnect_at = Instant::now() + Duration::from_secs(5);
            }
        }
        if agnos {
            let connected = link.as_ref().is_some_and(|peer| {
                peer.hello.load(Ordering::Acquire)
                    || peer.tcp.load(Ordering::Acquire)
                    || peer.session.configured().unwrap_or(true)
            });
            let charge_phone = ios_composite
                && params.get_bool("JetlinkChargePhone").unwrap_or(false);
            recovery.clear_stale_hold(connected || recovery::host_attached(), |action| {
                let stamp = openpilot_jetlink::now_ns();
                usb_helper(&["--recover-cable", action.name(), &stamp.to_string()]).unwrap_or_else(
                    |err| {
                        eprintln!("Jetlink USB {action:?}: {err}");
                        false
                    },
                )
            });
            if recovery.held()
                || recovery.charging()
                || charge_phone
                || params.get_bool(openpilot_ssikssik::USB).unwrap_or(false)
            {
                step_port_recovery(
                    &mut recovery,
                    now,
                    dormancy.is_dormant(),
                    connected,
                    || parked(&params),
                    |allow_recovery| {
                        recovery::observe_with_charging(allow_recovery, connected, charge_phone)
                    },
                    |action| {
                        let stamp = openpilot_jetlink::now_ns();
                        usb_helper(&["--recover-cable", action.name(), &stamp.to_string()])
                            .unwrap_or_else(|err| {
                                eprintln!("Jetlink USB {action:?}: {err}");
                                false
                            })
                    },
                );
            }
        }
        if agnos {
            let net_ready = link.as_ref().is_some_and(|current| current.cable.is_some());
            rps.step(now, offroad, net_ready, || mobile::root("rps").is_ok());
        }
        if owner.enabled() {
            if let Some(current) = &link {
                // Never bounce UDC in-place while a composite NCM cable owns the
                // netdev: unbinding destroys the NCM interface and crashes
                // MobileCable with ENODEV mid-enumeration (`owner.py:16-18`).
                if current.cable.is_none()
                    && !current.tcp.load(Ordering::Acquire)
                    && !current.session.configured().unwrap_or(true)
                {
                    let _ = current.session.check_stalled_enumeration();
                }
            }
        }
        if failed && Instant::now() >= reconnect_at {
            failed = false;
        }
        let raw_attached = openpilot_jetlink::physical::device_attached(transport_mode);
        let attached = presence.observe(now, raw_attached);
        if !attached && !owner.enabled() {
            retrying = None;
            speed_phy_restarted = false;
        }
        if link
            .as_ref()
            .and_then(|current| current.server.as_ref())
            .is_some_and(|server| server.ready.load(Ordering::Acquire))
        {
            speed_phy_restarted = false;
        }
        let lost = link
            .as_ref()
            .and_then(|link| link.server.as_ref())
            .is_some_and(|server| server.error.lock().is_ok_and(|error| !error.is_empty()));
        let requested_orin = if Path::new("/TICI").is_file() {
            selected_model.clone()
        } else {
            openpilot_jetlink::jetson_pick::requested_entry(&cache)
                .ok()
                .flatten()
                .map(|entry| entry.sha)
        };
        let model_switch = link.as_ref().is_some_and(|current| {
            let ready = current
                .server
                .as_ref()
                .is_some_and(|server| server.ready.load(Ordering::Acquire));
            let selected_tcp = current.tcp.load(Ordering::Acquire);
            let null = serde_json::Value::Null;
            let snapshot = current.status.lock().ok();
            let peer = snapshot
                .as_ref()
                .map(|value| &value["peer"])
                .unwrap_or(&null);
            let loaded_sha = snapshot.as_ref().and_then(|value| value["sha256"].as_str());
            should_switch_orin_model(
                offroad,
                in_park,
                selected_tcp,
                ready,
                peer,
                loaded_sha,
                requested_orin.as_deref(),
                openpilot_jetlink::park::servicing(),
            )
        });
        if owner.enabled() && (lost || model_switch || !attached) {
            let current = link
                .as_mut()
                .ok_or(Error::Contract("owned Jetlink session missing"))?;
            let selected_tcp = current.tcp.load(Ordering::Acquire);
            let hello_failed = !current.hello.load(Ordering::Acquire);
            let hello_attempted = current.hello_attempted.load(Ordering::Acquire);
            let lost_detail = current
                .server
                .as_ref()
                .and_then(|server| server.error.lock().ok().map(|v| v.clone()))
                .unwrap_or_default();
            let lost_peer = current
                .status
                .lock()
                .ok()
                .and_then(|value| value.get("peer").filter(|peer| peer.is_object()).cloned());
            if lost && attached && !model_switch && !lost_detail.is_empty() {
                retrying = Some(RetryContext {
                    detail: lost_detail.clone(),
                    peer: lost_peer,
                });
            } else {
                retrying = None;
            }
            let mut phy_restarted_now = false;
            if attached && selected_tcp && current.session.configured()? {
                // An established NCM selection never triggers a USB probe until
                // physical detach; reconnect over the retained cable owner.
                current.stop_inference()?;
            } else {
                owner.disable(|| current.teardown())?;
                link = None;
                rps.reset();
                if !raw_attached {
                    presence.clear();
                }
                if !attached {
                    protocol = openpilot_jetlink::protocol_choice::ProtocolChoice::parse(
                        if legacy_native {
                            "2"
                        } else if matches!(
                            transport_mode,
                            TransportMode::Ios | TransportMode::Android
                        ) {
                            "3"
                        } else {
                            &protocol_setting
                        },
                    )?;
                    effective_transport = transport_mode;
                    usb_probes = 0;
                    speed_phy_restarted = false;
                    grace = Duration::from_secs(5);
                } else {
                    if should_restart_phy_for_speed(
                        agnos,
                        lost,
                        attached,
                        model_switch,
                        selected_tcp,
                        dormancy.is_dormant(),
                        speed_phy_restarted,
                        &lost_detail,
                        parked(&params),
                    ) {
                        // A Jetson that fell back to USB 2.0 high-speed while UDC
                        // was unbound stays stuck there across UDC rebinds until
                        // the QMP SuperSpeed PHY is cold-restarted (`none -> peripheral`).
                        speed_phy_restarted = true;
                        let stamp = openpilot_jetlink::now_ns();
                        match usb_helper(&[
                            "--recover-cable",
                            Action::RestartPhy.name(),
                            &stamp.to_string(),
                        ]) {
                            Ok(true) => {
                                eprintln!(
                                    "jetlink: USB 2.0 high-speed fallback detected while parked; restarted SuperSpeed PHY"
                                );
                                phy_restarted_now = true;
                            }
                            Ok(false) => {}
                            Err(err) => {
                                eprintln!("Jetlink SuperSpeed PHY restart: {err}");
                            }
                        }
                    }
                    if !model_switch && hello_attempted && hello_failed && !selected_tcp {
                        protocol.handshake_failed();
                        usb_probes += 1;
                        if transport_mode == TransportMode::Auto
                            && protocol_setting == "auto"
                            && usb_probes >= 2
                        {
                            usb_probes = 0;
                            grace = Duration::from_secs(30);
                        } else {
                            grace = Duration::from_secs(5);
                        }
                    }
                }
            }
            reconnect_at = Instant::now()
                + if phy_restarted_now || (model_switch && !lost && attached) {
                    Duration::from_secs(1)
                } else {
                    Duration::from_secs(5)
                };
            failed = false;
        }
        let result =
            if raw_attached && !failed && !dormancy.is_dormant() && Instant::now() >= reconnect_at
            {
            if owner.enabled() {
                if let Some(link) = &mut link {
                    if link.server.is_none() {
                        let spawned = link.spawn(
                            &socket,
                            options(
                                TransportMode::Ios,
                                transport_mode,
                                openpilot_jetlink::wire::Version::V3,
                                grace,
                                &cache,
                                legacy_native,
                            ),
                        );
                        if spawned.is_ok() {
                            retrying = None;
                        }
                        spawned
                    } else {
                        Ok(())
                    }
                } else {
                    Err(Error::Contract("enabled gadget has no owner"))
                }
            } else {
                owner.enable(false, || {
                    setup_gadget(effective_transport)?;
                    let session = Session::open(
                        Path::new(openpilot_jetlink::gadget::FFS_MOUNT),
                        Path::new(openpilot_jetlink::gadget::GADGET),
                        Path::new("/sys/class/udc"),
                    )?;
                    let mut candidate = Link {
                        wifi: wifi.clone(),
                        session,
                        cable: None,
                        server: None,
                        cancel: None,
                        hello: Arc::new(AtomicBool::new(false)),
                        hello_attempted: Arc::new(AtomicBool::new(false)),
                        tcp: Arc::new(AtomicBool::new(false)),
                        status: Arc::new(Mutex::new(serde_json::json!({}))),
                    };
                    let prepared = (|| {
                        if effective_transport.composite() {
                            candidate.cable = Some(MobileCable::start(
                                Arc::clone(&candidate.session),
                                Duration::from_secs(5),
                            )?);
                        }
                        candidate.spawn(
                            &socket,
                            options(
                                effective_transport,
                                transport_mode,
                                protocol.version,
                                grace,
                                &cache,
                                legacy_native,
                            ),
                        )
                    })();
                    if let Err(error) = prepared {
                        if let Err(cleanup) = candidate.teardown() {
                            return Err(Error::Native(format!(
                                "{error}; unsafe Jetlink cleanup: {cleanup}"
                            )));
                        }
                        return Err(error);
                    }
                    rps.reset();
                    retrying = None;
                    link = Some(candidate);
                    Ok(())
                })
            }
        } else {
            Ok(())
        };
        let attempt_error = result.is_err();
        if let Err(error) = result {
            failed = true;
            failure_detail = error.to_string();
            reconnect_at = Instant::now() + setup_backoff(&failure_detail);
            if should_fallback_to_usb(
                transport_mode,
                effective_transport,
                link.is_some(),
                &failure_detail,
            ) {
                // Optional NCM setup must not disable the existing bulk path.
                // The root helper verifies the gadget is detached and owns the
                // network resources before a fresh USB-only attempt is allowed.
                match mobile::root("--teardown") {
                    Ok(()) => {
                        effective_transport = TransportMode::Usb;
                        reconnect_at = Instant::now() + Duration::from_secs(5);
                        failed = false;
                    }
                    Err(cleanup) => {
                        eprintln!("Jetlink cannot safely retry after NCM failure: {cleanup}")
                    }
                }
            }
            params.put(
                "JetlinkStatus",
                serde_json::to_vec(
                    &serde_json::json!({"phase":"ERROR","detail":error.to_string()}),
                )?
                .as_slice(),
            )?;
            publish_link(
                &socket,
                link.as_ref(),
                transport_mode,
                if failed { "blocked" } else { "retrying" },
                &error.to_string(),
            )?;
        }
        if !failed && !attempt_error {
            let server = link.as_ref().and_then(|link| link.server.as_ref());
            let mut detail = server
                .map(|s| {
                    s.error
                        .lock()
                        .map(|v| v.clone())
                        .unwrap_or_else(|_| "owner status poisoned".into())
                })
                .unwrap_or_default();
            let ready = server.is_some_and(|s| s.ready.load(Ordering::Acquire));
            let preserved_peer = if !owner.enabled() {
                if let Some(retry) = &retrying {
                    detail = retry.detail.clone();
                    retry.peer.as_ref()
                } else {
                    None
                }
            } else {
                None
            };
            let phase = if !owner.enabled() {
                if retrying.is_some() {
                    "LOST"
                } else {
                    "OFF"
                }
            } else if ready {
                "READY"
            } else if !detail.is_empty() {
                "LOST"
            } else {
                "PREPARING"
            };
            params.put("JetlinkStatus",&serde_json::to_vec(&serde_json::json!({"phase":phase,"detail":detail,"generation":server.as_ref().map(|s|openpilot_jetlink::rpc::encode_generation(s.generation)).unwrap_or_default()}))?)?;
            publish_link_with_peer(
                &socket,
                link.as_ref(),
                preserved_peer,
                transport_mode,
                match phase {
                    "OFF" => "waiting",
                    "READY" => "ready",
                    "LOST" => "retrying",
                    _ => "connecting",
                },
                &detail,
            )?;
        }
        if failed && !attempt_error {
            publish_link(
                &socket,
                link.as_ref(),
                transport_mode,
                "blocked",
                &failure_detail,
            )?;
        }
        if stop.load(Ordering::Acquire) {
            if let Some(started) = born.take() {
                lifecycle::forget_start(starts_path, started);
            }
            break;
        }
        count += 1;
        if iterations == Some(count) {
            break;
        }
        thread::sleep(Duration::from_millis(500));
    }
    if let Some(started) = born.take() {
        lifecycle::forget_start(starts_path, started);
    }
    if let Some(link) = &mut link {
        link.teardown()?;
    }
    lifecycle::set_dormant_marker(Path::new(lifecycle::DORMANT_PATH), false);
    if agnos {
        // Draw first while any role hold still keeps the far end attached (`owner.py:685`);
        // the helper itself refuses unless the port is empty.
        let _ = restore_input();
        recovery.release_on_shutdown(|action| {
            let stamp = openpilot_jetlink::now_ns();
            usb_helper(&["--recover-cable", action.name(), &stamp.to_string()]).unwrap_or_else(
                |err| {
                    eprintln!("Jetlink USB {action:?}: {err}");
                    false
                },
            )
        });
        if tuned || link_disabled(&params, Path::new("/sys/bus/usb/devices")) {
            if let Err(err) = usb_helper(&["--tune-restore"]) {
                eprintln!("Jetlink kernel tuning restore: {err}");
            }
        }
    }
    Ok(())
}

fn main() -> std::process::ExitCode {
    match openpilot_managed_entry::runtime("openpilot.jetlink_adapter", "jetlinkd", || {
        run().map_err(openpilot_managed_entry::StepError::raised)
    }) {
        Ok(_) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("jetlinkd: {error}");
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sc7_only_accepts_the_paired_orin_configuration_at_superspeed() {
        let mut status = serde_json::json!({
            "state": "ready",
            "peer": {"device":"Orin-sm87","backend":"trt","protocol":3,"sleep_after":300}
        });
        assert!(sc7_ready(&status, "super-speed"));
        assert!(!sc7_ready(&status, "high-speed"));
        for field in ["device", "backend", "protocol", "sleep_after"] {
            let mut incomplete = status.clone();
            incomplete["peer"].as_object_mut().unwrap().remove(field);
            assert!(!sc7_ready(&incomplete, "super-speed"));
        }
        status["state"] = serde_json::json!("loading");
        assert!(!sc7_ready(&status, "super-speed"));
    }

    #[test]
    fn sc7_hints_require_a_fresh_private_regular_file() {
        use std::os::unix::fs::{symlink, PermissionsExt};
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("hint");
        let now = 2_000_000_000;
        assert!(!sc7_hint(&file, now));
        for invalid in [
            "",
            "1100000000",
            "2000000001",
            "-1",
            "2000000000 ",
            "000000000002000000000",
        ] {
            fs::write(&file, invalid).unwrap();
            assert!(!sc7_hint(&file, now));
        }
        fs::write(&file, "1100000001").unwrap();
        fs::set_permissions(&file, fs::Permissions::from_mode(0o600)).unwrap();
        assert!(sc7_hint(&file, now));
        let alias = dir.path().join("alias");
        symlink(&file, &alias).unwrap();
        assert!(!sc7_hint(&alias, now));
        fs::set_permissions(&file, fs::Permissions::from_mode(0o666)).unwrap();
        assert!(!sc7_hint(&file, now));
    }

    #[test]
    fn controller_conflict_can_recover_after_adb_releases_without_hot_retry() {
        assert_eq!(
            setup_backoff("USB gadget 'g1' already holds the device controller (a600000.dwc3)"),
            Duration::from_secs(2)
        );
        assert_eq!(
            setup_backoff("a USB gadget already owns the controller"),
            Duration::from_secs(2)
        );
        assert_eq!(
            setup_backoff("[adb-handoff:opt_in_missing] ADB handoff permission is missing"),
            Duration::from_secs(2)
        );
        assert_eq!(setup_backoff("USB mount failed"), Duration::from_secs(60));
        assert_eq!(
            setup_backoff("mobile helper gadget: unexpected NCM configuration link"),
            Duration::from_secs(60)
        );
    }

    #[test]
    fn ncm_fallback_triggers_only_for_non_transient_auto_composite_failures() {
        assert!(should_fallback_to_usb(
            TransportMode::Auto,
            TransportMode::Auto,
            false,
            "mobile helper gadget: NCM unsupported"
        ));
        assert!(should_fallback_to_usb(
            TransportMode::Auto,
            TransportMode::Auto,
            false,
            "USB mount failed"
        ));
        // Transient controller conflicts must retry NCM rather than abandoning it.
        for transient in [
            "USB gadget 'g1' already holds the device controller (a600000.dwc3)",
            "a USB gadget already owns the controller",
            "[adb-handoff:offroad] Offroad required",
        ] {
            assert!(
                !should_fallback_to_usb(TransportMode::Auto, TransportMode::Auto, false, transient),
                "{transient}"
            );
        }
        // Non-Auto modes, already-fallback USB transport, and live links never fall back.
        assert!(!should_fallback_to_usb(
            TransportMode::Ios,
            TransportMode::Ios,
            false,
            "mobile helper gadget: NCM unsupported"
        ));
        assert!(!should_fallback_to_usb(
            TransportMode::Usb,
            TransportMode::Usb,
            false,
            "USB mount failed"
        ));
        assert!(!should_fallback_to_usb(
            TransportMode::Auto,
            TransportMode::Usb,
            false,
            "USB mount failed"
        ));
        assert!(!should_fallback_to_usb(
            TransportMode::Auto,
            TransportMode::Auto,
            true,
            "mobile helper gadget: NCM unsupported"
        ));
    }

    #[test]
    fn orin_model_switch_triggers_only_when_ready_usb_orin_is_parked_or_offroad() {
        let orin = serde_json::json!({
            "protocol": 3,
            "backend": "trt",
            "device": "NVIDIA Orin",
            "carrot_host": "jetson"
        });
        let phone = serde_json::json!({
            "protocol": 3,
            "backend": "ort",
            "device": "coreml-Apple A18"
        });
        let sha_a = Some(openpilot_jetlink::jetson_pick::KR_V5_SHA);
        let sha_b = Some(openpilot_jetlink::jetson_pick::KR_V8_SHA);

        // Offroad or in_park with changed model switches.
        assert!(should_switch_orin_model(
            true, false, false, true, &orin, sha_a, sha_b, false
        ));
        assert!(should_switch_orin_model(
            false, true, false, true, &orin, sha_a, sha_b, false
        ));
        // Explicit park servicing request switches even for same model while in_park.
        assert!(should_switch_orin_model(
            false, true, false, true, &orin, sha_a, sha_a, true
        ));

        // Driving (not offroad and not in_park) NEVER switches.
        assert!(!should_switch_orin_model(
            false, false, false, true, &orin, sha_a, sha_b, false
        ));
        assert!(!should_switch_orin_model(
            false, false, false, true, &orin, sha_a, sha_b, true
        ));
        // Same model without park servicing does not switch.
        assert!(!should_switch_orin_model(
            true, false, false, true, &orin, sha_a, sha_a, false
        ));
        // Not ready, TCP transport, non-Orin peer, or missing SHA never switch.
        assert!(!should_switch_orin_model(
            true, false, false, false, &orin, sha_a, sha_b, false
        ));
        assert!(!should_switch_orin_model(
            true, false, true, true, &orin, sha_a, sha_b, false
        ));
        assert!(!should_switch_orin_model(
            true, false, false, true, &phone, sha_a, sha_b, false
        ));
        assert!(!should_switch_orin_model(
            true, false, false, true, &orin, None, sha_b, false
        ));
        assert!(!should_switch_orin_model(
            true, false, false, true, &orin, sha_a, None, false
        ));
    }

    #[test]
    fn ep0_busy_retries_in_one_second_without_falling_back_from_ncm() {
        for detail in [
            "Jetlink contract: FunctionFS ep0 busy",
            "Device or resource busy (os error 16)",
        ] {
            assert_eq!(setup_backoff(detail), Duration::from_secs(1), "{detail}");
            assert!(
                !should_fallback_to_usb(TransportMode::Auto, TransportMode::Auto, false, detail),
                "{detail}"
            );
        }
    }

    #[test]
    fn gadget_ready_requires_ep0_matching_mode_symlinks_and_owned_udc() {
        use std::os::unix::fs::symlink;
        let dir = tempfile::tempdir().unwrap();
        let gadget = dir.path().join("gadget");
        let mount = dir.path().join("ffs");
        fs::create_dir_all(gadget.join("configs/c.1")).unwrap();
        fs::create_dir_all(gadget.join("functions/ffs.jetlink")).unwrap();
        fs::create_dir_all(gadget.join("functions/ncm.jetlink")).unwrap();
        fs::create_dir_all(&mount).unwrap();
        assert!(!gadget_ready(&gadget, &mount, false));

        fs::write(mount.join("ep0"), b"").unwrap();
        fs::write(gadget.join("UDC"), b"\n").unwrap();
        symlink(
            gadget.join("functions/ffs.jetlink"),
            gadget.join("configs/c.1/ffs.jetlink"),
        )
        .unwrap();
        assert!(gadget_ready(&gadget, &mount, false));
        assert!(!gadget_ready(&gadget, &mount, true));

        symlink(
            gadget.join("functions/ncm.jetlink"),
            gadget.join("configs/c.1/ncm.jetlink"),
        )
        .unwrap();
        assert!(gadget_ready(&gadget, &mount, true));
        assert!(!gadget_ready(&gadget, &mount, false));
    }

    #[test]
    fn link_disabled_detects_explicit_usb_off_and_egpu_presence() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let usb = dir.path().join("usb");
        fs::create_dir_all(&usb).unwrap();
        // Missing, empty, or non-"1" param -> disabled (matches settings.py:mode() and get_bool).
        assert!(link_disabled(&params, &usb));
        params.put(openpilot_ssikssik::USB, b"").unwrap();
        assert!(link_disabled(&params, &usb));
        params.put(openpilot_ssikssik::USB, b"2").unwrap();
        assert!(link_disabled(&params, &usb));
        // Explicit USB on ("1") and no eGPU -> enabled.
        params.put_bool(openpilot_ssikssik::USB, true).unwrap();
        assert!(!link_disabled(&params, &usb));
        // Explicit USB off -> disabled even without eGPU.
        params.put_bool(openpilot_ssikssik::USB, false).unwrap();
        assert!(link_disabled(&params, &usb));
        // USB on + eGPU present -> disabled.
        params.put_bool(openpilot_ssikssik::USB, true).unwrap();
        let dev = usb.join("1-1");
        fs::create_dir_all(&dev).unwrap();
        fs::write(dev.join("idVendor"), "174c\n").unwrap();
        fs::write(dev.join("idProduct"), "2464\n").unwrap();
        assert!(link_disabled(&params, &usb));
    }

    #[test]
    fn dormancy_suppresses_retry_and_restart_while_permitting_release_and_stop() {
        use openpilot_jetlink::recovery::{Cable, Role};

        // 1. Retry is suppressed while dormant (and not burned), then runs once awake.
        let mut retry_recovery = Recovery::default();
        let mut actions = Vec::new();
        for t in [0., 3.] {
            step_port_recovery(
                &mut retry_recovery,
                t,
                false,
                false,
                || true,
                |parked| Cable {
                    role: Role::Source,
                    parked,
                    jetson: true,
                    ..Default::default()
                },
                |a| {
                    actions.push((t, a));
                    false // initial Hold fails -> settled = true, held = false
                },
            );
        }
        assert_eq!(actions, [(3., Action::Hold)]);
        for t in [4., 6., 8., 10., 12.] {
            step_port_recovery(
                &mut retry_recovery,
                t,
                true, // dormant
                false,
                || true,
                |parked| {
                    assert!(!parked, "dormancy must clear Cable.parked");
                    Cable {
                        role: Role::Source,
                        parked,
                        jetson: true,
                        ..Default::default()
                    }
                },
                |a| {
                    actions.push((t, a));
                    true
                },
            );
        }
        assert_eq!(actions, [(3., Action::Hold)]);
        // Once awake and parked, Retry fires cleanly.
        for t in [14., 16., 18.] {
            step_port_recovery(
                &mut retry_recovery,
                t,
                false,
                false,
                || true,
                |parked| {
                    assert!(parked);
                    Cable {
                        role: Role::Source,
                        parked,
                        jetson: true,
                        ..Default::default()
                    }
                },
                |a| {
                    actions.push((t, a));
                    true
                },
            );
        }
        assert_eq!(actions, [(3., Action::Hold), (14., Action::Retry)]);
        assert!(retry_recovery.held());

        // 2. While dormant with an active hold, stalled Sink never triggers Restart,
        //    whereas unplugging to Empty still triggers Release and Stop.
        let mut cleanup_recovery = Recovery::default();
        let mut cleanup_actions = Vec::new();
        for t in [0., 3.] {
            step_port_recovery(
                &mut cleanup_recovery,
                t,
                false,
                false,
                || true,
                |parked| Cable {
                    role: Role::Source,
                    parked,
                    ..Default::default()
                },
                |a| {
                    cleanup_actions.push((t, a));
                    true // Hold succeeds -> held = true
                },
            );
        }
        assert!(cleanup_recovery.held());
        assert_eq!(cleanup_actions, [(3., Action::Hold)]);

        // Stalled Sink while dormant must not trigger Restart.
        for t in [4., 6., 18., 22., 30.] {
            step_port_recovery(
                &mut cleanup_recovery,
                t,
                true, // dormant
                false,
                || true,
                |parked| {
                    assert!(!parked);
                    Cable {
                        role: Role::Sink,
                        parked,
                        stalled: true,
                        ..Default::default()
                    }
                },
                |a| {
                    cleanup_actions.push((t, a));
                    true
                },
            );
        }
        assert_eq!(cleanup_actions, [(3., Action::Hold)]);

        // Unplugging while dormant must still Release the sink hold after 5 s
        // and Stop UDC peripheral mode 1.5 s later.
        for t in [31., 36., 37.5] {
            step_port_recovery(
                &mut cleanup_recovery,
                t,
                true, // dormant
                false,
                || true,
                |parked| {
                    assert!(!parked);
                    Cable {
                        role: Role::Empty,
                        parked,
                        peripheral_on: true,
                        ..Default::default()
                    }
                },
                |a| {
                    cleanup_actions.push((t, a));
                    true
                },
            );
        }
        assert!(!cleanup_recovery.held());
        assert_eq!(
            cleanup_actions,
            [
                (3., Action::Hold),
                (36., Action::Release),
                (37.5, Action::Stop),
            ]
        );

        // 3. Defense-in-depth closure check blocks Retry and Restart during dormancy
        //    even if Cable.parked were true.
        let mut guard_recovery = Recovery::default();
        let mut guard_actions = Vec::new();
        for t in [0., 3.] {
            step_port_recovery(
                &mut guard_recovery,
                t,
                false,
                false,
                || true,
                |parked| Cable {
                    role: Role::Source,
                    parked,
                    ..Default::default()
                },
                |a| {
                    guard_actions.push(a);
                    true
                },
            );
        }
        for t in [4., 6., 18., 22.] {
            step_port_recovery(
                &mut guard_recovery,
                t,
                true, // dormant
                false,
                || true,
                |_| Cable {
                    role: Role::Sink,
                    parked: true,
                    stalled: true,
                    ..Default::default()
                },
                |a| {
                    guard_actions.push(a);
                    true
                },
            );
        }
        assert_eq!(guard_actions, [Action::Hold]);
    }

    #[test]
    fn ncm_teardown_triggers_only_for_active_symlink_or_mobile_state() {
        use std::os::unix::fs::symlink;
        let dir = tempfile::tempdir().unwrap();
        let gadget = dir.path().join("gadget");
        let state = dir.path().join("state");
        fs::create_dir_all(gadget.join("configs/c.1")).unwrap();
        fs::create_dir_all(gadget.join("functions/ncm.jetlink")).unwrap();
        fs::create_dir_all(&state).unwrap();

        // Retained detached functions/ncm.jetlink directory alone needs no teardown.
        assert!(!needs_ncm_teardown(&gadget, &state));

        // Active NCM symlink requires teardown.
        symlink(
            gadget.join("functions/ncm.jetlink"),
            gadget.join("configs/c.1/ncm.jetlink"),
        )
        .unwrap();
        assert!(needs_ncm_teardown(&gadget, &state));
        fs::remove_file(gadget.join("configs/c.1/ncm.jetlink")).unwrap();
        assert!(!needs_ncm_teardown(&gadget, &state));

        // Active mobile interface or dnsmasq pid file also requires teardown.
        fs::write(state.join("interface"), "usb1 7\n").unwrap();
        assert!(needs_ncm_teardown(&gadget, &state));
        fs::remove_file(state.join("interface")).unwrap();
        fs::write(state.join("dnsmasq.pid"), "1234\n").unwrap();
        assert!(needs_ncm_teardown(&gadget, &state));
    }

    #[test]
    fn publish_link_with_peer_preserves_jetson_identity_during_retry_backoff() {
        let dir = tempfile::tempdir().unwrap();
        let socket = dir.path().join("carrot-jetlink.sock");
        let peer = serde_json::json!({
            "protocol": 3,
            "backend": "trt",
            "device": "NVIDIA Orin",
            "carrot_host": "jetson"
        });
        publish_link_with_peer(
            &socket,
            None,
            Some(&peer),
            TransportMode::Usb,
            "retrying",
            "park before preparing the Orin model",
        )
        .unwrap();
        let written = openpilot_jetlink::status::read_json(&dir.path().join("carrot-jetlink.json"));
        assert_eq!(written["state"], "retrying");
        assert_eq!(written["error"], "park before preparing the Orin model");
        assert_eq!(written["peer"]["device"], "NVIDIA Orin");
        assert_eq!(written["configured_transport"], "usb");
    }

    #[test]
    fn speed_phy_restart_triggers_only_once_for_parked_high_speed_rejection() {
        let speed_err = "Jetlink contract: unsupported USB speed; use USB3 data cable";
        assert!(should_restart_phy_for_speed(
            true, true, true, false, false, false, false, speed_err, true
        ));
        // Already restarted, driving (unparked), dormant, TCP, detached, or other error must not trigger.
        assert!(!should_restart_phy_for_speed(
            true, true, true, false, false, false, true, speed_err, true
        ));
        assert!(!should_restart_phy_for_speed(
            true, true, true, false, false, false, false, speed_err, false
        ));
        assert!(!should_restart_phy_for_speed(
            true, true, true, false, false, true, false, speed_err, true
        ));
        assert!(!should_restart_phy_for_speed(
            true, true, true, false, true, false, false, speed_err, true
        ));
        assert!(!should_restart_phy_for_speed(
            true, true, false, false, false, false, false, speed_err, true
        ));
        assert!(!should_restart_phy_for_speed(
            true,
            true,
            true,
            false,
            false,
            false,
            false,
            "Jetlink contract: host disconnected",
            true
        ));
    }
}
