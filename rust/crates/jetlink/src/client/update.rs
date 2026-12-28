//! Parked USB updates for the ssikssik V3 Jetson. The receiver independently
//! authenticates its release metadata through a fixed HTTPS relay.
use super::{model_cache, Client, Transport};
use crate::{Deadline, Error};
use base64::{engine::general_purpose::STANDARD, Engine};
use openpilot_params::Params;
use openpilot_ssikssik::jetson_version::{
    self, BRIDGE, LETTER_BRIDGE, PATCH_BRIDGE, PREFIX_BRIDGE, TARGET,
};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File},
    io::{Read, Seek, Write},
    net::{SocketAddr, TcpStream, ToSocketAddrs},
    path::Path,
    sync::{
        atomic::{AtomicU64, Ordering},
        mpsc::{self, SyncSender},
    },
    time::{Duration, Instant},
};

const PATCH_BRIDGE_SHA256: &str =
    "6a8f56b22bdef3682cf75e66575dc4968816d9bbc8ceedf3723dc43db595ad28";
const LETTER_BRIDGE_SHA256: &str =
    "4fdd7f0e44fcc4a669f74bfd8c52d3b34ae7442107533ef87a04d4099ad14e0c";
const PREFIX_BRIDGE_SHA256: &str =
    "544b879555f88d969b09a0dcce3c7e2980bc0edd0b4f30825fea1948c827f45c";
const TARGET_SHA256: &str = "6c8cc4ba9ab6e377828f1027d421979367c82a1921bc352eb25f0c204ae15f85";
const TRT11_SHA256: &str = "77a00b65246c7f79ca53995e05aca5ee0a1bed9c0a0eb8ee70ade3fdf932cdb4";
const ATTEMPT: &str = "/dev/shm/ssikssik-jetlink-upgrade";
const BLOCK: usize = 64 * 1024;
const LIMIT: usize = 64 << 20;
const COOLDOWN: Duration = Duration::from_secs(1800);

#[derive(Clone, Copy, Debug, PartialEq)]
struct Release {
    version: &'static str,
    digest: &'static str,
    trt11: bool,
}

pub(super) fn trt11_peer(hello: &Value) -> bool {
    hello["device"] == "Orin-sm87"
        && hello["trt_version"]
            .as_str()
            .is_some_and(|version| version.starts_with("11."))
}

fn release(current: &str, trt11: bool) -> Option<Release> {
    let version = jetson_version::next_for_runtime(current, trt11)?;
    let digest = match version {
        BRIDGE => "ea72ded63bacb266cb8d4880cdb390f7c7017b919280c0af7d4bc55cadcdc220",
        PATCH_BRIDGE => PATCH_BRIDGE_SHA256,
        LETTER_BRIDGE => LETTER_BRIDGE_SHA256,
        PREFIX_BRIDGE => PREFIX_BRIDGE_SHA256,
        _ if trt11 => TRT11_SHA256,
        v if v == TARGET => TARGET_SHA256,
        _ => return None,
    };
    Some(Release {
        version,
        digest,
        trt11,
    })
}

/// "pending <step> <permille>".
fn noo_step(reply: &str) -> Option<(&str, f64)> {
    let (step, value) = reply.strip_prefix("pending ")?.split_once(' ')?;
    let digits = (1..=4).contains(&value.len()) && value.bytes().all(|b| b.is_ascii_digit());
    let permille = value.parse::<u16>().ok().filter(|v| digits && *v <= 1000)?;
    matches!(step, "download" | "build" | "check").then(|| (step, f64::from(permille) / 1000.))
}

const R1: &str = "8481d32731445ff8e06e2190c3ceab00dae52e4d57557ca78e0c3c950a768e97";
const INTEGRATED: &str = "0e42a00ec008efcce119cbafecf3f4924102316671b2625ca919a4bf8f5ba030";

// 0.7 through 0.9 omit their version outside provisioning. Only ordinary
// sessions may reuse a legacy sidecar or the original integrated graph.
pub(super) const S2B: &str = "7bd6da6408e755266b1d326aebbdefec6e7415dd5ca923777cda03cb3c9b16e5";

pub(super) fn supports_noo_variant(
    hello: &Value,
    require_integrated: bool,
    prefer_s2b: bool,
) -> bool {
    (prefer_s2b
        && hello[crate::noo_v8::V3_CAPABILITY] == crate::parallax::PARALLAX_SHA
        && hello["ssikssik_noo_v8_graph"] == S2B)
        || supports_noo(hello, require_integrated)
}

fn supports_noo(hello: &Value, require_integrated: bool) -> bool {
    if hello[crate::noo_v8::V3_CAPABILITY] != crate::parallax::PARALLAX_SHA {
        return false;
    }
    let version = hello.get("ssikssik_update_v1");
    match hello.get("ssikssik_noo_v8_graph") {
        Some(graph) if graph == INTEGRATED => true,
        Some(graph) => {
            !require_integrated && graph == R1 && version.is_none_or(|v| v == PATCH_BRIDGE)
        }
        None => {
            !require_integrated
                && version.is_none_or(|v| v == "0.10.4-ssikssik-0.7" || v == "0.10.4-ssikssik-0.8")
        }
    }
}

const CHECK_RETRY: Duration = Duration::from_secs(60);
const NOO_LIMIT: Duration = Duration::from_secs(2400);
const PARK_CHECK_NS: u64 = 5_000_000_000;
const PARK_RETRY_NS: u64 = 600_000_000_000;
/// Outlives a client: every check that is due ends in a new connection.
static PARK_CHECK_AT: AtomicU64 = AtomicU64::new(0);

/// `record` is server-version.json. Without one, this server has never been
/// asked for its version.
fn update_due(record: &Value, marker: &Path) -> bool {
    match record.get("version") {
        None => true,
        Some(version) => version
            .as_str()
            .and_then(|version| release(version, record["trt11"] == true))
            .is_some_and(|release| remaining(marker, release.version).is_ok_and(|d| d.is_zero())),
    }
}

fn remaining(path: &Path, version: &str) -> std::io::Result<Duration> {
    let file = match File::open(path) {
        Ok(file) => file,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Duration::ZERO),
        Err(e) => return Err(e),
    };
    let elapsed = file.metadata()?.modified()?.elapsed().unwrap_or(COOLDOWN);
    let mut last = String::new();
    file.take(128).read_to_string(&mut last)?;
    let delay = if last == version {
        COOLDOWN
    } else if last.strip_prefix("check ") == Some(version) {
        CHECK_RETRY
    } else {
        Duration::ZERO
    };
    Ok(delay.saturating_sub(elapsed))
}

fn mark_attempt(path: &Path, value: &str) -> std::io::Result<()> {
    let mut mark = tempfile::NamedTempFile::new_in(path.parent().unwrap())?;
    mark.write_all(value.as_bytes())?;
    mark.persist(path).map_err(|e| e.error)?;
    Ok(())
}

fn verified(
    mut reader: impl Read,
    mut file: File,
    digest: &str,
    check: impl Fn() -> Result<(), Error>,
) -> Result<File, Error> {
    let mut hasher = Sha256::new();
    let mut buf = vec![0; BLOCK];
    let mut total = 0;
    loop {
        check()?;
        let n = reader.read(&mut buf)?;
        if n == 0 {
            break;
        }
        total += n;
        if total > LIMIT {
            return Err(Error::Contract("oversized Jetson release"));
        }
        hasher.update(&buf[..n]);
        file.write_all(&buf[..n])?;
    }
    if total == 0 || format!("{:x}", hasher.finalize()) != digest {
        return Err(Error::Contract("Jetson release checksum mismatch"));
    }
    file.rewind()?;
    Ok(file)
}

fn download(
    release: Release,
    root: &Path,
    marker: &Path,
    check: impl Fn() -> Result<(), Error>,
    tx: &SyncSender<Event>,
) -> Result<File, Error> {
    check()?;
    let version = release.version;
    let flavor = if release.trt11 {
        "linux-aarch64-trt11"
    } else {
        "linux-aarch64"
    };
    let url = format!("https://github.com/ssikssik/ssikssik-jetson/releases/download/v{version}/jetlink-server-{version}-{flavor}.tar.gz");
    let mut response =
        model_cache::get_following_redirects(&model_cache::agent(), &url, None, true)
            .map_err(|_| Error::Contract("Jetson release download failed"))?;
    if response.status() != 200 {
        return Err(Error::Contract("Jetson release unavailable"));
    }
    check()?;
    // A response body can be large. Throttle even an interrupted download,
    // but a failed DNS lookup during boot should not cost half an hour.
    mark_attempt(marker, version)?;
    fs::create_dir_all(root)?;
    let total = response
        .headers()
        .get("content-length")
        .and_then(|v| v.to_str().ok()?.parse().ok())
        .unwrap_or(0);
    let mut meter = Meter::new(tx, "server-download", total);
    verified(
        Metered(response.body_mut().as_reader(), &mut meter),
        tempfile::tempfile_in(root)?,
        release.digest,
        check,
    )
}

// DNS can return four IPv4 records before any IPv6 records (or vice
// versa). Keep the resolver's preferred family first, but give both a
// chance inside the original 12-second connection budget.
pub(super) fn connect_relay<T>(
    addrs: impl Iterator<Item = SocketAddr>,
    mut connect: impl FnMut(&SocketAddr, Duration) -> std::io::Result<T>,
) -> Result<T, Error> {
    let mut candidates = Vec::with_capacity(8);
    for addr in addrs {
        if !candidates.contains(&addr) {
            candidates.push(addr);
        }
    }
    let end = Instant::now() + Duration::from_secs(12);
    let mut previous = None;
    while !candidates.is_empty() {
        let remaining = end.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            break;
        }
        let index = candidates
            .iter()
            .position(|a| Some(a.is_ipv4()) != previous)
            .unwrap_or(0);
        let addr = candidates.remove(index);
        previous = Some(addr.is_ipv4());
        if let Ok(stream) = connect(&addr, remaining.min(Duration::from_secs(3))) {
            return Ok(stream);
        }
    }
    Err(Error::Contract("Jetson release metadata unavailable"))
}

// The peer chooses neither a destination nor a URL. Only the TLS stream to
// raw.githubusercontent.com:443 passes through this TCP connection.
fn relay() -> Result<TcpStream, Error> {
    let addrs = ("raw.githubusercontent.com", 443).to_socket_addrs()?;
    let stream = connect_relay(addrs, TcpStream::connect_timeout)?;
    let timeout = Duration::from_secs(3);
    stream.set_read_timeout(Some(timeout))?;
    stream.set_write_timeout(Some(timeout))?;
    Ok(stream)
}

fn transfer(
    mut file: File,
    version: &str,
    mut relay: impl Read + Write,
    mut exchange: impl FnMut(String) -> Result<String, Error>,
) -> Result<(), Error> {
    let mut reply = exchange(format!("start {version}"))?;
    let mut buf = vec![0; BLOCK];
    for _ in 0..64 {
        let data = reply
            .strip_prefix("tls ")
            .filter(|data| data.len() <= 100_000)
            .ok_or(Error::Contract("invalid Jetson release handshake"))?;
        relay.write_all(
            &STANDARD
                .decode(data)
                .map_err(|_| Error::Contract("invalid Jetson relay data"))?,
        )?;
        let n = relay.read(&mut buf[..16384])?;
        reply = exchange(format!("tls {}", STANDARD.encode(&buf[..n])))?;
        if reply == "next" {
            break;
        }
    }
    if reply != "next" {
        return Err(Error::Contract("Jetson release metadata rejected"));
    }
    drop(relay);
    loop {
        let n = file.read(&mut buf)?;
        if n == 0 {
            break;
        }
        if exchange(format!("data {}", STANDARD.encode(&buf[..n])))? != "next" {
            return Err(Error::Contract("Jetson release transfer interrupted"));
        }
    }
    if exchange("data ".into())? != "verified" || exchange(format!("apply {version}"))? != "queued"
    {
        return Err(Error::Contract("Jetson release not queued"));
    }
    Ok(())
}

/// Reports whole percent changes. Never waits for the USB owner: a report it
/// has no room for is replaced by the next one.
struct Meter<'a> {
    tx: &'a SyncSender<Event>,
    step: &'static str,
    done: u64,
    total: u64,
    shown: u64,
}

impl<'a> Meter<'a> {
    fn new(tx: &'a SyncSender<Event>, step: &'static str, total: u64) -> Self {
        Self {
            tx,
            step,
            done: 0,
            total,
            shown: 0,
        }
    }

    fn add(&mut self, bytes: u64) {
        self.done = self.done.saturating_add(bytes);
        // Without a known size there is no percentage to show.
        let percent = self.done.min(self.total).saturating_mul(100) / self.total.max(1);
        if percent != self.shown
            && self
                .tx
                .try_send(Event::Progress(self.step, percent as f64 / 100.))
                .is_ok()
        {
            self.shown = percent;
        }
    }
}

struct Metered<'a, 'b, R>(R, &'a mut Meter<'b>);

impl<R: Read> Read for Metered<'_, '_, R> {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let n = self.0.read(buf)?;
        self.1.add(n as u64);
        Ok(n)
    }
}

enum Event {
    Packet(String, SyncSender<String>),
    Progress(&'static str, f64),
    Done(Result<(), Error>),
}

fn start(
    release: Release,
    root: std::path::PathBuf,
    owner: std::sync::Weak<()>,
) -> Result<mpsc::Receiver<Event>, Error> {
    // Keep DNS, HTTP and relay I/O off the USB owner. Dropping the receiver
    // cancels the worker without ever lending it a USB handle.
    let (tx, rx) = mpsc::sync_channel(1);
    std::thread::Builder::new()
        .name("jetlink-update".into())
        .spawn(move || {
            let result = (|| {
                let check = || {
                    if owner.upgrade().is_none() {
                        return Err(Error::Closed);
                    }
                    permitted()
                };
                let file = download(release, &root, Path::new(ATTEMPT), check, &tx)?;
                check()?;
                let stream = relay()?;
                let mut meter = Meter::new(&tx, "server-upload", file.metadata()?.len());
                transfer(file, release.version, stream, |line| {
                    let sent = line.strip_prefix("data ").map_or(0, |v| v.len() / 4 * 3);
                    let (reply, wait) = mpsc::sync_channel(1);
                    tx.send(Event::Packet(line, reply))
                        .map_err(|_| Error::Closed)?;
                    let reply = wait
                        .recv_timeout(Duration::from_secs(9))
                        .map_err(|_| Error::Closed)?;
                    meter.add(sent as u64);
                    Ok(reply)
                })
            })();
            let _ = tx.send(Event::Done(result));
        })?;
    Ok(rx)
}

fn permitted() -> Result<(), Error> {
    if (super::parked() || crate::park::in_park())
        && fs::read("/data/params/d/SsikssikJetlinkUSB").is_ok_and(|v| v == b"1")
        && matches!(
            Path::new(crate::lifecycle::SHUTDOWN_REQUEST_PATH).try_exists(),
            Ok(false)
        )
    {
        Ok(())
    } else {
        Err(Error::Closed)
    }
}

impl<T: Transport> Client<T> {
    pub(crate) fn enable_jetson_updates(&mut self) {
        self.update_gate = Some(permitted);
    }

    pub(super) fn check_update_window(&self) -> Result<(), Error> {
        self.require_setup()?;
        if !self.transport.gadget()
            || self.transport.version() != crate::wire::Version::V3
            || !self
                .app
                .as_ref()
                .is_some_and(|app| (app.parked)() || crate::park::in_park())
        {
            return Err(Error::Closed);
        }
        self.update_gate.ok_or(Error::Closed)?()
    }

    /// The update runs during HELLO, but modeld keeps one session for the
    /// whole drive. In P with the ignition on, a due update needs a new one.
    /// Each costs a reconnect, so space them out, also when the update fails.
    pub(super) fn update_due_in_park(&self) -> bool {
        let now = crate::now_ns();
        if !self.orin_peer
            || self.provisioning
            || now < PARK_CHECK_AT.load(Ordering::Acquire)
            || !self.app.as_ref().is_some_and(|app| (app.in_park)())
            || self.check_update_window().is_err()
        {
            return false;
        }
        let due = self.server_version_root().is_some_and(|dir| {
            let record = super::read_server_version(&dir.join("server-version.json"));
            update_due(&record, Path::new(ATTEMPT))
        });
        let wait = if due { PARK_RETRY_NS } else { PARK_CHECK_NS };
        PARK_CHECK_AT.store(now.saturating_add(wait), Ordering::Release);
        due
    }

    pub(super) fn check_before_model(
        &mut self,
        hello: &Value,
        payload: &[u8],
        noo: Option<&Params>,
    ) -> Result<Option<Value>, Error> {
        if !self.wifi_eligible(hello) {
            return Ok(None);
        }
        if self.check_update_window().is_err() {
            return if self.jetpack_in_the_way(hello) {
                Err(Error::Contract("젯슨 JetPack 업데이트 중"))
            } else {
                Ok(None)
            };
        }
        // An old server cannot acknowledge NOO v8. Before rejecting that
        // selection, let the parked owner negotiate an update without NOO.
        let probe = self.read_provision_version()?;
        // Never let a peer enable this feature. Only a local V3 Springbok
        // request may prepare the integrated model on a compatible USB host.
        let version = probe["ssikssik_update_v1"].as_str().unwrap_or_default();
        self.serve_jetpack(version, trt11_peer(hello))?;
        let integrated = noo.filter(|_| jetson_version::integrated_noo(version));
        if let Some(params) = integrated {
            if !(self.prefer_noo_s2b && probe["ssikssik_noo_v8_s2b_ready"] == S2B) {
                self.prepare_noo(params, jetson_version::noo_progress(version))?;
            }
        }
        // Every provision HELLO clears the peer's model and NOO request.
        // Re-send the complete original selection, including its pick.
        self.require_setup()?;
        let seq = self.send(1, payload, Deadline::after(self.hello_timeout)?)?;
        let message = self.expect_setup(2, seq, Deadline::after(self.hello_timeout)?)?;
        let restored = serde_json::from_slice(&message.payload)?;
        if !self.wifi_eligible(&restored) {
            return Err(Error::Contract("USB peer changed"));
        }
        if let Some(check) = &self.hello_check {
            check(&restored)?;
        }
        if let Some(params) = integrated {
            self.require_noo(params)?;
            if !supports_noo_variant(&restored, true, self.prefer_noo_s2b) {
                return self.restore_v3(params, "missing capability");
            }
        }
        self.provisioning = false;
        Ok(Some(restored))
    }

    pub(super) fn update_if_needed(&mut self, hello: &Value) -> Result<(), Error> {
        if self.update_gate.is_none() || !self.wifi_eligible(hello) {
            return Ok(());
        }
        let Some(release) = hello["ssikssik_update_v1"]
            .as_str()
            .and_then(|version| release(version, trt11_peer(hello)))
        else {
            return Ok(());
        };
        if self.check_update_window().is_err()
            || matches!(hello["engine_state"].as_str(), Some("loading" | "building"))
        {
            self.update_after = crate::now_ns() + 15_000_000_000;
            return Ok(());
        }
        let marker = Path::new(ATTEMPT);
        let delay = remaining(marker, release.version).unwrap_or(CHECK_RETRY);
        if !delay.is_zero() {
            self.update_after = crate::now_ns() + delay.as_nanos() as u64;
            return Ok(());
        }
        self.update_after = crate::now_ns() + CHECK_RETRY.as_nanos() as u64;
        if mark_attempt(marker, &format!("check {}", release.version)).is_err() {
            return Ok(());
        }
        let dir = self.server_version_root().ok_or(Error::Closed)?;
        let owner = std::sync::Arc::new(());
        let events = start(release, dir.clone(), std::sync::Arc::downgrade(&owner))?;
        self.report("loading", "download", None, None);
        self.set_progress("server-download", 0.);
        let queued = self.serve_update(events)?;
        if !queued {
            self.update_after = crate::now_ns()
                + remaining(marker, release.version)
                    .unwrap_or(CHECK_RETRY)
                    .max(CHECK_RETRY)
                    .as_nanos() as u64;
            return Ok(());
        }
        let path = dir.join("server-version.json");
        let mut record = super::read_server_version(&path);
        record["queued"] = json!(release.version);
        record["queued_at"] = json!(std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs());
        if let Err(e) = super::write_server_version(&path, &record) {
            eprintln!("jetlink: cannot save queued server version: {e}");
        }
        self.report("loading", "waiting", None, None);
        // Reconnect and wait for the *installed* version in a new HELLO.
        Err(Error::Closed)
    }

    pub(super) fn update_packet(&mut self, line: &str) -> Result<String, Error> {
        let nonce = self.client_nonce.as_deref().ok_or(Error::Closed)?;
        let packet = serde_json::to_vec(
            &json!({"client":{"name":"provision","nonce":nonce,"ssikssik_update":line}}),
        )?;
        self.check_update_window()?;
        let seq = self.send(1, &packet, Deadline::after(Duration::from_secs(2))?)?;
        let msg = self.expect_setup(2, seq, Deadline::after(Duration::from_secs(6))?)?;
        let body: Value = serde_json::from_slice(&msg.payload)?;
        body["ssikssik_update"]
            .as_str()
            .filter(|s| s.len() <= 100_000)
            .map(str::to_owned)
            .ok_or(Error::Contract("invalid Jetson update answer"))
    }

    fn require_noo(&self, params: &Params) -> Result<(), Error> {
        self.check_update_window()?;
        let selected = openpilot_ssikssik::selected(params).map_err(|_| Error::Closed)?;
        if params.get_bool("JetlinkOrinNooV8").unwrap_or(false)
            && selected.is_some_and(|m| m.0 == crate::parallax::PARALLAX_SHA)
        {
            Ok(())
        } else {
            Err(Error::Closed)
        }
    }

    fn set_progress(&self, step: &str, fraction: f64) {
        if let Ok(mut status) = self.status.lock() {
            status["preparation"]["step"] = json!(step);
            status["preparation"]["fraction"] = json!(fraction);
        }
    }

    fn restore_v3<R>(&self, params: &Params, reason: &str) -> Result<R, Error> {
        self.restore_v3_with(
            params,
            reason,
            "NOO v8 준비 실패로 옵션을 끄고 기본 V3로 다시 연결합니다",
        )
    }

    fn restore_v3_with<R>(
        &self,
        params: &Params,
        reason: &str,
        message: &'static str,
    ) -> Result<R, Error> {
        // Recheck immediately before the only settings write. A cancelled
        // operation (including ignition) must not change the user's choice.
        self.require_noo(params)?;
        params
            .put_bool("JetlinkOrinNooV8", false)
            .map_err(|_| Error::Contract("cannot disable NOO v8"))?;
        eprintln!(
            "jetlink: NOO v8 {reason}. Disabled the option and reconnecting with standard V3."
        );
        // Only the manager publishes the active model. Reconnect for a
        // fresh model slot and HELLO rather than mutating a live contract.
        Err(Error::Contract(message))
    }

    /// `detailed` servers add their current step and its fraction to "pending".
    fn prepare_noo(&mut self, params: &Params, detailed: bool) -> Result<(), Error> {
        let start = Instant::now();
        let mut line = "start noo-v8-3";
        let poll = if detailed {
            "poll noo-v8-3 progress"
        } else {
            "poll noo-v8-3"
        };
        let mut downloading = false;
        self.report("loading", "noo-v8", None, None);
        if let Ok(mut status) = self.status.lock() {
            status["preparation"]["message"] = json!("NOO v8 통합 모델 준비 및 추론 검사 중");
            // Same monotonic clock as "updated". Servers before 0.9.4b only answer
            // "pending", so elapsed time is all the comma can honestly report.
            status["preparation"]["started"] = json!(crate::now_ns() as f64 / 1e9);
            status["preparation"]["limit_s"] = json!(NOO_LIMIT.as_secs());
        }
        loop {
            self.require_noo(params)?;
            if start.elapsed() >= NOO_LIMIT {
                return self.restore_v3(params, "timeout");
            }
            let reply = self.update_packet(line)?;
            self.require_noo(params)?;
            match reply.as_str() {
                "ready" => return Ok(()),
                "pending" => line = poll,
                "busy" if line == "start noo-v8-3" && start.elapsed() < Duration::from_secs(60) => {
                }
                // The Jetson keeps the received part and continues from there.
                "deferred" if downloading => {
                    return self.restore_v3_with(
                        params,
                        "download incomplete",
                        "NOO v8 모델을 다 받지 못해 기본 V3로 연결합니다. 젯슨 인터넷을 확인하고 다시 켜면 이어서 받습니다",
                    );
                }
                "deferred" | "fallback" | "busy" | "failed" => {
                    return self.restore_v3(params, &reply);
                }
                step => {
                    let (step, fraction) = noo_step(step)
                        .filter(|_| line == "poll noo-v8-3 progress")
                        .ok_or(Error::Contract("invalid NOO v8 preparation reply"))?;
                    downloading = step == "download" && fraction < 1.;
                    self.set_progress(step, fraction);
                }
            }
            // The Jetson cancels work when polls stop. Check ownership and
            // offroad conditions while waiting, not just before each packet.
            for _ in 0..10 {
                std::thread::sleep(Duration::from_millis(100));
                self.check_update_window()?;
            }
        }
    }

    fn serve_update(&mut self, events: mpsc::Receiver<Event>) -> Result<bool, Error> {
        let mut end = Instant::now() + Duration::from_secs(120);
        let mut started = false;
        loop {
            self.check_update_window()?;
            if Instant::now() >= end {
                return Err(Error::Deadline);
            }
            match events.recv_timeout(Duration::from_millis(50)) {
                Err(mpsc::RecvTimeoutError::Timeout) => continue,
                Err(_) => return Err(Error::Closed),
                Ok(Event::Done(Ok(()))) => return Ok(true),
                Ok(Event::Done(Err(error))) => {
                    eprintln!("jetlink: Jetson USB update deferred: {error}");
                    // A regular HELLO discards the server's partial transfer.
                    return Ok(false);
                }
                Ok(Event::Progress(step, fraction)) => self.set_progress(step, fraction),
                Ok(Event::Packet(line, reply)) => {
                    if !started {
                        started = true;
                        end = Instant::now() + Duration::from_secs(85);
                        self.report("loading", "upload", None, None);
                        self.set_progress("server-upload", 0.);
                    }
                    let answer = self.update_packet(&line)?;
                    reply.send(answer).map_err(|_| Error::Closed)?;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        client::Message,
        wire::{Header, Version},
    };
    use std::io::Cursor;

    const OLD: &str = "0.10.4-ssikssik-0.6";

    #[test]
    fn s2b_requires_explicit_opt_in_and_noo_capability() {
        let mut hello = json!({"ssikssik_noo_v8_graph": S2B});
        assert!(!supports_noo_variant(&hello, true, true));
        hello[crate::noo_v8::V3_CAPABILITY] = json!(crate::parallax::PARALLAX_SHA);
        assert!(supports_noo_variant(&hello, true, true));
        assert!(!supports_noo_variant(&hello, false, false));
    }

    #[test]
    fn bridge_and_downgrade_policy() {
        let bridge = release(OLD, false).unwrap();
        assert_eq!(bridge.version, "0.10.4-ssikssik-0.9");
        assert_eq!(
            bridge.digest,
            "6a8f56b22bdef3682cf75e66575dc4968816d9bbc8ceedf3723dc43db595ad28"
        );
        let prefix = release(bridge.version, false).unwrap();
        assert_eq!(prefix.version, "0.10.4-ssikssik-0.9.4");
        assert_eq!(prefix.digest, PREFIX_BRIDGE_SHA256);
        let letter = release(prefix.version, false).unwrap();
        assert_eq!(letter.version, "0.11.2-ssikssik-0.9.8a");
        assert_eq!(letter.digest, TARGET_SHA256);
        assert_eq!(release("0.11.2-ssikssik-0.9.8", false), Some(letter));
        assert_ne!(prefix.digest, letter.digest);
        assert_eq!(release("0.10.4-ssikssik-0.9.1", false), Some(prefix));
        assert_eq!(release("0.10.4-ssikssik-0.9.2a", false), Some(prefix));
        assert_eq!(release("0.10.4-ssikssik-0.9.3", false), Some(prefix));
        assert_ne!(prefix.digest, bridge.digest);
        assert_eq!(
            release("0.10.4-ssikssik-n16.4", false).unwrap().version,
            BRIDGE
        );
        for current in [
            BRIDGE,
            "0.10.4-ssikssik-0.5",
            "0.10.4-ssikssik-0.7",
            "0.10.4-ssikssik-0.8",
            "0.10.4-ssikssik-0.8.1",
        ] {
            assert_eq!(release(current, false), Some(bridge));
        }
        for current in [
            TARGET,
            "0.11.2-ssikssik-0.9.8b",
            "0.10.4-ssikssik-0.9.8a",
            "0.10.4-ssikssik-0.10",
            "0.10.4-ssikssik-0.06",
            "0.10.4-ssikssik-n16.3",
            "",
            "0.10.4-ssikssik-0.6\n",
        ] {
            assert_eq!(release(current, false), None);
        }
    }

    #[test]
    fn orin_trt11_selects_its_own_artifact() {
        let hello = json!({"device": "Orin-sm87", "trt_version": "11.4.1.31"});
        let update = release("0.11.2-ssikssik-0.9.8", trt11_peer(&hello)).unwrap();
        assert!(update.trt11);
        assert_eq!(update.digest, TRT11_SHA256);
        assert_eq!(update.version, jetson_version::target(true));
        assert_eq!(release(TARGET, true), None);
        assert_eq!(release(TARGET, false), None);
        assert!(!trt11_peer(
            &json!({"device": "PC", "trt_version": "11.4.1.31"})
        ));
    }

    #[test]
    fn throttle_is_shared_across_connections_but_not_bridge_steps() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("attempt");
        assert!(remaining(&path, BRIDGE).unwrap().is_zero());
        mark_attempt(&path, &format!("check {BRIDGE}")).unwrap();
        let preflight = remaining(&path, BRIDGE).unwrap();
        assert!(!preflight.is_zero() && preflight <= CHECK_RETRY);
        mark_attempt(&path, BRIDGE).unwrap();
        assert!(remaining(&path, BRIDGE).unwrap() > CHECK_RETRY);
        assert!(remaining(&path, TARGET).unwrap().is_zero());
        mark_attempt(&path, TARGET).unwrap();
        let previous = remaining(&path, TARGET).unwrap();
        assert!(previous > CHECK_RETRY && remaining(&path, TARGET).unwrap() <= previous);
    }

    #[test]
    fn relay_tries_the_other_family_even_after_four_same_family_records() {
        let v4: Vec<_> = (1..=4)
            .map(|i| SocketAddr::from(([192, 0, 2, i], 443)))
            .collect();
        let v6: Vec<_> = (1..=4)
            .map(|i| SocketAddr::from(([0x2001, 0xdb8, 0, 0, 0, 0, 0, i], 443)))
            .collect();
        for (bad, good) in [(&v4, &v6), (&v6, &v4)] {
            let mut attempts = Vec::new();
            let socket = connect_relay(bad.iter().chain(good).copied(), |addr, timeout| {
                assert!(!timeout.is_zero() && timeout <= Duration::from_secs(3));
                attempts.push(*addr);
                if good.contains(addr) {
                    Ok(*addr)
                } else {
                    Err(std::io::ErrorKind::NotConnected.into())
                }
            });
            assert_eq!(socket.unwrap(), good[0]);
            assert_eq!(attempts, [bad[0], good[0]]);
        }
    }

    #[test]
    fn relay_preserves_single_family_order_and_does_not_repeat_addresses() {
        let a = SocketAddr::from(([192, 0, 2, 1], 443));
        let b = SocketAddr::from(([192, 0, 2, 2], 443));
        let mut attempted = Vec::new();
        let result = connect_relay([a, a, b].into_iter(), |addr, _| {
            attempted.push(*addr);
            Err::<(), _>(std::io::ErrorKind::TimedOut.into())
        });
        assert!(result.is_err());
        assert_eq!(attempted, [a, b]);
        assert!(connect_relay(std::iter::empty(), |_, _| Ok(())).is_err());
    }

    struct Relay;
    impl Read for Relay {
        fn read(&mut self, out: &mut [u8]) -> std::io::Result<usize> {
            out[..3].copy_from_slice(b"ack");
            Ok(3)
        }
    }
    impl Write for Relay {
        fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
            assert_eq!(data, b"tls");
            Ok(data.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn file_must_be_verified_and_rewound_before_streaming() {
        let bytes = vec![42u8; BLOCK * 2 + 19];
        let digest = format!("{:x}", Sha256::digest(&bytes));
        let file = || tempfile::tempfile().unwrap();
        assert!(verified(&b"tampered"[..], file(), &digest, || Ok(())).is_err());
        assert!(verified(Cursor::new(&bytes), file(), &digest, || Err(Error::Closed)).is_err());
        assert!(verified(
            std::io::repeat(0).take((LIMIT + 1) as u64),
            file(),
            "",
            || Ok(())
        )
        .is_err());
        for accepted in [true, false] {
            let mut received = Vec::new();
            let mut apply = false;
            let mut sent = 0;
            let source = verified(Cursor::new(&bytes), file(), &digest, || Ok(())).unwrap();
            let result = transfer(source, TARGET, Relay, |line| {
                assert!(line.len() <= 100_000);
                sent += 1;
                Ok(match line.as_str() {
                    "start 0.11.2-ssikssik-0.9.8a" => "tls dGxz",
                    "tls YWNr" => "next",
                    "data " => {
                        if accepted {
                            "verified"
                        } else {
                            "failed"
                        }
                    }
                    "apply 0.11.2-ssikssik-0.9.8a" => {
                        apply = true;
                        "queued"
                    }
                    _ => {
                        received.extend(
                            STANDARD
                                .decode(line.strip_prefix("data ").unwrap())
                                .unwrap(),
                        );
                        "next"
                    }
                }
                .into())
            });
            assert_eq!(received, bytes);
            assert_eq!(apply, accepted);
            assert_eq!(sent, if accepted { 7 } else { 6 });
            assert_eq!(result.is_ok(), accepted);
        }
        for reply in ["busy", "failed", "next", "tls %", "tls dGxz"] {
            let mut count = 0;
            assert!(transfer(file(), TARGET, Relay, |line| {
                count += 1;
                assert!(!line.starts_with("apply "));
                Ok(reply.into())
            })
            .is_err());
            assert!(count <= 65);
        }
    }

    #[derive(Default)]
    struct Usb {
        seq: u32,
        name: String,
        sent: Vec<Value>,
        tcp: bool,
        helper: std::collections::VecDeque<&'static str>,
        jetpack: std::collections::VecDeque<&'static str>,
        jetpack_sent: Vec<String>,
        version: Option<&'static str>,
        ack: bool,
        building: bool,
    }
    impl Transport for Usb {
        fn gadget(&self) -> bool {
            !self.tcp
        }
        fn version(&self) -> Version {
            Version::V3
        }
        fn send(&mut self, data: &[u8], _: Deadline) -> Result<(), Error> {
            let header = Header::decode_version(data[..32].try_into().unwrap(), Version::V3)?;
            assert_eq!(header.kind, 1);
            self.seq = header.sequence;
            let body: Value = serde_json::from_slice(&data[32..32 + header.length as usize])?;
            self.name = body["client"]["name"].as_str().unwrap().to_owned();
            let line = body["client"]["ssikssik_update"]
                .as_str()
                .unwrap_or_default();
            if line.starts_with("start jetpack-") {
                self.name = "jetpack".into();
                self.jetpack_sent.push(line.into());
                return Ok(());
            }
            self.sent.push(body["client"].clone());
            Ok(())
        }
        fn receive(&mut self, _: Deadline) -> Result<Message, Error> {
            let mut body = json!({"protocol":3,"backend":"trt","device":"Orin","loaded":null});
            if self.name == "provision" {
                body["ssikssik_update_v1"] = json!(self.version.unwrap_or(TARGET));
                if self.building {
                    body["engine_state"] = json!("building");
                }
            } else if self.ack {
                body[crate::noo_v8::V3_CAPABILITY] = json!(crate::parallax::PARALLAX_SHA);
                body["ssikssik_noo_v8_graph"] = json!(if self.version == Some(PATCH_BRIDGE) {
                    R1
                } else {
                    INTEGRATED
                });
            }
            if self.name == "jetpack" {
                let reply = self
                    .jetpack
                    .pop_front()
                    .unwrap_or("jetpack 39.2.1 idle 0 -");
                body = json!({"ssikssik_update": reply});
            } else if self.sent.last().unwrap().get("ssikssik_update").is_some() {
                body = json!({"ssikssik_update":self.helper.pop_front().unwrap_or("verified")});
            }
            let payload = serde_json::to_vec(&body)?;
            Ok(Message {
                header: Header {
                    kind: 2,
                    sequence: self.seq,
                    length: payload.len() as u32,
                    flags: 0,
                    reserved: 0,
                },
                payload,
            })
        }
        fn close(&mut self) {}
    }

    fn client(root: &Path) -> Client<Usb> {
        let mut c = Client::app(Usb::default(), root.into());
        c.set_server_version_dir(root.into());
        c.client_nonce = Some("nonce".into());
        c.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        c.update_gate = Some(|| Ok(()));
        c
    }

    #[test]
    fn meter_reports_whole_percents_without_waiting() {
        let (tx, rx) = mpsc::sync_channel(1);
        let next = || match rx.try_recv() {
            Ok(Event::Progress(step, fraction)) => Some((step, fraction)),
            _ => None,
        };
        let mut meter = Meter::new(&tx, "server-download", 1000);
        meter.add(9);
        assert_eq!(next(), None);
        meter.add(1);
        // The owner is busy: skip this report, then catch up.
        meter.add(100);
        assert_eq!(next(), Some(("server-download", 0.01)));
        meter.add(0);
        assert_eq!(next(), Some(("server-download", 0.11)));
        meter.add(5000);
        assert_eq!(next(), Some(("server-download", 1.)));
        let mut unknown = Meter::new(&tx, "server-download", 0);
        unknown.add(5000);
        assert_eq!(next(), None);
        let mut copied = Vec::new();
        let mut meter = Meter::new(&tx, "server-download", 4);
        Metered(&b"data"[..], &mut meter)
            .read_to_end(&mut copied)
            .unwrap();
        assert_eq!(
            (copied.as_slice(), next()),
            (&b"data"[..], Some(("server-download", 1.)))
        );
    }

    #[test]
    fn park_reconnects_only_for_an_update_that_can_start_now() {
        let dir = tempfile::tempdir().unwrap();
        let marker = dir.path().join("attempt");
        let old = json!({"version": "0.11.2-ssikssik-0.9.4a"});
        assert!(update_due(&json!({}), &marker));
        assert!(update_due(&old, &marker));
        for version in [json!(TARGET), json!("0.11.2-ssikssik-0.9.8b"), Value::Null] {
            assert!(!update_due(&json!({ "version": version }), &marker));
        }
        for attempt in [TARGET.to_owned(), format!("check {TARGET}")] {
            mark_attempt(&marker, &attempt).unwrap();
            assert!(!update_due(&old, &marker));
        }
        // Another hop of the same upgrade may start at once.
        mark_attempt(&marker, PREFIX_BRIDGE).unwrap();
        assert!(update_due(&old, &marker));
    }

    #[test]
    fn parked_probe_restores_original_model_hello_and_skips_tcp_or_onroad() {
        let dir = tempfile::tempdir().unwrap();
        let mut c = client(dir.path());
        let hello = json!({"protocol":3,"backend":"trt","device":"Orin"});
        let payload = json!({"client":{"name":"jetlinkd-rs","nonce":"nonce","ssikssik_noo_v8":crate::parallax::PARALLAX_SHA}});
        let packet = serde_json::to_vec(&payload).unwrap();
        c.transport.tcp = true;
        assert!(c
            .check_before_model(&hello, &packet, None)
            .unwrap()
            .is_none());
        c.transport.tcp = false;
        c.app.as_mut().unwrap().parked = std::sync::Arc::new(|| false);
        c.app.as_mut().unwrap().in_park = std::sync::Arc::new(|| true);
        assert!(c
            .check_before_model(&hello, &packet, None)
            .unwrap()
            .is_none());
        c.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        assert!(c
            .check_before_model(&hello, &packet, None)
            .unwrap()
            .is_some());
        assert_eq!(c.transport.sent.len(), 2);
        assert_eq!(c.transport.sent[0]["name"], "provision");
        assert_eq!(c.transport.sent[1], payload["client"]);
        assert!(!c.provisioning);
        let path = dir.path().join("server-version.json");
        assert_eq!(super::super::read_server_version(&path)["version"], TARGET);
    }

    fn requested(root: &Path) -> Params {
        let params = Params::open(root, "d").unwrap();
        params.put_bool(openpilot_ssikssik::USB, true).unwrap();
        params.put_bool("JetlinkOrinNooV8", true).unwrap();
        params
            .put(
                openpilot_ssikssik::ACTIVE,
                &serde_json::to_vec(&json!({"sha256":crate::parallax::PARALLAX_SHA})).unwrap(),
            )
            .unwrap();
        params
    }

    #[test]
    fn integrated_identity_is_distinct_from_the_wire_layout() {
        let mut hello = json!({"ssikssik_noo_v8": crate::parallax::PARALLAX_SHA});
        assert!(supports_noo(&hello, false));
        assert!(!supports_noo(&hello, true));
        hello["ssikssik_noo_v8_graph"] = json!(crate::parallax::PARALLAX_SHA);
        assert!(!supports_noo(&hello, false));
        assert!(!supports_noo(&hello, true));
        hello["ssikssik_noo_v8_graph"] = json!(R1);
        assert!(supports_noo(&hello, false));
        assert!(!supports_noo(&hello, true));
        hello["ssikssik_update_v1"] = json!(PATCH_BRIDGE);
        assert!(supports_noo(&hello, false));
        for version in [LETTER_BRIDGE, TARGET] {
            hello["ssikssik_update_v1"] = json!(version);
            hello["ssikssik_noo_v8_graph"] = json!(R1);
            assert!(!supports_noo(&hello, false));
            hello
                .as_object_mut()
                .unwrap()
                .remove("ssikssik_noo_v8_graph");
            assert!(!supports_noo(&hello, false));
            hello["ssikssik_noo_v8_graph"] = json!(INTEGRATED);
            assert!(supports_noo(&hello, true));
            assert!(supports_noo(&hello, false));
        }
    }

    #[test]
    fn deferred_patch_keeps_r1_without_requesting_r2() {
        let dir = tempfile::tempdir().unwrap();
        let params = requested(dir.path());
        let mut c = client(dir.path());
        c.transport.version = Some(PATCH_BRIDGE);
        c.transport.building = true;
        c.transport.ack = true;
        let hello = json!({"protocol":3,"backend":"trt","device":"Orin"});
        let payload = json!({"client":{"name":"jetlinkd-rs","nonce":"nonce","ssikssik_noo_v8":crate::parallax::PARALLAX_SHA}});
        let packet = serde_json::to_vec(&payload).unwrap();
        let restored = c
            .check_before_model(&hello, &packet, Some(&params))
            .unwrap()
            .unwrap();
        assert!(supports_noo(&restored, false));
        assert!(!supports_noo(&restored, true));
        assert_eq!(c.transport.sent.len(), 2);
        assert_eq!(c.transport.sent[1], payload["client"]);
        assert!(params.get_bool("JetlinkOrinNooV8").unwrap());
    }

    #[test]
    fn noo_update_polls_until_ready_and_requires_fresh_ack() {
        let dir = tempfile::tempdir().unwrap();
        let params = requested(dir.path());
        let mut c = client(dir.path());
        let hello = json!({"protocol":3,"backend":"trt","device":"Orin"});
        let payload = json!({"client":{"name":"jetlinkd-rs","nonce":"nonce","ssikssik_noo_v8":crate::parallax::PARALLAX_SHA}});
        let packet = serde_json::to_vec(&payload).unwrap();
        c.transport.helper = ["busy", "pending", "ready"].into();
        c.transport.ack = true;
        let restored = c
            .check_before_model(&hello, &packet, Some(&params))
            .unwrap()
            .unwrap();
        assert_eq!(
            restored[crate::noo_v8::V3_CAPABILITY],
            crate::parallax::PARALLAX_SHA
        );
        assert!(params.get_bool("JetlinkOrinNooV8").unwrap());
        {
            let status = c.status.lock().unwrap();
            let started = status["preparation"]["started"].as_f64().unwrap();
            let now = crate::now_ns() as f64 / 1e9;
            assert!((0. ..60.).contains(&(now - started)));
            assert_eq!(status["preparation"]["limit_s"], 2400);
        }
        assert_eq!(c.transport.sent.len(), 5);
        for (packet, expected) in c.transport.sent[1..4].iter().zip([
            "start noo-v8-3",
            "start noo-v8-3",
            "poll noo-v8-3 progress",
        ]) {
            assert_eq!(
                packet,
                &json!({"name":"provision","nonce":"nonce","ssikssik_update":expected})
            );
        }
        assert_eq!(c.transport.sent[4], payload["client"]);
        c.transport.version = Some("0.11.2-ssikssik-0.9.4c");
        c.transport.helper = ["ready"].into();
        c.transport.ack = false;
        assert!(c
            .check_before_model(&hello, &packet, Some(&params))
            .is_err());
        assert!(!params.get_bool("JetlinkOrinNooV8").unwrap());
    }

    #[test]
    fn a_pressed_jetpack_button_starts_once_and_its_steps_are_saved() {
        use openpilot_ssikssik::jetpack;
        let dir = tempfile::tempdir().unwrap();
        let request = dir.path().join("request");
        let record = || super::super::read_server_version(&dir.path().join(jetpack::RECORD));
        let mut c = client(dir.path());
        c.serve_jetpack_with(LETTER_BRIDGE, false, &request)
            .unwrap();
        assert!(c.transport.jetpack_sent.is_empty());
        jetpack::request(&request, crate::now_ns(), false).unwrap();
        c.transport.jetpack = [
            "jetpack 39.2.1 idle 0 -",
            "jetpack 39.2.1 check 0 -",
            "jetpack 39.2.1 failed 0 space",
        ]
        .into();
        c.serve_jetpack_with(TARGET, false, &request).unwrap();
        assert_eq!(
            c.transport.jetpack_sent,
            [jetpack::STATUS_USB, jetpack::START_USB, jetpack::STATUS_USB]
        );
        assert_eq!(
            (&record()["phase"], &record()["error"]),
            (&json!("failed"), &json!("space"))
        );
        assert!(!request.exists());
        // An older server only knows the first pair, and cannot share.
        c.transport.jetpack_sent.clear();
        jetpack::request(&request, crate::now_ns(), false).unwrap();
        c.serve_jetpack_with("0.11.2-ssikssik-0.9.5", false, &request)
            .unwrap();
        assert_eq!(c.transport.jetpack_sent, [jetpack::STATUS, jetpack::START]);
        jetpack::clear_request(&request);
        c.transport.jetpack_sent.clear();
        c.transport.jetpack = [
            "jetpack 39.2.1 check 0 - usb 0",
            "jetpack 39.2.1 failed 0 data - 0",
            "jetpack 39.2.1 failed 0 data - 0",
        ]
        .into();
        c.serve_jetpack_with(TARGET, false, &request).unwrap();
        assert_eq!(
            c.transport.jetpack_sent,
            [
                jetpack::STATUS_USB,
                "start jetpack-net-1",
                jetpack::STATUS_USB
            ]
        );
        assert_eq!(record()["error"], "data");
        // Declined mobile data: asked once, then the model goes on.
        c.transport.jetpack_sent.clear();
        c.transport.jetpack = ["jetpack 39.2.1 confirm 0 - usb 4300"].into();
        jetpack::decline(&dir.path().join(jetpack::RECORD), true).unwrap();
        c.serve_jetpack_with(TARGET, false, &request).unwrap();
        assert_eq!(c.transport.jetpack_sent, [jetpack::STATUS_USB]);
        assert_eq!(record()["phase"], "confirm");
        jetpack::decline(&dir.path().join(jetpack::RECORD), false).unwrap();
        // While driving, only a Jetson in the middle of the change is refused.
        let hello = json!({"protocol":3,"backend":"trt","device":"Orin-sm87"});
        c.update_gate = Some(|| Err(Error::Closed));
        assert!(c.check_before_model(&hello, b"{}", None).unwrap().is_none());
        let report = jetpack::Report::parse("jetpack 39.2.1 install 0 -").unwrap();
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap();
        let path = dir.path().join(jetpack::RECORD);
        super::super::write_server_version(&path, &report.record(now.as_secs())).unwrap();
        assert!(c.check_before_model(&hello, b"{}", None).is_err());
        let hello =
            json!({"protocol":3,"backend":"trt","device":"Orin-sm87","trt_version":"11.4.1"});
        assert!(c.check_before_model(&hello, b"{}", None).unwrap().is_none());
    }

    #[test]
    fn noo_update_reports_the_current_step_only_from_servers_that_offer_it() {
        let dir = tempfile::tempdir().unwrap();
        let params = requested(dir.path());
        let mut c = client(dir.path());
        c.transport.helper = [
            "pending",
            "pending download 423",
            "pending build 7",
            "ready",
        ]
        .into();
        c.prepare_noo(&params, true).unwrap();
        {
            let status = c.status.lock().unwrap();
            assert_eq!(status["preparation"]["step"], "build");
            assert_eq!(status["preparation"]["fraction"], 0.007);
        }
        // An older server never gets the new request and may not send a step.
        let sent = c.transport.sent.len();
        c.transport.helper = ["pending", "pending build 7"].into();
        assert!(c.prepare_noo(&params, false).is_err());
        assert_eq!(
            c.transport.sent[sent + 1]["ssikssik_update"],
            "poll noo-v8-3"
        );
        assert!(params.get_bool("JetlinkOrinNooV8").unwrap());
        for (last, resumable) in [
            ("download 990", true),
            ("download 1000", false),
            ("build 10", false),
        ] {
            params.put_bool("JetlinkOrinNooV8", true).unwrap();
            let last: &'static str = format!("pending {last}").leak();
            c.transport.helper = ["pending", last, "deferred"].into();
            let Err(Error::Contract(message)) = c.prepare_noo(&params, true) else {
                panic!("must fall back")
            };
            assert_eq!(message.contains("이어서"), resumable, "{last}");
            assert!(!params.get_bool("JetlinkOrinNooV8").unwrap());
        }
    }

    #[test]
    fn noo_step_accepts_only_the_documented_form() {
        assert_eq!(noo_step("pending download 0"), Some(("download", 0.)));
        assert_eq!(noo_step("pending check 1000"), Some(("check", 1.)));
        for bad in [
            "pending",
            "pending ",
            "pending build",
            "pending build 1001",
            "pending build +5",
            "pending build 5 5",
            "pending other 5",
            "pending build 00005",
            "pending build -1",
        ] {
            assert_eq!(noo_step(bad), None, "{bad}");
        }
    }

    #[test]
    fn noo_update_does_not_run_for_other_servers_models_or_disabled_option() {
        let dir = tempfile::tempdir().unwrap();
        let params = requested(dir.path());
        let mut c = client(dir.path());
        let hello = json!({"protocol":3,"backend":"trt","device":"Orin"});
        let packet = br#"{"client":{"name":"jetlinkd-rs","nonce":"nonce"}}"#;
        c.transport.version = Some("0.10.4-ssikssik-0.10");
        assert!(c
            .check_before_model(&hello, packet, Some(&params))
            .unwrap()
            .is_some());
        assert_eq!(c.transport.sent.len(), 2);
        c.transport.version = Some(TARGET);
        params.put_bool("JetlinkOrinNooV8", false).unwrap();
        assert!(c.prepare_noo(&params, true).is_err());
        params.put_bool("JetlinkOrinNooV8", true).unwrap();
        params.put(openpilot_ssikssik::ACTIVE, b"{}").unwrap();
        assert!(c.prepare_noo(&params, true).is_err());
        assert_eq!(c.transport.sent.len(), 2);
        assert!(params.get_bool("JetlinkOrinNooV8").unwrap());
    }

    #[test]
    fn noo_helper_failure_restores_v3_and_does_not_overwrite_active_model() {
        for reply in ["fallback", "deferred", "failed"] {
            let dir = tempfile::tempdir().unwrap();
            let params = requested(dir.path());
            let mut c = client(dir.path());
            c.transport.helper = [reply].into();
            assert!(c.prepare_noo(&params, true).is_err());
            assert!(!params.get_bool("JetlinkOrinNooV8").unwrap());
            assert!(params.get_bool(openpilot_ssikssik::USB).unwrap());
            assert_eq!(
                openpilot_ssikssik::selected(&params).unwrap().unwrap().0,
                crate::parallax::PARALLAX_SHA
            );
            let mut manager = openpilot_ssikssik::DriveSelection::default();
            assert!(manager.update(&params, false).unwrap());
            assert_eq!(
                openpilot_ssikssik::selected(&params).unwrap().unwrap().0,
                openpilot_ssikssik::catalog::SPRINGBOCK_SHA
            );
        }
    }

    #[test]
    fn noo_lost_park_cancels_poll_and_never_changes_preference() {
        for reply in ["pending", "fallback", "deferred"] {
            let dir = tempfile::tempdir().unwrap();
            let params = requested(dir.path());
            let mut c = client(dir.path());
            c.transport.helper = [reply].into();
            let calls = std::sync::atomic::AtomicUsize::new(0);
            c.app.as_mut().unwrap().parked = std::sync::Arc::new(move || {
                calls.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 3
            });
            assert!(matches!(c.prepare_noo(&params, true), Err(Error::Closed)));
            assert_eq!(c.transport.sent.len(), 1);
            assert!(params.get_bool("JetlinkOrinNooV8").unwrap());
        }
    }

    #[test]
    fn leave_offroad_before_apply_stops_at_verified() {
        let dir = tempfile::tempdir().unwrap();
        let mut c = client(dir.path());
        let (tx, rx) = mpsc::sync_channel(3);
        let (reply, answer) = mpsc::sync_channel(1);
        tx.send(Event::Packet("data ".into(), reply.clone()))
            .unwrap();
        tx.send(Event::Packet(format!("apply {TARGET}"), reply))
            .unwrap();
        let calls = std::sync::atomic::AtomicUsize::new(0);
        c.app.as_mut().unwrap().parked = std::sync::Arc::new(move || {
            calls.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 3
        });
        assert!(matches!(c.serve_update(rx), Err(Error::Closed)));
        assert_eq!(answer.recv().unwrap(), "verified");
        assert_eq!(
            c.transport.sent,
            vec![json!({"name":"provision","nonce":"nonce","ssikssik_update":"data "})]
        );
    }
}
