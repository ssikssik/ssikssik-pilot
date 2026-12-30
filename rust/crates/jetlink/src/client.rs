//! Strict original artifact identity and frame/sequence guard around the v2 peer.
//! Wire peer ported from third_party/jetlink/client.py (MIT, Copyright (c) 2026 Zeph Leggett).
use crate::{
    contract::{self, Identity},
    owner::Backend,
    route_map, rpc,
    wire::{self, Header},
    Deadline, Error,
};
use openpilot_ssikssik::jetson_version::known as known_server_version;
use serde_json::{json, Value};
use std::{
    fs::File,
    io::Read,
    time::{Duration, Instant},
};
mod boot;
pub mod jetpack;
mod model_cache;
mod relay;
mod update;
mod upload;
mod wifi;

pub struct Message {
    pub header: Header,
    pub payload: Vec<u8>,
}
pub trait Transport: Send + 'static {
    fn version(&self) -> wire::Version {
        wire::Version::V2
    }
    fn gadget(&self) -> bool {
        true
    }
    fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error>;
    fn receive(&mut self, deadline: Deadline) -> Result<Message, Error>;
    fn close(&mut self);
}
impl<T: Transport + ?Sized> Transport for Box<T> {
    fn version(&self) -> wire::Version {
        (**self).version()
    }
    fn gadget(&self) -> bool {
        (**self).gadget()
    }
    fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error> {
        (**self).send(bytes, deadline)
    }
    fn receive(&mut self, deadline: Deadline) -> Result<Message, Error> {
        (**self).receive(deadline)
    }
    fn close(&mut self) {
        (**self).close();
    }
}
type HelloCheck = Box<dyn Fn(&Value) -> Result<(), Error> + Send>;
/// INFER_REQ flag: a uint8 256x256 route map follows the packed floats
/// (the modified Jetlink app; the server keeps it until the next one).
pub const NAV_MAP_FLAG: u32 = 1 << 3;
/// Graceful Jetson power-off RPC (`jetlink/protocol.py`: `SHUTDOWN_REQ = 17`, `SHUTDOWN_RESP = 18`).
pub const SHUTDOWN_REQ: u16 = 17;
pub const SHUTDOWN_RESP: u16 = 18;
pub struct Client<T: Transport> {
    transport: T,
    sequence: u32,
    tx_frame: Vec<u8>,
    last_frame: Option<u32>,
    last_usb_io: Option<[Duration; 2]>,
    ready: bool,
    dead: bool,
    session: Option<crate::session_contract::SessionContract>,
    app: Option<AppSelection>,
    telemetry_at: u64,
    /// rendered_ns of the last route map sent to a navigation graph; Some(0)
    /// after a blank one; None when the server's copy is unknown (new
    /// session or a reset), so the next frame sends the current map.
    map_sent: Option<u64>,
    last_n16_map: Option<Vec<u8>>,
    last_map_valid: bool,
    n16_image: fn() -> Option<Vec<u8>>,
    ssikssik_n16: bool,
    prefer_noo_s2b: bool,
    noo_s2b_active: bool,
    idle_at: u64,
    sc7_quiet_until: u64,
    hello_timeout: Duration,
    hello_check: Option<HelloCheck>,
    source_sof: u64,
    phase: crate::phase::Publisher,
    phase_enabled: bool,
    /// carrot's Jetson HUD (`crate::hud`), when the peer accepts display data.
    hud: Option<crate::hud::Hud>,
    app_request_pending: bool,
    client_nonce: Option<String>,
    pub(crate) wifi_service: Option<crate::wifi::Service>,
    wifi: Option<crate::wifi::Session>,
    provisioning: bool,
    /// Carrot's auxiliary vision (`crate::aux`): set when this link may carry it.
    aux: Option<std::sync::Arc<crate::aux::Hub>>,
    /// The App said `carrot_aux_v1` and the session is up: the hub is live.
    aux_live: bool,
    /// When `after_reply` last looked for a pick made in P (ns).
    pick_checked_at: u64,
    /// Connected USB peer is a Jetson Orin whose active model tracks `jetson_pick::requested`.
    orin_peer: bool,
    /// Connected peer follows the mobile/Mac App lifecycle (`release_app_request`).
    follows_app: bool,
    /// True once a `provision` (or explicit versioned) HELLO observed `ssikssik_update_v1`.
    server_version_observed: bool,
    update_gate: Option<fn() -> Result<(), Error>>,
    update_after: u64,
    /// True when the comma's own composite NCM gadget (`192.168.60.1/24`) is active alongside USB FFS.
    ncm_active: bool,
    /// Injectable base directory for `server-version.json` (defaults to AGNOS model root or cache).
    server_version_dir: Option<std::path::PathBuf>,
    /// V2 peer negotiated `carrot_parallax_v4214_bsd` and runs Parallax server-side (8487->2214).
    parallax_v2: bool,
    /// V3 Swift peer returns raw 22,040 floats and this client runs Parallax host-side (12->22040->2214).
    parallax_host: Option<crate::parallax::HostPolicy>,
    /// The Reality View (`RealityView`) draws from the vision features of
    /// Parallax on V3: where they go, and those of the frame just answered.
    reality: Option<openpilot_reality_view::memory::Features>,
    reality_row: Option<(u32, Vec<f32>)>,
    pub status: std::sync::Arc<std::sync::Mutex<Value>>,
    pub hello_complete: std::sync::Arc<std::sync::atomic::AtomicBool>,
    pub hello_attempted: std::sync::Arc<std::sync::atomic::AtomicBool>,
}
struct AppSelection {
    cache: std::path::PathBuf,
    connected: std::sync::Arc<dyn Fn() -> bool + Send + Sync>,
    /// Parked: `IsOffroad and not IsOnroad`, as carrot's daemon reads it.
    parked: std::sync::Arc<dyn Fn() -> bool + Send + Sync>,
    /// Onroad stationary P window (`crate::park::in_park`), injectable in tests.
    in_park: std::sync::Arc<dyn Fn() -> bool + Send + Sync>,
    /// Onroad stationary P servicing request (`crate::park::servicing`), injectable in tests.
    servicing: std::sync::Arc<dyn Fn() -> bool + Send + Sync>,
    /// Our engine request was given back to the App and must be made again
    /// before the next modeld session.
    released: bool,
    /// `at` of the comma's pick named in the last hello; a new pick made
    /// while parked reconnects so the App hears it.
    pick_at: Option<f64>,
}
/// The host's own part of preparing a model. Reading the ONNX is a few seconds
/// before the build; loading a finished engine has no useful fraction.
fn model_progress(payload: &[u8]) -> Option<(&'static str, f64)> {
    let value: Value = serde_json::from_slice(payload).ok()?;
    let fraction = value["frac"].as_f64().filter(|v| (0. ..=1.).contains(v))?;
    match value["stage"].as_str()? {
        "download" => Some(("download", fraction)),
        "patch" | "parse" => Some(("build", 0.)),
        "build" => Some(("build", fraction)),
        _ => None,
    }
}
fn parked() -> bool {
    let read = |name: &str| std::fs::read_to_string(format!("/data/params/d/{name}"));
    read("IsOffroad").is_ok_and(|value| value.trim() == "1")
        && read("IsOnroad").is_ok_and(|value| value.trim() == "0")
}
/// `at` of the pick named in the last hello of this process, as f64 bits;
/// 0 for none. In P (`crate::park`) only a pick not named yet rejoins, so
/// shifting into P does not drop the link every time.
static NAMED_PICK_AT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
fn named_pick_at() -> Option<f64> {
    let bits = NAMED_PICK_AT.load(std::sync::atomic::Ordering::Acquire);
    (bits != 0).then(|| f64::from_bits(bits))
}
impl<T: Transport> Client<T> {
    /// The hidden_state range a protocol-3 stateful session leaves out of
    /// replies. carrot's client asked for the whole vector (WANT_HIDDEN)
    /// though nothing on the comma reads a stateful graph's hidden state.
    fn omitted_hidden(&self) -> Option<[usize; 2]> {
        let contract = self.session_contract();
        (contract.version == wire::Version::V3
            && contract.spec.stateful()
            && !contract.spec.is_parallax())
        .then(|| contract.spec.range("hidden_state").ok())
        .flatten()
    }

    /// HELLO: our identity, and on protocol 3 the model picked on the comma.
    fn hello_payload(
        &mut self,
        nonce: &str,
        capability: &str,
    ) -> Result<(Vec<u8>, Option<crate::app_pick::AppPick>), Error> {
        let mut hello = json!({"client":{"name":"jetlinkd-rs","nonce":nonce}});
        if self.transport.version() == wire::Version::V2 {
            hello["client"][capability] = json!(crate::parallax::PARALLAX_SPEC_SHA);
        }
        if self.transport.gadget() && self.transport.version() == wire::Version::V3 {
            if capability == crate::noo_v8::V3_CAPABILITY {
                hello["client"][capability] = json!(crate::parallax::PARALLAX_SHA);
                if self.prefer_noo_s2b {
                    hello["client"]["ssikssik_noo_v8_s2b"] = json!(update::S2B);
                }
            }
            hello["client"]["ssikssik_n16"] = json!(1);
            hello["client"]["ssik_n16"] = json!(1);
            hello["client"]["ssikssik_host_ip"] = json!(1);
        }
        let pick = self
            .app
            .as_ref()
            // Only while parked: a link that drops and rejoins on the road
            // keeps the model the App runs; the pick goes at the next park.
            // In P, stopped and disengaged counts (crate::park): in cars whose
            // comma turns off with the ignition there is no other park.
            .filter(|app| {
                self.transport.version() == wire::Version::V3 && ((app.parked)() || (app.in_park)())
            })
            .and_then(|app| crate::app_pick::current(&app.cache));
        if let Some(pick) = &pick {
            // Inside `client`: the App reads the pick from the hello's client.
            hello["client"]["pick"] = pick.hello(crate::now_ns() as f64 / 1e9);
            NAMED_PICK_AT.store(pick.at.to_bits(), std::sync::atomic::Ordering::Release);
        }
        if let Some(app) = &mut self.app {
            app.pick_at = pick.as_ref().map(|pick| pick.at);
        }
        Ok((serde_json::to_vec(&hello)?, pick))
    }

    pub fn new(transport: T) -> Self {
        Self {
            transport,
            sequence: 0,
            tx_frame: Vec::new(),
            last_frame: None,
            last_usb_io: None,
            ready: false,
            dead: false,
            session: None,
            app: None,
            telemetry_at: 0,
            map_sent: None,
            last_n16_map: None,
            last_map_valid: false,
            n16_image: route_map::image,
            ssikssik_n16: false,
            prefer_noo_s2b: false,
            noo_s2b_active: false,
            idle_at: 0,
            sc7_quiet_until: 0,
            hello_timeout: Duration::from_secs(5),
            hello_check: None,
            source_sof: 0,
            phase: crate::phase::Publisher::device(),
            phase_enabled: false,
            hud: None,
            app_request_pending: false,
            client_nonce: None,
            wifi_service: None,
            wifi: None,
            provisioning: false,
            aux: None,
            aux_live: false,
            pick_checked_at: 0,
            orin_peer: false,
            follows_app: false,
            server_version_observed: false,
            update_gate: None,
            update_after: 0,
            ncm_active: false,
            server_version_dir: None,
            parallax_v2: false,
            parallax_host: None,
            reality: None,
            reality_row: None,
            status: std::sync::Arc::new(std::sync::Mutex::new(json!({}))),
            hello_complete: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            hello_attempted: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
        }
    }
    pub fn app(transport: T, cache: std::path::PathBuf) -> Self {
        let mut client = Self::new(transport);
        client.app = Some(AppSelection {
            cache,
            connected: std::sync::Arc::new(|| true),
            parked: std::sync::Arc::new(parked),
            in_park: std::sync::Arc::new(crate::park::in_park),
            servicing: std::sync::Arc::new(crate::park::servicing),
            released: false,
            pick_at: None,
        });
        client
    }
    pub fn set_server_version_dir(&mut self, dir: std::path::PathBuf) {
        self.server_version_dir = Some(dir);
    }
    pub fn set_ncm_active(&mut self, active: bool) {
        self.ncm_active = active;
    }
    fn server_version_root(&self) -> Option<std::path::PathBuf> {
        Some(if let Some(dir) = &self.server_version_dir {
            dir.clone()
        } else if std::path::Path::new("/AGNOS").is_file() {
            std::path::PathBuf::from("/data/media/0/models/jetlink")
        } else if let Some(app) = &self.app {
            app.cache.clone()
        } else {
            return None;
        })
    }
    pub(super) fn observe_server_version(&self, hello: &Value) {
        let Some(dir) = self.server_version_root() else {
            return;
        };
        observe_server_version_in(
            &dir,
            hello.get("ssikssik_update_v1"),
            update::trt11_peer(hello),
        );
    }
    fn report(&self, state: &str, stage: &str, peer: Option<&Value>, telemetry: Option<&Value>) {
        if let Ok(mut value) = self.status.lock() {
            value["state"] = json!(state);
            let noo_v8 = self.session.as_ref().is_some_and(|session| session.noo_v8);
            value["noo_v8"] = json!(noo_v8);
            value["noo_s2b"] = json!(noo_v8 && self.noo_s2b_active);
            if let Some(sha256) = self
                .session
                .as_ref()
                .map(|session| session.spec.sha256.as_str())
                .or_else(|| self.app.is_none().then_some(contract::SHA256))
            {
                value["sha256"] = json!(sha256);
                // A signed V2 package brings its own Parallax. The catalog names the comma's.
                let head = self
                    .session
                    .as_ref()
                    .map_or(crate::parallax::HEAD, |session| session.parallax_head());
                value["model"] = if noo_v8 {
                    let variant = if self.noo_s2b_active { " S2b" } else { "" };
                    json!(format!("Springbok NOO v8{variant} / Parallax {head}"))
                } else {
                    json!(crate::status::model_name(sha256).replace(crate::parallax::HEAD, head))
                };
            }
            value["preparation"] = json!({"stage":stage});
            if let Some(peer) = peer {
                let mut identity = serde_json::Map::new();
                for key in [
                    "protocol",
                    "carrot_host",
                    "backend",
                    "device",
                    "sleep_after",
                ] {
                    if let Some(item) = peer.get(key) {
                        identity.insert(
                            key.into(),
                            if let Some(text) = item.as_str() {
                                json!(text.chars().take(200).collect::<String>())
                            } else if item.is_number() || item.is_null() {
                                item.clone()
                            } else {
                                Value::Null
                            },
                        );
                    }
                }
                value["peer"] = Value::Object(identity);
            }
            if let Some(telemetry) = telemetry {
                // Bounded display snapshot; no executable model context is copied.
                if telemetry["carrot_health"].is_object() {
                    let health = &telemetry["carrot_health"];
                    let mut compact = serde_json::Map::new();
                    for key in ["age_s", "temp_c", "severity", "reason"] {
                        if let Some(item) = health.get(key) {
                            compact.insert(
                                key.into(),
                                if let Some(text) = item.as_str() {
                                    json!(text.chars().take(240).collect::<String>())
                                } else if item.is_number() || item.is_null() || item.is_boolean() {
                                    item.clone()
                                } else {
                                    Value::Null
                                },
                            );
                        }
                    }
                    if let Some(addresses) = health["addresses"].as_array() {
                        compact.insert(
                            "addresses".into(),
                            Value::Array(
                                addresses
                                    .iter()
                                    .take(8)
                                    .filter_map(|entry| entry["address"].as_str())
                                    .map(|address| {
                                        json!({"address":address.chars().take(80).collect::<String>()})
                                    })
                                    .collect(),
                            ),
                        );
                    }
                    value["telemetry"] = json!({"carrot_health": compact});
                    value["telemetry_updated"] = json!(crate::now_ns() as f64 / 1e9);
                } else if let Some(v3) = parse_v3_health_with(telemetry, self.ncm_active) {
                    let mut compact = serde_json::Map::new();
                    compact.insert("age_s".into(), json!(0.0));
                    compact.insert("severity".into(), json!("ok"));
                    for key in ["temp_c", "gpu_load_pct", "gpu_clock_mhz", "power_w", "fan_rpm"] {
                        if let Some(item) = v3.get(key) {
                            compact.insert(key.into(), item.clone());
                        }
                    }
                    if let Some(addresses) = v3.get("addresses").and_then(Value::as_array) {
                        compact.insert(
                            "addresses".into(),
                            Value::Array(
                                addresses
                                    .iter()
                                    .filter_map(Value::as_str)
                                    .map(|address| json!({"address": address}))
                                    .collect(),
                            ),
                        );
                    }
                    let mut snapshot = v3;
                    snapshot.insert("carrot_health".into(), Value::Object(compact));
                    value["telemetry"] = Value::Object(snapshot);
                    value["telemetry_updated"] = json!(crate::now_ns() as f64 / 1e9);
                }
            }
        }
    }
    pub fn idle(&mut self) -> Result<(), Error> {
        let result = self.idle_inner();
        if result.is_err() {
            self.close();
        }
        result
    }
    fn park_eligible(&self) -> bool {
        self.ready
            && !self.dead
            && self.orin_peer
            && self.transport.gadget()
            && self.transport.version() == wire::Version::V3
            && self
                .app
                .as_ref()
                .is_some_and(|app| (app.parked)() && (app.connected)())
    }

    fn sc7_hello(&mut self, line: &str, deadline: Deadline) -> Result<String, Error> {
        let nonce = self.client_nonce.as_deref().ok_or(Error::Closed)?;
        let packet = serde_json::to_vec(
            &json!({"client":{"name":"provision","nonce":nonce,"ssikssik_update":line}}),
        )?;
        if !self.park_eligible() || deadline.remaining()? < Duration::from_millis(300) {
            return Err(Error::Closed);
        }
        let sequence = self.send(1, &packet, deadline)?;
        // A provision greeting resets Session.greet's model/NOO request. If
        // the park is aborted, resume_owner re-establishes it before use.
        self.provisioning = true;
        if let Some(app) = &mut self.app {
            app.released = true;
        }
        let message = self.expect_setup(2, sequence, deadline)?;
        let body: Value = serde_json::from_slice(&message.payload)?;
        body["ssikssik_update"]
            .as_str()
            .filter(|s| s.len() <= 80)
            .map(str::to_owned)
            .ok_or(Error::Contract("invalid USB park reply"))
    }

    fn sc7_park(
        &mut self,
        deadline: Deadline,
        sign: impl FnOnce(&str, Deadline) -> Result<String, Error>,
    ) -> Result<(), Error> {
        if self.provisioning
            || !self.park_eligible()
            || deadline.remaining()? < Duration::from_millis(850)
        {
            return Err(Error::Closed);
        }
        let start = self.sc7_hello("start ssikssik-sc7-v1", deadline)?;
        let challenge = crate::sc7::hex_field(&start, "challenge ")?;
        if !self.park_eligible() {
            return Err(Error::Closed);
        }
        let proof = sign(challenge, deadline)?;
        crate::sc7::hex_field(&proof, "proof ")?;
        let result = self.sc7_hello(&proof, deadline)?;
        if crate::sc7::hex_field(&result, "armed ")? != challenge || !self.park_eligible() {
            return Err(Error::Contract("USB park not acknowledged"));
        }
        deadline.remaining()?;
        self.sc7_quiet_until = crate::now_ns().saturating_add(5_000_000_000);
        Ok(())
    }

    fn idle_inner(&mut self) -> Result<(), Error> {
        if crate::now_ns() < self.sc7_quiet_until {
            return Ok(());
        }
        if let Some(request) = crate::sc7::take() {
            let result = self.sc7_park(request.deadline, crate::sc7::sign);
            let _ = request.reply.send(result.is_ok());
            // On denial normal idle processing will restore the owner.
            return Ok(());
        }
        if self.wifi.is_some() {
            self.poll_wifi()?;
        } else {
            // USB-only parking must recover even if the Wi-Fi service is absent.
            self.resume_owner()?;
        }
        if self.ready {
            self.publish_hud(Deadline::after(Duration::from_secs(1))?)?;
        }
        if !self.ready || self.app.is_none() || crate::now_ns() < self.idle_at {
            return Ok(());
        }
        // Carrot's daemon gives its engine request back only while parked, so
        // the App's "Use Model" does not compete with it there. While driving
        // the request must stay: without it the phone answers NOT_READY to the
        // first real frame, which made the link drop and reconnect in a loop.
        if self.app.as_ref().is_some_and(|app| (app.parked)()) {
            if let Some(app) = &self.app {
                let picked = crate::app_pick::current(&app.cache).map(|pick| pick.at);
                if self.transport.version() == wire::Version::V3
                    && picked.is_some()
                    && picked != app.pick_at
                {
                    // Rejoin: the next hello carries the new pick.
                    return Err(Error::Contract("model picked on the comma"));
                }
            }
            if self.orin_switch_pending() {
                return Err(Error::Contract("Orin model changed while parked"));
            }
            if self.orin_peer
                && (!self.server_version_observed
                    || (self.update_after != 0 && crate::now_ns() >= self.update_after))
                && !self.provisioning
                && self.transport.version() == wire::Version::V3
            {
                self.probe_server_version()?;
            }
            if self.jetpack_due() {
                return Err(Error::Contract("JetPack update requested"));
            }
            self.release_app_request()?;
        } else if self.picked_in_park() {
            return Err(Error::Contract("model picked on the comma"));
        } else if self.orin_switch_pending() {
            return Err(Error::Contract("Orin model changed while parked"));
        } else if self.update_due_in_park() {
            return Err(Error::Contract("Jetson update due in Park"));
        } else if self.jetpack_due() {
            return Err(Error::Contract("JetPack update requested"));
        }
        // Jetson TelemetrySampler expires samples after 1.0 s; poll under that bound.
        let idle_interval_ns = if self.orin_peer {
            750_000_000
        } else {
            2_000_000_000
        };
        self.idle_at = crate::now_ns().saturating_add(idle_interval_ns);
        let deadline = Deadline::after(Duration::from_millis(500))?;
        let sequence = self.send(12, b"{}", deadline)?;
        let state: Value = serde_json::from_slice(&self.expect(13, sequence, deadline)?.payload)?;
        if !state.is_object() {
            return Err(Error::Contract("idle state object"));
        }
        self.observe_hud(&state);
        crate::selection::check_loaded(&self.session_contract().spec, &state)?;
        self.report("ready", "ready", None, Some(&state));
        Ok(())
    }
    /// A pick made on the comma that the App has not heard, while in P,
    /// stopped and disengaged (`crate::park`): the link rejoins so the next
    /// hello carries it. Only a pick not named before counts.
    fn picked_in_park(&self) -> bool {
        let Some(app) = &self.app else {
            return false;
        };
        if self.transport.version() != wire::Version::V3 || !(app.in_park)() {
            return false;
        }
        let picked = crate::app_pick::current(&app.cache).map(|pick| pick.at);
        picked.is_some() && picked != app.pick_at && picked != named_pick_at()
    }
    fn orin_model_changed(&self) -> bool {
        if !self.orin_peer {
            return false;
        }
        let (Some(app), Some(session)) = (&self.app, &self.session) else {
            return false;
        };
        match crate::jetson_pick::requested_entry(&app.cache) {
            Ok(Some(entry)) => {
                if session.version == wire::Version::V3
                    && session.spec.is_parallax()
                    && crate::noo_v8::orin_requested()
                        .is_ok_and(|requested| requested != session.noo_v8)
                {
                    return true;
                }
                entry.sha != session.spec.sha256
                    && !(session.version == wire::Version::V2
                        && session.noo_v8
                        && entry.sha == openpilot_ssikssik::catalog::SPRINGBOCK_SHA)
            }
            Ok(None) | Err(_) => false,
        }
    }
    /// Live `SsikssikJetlinkModel` changes disconnect for reconnect only while
    /// offroad/parked, never while driving.
    fn orin_switch_pending(&self) -> bool {
        if !self.orin_peer {
            return false;
        }
        let Some(app) = &self.app else {
            return false;
        };
        let offroad_parked = (app.parked)();
        let in_park = (app.in_park)();
        if !offroad_parked && !in_park {
            return false;
        }
        self.orin_model_changed() || (in_park && (app.servicing)())
    }
    /// Lets this link carry carrot's auxiliary vision when the App offers it.
    pub fn set_aux(&mut self, hub: std::sync::Arc<crate::aux::Hub>) {
        self.aux = Some(hub);
    }
    /// One auxiliary message, right after a driving reply (`crate::aux`).
    fn pump_aux(&mut self) -> Result<(), Error> {
        if !self.aux_live {
            return Ok(());
        }
        let Some(next) = self.aux.as_ref().and_then(|hub| hub.next_outbound()) else {
            return Ok(());
        };
        self.send(
            next.0,
            &next.1,
            Deadline::after(Duration::from_millis(250))?,
        )?;
        Ok(())
    }
    fn deliver_aux(&self, message: &Message) -> bool {
        if !crate::aux::is_aux(message.header.kind) {
            return false;
        }
        if let Some(hub) = &self.aux {
            hub.deliver(message.header.kind, &message.payload);
        }
        true
    }
    pub fn set_connected_check(
        &mut self,
        connected: std::sync::Arc<dyn Fn() -> bool + Send + Sync>,
    ) {
        if let Some(app) = &mut self.app {
            app.connected = connected;
        }
    }
    fn require_setup(&self) -> Result<(), Error> {
        let app = self
            .app
            .as_ref()
            .ok_or(Error::Contract("App setup missing"))?;
        if !(app.connected)() {
            return Err(Error::Closed);
        }
        Ok(())
    }
    fn receive_setup(&mut self, deadline: Deadline) -> Result<Message, Error> {
        loop {
            deadline.remaining()?;
            self.require_setup()?;
            let poll = Deadline(
                deadline
                    .0
                    .min(crate::now_ns().saturating_add(1_000_000_000)),
            );
            match self.transport.receive(poll) {
                Err(Error::Deadline) => continue,
                Ok(message) if self.deliver_aux(&message) => continue,
                Ok(message) => {
                    if message.header.kind == 7 {
                        self.observe_model_progress(&message.payload);
                    }
                    return Ok(message);
                }
                result => return result,
            }
        }
    }
    /// Display only. A NOO v8 preparation or server update reports its own steps.
    fn observe_model_progress(&self, payload: &[u8]) {
        let Some((stage, fraction)) = model_progress(payload) else {
            return;
        };
        if let Ok(mut value) = self.status.lock() {
            let item = &value["preparation"];
            if value["state"] == "loading" && item["stage"] != "noo-v8" && item["step"].is_null() {
                value["preparation"] = json!({"stage":stage,"fraction":fraction});
            }
        }
    }
    fn release_app_request(&mut self) -> Result<(), Error> {
        if !self.app_request_pending {
            return Ok(());
        }
        self.require_setup()?;
        let deadline = Deadline::after(Duration::from_secs(2))?;
        let nonce = self.client_nonce.clone().unwrap_or_default();
        let payload = self
            .hello_payload(
                &nonce,
                if self.session_contract().orin_noo_v8() {
                    crate::noo_v8::V3_CAPABILITY
                } else if self.session_contract().noo_v8 {
                    crate::noo_v8::CAPABILITY
                } else {
                    crate::parallax::CAPABILITY
                },
            )?
            .0;
        let sequence = self.send(1, &payload, deadline)?;
        let hello: Value =
            serde_json::from_slice(&self.expect_setup(2, sequence, deadline)?.payload)?;
        if hello["protocol"].as_u64() != Some(self.transport.version() as u64) {
            return Err(Error::Contract("fresh App HELLO protocol"));
        }
        if self.session_contract().orin_noo_v8()
            && (!update::supports_noo_variant(&hello, false, self.prefer_noo_s2b)
                || self.noo_s2b_active != (hello["ssikssik_noo_v8_graph"] == update::S2B))
        {
            return Err(Error::Contract("fresh HELLO lost V3 NOO v8 support"));
        }
        crate::selection::check_loaded(&self.session_contract().spec, &hello)?;
        self.app_request_pending = false;
        if let Some(app) = &mut self.app {
            app.released = true;
        }
        Ok(())
    }
    /// Before a modeld session: ask for the engine again if it was given back
    /// while parked (daemon.py `if not requested: ... ensure_engine`). Runs
    /// outside every frame deadline.
    pub fn session_start(&mut self) -> Result<(), Error> {
        self.sc7_quiet_until = 0;
        if let Some(host) = &mut self.parallax_host {
            host.reset();
        }
        if let Some(session) = &mut self.wifi {
            session.pause();
        }
        self.resume_owner()?;
        if !self.ready || !self.app.as_ref().is_some_and(|app| app.released) {
            return Ok(());
        }
        let result = self.request_engine_again();
        if result.is_err() {
            self.close();
        }
        result
    }
    fn request_engine_again(&mut self) -> Result<(), Error> {
        let spec = self.session_contract().spec.clone();
        let deadline = Deadline::after(Duration::from_millis(500))?;
        let sequence = self.send(12, b"{}", deadline)?;
        let state: Value = serde_json::from_slice(&self.expect(13, sequence, deadline)?.payload)?;
        crate::selection::check_loaded(&spec, &state)?;
        let deadline = Deadline::after(Duration::from_secs(30))?;
        let sequence = self.send(
            3,
            &serde_json::to_vec(
                &json!({"sha256":spec.sha256,"nbytes":spec.nbytes,"frame_skip":spec.frame_skip}),
            )?,
            deadline,
        )?;
        let mut state: Value =
            serde_json::from_slice(&self.expect_setup(4, sequence, deadline)?.payload)?;
        loop {
            match state["state"].as_str() {
                Some("ready") => break,
                Some("failed" | "need_upload") => {
                    return Err(Error::Contract("App engine unavailable"))
                }
                _ => {}
            }
            let message = self.receive_setup(deadline)?;
            if message.header.kind == 14 {
                return Err(Error::Contract("App engine error"));
            }
            if message.header.kind == 4 {
                let candidate: Value = serde_json::from_slice(&message.payload)?;
                if candidate["sha256"].is_null() || candidate["sha256"] == spec.sha256 {
                    state = candidate;
                }
            }
        }
        let session = crate::session_contract::SessionContract::parse(
            state["spec"].clone(),
            self.transport.version(),
        )?;
        if session.spec != spec {
            return Err(Error::Contract(
                "model contract changed before local inference",
            ));
        }
        self.app_request_pending = self.follows_app;
        if let Some(app) = &mut self.app {
            app.released = false;
        }
        Ok(())
    }
    /// carrot's daemon starts its display publisher once the runtime server
    /// greeted us; a display failure never affects the model link.
    fn start_hud(&mut self, hello: &Value) {
        self.hud = None;
        if let Some(policy) = crate::hud::policy(hello) {
            match crate::hud::Hud::spawn(policy) {
                Ok(hud) => self.hud = Some(hud),
                Err(error) => eprintln!("jetlink HUD unavailable: {error}"),
            }
        }
    }
    fn observe_hud(&mut self, state: &Value) {
        if let Some(hud) = &mut self.hud {
            hud.observe(state);
        }
    }
    /// `daemon.publish_hud`: the newest unsent snapshot, then at most one
    /// small media fragment. No decoding or waiting happens on this thread.
    fn publish_hud(&mut self, deadline: Deadline) -> Result<(), Error> {
        let Some(hud) = &mut self.hud else {
            return Ok(());
        };
        let (packet, media) = (hud.packet(), hud.media_packet());
        if let Some(packet) = packet {
            self.send(crate::hud::MESSAGE, &packet, deadline)?;
        }
        if let Some(media) = media {
            self.send(crate::hud::navi::MESSAGE, &media, deadline)?;
        }
        Ok(())
    }
    /// `hud_navi.send_ready_during_inference`: one extra fragment early in
    /// the GPU window, never after its reply could be waiting.
    fn early_media(
        &mut self,
        sent_at: std::time::Instant,
        deadline: Deadline,
    ) -> Result<(), Error> {
        if sent_at.elapsed() >= Duration::from_millis(4) {
            return Ok(());
        }
        if let Some(media) = self.hud.as_mut().and_then(crate::hud::Hud::media_packet) {
            self.send(crate::hud::navi::MESSAGE, &media, deadline)?;
        }
        Ok(())
    }
    /// After modeld has its reply: the snapshot for a peer without navigation
    /// media, else `send_ready_after_reply`'s bounded tail (2 ms admission).
    fn hud_after_reply(&mut self) -> Result<(), Error> {
        let Some(policy) = self.hud.as_ref().map(|hud| hud.policy) else {
            return Ok(());
        };
        let deadline = Deadline::after(Duration::from_secs(1))?;
        if !policy.navi {
            return self.publish_hud(deadline);
        }
        let Some(limit) = policy.tail else {
            return Ok(());
        };
        let started = std::time::Instant::now();
        let mut sent = 0;
        for _ in 0..limit {
            if started.elapsed() >= Duration::from_millis(2) {
                break;
            }
            let Some(media) = self.hud.as_mut().and_then(crate::hud::Hud::media_packet) else {
                break;
            };
            self.send(crate::hud::navi::MESSAGE, &media, deadline)?;
            sent += 1;
        }
        if let Some(hud) = &mut self.hud {
            let stats = &mut hud.tail_stats;
            stats.calls += 1;
            stats.fragments += sent;
            stats.max_ms = stats.max_ms.max(started.elapsed().as_secs_f64() * 1000.);
        }
        Ok(())
    }
    pub fn set_source_sof(&mut self, source_sof: u64) {
        self.source_sof = source_sof;
    }
    pub fn set_hello_check(
        &mut self,
        check: impl Fn(&Value) -> Result<(), Error> + Send + 'static,
    ) {
        self.hello_check = Some(Box::new(check));
    }
    pub fn set_hello_timeout(&mut self, timeout: Duration) -> Result<(), Error> {
        if timeout.is_zero() || timeout > Duration::from_secs(5) {
            return Err(Error::Contract(
                "HELLO timeout must be positive and bounded",
            ));
        }
        self.hello_timeout = timeout;
        Ok(())
    }
    fn send(&mut self, kind: u16, payload: &[u8], deadline: Deadline) -> Result<u32, Error> {
        let sequence = self.frame_with(kind, payload.len(), |bytes| {
            bytes.extend_from_slice(payload);
        })?;
        self.transport.send(&self.tx_frame, deadline)?;
        Ok(sequence)
    }
    fn frame_with(
        &mut self,
        kind: u16,
        payload_len: usize,
        append: impl FnOnce(&mut Vec<u8>),
    ) -> Result<u32, Error> {
        self.sequence = self
            .sequence
            .checked_add(1)
            .ok_or(Error::Contract("sequence exhausted"))?;
        wire::frame_into(
            &mut self.tx_frame,
            kind,
            self.sequence,
            payload_len,
            self.transport.gadget(),
            self.transport.version(),
            append,
        )?;
        Ok(self.sequence)
    }
    fn expect(&mut self, kind: u16, sequence: u32, deadline: Deadline) -> Result<Message, Error> {
        loop {
            deadline.remaining()?;
            let message = self.transport.receive(deadline)?;
            if message.header.kind == kind && message.header.sequence == sequence {
                return Ok(message);
            }
            if self.deliver_aux(&message) {
                continue;
            }
            if message.header.kind == 13 {
                let state: Value = serde_json::from_slice(&message.payload)?;
                self.observe_hud(&state);
                if let Some(session) = &self.session {
                    crate::selection::check_loaded(&session.spec, &state)?;
                }
            }
            if message.header.kind == 14 {
                return Err(Error::Contract("peer error"));
            }
            // Progress, engine notifications, and replies abandoned by an earlier call do not acquire this request's identity.
        }
    }
    fn expect_setup(
        &mut self,
        kind: u16,
        sequence: u32,
        deadline: Deadline,
    ) -> Result<Message, Error> {
        loop {
            let message = self.receive_setup(deadline)?;
            if message.header.kind == kind && message.header.sequence == sequence {
                return Ok(message);
            }
            if message.header.kind == 14 {
                return Err(Error::Contract("preparation peer error"));
            }
        }
    }
    fn connect_inner(&mut self) -> Result<Identity, Error> {
        if self.app.is_some() {
            return self.connect_app();
        }
        self.connect_legacy()
    }
    fn connect_app(&mut self) -> Result<Identity, Error> {
        let v3 = self.transport.version() == wire::Version::V3;
        self.connect_app_policy(
            !v3 && crate::host_release::noo_requested()?,
            v3 && self.transport.gadget() && crate::noo_v8::orin_requested()?,
        )
    }
    fn connect_app_policy(&mut self, noo_boot: bool, orin_noo: bool) -> Result<Identity, Error> {
        // V2 selects the signed profile at boot. The V3 Orin option is
        // independent and applies only to the manager's active Parallax graph.
        let v3 = self.transport.version() == wire::Version::V3;
        let noo = if (v3 && orin_noo) || (!v3 && noo_boot) {
            let cache = &self.app.as_ref().ok_or(Error::Closed)?.cache;
            crate::jetson_pick::requested_entry(cache)?.is_some_and(|entry| {
                if v3 {
                    self.transport.gadget() && entry.sha == crate::parallax::PARALLAX_SHA
                } else {
                    entry.sha == crate::parallax::PARALLAX_SHA
                        || entry.sha == openpilot_ssikssik::catalog::SPRINGBOCK_SHA
                }
            })
        } else {
            false
        };
        self.prefer_noo_s2b = noo
            && v3
            && openpilot_params::Params::for_runtime()
                .and_then(|params| params.get_bool("JetlinkOrinNooS2b"))
                .unwrap_or(false);
        let capability = if noo && v3 {
            crate::noo_v8::V3_CAPABILITY
        } else if noo {
            crate::noo_v8::CAPABILITY
        } else {
            crate::parallax::CAPABILITY
        };
        if self.dead {
            return Err(Error::Closed);
        }
        self.parallax_v2 = false;
        self.parallax_host = None;
        let deadline = Deadline::after(self.hello_timeout)?;
        let mut nonce = [0; 4];
        File::open("/dev/urandom")?.read_exact(&mut nonce)?;
        let nonce: String = nonce.iter().map(|v| format!("{v:02x}")).collect();
        self.client_nonce = Some(nonce.clone());
        let (payload, pick) = self.hello_payload(&nonce, capability)?;
        self.hello_attempted
            .store(true, std::sync::atomic::Ordering::Release);
        let seq = self.send(1, &payload, deadline)?;
        let mut hello: Value = serde_json::from_slice(&self.expect(2, seq, deadline)?.payload)?;
        if hello["protocol"].as_u64() != Some(self.transport.version() as u64) {
            return Err(Error::Contract(
                "HELLO selected protocol differs from transport",
            ));
        }
        self.report("loading", "hello", Some(&hello), None);
        self.phase_enabled = hello["carrot_host"] == "jetson";
        self.hello_complete
            .store(true, std::sync::atomic::Ordering::Release);
        if let Some(check) = &self.hello_check {
            check(&hello)?;
        }
        // Jetson 0.10.4-ssikssik-0.6 only sends `ssikssik_update_v1` to `name == "provision"`.
        // Never overwrite `server-version.json` with `null` on a normal `jetlinkd-rs` HELLO;
        // parked `idle_inner` runs a read-only `provision` probe when absent here.
        if self.transport.gadget()
            && crate::physical::legacy_usb_peer(&hello)
            && hello.get("ssikssik_update_v1").is_some()
        {
            self.observe_server_version(&hello);
            self.server_version_observed = true;
        }
        let orin_peer = self.transport.gadget()
            && hello["backend"] == "trt"
            && crate::physical::legacy_usb_peer(&hello);
        if orin_peer && v3 {
            let helper_params = if noo && self.update_gate.is_some() {
                Some(openpilot_params::Params::for_runtime().map_err(|_| Error::Closed)?)
            } else {
                None
            };
            if let Some(restored) =
                self.check_before_model(&hello, &payload, helper_params.as_ref())?
            {
                hello = restored;
            }
        }
        // A server update never authorizes preparing an incompatible model.
        if noo
            && v3
            && (!orin_peer || !update::supports_noo_variant(&hello, false, self.prefer_noo_s2b))
        {
            return Err(Error::Contract(
                "Springbok NOO v8 requires a compatible V3 Orin server and matching engines",
            ));
        }
        self.noo_s2b_active =
            noo && v3 && self.prefer_noo_s2b && hello["ssikssik_noo_v8_graph"] == update::S2B;
        // A peer capability by itself never requests or authorizes sharing.
        let wifi_eligible = self.wifi_eligible(&hello);
        if hello["carrot_host"] == "jetson"
            && hello["carrot_boot_update_v1"] == true
            && (v3 || !noo)
            && (noo_boot || crate::host_release::noo_requested()?)
        {
            return Err(Error::Contract(
                "NOO v8 release requires a v2 Springbok selection",
            ));
        }
        self.boot_update(&hello)?;
        self.start_hud(&hello);
        let aux_offered = hello[crate::aux::CAPABILITY] == true;
        let aux_compact = hello[crate::aux::CAPABILITY_V2] == true;
        let path = if self.transport.gadget() {
            "usb"
        } else {
            "tcp"
        };
        let follows_app = crate::peer::classify(&hello, path).is_some()
            && self.transport.version() == wire::Version::V3;
        self.follows_app = follows_app;
        if self.transport.version() == wire::Version::V3
            && !follows_app
            && hello.get("loaded").is_none()
        {
            return Err(Error::Contract(
                "select and prepare a driving model in the App",
            ));
        }
        // The App answers with the newer of its pick and ours; when that is
        // ours, ask for it whatever the App has loaded (hot swap), else
        // follow the App's own choice.
        // ssikssik Jetsons advertise navigation in HELLO without carrot_host.
        let n16_v3 = self.transport.version() == wire::Version::V3 && supports_n16(&hello);
        let parallax_v2 = self.transport.version() == wire::Version::V2
            && hello["stateful_v2"] == true
            && hello[capability].as_str() == Some(crate::parallax::PARALLAX_SPEC_SHA);
        if noo && !v3 && (!orin_peer || !parallax_v2) {
            return Err(Error::Contract("NOO v8 requires the signed Jetson v2 host"));
        }
        self.orin_peer = orin_peer;
        let park_token = if orin_peer { crate::park::pending() } else { 0 };
        let orin_id = if orin_peer {
            let app = self
                .app
                .as_ref()
                .ok_or(Error::Contract("missing Orin selection"))?;
            let entry = crate::jetson_pick::requested_entry(&app.cache)?;
            if noo {
                if !entry.is_some_and(|entry| {
                    entry.sha == crate::parallax::PARALLAX_SHA
                        || (!v3 && entry.sha == openpilot_ssikssik::catalog::SPRINGBOCK_SHA)
                }) {
                    return Err(Error::Contract("NOO v8 selection changed during HELLO"));
                }
                Some(openpilot_ssikssik::catalog::parallax_entry())
            } else {
                entry
            }
        } else {
            None
        };
        let orin = match &orin_id {
            Some(entry) => crate::jetson_pick::navigation_pick(&entry.sha)?,
            None => None,
        };
        self.last_n16_map = None;
        self.last_map_valid = false;
        self.ssikssik_n16 = n16_v3 && orin.is_some();
        if let Some(entry) = &orin_id {
            if orin.is_some() && self.transport.version() == wire::Version::V3 && !n16_v3 {
                return Err(Error::Contract("N16 requires the ssikssik Jetlink server"));
            }
            if orin.is_some()
                && self.transport.version() == wire::Version::V2
                && (hello["stateful_v2"] != true || hello["carrot_nav_u8_v1"] != true)
            {
                return Err(Error::Contract("Orin host lacks v2 navigation support"));
            }
            let app = self.app.as_ref().ok_or(Error::Closed)?;
            if hello["loaded"] != entry.sha && !(app.parked)() && !(app.in_park)() {
                return Err(Error::Contract("park before preparing the Orin model"));
            }
        }
        let ours = orin.as_ref().or_else(|| {
            pick.as_ref()
                .filter(|pick| orin_id.is_none() && follows_app && pick.won(&hello))
        });
        if follows_app && orin_id.is_none() && ours.is_none() {
            let until = Deadline::after(Duration::from_secs(300))?;
            while hello["loaded"].is_null() {
                self.report("loading", "app-selection", None, None);
                until.remaining()?;
                self.require_setup()?;
                let deadline = Deadline::after(Duration::from_secs(2))?;
                let seq = self.send(12, b"{}", deadline)?;
                let state: Value =
                    serde_json::from_slice(&self.expect(13, seq, deadline)?.payload)?;
                let loaded = state
                    .get("loaded")
                    .ok_or(Error::Contract("App loaded state missing"))?
                    .clone();
                hello["loaded"] = loaded;
                if hello["loaded"].is_null() {
                    std::thread::sleep(Duration::from_secs(1));
                }
            }
        }
        let app = self
            .app
            .as_ref()
            .ok_or(Error::Contract("App selection missing"))?;
        crate::selection::approved(&app.cache)?;
        let fallback =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes())?;
        let selected = if let Some(entry) = &orin_id {
            entry.sha.clone()
        } else if let Some(pick) = &ours {
            pick.spec.sha256.clone()
        } else if follows_app {
            hello["loaded"]
                .as_str()
                .ok_or(Error::Contract("App loaded model identity"))?
                .to_owned()
        } else if orin_peer && self.transport.version() == wire::Version::V3 {
            return Err(Error::Contract("Orin model selection required"));
        } else {
            fallback.sha256.clone()
        };
        if !valid_sha(&selected) {
            return Err(Error::Contract("App loaded model identity"));
        }
        if selected == crate::parallax::PARALLAX_SHA
            && self.transport.version() == wire::Version::V2
            && !parallax_v2
        {
            return Err(Error::Contract("Jetson Parallax V4.2.14 unavailable"));
        }
        let preloaded = hello["loaded"] == selected;
        if !preloaded {
            self.require_setup()?;
        }
        if follows_app && orin_id.is_none() && ours.is_none() {
            let deadline = Deadline::after(Duration::from_secs(2))?;
            let sequence = self.send(12, b"{}", deadline)?;
            let current: Value =
                serde_json::from_slice(&self.expect_setup(13, sequence, deadline)?.payload)?;
            if current.get("loaded") != Some(&json!(selected)) {
                return Err(Error::Contract("App engine changed before approval"));
            }
        }
        let bytes = if let Some(entry) = &orin_id {
            entry.size
        } else if let Some(pick) = &ours {
            pick.spec.nbytes
        } else if selected == fallback.sha256 {
            fallback.nbytes
        } else {
            0
        };
        let deadline = Deadline::after(Duration::from_secs(60))?;
        let mut request = json!({"sha256":selected,"nbytes":bytes,"frame_skip":4});
        if orin_id.is_some() && !preloaded && crate::jetson_pick::server_fetch(&selected) {
            self.require_parked_setup()?;
            request["fetch"] = json!(true);
        }
        let seq = self.send(3, &serde_json::to_vec(&request)?, deadline)?;
        let mut state: Value =
            serde_json::from_slice(&self.expect_setup(4, seq, deadline)?.payload)?;
        if state["state"] == "need_upload" {
            let orin_cache = if std::path::Path::new("/TICI").is_file() {
                std::path::PathBuf::from("/data/media/0/models/jetlink")
            } else {
                self.app.as_ref().ok_or(Error::Closed)?.cache.clone()
            };
            let cached = if let Some(entry) = &orin_id {
                self.require_parked_setup()?;
                self.upload_cached_orin(&orin_cache, &entry.sha, entry.size, &state)?
            } else {
                None
            };
            if let Some(reply) = cached {
                state = reply;
            } else if let Some(pick) = &ours {
                state = match self.upload_picked_model(pick, orin_id.is_some()) {
                    // A cable pulled mid-way is not the pick's fault.
                    Err(Error::Closed) => return Err(Error::Closed),
                    Err(error) => {
                        if let (None, Some(app)) = (&orin, &self.app) {
                            crate::app_pick::failed(&app.cache, pick);
                        }
                        return Err(error);
                    }
                    Ok(state) => state,
                };
            } else if let Some(entry) = &orin_id {
                state = self.upload_orin_entry(&orin_cache, entry)?;
            } else if !follows_app {
                state = self.prepare_legacy_model(&fallback)?;
            }
        }
        let deadline = Deadline::after(Duration::from_secs(900))?;
        loop {
            match state["state"].as_str() {
                Some("ready") => break,
                Some("failed" | "need_upload") => {
                    if let (None, Some(pick), Some(app)) = (&orin, &ours, &self.app) {
                        crate::app_pick::failed(&app.cache, pick);
                    }
                    return Err(Error::Contract("App engine unavailable"));
                }
                _ => {}
            }
            self.require_setup()?;
            let message = self.receive_setup(deadline)?;
            if message.header.kind == 14 {
                return Err(Error::Contract("App engine error"));
            }
            if message.header.kind == 4 {
                let candidate: Value = serde_json::from_slice(&message.payload)?;
                if candidate["sha256"].is_null() || candidate["sha256"] == selected {
                    state = candidate;
                }
            }
        }
        self.report("loading", "engine", None, Some(&state));
        let session = crate::session_contract::SessionContract::parse(
            state["spec"].clone(),
            self.transport.version(),
        )?;
        let session = if noo && v3 {
            session.with_orin_noo_v8(hello[capability].as_str().unwrap_or_default())?
        } else if noo {
            session.with_noo_v8()?
        } else {
            session
        };
        if self.transport.version() == wire::Version::V2
            && crate::jetson_pick::supports_v2(&session.spec)
            && session.spec.navigation()
            && orin.is_none()
        {
            return Err(Error::Contract(
                "v2 navigation requires an Orin model selection",
            ));
        }
        if session.spec.is_parallax() {
            if self.transport.version() == wire::Version::V2 {
                if !parallax_v2 {
                    return Err(Error::Contract("Jetson Parallax V4.2.14 unavailable"));
                }
                self.parallax_v2 = true;
                self.parallax_host = None;
            } else {
                self.parallax_v2 = false;
                self.parallax_host = Some(crate::parallax::HostPolicy::new()?);
            }
        } else {
            self.parallax_v2 = false;
            self.parallax_host = None;
        }
        if orin_id.is_some() && orin.is_none() && session.spec.navigation() {
            return Err(Error::Contract("unknown navigation model"));
        }
        if session.spec.sha256 != selected || bytes != 0 && session.spec.nbytes != bytes {
            return Err(Error::Contract("App engine identity/extent changed"));
        }
        if let Some(model) = &orin {
            // Sidecars may encode full Python slices with a third null step.
            if session.spec.input_shapes != model.spec.input_shapes
                || session.spec.output_shapes != model.spec.output_shapes
                || session.spec.checkpoint != model.spec.checkpoint
                || session.spec.output_slices.len() != model.spec.output_slices.len()
                || model
                    .spec
                    .output_slices
                    .keys()
                    .any(|k| session.spec.range(k).ok() != model.spec.range(k).ok())
            {
                return Err(Error::Contract("Orin N16 graph contract mismatch"));
            }
        }
        if selected == fallback.sha256 && session.spec != fallback {
            return Err(Error::Contract("source Cinque v2 model contract changed"));
        }
        if orin_id.is_some() || ours.is_some() {
            // Loaded now at our request; the hello still names the old one.
            hello["loaded"] = json!(selected);
        }
        if follows_app {
            crate::selection::check_loaded(&session.spec, &hello)?;
        }
        let app = self
            .app
            .as_ref()
            .ok_or(Error::Contract("App selection missing"))?;
        crate::selection::remember(&app.cache, &session.spec)?;
        let mut identity = Identity::new();
        for key in [
            "device_model",
            "android_api",
            "backend_requested",
            "app_version",
        ] {
            let value = &hello["telemetry"][key];
            let fallback = match key {
                "device_model" => &hello["device"],
                "backend_requested" => &hello["backend"],
                _ => &Value::Null,
            };
            let value = if value.is_null() { fallback } else { value };
            let text = if value.is_null() {
                String::new()
            } else if let Some(text) = value.as_str() {
                text.to_owned()
            } else {
                value.to_string()
            };
            identity.insert(key.into(), text.chars().take(200).collect());
        }
        identity.insert("artifact_sha256".into(), selected);
        identity.insert(
            "runtime_version".into(),
            hello["runtime_version"]
                .as_str()
                .unwrap_or_default()
                .chars()
                .take(200)
                .collect(),
        );
        let mut packed = vec![0.; session.packed_count()];
        let prime = session.noo_v8
            && openpilot_params::Params::for_runtime()
                .is_ok_and(|p| openpilot_ssikssik::catalog::parallax_requested(&p));
        self.session = Some(session);
        self.ready = true;
        let warped = vec![0; contract::WARPED_BYTES];
        self.report("loading", "warmup", None, Some(&state));
        for frame in 0..(if prime { 37 } else { 10 }) {
            if prime {
                crate::noo_v8::warmup_input(&mut packed, frame);
            }
            let reply = self.infer_inner(
                frame,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(3))?,
                !prime || frame == 0 || frame == 36,
            )?;
            if prime
                && frame == 36
                && reply[crate::parallax::PREFIX_FLOATS..]
                    .iter()
                    .any(|&x| x != 0.)
            {
                return Err(Error::Contract("NOO v8 warmup did not reset"));
            }
        }
        // Held until the device is parked; see idle_inner.
        self.app_request_pending = follows_app;
        if wifi_eligible {
            if let (Some(service), Some(app)) = (&self.wifi_service, &self.app) {
                self.wifi = Some(service.session(app.connected.clone()));
            }
        }
        if aux_offered {
            if let Some(hub) = &self.aux {
                hub.set_link(true, aux_compact);
                self.aux_live = true;
            }
        }
        self.last_frame = None;
        self.telemetry_at = 0;
        self.idle_at = crate::now_ns().saturating_add(if self.orin_peer {
            750_000_000
        } else {
            2_000_000_000
        });
        self.report("ready", "ready", None, None);
        if park_token != 0 {
            crate::park::complete(park_token);
        }
        Ok(identity)
    }
    fn connect_legacy(&mut self) -> Result<Identity, Error> {
        if self.dead {
            return Err(Error::Closed);
        }
        let mut nonce = [0; 4];
        File::open("/dev/urandom")?.read_exact(&mut nonce)?;
        let nonce: String = nonce.iter().map(|v| format!("{v:02x}")).collect();
        self.client_nonce = Some(nonce.clone());
        let deadline = Deadline::after(self.hello_timeout)?;
        self.hello_attempted
            .store(true, std::sync::atomic::Ordering::Release);
        let seq = self.send(
            1,
            &serde_json::to_vec(&json!({"client":{"name":"jetlinkd-rs","nonce":nonce}}))?,
            deadline,
        )?;
        let hello: Value = serde_json::from_slice(&self.expect(2, seq, deadline)?.payload)?;
        if hello["protocol"] != 2
            || hello["backend"] != "ort"
            || hello["runtime_version"] != "1.22.0"
            || hello["telemetry"]["artifact_sha256"] != contract::SHA256
            || hello["telemetry"]["source_sha256"] != contract::SHA256
        {
            return Err(Error::Contract("peer runtime/artifact"));
        }
        self.report("loading", "hello", Some(&hello), None);
        self.phase_enabled = hello["carrot_host"] == "jetson";
        self.hello_complete
            .store(true, std::sync::atomic::Ordering::Release);
        if let Some(check) = &self.hello_check {
            check(&hello)?;
        }
        let deadline = Deadline::after(Duration::from_secs(60))?;
        let seq = self.send(
            3,
            &serde_json::to_vec(
                &json!({"sha256":contract::SHA256,"nbytes":766354845,"frame_skip":4}),
            )?,
            deadline,
        )?;
        let mut state: Value = serde_json::from_slice(&self.expect(4, seq, deadline)?.payload)?;
        let deadline = Deadline::after(Duration::from_secs(300))?;
        loop {
            match state["state"].as_str() {
                Some("ready") => break,
                Some("failed" | "need_upload") => {
                    return Err(Error::Contract("peer engine unavailable"))
                }
                _ => {}
            }
            let message = self.transport.receive(deadline)?;
            match message.header.kind {
                4 => {
                    let candidate: Value = serde_json::from_slice(&message.payload)?;
                    if candidate["sha256"].is_null() || candidate["sha256"] == contract::SHA256 {
                        state = candidate;
                    }
                }
                14 => return Err(Error::Contract("peer engine error")),
                _ => {}
            }
        }
        self.report("ready", "ready", None, Some(&state));
        if state["spec"] != contract::contract()? {
            return Err(Error::Contract("peer model contract"));
        }
        self.ready = true;
        let mut identity = Identity::new();
        for key in [
            "device_model",
            "android_api",
            "backend_requested",
            "app_version",
            "artifact_sha256",
        ] {
            let value = &hello["telemetry"][key];
            let text = if value.is_null() {
                String::new()
            } else if let Some(text) = value.as_str() {
                text.to_owned()
            } else {
                value.to_string()
            };
            identity.insert(key.to_owned(), text.chars().take(200).collect());
        }
        identity.insert("runtime_version".to_owned(), "1.22.0".to_owned());
        Ok(identity)
    }
    fn infer_inner(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
    ) -> Result<Vec<f32>, Error> {
        if !self.ready || self.dead {
            return Err(Error::Closed);
        }
        deadline.remaining()?;
        if !reset && self.last_frame.is_some_and(|previous| frame <= previous) {
            return Err(Error::Contract("frame order"));
        }
        self.session_contract().check_input(warped, packed)?;
        // Split before any V2/V3 payload or NOO map processing. Wide pixels stay on comma.
        let (packed, wide) = packed.split_at(packed.len() - self.session_contract().wide_words());
        if reset {
            if let Some(host) = &mut self.parallax_host {
                host.reset();
            }
        }
        if self.sequence >= 0xffff_fffe {
            return Err(Error::Contract("sequence exhausted; reconnect"));
        }
        // Jetson TelemetrySampler keeps samples fresh for 1.0 s and only refreshes
        // asynchronously after a read; polling every 0.5 s stays safely inside maxAge.
        let want_state = self.app.is_some() && crate::now_ns() >= self.telemetry_at;
        if want_state {
            self.telemetry_at = crate::now_ns().saturating_add(500_000_000);
        }
        let v2_map = self.transport.version() == wire::Version::V2
            && self.session_contract().spec.navigation();
        let map = if self.ssikssik_n16 {
            (self.n16_image)()
        } else if v2_map {
            // The Jetson v2 codec expects the image on every inference.
            openpilot_mapsd::output::changed_image(&mut None, crate::now_ns())
        } else if self.session_contract().spec.navigation() {
            if reset {
                self.map_sent = None; // RESET_QUEUES clears the server's map
            }
            openpilot_mapsd::output::changed_image(&mut self.map_sent, crate::now_ns())
        } else {
            None
        };
        // A stateful graph's hidden_state never feeds back from the comma: ask
        // the server to leave it out (64 KB a frame) and zero-fill it below.
        let omitted = self.omitted_hidden();
        let orin_noo = self.session_contract().orin_noo_v8();
        let map_flags = if orin_noo {
            crate::noo_v8::V3_FLAG
        } else if self.ssikssik_n16 {
            route_map::flags(self.last_n16_map.as_deref(), map.as_deref(), reset)
        } else if map.is_some() {
            NAV_MAP_FLAG
        } else {
            0
        };
        let flags = u32::from(reset)
            | if self.transport.version() == wire::Version::V3 && omitted.is_none() {
                4
            } else {
                0
            }
            | if want_state { 2 } else { 0 }
            | map_flags;
        let map_sent = orin_noo || map_flags & (NAV_MAP_FLAG | route_map::SEND) != 0;
        let image = map.as_deref().filter(|_| map_sent).unwrap_or_default();
        let compact = self
            .session_contract()
            .noo_v8
            .then(|| crate::noo_v8::compact_map(packed))
            .transpose()?;
        let image = compact.as_deref().unwrap_or(image);
        // An unchanged V3 image stays on the peer. Negotiated N16 is
        // different: absence explicitly clears it, even without pixel bytes.
        let nonblank = if compact.is_some() || map_sent {
            route_map::nonblank(image)
        } else if self.ssikssik_n16 {
            map_flags == route_map::REUSE && self.last_map_valid
        } else {
            self.session_contract().spec.navigation() && self.last_map_valid
        };
        // V3 explicitly clears a stale route with a full zero map. V2 omits it.
        let image: &[u8] = if orin_noo && image.is_empty() {
            &[0; 65536]
        } else {
            image
        };
        let v3_controls = orin_noo
            .then(|| crate::noo_v8::v3_controls(packed))
            .transpose()?;
        let wire_packed_len = self.session_contract().wire_packed_count()?;
        let wire_packed = v3_controls
            .as_ref()
            .map_or(&packed[..wire_packed_len], |x| x.as_slice());
        // The v2 codec expects compact map pixels before the navigation vector.
        let (controls, navigation) = if v2_map && map_sent {
            wire_packed.split_at(12)
        } else {
            (wire_packed, &wire_packed[..0])
        };
        let size = 8 + warped.len() + std::mem::size_of_val(wire_packed) + image.len();
        let seq = self.frame_with(8, size, |bytes| {
            bytes.extend(frame.to_le_bytes());
            bytes.extend(flags.to_le_bytes());
            bytes.extend_from_slice(warped);
            for value in controls {
                bytes.extend(value.to_le_bytes());
            }
            bytes.extend_from_slice(image);
            for value in navigation {
                bytes.extend(value.to_le_bytes());
            }
        })?;
        let is_usb = self.transport.gadget();
        let send_started = is_usb.then(Instant::now);
        self.transport.send(&self.tx_frame, deadline)?;
        let send_elapsed = send_started.map(|start| start.elapsed());
        self.last_map_valid = nonblank;
        if self.ssikssik_n16 {
            self.last_n16_map = map;
        }
        let sent_at = Instant::now();
        if self.phase_enabled {
            self.phase.sent(self.source_sof);
        }
        if let Some(policy) = self.hud.as_ref().map(|hud| hud.policy) {
            if policy.navi {
                self.publish_hud(deadline)?;
                if policy.early_media && !map_sent {
                    self.early_media(sent_at, deadline)?;
                }
            }
        }
        let is_v3_parallax = self.session_contract().spec.is_parallax() && !self.parallax_v2;
        if is_v3_parallax {
            // The request is on the wire: use the Jetson's inference time.
            if let Some(host) = &mut self.parallax_host {
                host.prepare(&packed[12..crate::noo_v8::SPEED]);
            }
        }
        // This wait includes any remaining peer inference and may consume
        // interleaved messages before the matching reply arrives.
        let receive_started = is_usb.then(Instant::now);
        let response = self.expect(9, seq, deadline)?;
        let receive_elapsed = receive_started.map(|start| start.elapsed());
        let wire_output_count = if orin_noo {
            crate::parallax::FULL_OUTPUTS + crate::noo_v8::V3_LATERAL
        } else if self.parallax_v2 {
            crate::parallax::REPLY_FLOATS
        } else {
            self.session_contract().spec.output_count()?
        };
        let omitted_len = omitted.map_or(0, |[start, stop]| stop - start);
        let end = 20 + (wire_output_count - omitted_len) * 4;
        if response.payload.len() < 20 {
            return Err(Error::Contract("inference response is missing its header"));
        }
        // Report which check failed, as the source client does: one merged
        // message hid why a phone refused every real frame while driving.
        let (answered, status) = (
            wire::word(&response.payload, 0),
            wire::word(&response.payload, 4),
        );
        if status != 0 {
            if let Some(host) = &mut self.parallax_host {
                host.reset();
            }
            let name = match status {
                1 => "NOT_READY",
                2 => "BAD_SHAPE",
                3 => "INFER_FAILED",
                4 => "NOT_FINITE",
                _ => "unknown status",
            };
            return Err(Error::Peer(format!(
                "inference failed: {name} ({status}) for frame {answered}"
            )));
        }
        if answered != frame {
            return Err(Error::Peer(format!(
                "inference response frame {answered}, expected {frame}"
            )));
        }
        if response.payload.len() < end {
            return Err(Error::Peer(format!(
                "inference response is {} bytes, expected {end}",
                response.payload.len()
            )));
        }
        if let Ok(mut status) = self.status.lock() {
            status["timings"] = json!([
                wire::word(&response.payload, 8),
                wire::word(&response.payload, 12),
                wire::word(&response.payload, 16)
            ]);
        }
        if response.payload.len() > end {
            if !want_state {
                return Err(Error::Contract("unexpected inference telemetry"));
            }
            let state: Value = serde_json::from_slice(&response.payload[end..])?;
            if !state.is_object() {
                return Err(Error::Contract("inference telemetry object"));
            }
            self.observe_hud(&state);
            crate::selection::check_loaded(&self.session_contract().spec, &state)?;
            self.report("ready", "ready", None, Some(&state));
        }
        // Decode into the final model layout, including the omitted state span.
        let output = if is_v3_parallax {
            let row = rpc::decode_floats(&response.payload[20..end])?;
            let (raw_row, lateral) = row.split_at(crate::parallax::FULL_OUTPUTS);
            if let Err(err) = self.session_contract().check_full_output(raw_row) {
                if let Some(host) = &mut self.parallax_host {
                    host.reset();
                }
                return Err(err);
            }
            let host = self
                .parallax_host
                .as_mut()
                .ok_or(Error::Contract("Parallax host missing"))?;
            let mut reply = host.reply_wide(
                raw_row,
                &packed[12..crate::noo_v8::SPEED],
                &packed[8..10],
                wide,
            );
            if orin_noo {
                if let Err(err) = crate::noo_v8::merge_v3(&mut reply, lateral) {
                    host.reset();
                    return Err(err);
                }
            }
            // Written after the reply: modeld does not wait for a picture.
            self.reality_row = self.reality.is_some().then_some((frame, row));
            let output = reply.to_vec();
            self.session_contract().check_output(&output)?;
            output
        } else {
            let mut values = rpc::float_values(&response.payload[20..end])?;
            let mut output = Vec::with_capacity(wire_output_count);
            if let Some([start, stop]) = omitted {
                output.extend(values.by_ref().take(start));
                output.resize(stop, 0.);
            }
            output.extend(values);
            self.session_contract().check_output(&output)?;
            output
        };
        deadline.remaining()?;
        self.last_frame = Some(frame);
        self.last_usb_io = send_elapsed
            .zip(receive_elapsed)
            .map(|(send, receive)| [send, receive]);
        Ok(output)
    }

    /// Graceful Jetson power-off RPC (`provision.py:shutdown_jetson`, `client.py:shutdown`).
    /// Starts with a fresh HELLO so the peer resets sequence replay tracking, then sends
    /// `SHUTDOWN_REQ (17)` with `{"reason": reason}` and waits for `SHUTDOWN_RESP (18)`.
    pub fn shutdown_jetson(&mut self, reason: &str, timeout: Duration) -> Result<Value, Error> {
        let deadline = Deadline::after(timeout)?;
        let mut nonce = [0; 4];
        File::open("/dev/urandom")?.read_exact(&mut nonce)?;
        let nonce: String = nonce.iter().map(|v| format!("{v:02x}")).collect();
        let hello_seq = self.send(
            1,
            &serde_json::to_vec(&json!({"client":{"name":"jetlinkd-rs","nonce":nonce}}))?,
            deadline,
        )?;
        let _hello = self.expect(2, hello_seq, deadline)?;
        let shutdown_seq = self.send(
            SHUTDOWN_REQ,
            &serde_json::to_vec(&json!({"reason": reason}))?,
            deadline,
        )?;
        let reply = self.expect(SHUTDOWN_RESP, shutdown_seq, deadline)?;
        serde_json::from_slice(&reply.payload).map_err(Error::from)
    }
}

/// Send a one-shot graceful Jetson shutdown RPC over a fresh transport.
pub fn shutdown_over_transport<T: Transport>(
    transport: T,
    reason: &str,
    timeout: Duration,
) -> Result<Value, Error> {
    let mut client = Client::new(transport);
    let result = client.shutdown_jetson(reason, timeout);
    client.close();
    result
}
/// Where the vision features go when the Reality View is on.
fn reality_features() -> Option<openpilot_reality_view::memory::Features> {
    use openpilot_reality_view::memory::{folder, Features};
    if !openpilot_params::Params::for_runtime()
        .is_ok_and(|params| params.get_bool("RealityView").unwrap_or(false))
    {
        return None;
    }
    Features::open(&folder())
        .inspect_err(|error| eprintln!("jetlink: no Reality View: {error}"))
        .ok()
}

impl<T: Transport> Client<T> {
    /// The Reality View never stops the link: at an error it ends, not we.
    fn share_vision(&mut self) {
        let Some((frame, row)) = self.reality_row.take() else {
            return;
        };
        let Some(features) = &mut self.reality else {
            return;
        };
        if let Err(error) = features.write(&row, frame.into()) {
            eprintln!("jetlink: Reality View ends: {error}");
            self.reality = None;
        }
    }
}

impl<T: Transport> Backend for Client<T> {
    fn after_reply(&mut self) -> Result<(), Error> {
        self.share_vision();
        self.hud_after_reply()?;
        // modeld keeps the link busy onroad, so idle() rarely runs there: a
        // pick made in P is looked for here too, once a second.
        let now = crate::now_ns();
        if now >= self.pick_checked_at {
            self.pick_checked_at = now.saturating_add(1_000_000_000);
            if self.picked_in_park() {
                self.close();
                return Err(Error::Contract("model picked on the comma"));
            }
            if self.orin_switch_pending() {
                self.close();
                return Err(Error::Contract("Orin model changed while parked"));
            }
            if self.update_due_in_park() {
                self.close();
                return Err(Error::Contract("Jetson update due in Park"));
            }
            if self.jetpack_due() {
                self.close();
                return Err(Error::Contract("JetPack update requested"));
            }
        }
        self.pump_aux()
    }
    fn idle(&mut self) -> Result<(), Error> {
        Client::idle(self)
    }
    fn session_start(&mut self) -> Result<(), Error> {
        self.reality = reality_features();
        Client::session_start(self)
    }
    fn source_sof(&mut self, source_sof: u64) {
        self.set_source_sof(source_sof);
    }
    fn last_map_valid(&self) -> bool {
        self.last_map_valid
    }
    fn last_usb_io(&self) -> Option<[Duration; 2]> {
        self.last_usb_io
    }
    fn last_timings(&self) -> Option<[f64; 3]> {
        // The peer reports microseconds; the status file keeps them as sent.
        let status = self.status.lock().ok()?;
        let timings = status.get("timings")?.as_array()?;
        Some([
            timings.first()?.as_f64()? / 1000.0,
            timings.get(1)?.as_f64()? / 1000.0,
            timings.get(2)?.as_f64()? / 1000.0,
        ])
    }
    fn session_contract(&self) -> &crate::session_contract::SessionContract {
        self.session
            .as_ref()
            .unwrap_or_else(|| crate::session_contract::SessionContract::native_default())
    }
    fn connect(&mut self) -> Result<Identity, Error> {
        let result = self.connect_inner();
        if result.is_err() {
            self.close();
        }
        result
    }
    fn infer(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
    ) -> Result<Vec<f32>, Error> {
        self.last_usb_io = None;
        let result = self.infer_inner(frame, warped, packed, deadline, reset);
        if result.is_err() {
            self.close();
        }
        result
    }
    fn dead(&self) -> bool {
        self.dead
    }
    fn close(&mut self) {
        if let Some(host) = &mut self.parallax_host {
            host.reset();
        }
        self.wifi = None;
        if self.aux_live {
            self.aux_live = false;
            if let Some(hub) = &self.aux {
                hub.set_live(false);
            }
        }
        if !self.dead {
            self.dead = true;
            self.hud = None;
            self.transport.close();
        }
    }
}

fn read_server_version(path: &std::path::Path) -> Value {
    File::open(path)
        .ok()
        .and_then(|file| serde_json::from_reader::<_, Value>(file.take(65536)).ok())
        .filter(Value::is_object)
        .unwrap_or_else(|| json!({}))
}

fn write_server_version(path: &std::path::Path, record: &Value) -> std::io::Result<()> {
    use std::io::Write;
    let parent = path
        .parent()
        .ok_or_else(|| std::io::Error::other("server-version path has no parent"))?;
    std::fs::create_dir_all(parent)?;
    let mut tmp = tempfile::Builder::new()
        .prefix(".server-version-")
        .suffix(".tmp")
        .tempfile_in(parent)?;
    serde_json::to_writer(&mut tmp, record)
        .map_err(|error| std::io::Error::other(error.to_string()))?;
    tmp.flush()?;
    tmp.as_file().sync_all()?;
    tmp.persist(path).map_err(|error| error.error)?;
    Ok(())
}

fn observe_server_version_in(base_dir: &std::path::Path, value: Option<&Value>, trt11: bool) {
    let checked = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|duration| duration.as_secs())
        .unwrap_or(0);
    observe_server_version_at(base_dir, value, checked, trt11);
}

fn observe_server_version_at(
    base_dir: &std::path::Path,
    value: Option<&Value>,
    checked: u64,
    trt11: bool,
) {
    let path = base_dir.join("server-version.json");
    let old = read_server_version(&path);
    let version = value
        .and_then(Value::as_str)
        .filter(|version| known_server_version(version));
    let automatic = version.is_some_and(|version| {
        old.get("queued").and_then(Value::as_str) == Some(version)
            || (old.get("version").and_then(Value::as_str) == Some(version)
                && old.get("automatic") == Some(&Value::Bool(true)))
    });
    let mut record = json!({
        "version": version,
        "checked": checked,
        "automatic": automatic,
    });
    if trt11 {
        record["trt11"] = json!(true);
    }
    // The original service may still answer during systemd's installation window.
    if version.is_some()
        && old["version"] == record["version"]
        && old["queued"].as_str().is_some_and(known_server_version)
        && old["queued_at"]
            .as_u64()
            .is_some_and(|at| checked >= at && checked - at < 180)
    {
        record["queued"] = old["queued"].clone();
        record["queued_at"] = old["queued_at"].clone();
    }
    if let Err(error) = write_server_version(&path, &record) {
        eprintln!("jetlink: could not save the server version: {error}");
    }
}

fn valid_sha(value: &str) -> bool {
    value.len() == 64
        && value
            .bytes()
            .all(|v| v.is_ascii_digit() || (b'a'..=b'f').contains(&v))
}

pub(crate) fn supports_n16(hello: &Value) -> bool {
    hello
        .get("ssikssik_n16")
        .or_else(|| hello.get("ssik_n16"))
        .and_then(Value::as_u64)
        == Some(1)
}

#[cfg(test)]
pub(crate) fn parse_v3_health(telemetry: &Value) -> Option<serde_json::Map<String, Value>> {
    parse_v3_health_with(telemetry, false)
}

pub(crate) fn parse_v3_health_with(
    telemetry: &Value,
    exclude_ncm_subnet: bool,
) -> Option<serde_json::Map<String, Value>> {
    let object = telemetry.as_object()?;
    let mut health = serde_json::Map::new();
    for (key, low, high, nonzero) in [
        ("temp_c", -20.0_f64, 150.0_f64, true),
        ("gpu_load_pct", 0.0_f64, 100.0_f64, false),
        ("gpu_clock_mhz", 0.0_f64, 10000.0_f64, true),
        ("power_w", 0.0_f64, 500.0_f64, true),
        ("fan_rpm", 0.0_f64, 50000.0_f64, false),
    ] {
        if let Some(item) = object.get(key) {
            if let Some(number) = item.as_f64() {
                if number.is_finite()
                    && (low..=high).contains(&number)
                    && (!nonzero || number != 0.0)
                {
                    health.insert(key.into(), item.clone());
                }
            }
        }
    }
    if let Some(entries) = object.get("addresses").and_then(Value::as_array) {
        let mut addresses = Vec::new();
        for entry in entries.iter().take(4) {
            let Some(text) = entry.as_str().filter(|s| s.len() <= 15) else {
                continue;
            };
            let Ok(ip) = text.parse::<std::net::Ipv4Addr>() else {
                continue;
            };
            if ip.is_loopback()
                || ip.is_unspecified()
                || ip.is_link_local()
                || ip.is_multicast()
                || ip.is_broadcast()
                || ip.octets()[0] >= 240
                || (exclude_ncm_subnet && ip.octets()[..3] == [192, 168, 60])
            {
                continue;
            }
            if !addresses.iter().any(|existing: &Value| existing == text) {
                addresses.push(json!(text));
            }
        }
        health.insert("addresses".into(), Value::Array(addresses));
    }
    (!health.is_empty()).then_some(health)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    struct WireFixture {
        replies: VecDeque<Message>,
        sent: usize,
        closed: bool,
    }
    impl Transport for WireFixture {
        fn send(&mut self, _: &[u8], _: Deadline) -> Result<(), Error> {
            self.sent += 1;
            Ok(())
        }
        fn receive(&mut self, _: Deadline) -> Result<Message, Error> {
            self.replies.pop_front().ok_or(Error::Closed)
        }
        fn close(&mut self) {
            self.closed = true;
        }
    }
    fn reply(sequence: u32, frame: u32, status: u32, values: &[f32]) -> Message {
        let mut payload = Vec::new();
        for value in [frame, status, 0, 0, 0] {
            payload.extend(value.to_le_bytes());
        }
        for value in values {
            payload.extend(value.to_le_bytes());
        }
        Message {
            header: Header {
                kind: 9,
                sequence,
                flags: 0,
                length: u32::try_from(payload.len()).unwrap(),
                reserved: 0,
            },
            payload,
        }
    }
    fn client(replies: Vec<Message>) -> Client<WireFixture> {
        let mut client = Client::new(WireFixture {
            replies: replies.into(),
            sent: 0,
            closed: false,
        });
        client.ready = true;
        client
    }
    #[test]
    fn sequence_exhaustion_closes_before_sending() {
        // Given the final safe wire sequence has already been used.
        let mut client = client(vec![]);
        client.sequence = 0xffff_fffe;
        // When a new frame is requested, then no sequence can wrap and reuse an identity.
        assert!(client
            .infer(
                42,
                &vec![0; contract::WARPED_BYTES],
                &[0.0; 12],
                Deadline::after(Duration::from_millis(50)).unwrap(),
                false
            )
            .is_err());
        assert!(client.dead());
        assert_eq!(client.transport.sent, 0);
    }
    #[test]
    fn reset_explicitly_allows_frame_restart_and_stale_sequence_is_discarded() {
        // Given an earlier frame and an unrelated old reply ahead of this result.
        let values = vec![0.25; contract::OUTPUT_FLOATS];
        let mut client = client(vec![reply(99, 42, 0, &values), reply(1, 42, 0, &values)]);
        client.last_frame = Some(100);
        // When a reset is explicit, then only the new request's sequence can supply output.
        assert_eq!(
            client
                .infer(
                    42,
                    &vec![0; contract::WARPED_BYTES],
                    &[0.0; 12],
                    Deadline::after(Duration::from_millis(50)).unwrap(),
                    true
                )
                .unwrap(),
            values
        );
        assert_eq!(client.last_frame, Some(42));
        assert!(client.last_usb_io().is_some());

        // The successful frame must not supply timing for the next failed request.
        assert!(client
            .infer(
                43,
                &vec![0; contract::WARPED_BYTES],
                &[0.0; 12],
                Deadline::after(Duration::from_millis(50)).unwrap(),
                false
            )
            .is_err());
        assert!(client.last_usb_io().is_none());
    }
    #[test]
    fn nonfinite_input_is_rejected_before_usb_send() {
        // Given a nonfinite scalar that otherwise has valid dimensions.
        let mut client = client(vec![]);
        let mut packed = [0.0; 12];
        packed[9] = f32::NAN;
        // When inference crosses the wire boundary, then the session dies without transmitting it.
        assert!(client
            .infer(
                42,
                &vec![0; contract::WARPED_BYTES],
                &packed,
                Deadline::after(Duration::from_millis(50)).unwrap(),
                true
            )
            .is_err());
        assert!(client.dead());
        assert_eq!(client.transport.sent, 0);
    }
    #[test]
    fn invalid_outputs_close_without_advancing_last_frame() {
        for (frame, status, count, value) in [
            (41, 0, contract::OUTPUT_FLOATS, 0.0),
            (42, 4, contract::OUTPUT_FLOATS, 0.0),
            (42, 0, 10, 0.0),
            (42, 0, contract::OUTPUT_FLOATS, f32::INFINITY),
        ] {
            // Given a mismatched, failed, truncated, or nonfinite peer response.
            let mut client = client(vec![reply(1, frame, status, &vec![value; count])]);
            // When this frame completes, then none of those responses gains a valid frame identity.
            assert!(client
                .infer(
                    42,
                    &vec![0; contract::WARPED_BYTES],
                    &[0.0; 12],
                    Deadline::after(Duration::from_millis(50)).unwrap(),
                    true
                )
                .is_err());
            assert!(client.dead());
            assert_eq!(client.last_frame, None);
        }
    }
    struct AppWire {
        version: wire::Version,
        replies: VecDeque<Message>,
        sent: Vec<Vec<u8>>,
        closed: bool,
    }
    impl Transport for AppWire {
        fn version(&self) -> wire::Version {
            self.version
        }
        fn send(&mut self, bytes: &[u8], _: Deadline) -> Result<(), Error> {
            self.sent.push(bytes.to_vec());
            Ok(())
        }
        fn receive(&mut self, _: Deadline) -> Result<Message, Error> {
            self.replies.pop_front().ok_or(Error::Closed)
        }
        fn close(&mut self) {
            self.closed = true;
        }
    }
    #[test]
    fn v3_preserves_outputs_on_both_sides_of_the_omitted_state() -> Result<(), Error> {
        use crate::session_contract::SessionContract;

        let session = SessionContract::parse(contract::contract()?, wire::Version::V3)?;
        let [start, stop] = session.spec.range("hidden_state")?;
        let count = session.spec.output_count()?;
        let mut values = vec![0.; count - (stop - start)];
        values[start - 1] = -1.25;
        values[start] = 0.5;
        *values.last_mut().unwrap() = 3.25;
        let mut client = Client::new(AppWire {
            version: wire::Version::V3,
            replies: vec![reply(1, 42, 0, &values)].into(),
            sent: Vec::new(),
            closed: false,
        });
        client.session = Some(session);
        client.ready = true;
        let camera = vec![0; contract::WARPED_BYTES];
        let deadline = Deadline::after(Duration::from_secs(1))?;
        let output = client.infer(42, &camera, &[0.; 12], deadline, true)?;
        assert_eq!(output.len(), count);
        assert_eq!(output[..start], values[..start]);
        assert!(output[start..stop].iter().all(|&v| v == 0.));
        assert_eq!(output[stop..], values[start..]);
        let flags = wire::word(&client.transport.sent[0], wire::HEADER_SIZE + 4);
        assert_eq!(flags & 4, 0);
        Ok(())
    }
    fn json_reply(kind: u16, sequence: u32, value: Value) -> Message {
        let payload = serde_json::to_vec(&value).unwrap();
        Message {
            header: Header {
                kind,
                sequence,
                flags: 0,
                length: payload.len() as u32,
                reserved: 0,
            },
            payload,
        }
    }
    fn sc7_fixture(armed: &str) -> Client<AppWire> {
        let transport = AppWire {
            version: wire::Version::V3,
            replies: vec![
                json_reply(
                    2,
                    1,
                    json!({"ssikssik_update":format!("challenge {}", "a".repeat(64))}),
                ),
                json_reply(2, 2, json!({"ssikssik_update":format!("armed {armed}")})),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        let mut client = Client::app(transport, std::path::PathBuf::new());
        client.ready = true;
        client.orin_peer = true;
        client.client_nonce = Some("01020304".into());
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        client
    }
    #[test]
    fn sc7_usb_ack_is_challenge_bound_and_quiet() {
        let expected = "a".repeat(64);
        for nonce in [&expected, &"b".repeat(64)] {
            let mut client = sc7_fixture(nonce);
            let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
            let accepted = client
                .sc7_park(deadline, |challenge, _| {
                    assert_eq!(challenge, expected);
                    Ok(format!("proof {}", "3".repeat(64)))
                })
                .is_ok();
            assert_eq!(accepted, *nonce == expected);
            if accepted {
                client.idle().unwrap();
            }
            assert_eq!(client.transport.sent.len(), 2);
            for (frame, line) in client.transport.sent.iter().zip([
                "start ssikssik-sc7-v1".to_string(),
                format!("proof {}", "3".repeat(64)),
            ]) {
                let header =
                    Header::decode_version(frame[..32].try_into().unwrap(), wire::Version::V3)
                        .unwrap();
                assert_eq!(header.kind, 1);
                let msg: Value =
                    serde_json::from_slice(&frame[32..32 + header.length as usize]).unwrap();
                assert_eq!(
                    msg,
                    json!({"client":{"name":"provision","nonce":"01020304","ssikssik_update":line}})
                );
            }
            assert!(client.app.as_ref().unwrap().released);
            assert!(!client.transport.closed);
        }
    }
    #[test]
    fn sc7_denial_restores_owner_without_wifi() {
        let mut client = sc7_fixture(&"b".repeat(64));
        let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
        assert!(client
            .sc7_park(deadline, |_, _| Ok(format!("proof {}", "3".repeat(64))))
            .is_err());
        assert!(client.provisioning);
        assert!(client.wifi.is_none());
        client.transport.replies.push_back(json_reply(
            2,
            3,
            json!({"protocol":3,"backend":"trt","device":"Orin-sm87"}),
        ));
        client.idle_at = u64::MAX;
        client.idle().unwrap();
        assert!(!client.provisioning);
        assert_eq!(client.transport.sent.len(), 3);
        assert!(!client.transport.closed);
    }

    #[test]
    fn sc7_usb_only_parked_and_not_late() {
        for case in 0..6 {
            let mut client = sc7_fixture(&"a".repeat(64));
            let mut deadline = Deadline::after(Duration::from_secs(2)).unwrap();
            match case {
                0 => client.provisioning = true,
                1 => client.orin_peer = false,
                2 => client.ready = false,
                3 => client.transport.version = wire::Version::V2,
                4 => client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| false),
                _ => deadline = Deadline(0),
            }
            assert!(client.sc7_park(deadline, |_, _| panic!()).is_err());
            assert!(client.transport.sent.is_empty());
        }
    }
    #[test]
    fn sc7_usb_ignition_during_signing_blocks_proof() {
        use std::sync::{
            atomic::{AtomicBool, Ordering},
            Arc,
        };
        let mut client = sc7_fixture(&"a".repeat(64));
        let off = Arc::new(AtomicBool::new(true));
        let seen = off.clone();
        client.app.as_mut().unwrap().parked = Arc::new(move || seen.load(Ordering::Acquire));
        let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
        assert!(client
            .sc7_park(deadline, |_, _| {
                off.store(false, Ordering::Release);
                Ok(format!("proof {}", "3".repeat(64)))
            })
            .is_err());
        assert_eq!(client.transport.sent.len(), 1);
    }

    fn app_wire(spec: &Value, version: u16) -> AppWire {
        let hello = json!({"protocol":version,"backend":"ort","device":"coreml-Apple M4","runtime_version":"1.22.0","loaded":spec["sha256"],"telemetry":{"device_model":"Mac","android_api":"none","backend_requested":"coreml","app_version":"test"}});
        let mut transport = AppWire {
            version: wire::Version::V3,
            replies: vec![
                json_reply(2, 1, hello.clone()),
                json_reply(13, 2, json!({"loaded":spec["sha256"]})),
                json_reply(
                    4,
                    3,
                    json!({"state":"ready","sha256":spec["sha256"],"spec":spec}),
                ),
            ]
            .into(),
            sent: Vec::new(),
            closed: false,
        };
        let parsed =
            crate::model_spec::ModelSpec::parse(&serde_json::to_vec(spec).unwrap()).unwrap();
        for frame in 0..10 {
            transport.replies.push_back(reply(
                4 + frame,
                frame,
                0,
                &vec![0.; parsed.output_count().unwrap()],
            ));
        }
        transport.replies.push_back(json_reply(2, 14, hello));
        transport
    }
    #[test]
    fn active_v3_app_contract_controls_real_wire_and_owned_ipc() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let count = crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes())
            .unwrap()
            .output_count()
            .unwrap();
        let mut transport = app_wire(&spec, 3);
        let mut output = reply(15, 7, 0, &vec![0.; count]);
        output
            .payload
            .extend(serde_json::to_vec(&json!({"loaded":spec["sha256"]})).unwrap());
        output.header.length = output.payload.len() as u32;
        transport.replies.push_back(output);
        let mut client = Client::app(transport, cache.path().to_owned());
        let identity = client.connect().unwrap();
        client.release_app_request().unwrap();
        assert_eq!(identity["artifact_sha256"], spec["sha256"]);
        assert_eq!(client.session_contract().packed_count(), 12);
        let hellos: Vec<Value> = client
            .transport
            .sent
            .iter()
            .filter_map(|bytes| {
                let header =
                    Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V3)
                        .unwrap();
                if header.kind == 1 {
                    Some(serde_json::from_slice(&bytes[32..32 + header.length as usize]).unwrap())
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(hellos.len(), 2);
        assert_eq!(hellos[0]["client"]["nonce"], hellos[1]["client"]["nonce"]);
        let camera = vec![0xab; contract::WARPED_BYTES];
        let mut packed = [0.; 12];
        packed[3] = 1.;
        packed[11] = -0.25;
        let deadline = Deadline::after(Duration::from_millis(50)).unwrap();
        let output = client.infer(7, &camera, &packed, deadline, true).unwrap();
        assert_eq!(output.len(), count);
        let bytes = &client.transport.sent[14];
        let header =
            Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V3).unwrap();
        assert_eq!(header.kind, 8);
        assert_eq!(wire::word(bytes, 36), 7);
        assert_eq!(header.length as usize, 8 + contract::WARPED_BYTES + 12 * 4);
        let start = wire::HEADER_SIZE + 8;
        let end = start + camera.len();
        assert_eq!(&bytes[start..end], camera.as_slice());
        for (i, value) in packed.iter().enumerate() {
            assert_eq!(wire::word(bytes, end + i * 4), value.to_bits());
        }
        assert_eq!(
            crate::selection::approved(cache.path())
                .unwrap()
                .unwrap()
                .sha256,
            identity["artifact_sha256"]
        );
    }
    #[test]
    fn dynamic_app_session_crosses_real_owner_proxy_socket() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let parsed =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap();
        let mut transport = app_wire(&spec, 3);
        transport.replies.pop_back();
        transport
            .replies
            .push_back(reply(14, 9, 0, &vec![0.; parsed.output_count().unwrap()]));
        let client = Client::app(transport, cache.path().to_owned());
        let directory = tempfile::tempdir().unwrap();
        let path = directory.path().join("owner.sock");
        let mut server = crate::owner::Server::spawn(client, &path).unwrap();
        let until = std::time::Instant::now() + Duration::from_secs(2);
        while !server.ready.load(std::sync::atomic::Ordering::Acquire) {
            assert!(
                std::time::Instant::now() < until,
                "{}",
                server.error.lock().unwrap()
            );
            std::thread::sleep(Duration::from_millis(1));
        }
        let mut proxy = crate::rpc::ProxyClient::connect(&path).unwrap();
        assert_eq!(proxy.session.spec, parsed);
        assert_eq!(proxy.session.version, wire::Version::V3);
        assert_eq!(
            proxy
                .infer(
                    9,
                    &vec![0; contract::WARPED_BYTES],
                    &[0.; 12],
                    Deadline::after(Duration::from_millis(50)).unwrap(),
                    true
                )
                .unwrap()
                .len(),
            parsed.output_count().unwrap()
        );
        proxy.close();
        server.stop(Duration::from_secs(2)).unwrap();
    }
    #[test]
    fn idle_state_updates_fresh_health_and_closes_on_app_unload() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut transport = app_wire(&spec, 3);
        transport.replies.push_back(json_reply(13, 15, json!({"loaded":spec["sha256"],"carrot_health":{"age_s":0.,"severity":"ok","temp_c":42.,"addresses":[{"address":"192.168.60.2"}]}})));
        transport
            .replies
            .push_back(json_reply(13, 16, json!({"loaded":null})));
        let mut client = Client::app(transport, cache.path().to_owned());
        client.connect().unwrap();
        client.release_app_request().unwrap();
        client.idle_at = 0;
        client.idle().unwrap();
        let snapshot = client.status.lock().unwrap().clone();
        assert_eq!(snapshot["telemetry"]["carrot_health"]["temp_c"], 42.);
        assert_eq!(snapshot["peer"]["device"], "coreml-Apple M4");
        assert!(snapshot["telemetry_updated"].as_f64().unwrap() > 0.);
        client.idle_at = 0;
        assert!(client.idle().is_err());
        assert!(client.transport.closed);
    }
    #[test]
    fn physical_hello_rejection_closes_before_engine_or_approval() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut client = Client::app(app_wire(&spec, 3), cache.path().to_owned());
        client.set_hello_check(|_| Err(Error::Contract("unsupported physical cable")));
        assert!(client.connect().is_err());
        assert!(client.transport.closed);
        assert_eq!(client.transport.sent.len(), 1);
        assert!(client
            .hello_complete
            .load(std::sync::atomic::Ordering::Acquire));
        assert!(crate::selection::approved(cache.path()).unwrap().is_none());
    }
    #[test]
    fn v3_hello_mismatch_closes_before_protocol_can_change() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut client = Client::app(app_wire(&spec, 2), cache.path().to_owned());
        assert!(client.connect().is_err());
        assert!(client.transport.closed);
        assert!(!client
            .hello_complete
            .load(std::sync::atomic::Ordering::Acquire));
    }
    #[test]
    fn app_current_pick_is_checked_before_engine_and_known_model_keeps_exact_contract() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut transport = app_wire(&spec, 3);
        transport.replies[1] = json_reply(13, 2, json!({"loaded":"b".repeat(64)}));
        let mut client = Client::app(transport, cache.path().to_owned());
        assert!(client.connect().is_err());
        assert_eq!(client.transport.sent.len(), 2);
        assert!(crate::selection::approved(cache.path()).unwrap().is_none());
        let mut changed = spec;
        changed["checkpoint"] = json!("different-checkpoint");
        let mut transport = app_wire(
            &serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap(),
            3,
        );
        transport.replies[2] = json_reply(
            4,
            3,
            json!({"state":"ready","sha256":changed["sha256"],"spec":changed}),
        );
        let mut client = Client::app(transport, cache.path().to_owned());
        assert!(client.connect().is_err());
        assert_eq!(client.transport.sent.len(), 3);
        assert!(crate::selection::approved(cache.path()).unwrap().is_none());
    }
    #[test]
    fn orin_catalog_requests_exact_sha_and_bytes_without_upload_or_live_swap() {
        let cache = tempfile::tempdir().unwrap();
        for &(sha, _, bytes) in openpilot_ssikssik::MODELS.iter() {
            crate::jetson_pick::save(cache.path(), sha).unwrap();
            for parked in [false, true] {
                let hello = json!({"protocol":3,"backend":"trt","device":"NVIDIA Orin","carrot_wifi_v1":true,"carrot_host":"jetson","ssikssik_n16":1,"loaded":null});
                let wire = AppWire {
                    version: wire::Version::V3,
                    replies: [json_reply(2, 1, hello)].into(),
                    sent: vec![],
                    closed: false,
                };
                let mut client = Client::app(wire, cache.path().to_owned());
                client.app.as_mut().unwrap().parked = std::sync::Arc::new(move || parked);
                assert!(client.connect().is_err()); // Fixture deliberately ends before READY.
                assert_eq!(client.transport.sent.len(), if parked { 2 } else { 1 });
                if parked {
                    let packet = &client.transport.sent[1];
                    let h =
                        Header::decode_version(packet[..32].try_into().unwrap(), wire::Version::V3)
                            .unwrap();
                    let request: Value =
                        serde_json::from_slice(&packet[32..32 + h.length as usize]).unwrap();
                    assert_eq!(request["sha256"], sha);
                    assert_eq!(request["nbytes"], bytes);
                    assert_eq!(
                        request["fetch"] == true,
                        crate::jetson_pick::server_fetch(sha)
                    );
                }
            }
        }
    }

    #[test]
    fn orin_override_requests_the_verified_model_only_while_parked() {
        for parked in [true, false] {
            let cache = tempfile::tempdir().unwrap();
            crate::jetson_pick::save(cache.path(), "n16-kr-v8").unwrap();
            let hello = json!({"protocol":3,"backend":"trt","device":"NVIDIA Orin",
                "carrot_host":"jetson","ssikssik_n16":1,"loaded":null});
            let wire = AppWire {
                version: wire::Version::V3,
                replies: [json_reply(2, 1, hello)].into(),
                sent: vec![],
                closed: false,
            };
            let mut client = Client::app(wire, cache.path().to_owned());
            client.app.as_mut().unwrap().parked = std::sync::Arc::new(move || parked);
            assert!(client.connect().is_err()); // Fixture ends before the engine responds.
            assert_eq!(client.transport.sent.len(), if parked { 2 } else { 1 });
            if parked {
                let packet = &client.transport.sent[1];
                let h = Header::decode_version(packet[..32].try_into().unwrap(), wire::Version::V3)
                    .unwrap();
                let request: Value =
                    serde_json::from_slice(&packet[32..32 + h.length as usize]).unwrap();
                assert_eq!(request["sha256"], crate::jetson_pick::KR_V8_SHA);
                assert_eq!(request["nbytes"], 814591107);
            }
        }
    }
    #[test]
    fn wifi_offer_uses_only_an_idle_usb_owner_and_restores_the_model_identity() {
        use crate::wifi::{Action, Request, Service, Stage};
        use base64::{engine::general_purpose::STANDARD, Engine};
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        for key in [openpilot_ssikssik::USB, "IsOffroad"] {
            params.put_bool(key, true).unwrap();
        }
        params.put_bool("IsOnroad", false).unwrap();
        let service = Service::bind(&root.path().join("control.sock"), params).unwrap();
        let request = |action, peer| service.test_request(Request { action, peer }).unwrap();
        let cache = root.path().join("models");
        crate::jetson_pick::save(&cache, "n16-kr-t6w5").unwrap();
        let spec = crate::jetson_pick::resolve(&cache).unwrap().unwrap().spec;
        let hello = json!({"protocol":3,"backend":"trt","device":"Orin-sm87",
            "ssikssik_n16":1,"loaded":spec.sha256,"carrot_wifi_v1":true});
        let mut wire = AppWire {
            version: wire::Version::V3,
            replies: [
                json_reply(2, 1, hello.clone()),
                json_reply(4, 2, json!({"state":"ready","spec":spec})),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        for frame in 0..10 {
            wire.replies
                .push_back(reply(3 + frame, frame, 0, &vec![0.; 2213]));
        }
        let mut client = Client::app(wire, cache);
        client.wifi_service = Some(service.clone());
        client.n16_image = || Some(vec![7; 65536]);
        client.connect().unwrap();
        client.idle().unwrap();
        assert_eq!(client.transport.sent.len(), 12);
        assert_eq!(request(Action::View, None).state, Stage::Off);
        let mut offered = hello.clone();
        offered["ssikssik_wifi"] = json!(1);
        offered["ssikssik_update_v1"] = json!("0.10.4-ssikssik-0.6");
        offered["ssikssik_wifi_result"] = json!({"key":STANDARD.encode([8;32]),"challenge":"bf".repeat(16),"extra":"NO_PUBLIC_COPY"});
        client
            .transport
            .replies
            .push_back(json_reply(2, 13, offered));
        client.transport.replies.push_back(json_reply(2, 14, hello));
        // session_start() must re-request the engine because HELLO_REQ cleared server request.
        client
            .transport
            .replies
            .push_back(json_reply(13, 15, json!({"loaded": spec.sha256})));
        client.transport.replies.push_back(json_reply(
            4,
            16,
            json!({"state": "ready", "sha256": spec.sha256, "spec": spec}),
        ));
        request(Action::Find, None);
        client.idle().unwrap();
        let candidate = request(Action::View, None);
        assert_eq!(candidate.state, Stage::Confirm);
        let packet = |i: usize| {
            let bytes = &client.transport.sent[i];
            let header =
                Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V3).unwrap();
            serde_json::from_slice::<Value>(&bytes[32..32 + header.length as usize]).unwrap()
                ["client"]
                .clone()
        };
        assert_eq!(packet(12)["name"], "provision");
        assert_eq!(packet(12)["ssikssik_wifi"], "offer");
        assert_eq!(packet(13)["name"], "jetlinkd-rs");
        assert_eq!(packet(13)["ssikssik_host_ip"], 1);
        assert_eq!(packet(12)["nonce"], packet(13)["nonce"]);
        assert!(packet(13).get("ssikssik_wifi").is_none());
        assert!(!client
            .status
            .lock()
            .unwrap()
            .to_string()
            .contains("NO_PUBLIC_COPY"));
        assert_eq!(
            request(Action::Trust, candidate.peer.clone()).state,
            Stage::Paired
        );
        client.idle().unwrap();
        assert_eq!(client.transport.sent.len(), 14);
        request(Action::Sync, candidate.peer);
        client.session_start().unwrap();
        assert_eq!(request(Action::View, None).state, Stage::Disconnected);
        // STATE_REQ (15) + ENGINE_REQ (16) restored the engine request on the server.
        assert_eq!(client.transport.sent.len(), 16);
        assert!(!client.app_request_pending);
        client.idle().unwrap();
        assert_eq!(client.transport.sent.len(), 16);
    }

    fn t6w5_client(cache: &tempfile::TempDir, last_frame: u32) -> Client<AppWire> {
        crate::jetson_pick::save(cache.path(), "n16-kr-t6w5").unwrap();
        let spec = crate::jetson_pick::resolve(cache.path())
            .unwrap()
            .unwrap()
            .spec;
        let hello = json!({"protocol":3,"backend":"trt","device":"Orin-sm87",
                           "ssikssik_n16":1,"loaded":spec.sha256});
        let mut wire = AppWire {
            version: wire::Version::V3,
            replies: [
                json_reply(2, 1, hello),
                json_reply(4, 2, json!({"state":"ready","spec":spec})),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        let mut output = vec![0.; 2213];
        output[2212] = 7.;
        for frame in 0..=last_frame {
            wire.replies.push_back(reply(3 + frame, frame, 0, &output));
        }
        Client::app(wire, cache.path().to_owned())
    }

    #[test]
    fn t6w5_map_status_follows_the_answer_over_the_owner_socket() {
        use crate::rpc::{self, ProxyClient};
        use std::os::unix::net::UnixStream;
        use std::sync::atomic::{AtomicU8, Ordering};
        static PIXEL: AtomicU8 = AtomicU8::new(1);
        let cache = tempfile::tempdir().unwrap();
        let mut client = t6w5_client(&cache, 16);
        client.n16_image = || match PIXEL.load(Ordering::Acquire) {
            255 => None,
            pixel => Some(vec![pixel; 65536]),
        };
        let path = cache.path().join("owner.sock");
        let mut server = crate::owner::Server::spawn(client, &path).unwrap();
        let until = Instant::now() + Duration::from_secs(3);
        while !server.ready.load(Ordering::Acquire) {
            assert!(Instant::now() < until, "{}", server.error.lock().unwrap());
            std::thread::sleep(Duration::from_millis(1));
        }
        let warped = vec![0; contract::WARPED_BYTES];
        let deadline =
            || Deadline::after(Duration::from_nanos(crate::runtime::FRAME_BUDGET_NS)).unwrap();

        // An older modeld does not opt in. Its response must remain byte
        // compatible even though this frame used a nonblank N16 image.
        let mut legacy = UnixStream::connect(&path).unwrap();
        rpc::send_packet(&mut legacy, b"H", deadline()).unwrap();
        let reply = rpc::recv_packet(&mut legacy, deadline()).unwrap();
        assert_eq!(reply[0], b'J');
        let hello: rpc::Hello = serde_json::from_slice(&reply[1..]).unwrap();
        assert!(hello.map_status_v1);
        let request =
            rpc::encode_request(server.generation, 10, deadline(), true, &warped, &[0.; 59]);
        rpc::send_packet(&mut legacy, &request, deadline()).unwrap();
        let answer = rpc::recv_packet(&mut legacy, deadline()).unwrap();
        assert_eq!(answer[0], b'R');
        assert_eq!(answer.len(), 21 + 18597 * 4);
        drop(legacy);

        let mut proxy = ProxyClient::connect(&path).unwrap();
        assert_eq!(proxy.navigation_map(), Some(false));
        // Reuse of a blank image, an explicit clear, then a new route.
        for (frame, pixel, expected) in [
            (11, 1, true),
            (12, 1, true),
            (13, 0, false),
            (14, 0, false),
            (15, 255, false),
            (16, 3, true),
        ] {
            PIXEL.store(pixel, Ordering::Release);
            let out = proxy
                .infer(frame, &warped, &[0.; 59], deadline(), frame == 11)
                .unwrap();
            assert_eq!(out[18596], 7.);
            assert_eq!(proxy.navigation_map(), Some(expected), "frame {frame}");
        }
        proxy.close();
        server.stop(Duration::from_secs(2)).unwrap();
    }

    #[test]
    fn t6w5_v3_negotiates_map_and_restores_aux_after_hidden_state() {
        let cache = tempfile::tempdir().unwrap();
        let mut client = t6w5_client(&cache, 11);
        let spec = crate::jetson_pick::resolve(cache.path())
            .unwrap()
            .unwrap()
            .spec;
        client.n16_image = || Some(vec![7; 65536]);
        client.connect().unwrap();
        let packet = &client.transport.sent[0];
        let header =
            Header::decode_version(packet[..32].try_into().unwrap(), wire::Version::V3).unwrap();
        let sent: Value = serde_json::from_slice(&packet[32..32 + header.length as usize]).unwrap();
        assert_eq!(sent["client"]["ssikssik_n16"], 1);
        let first = &client.transport.sent[2][32..];
        assert_eq!(wire::word(first, 4) & 56, 16);
        let map_offset = 8 + contract::WARPED_BYTES + 59 * 4;
        let payload_len = |packet: &[u8]| {
            Header::decode_version(packet[..32].try_into().unwrap(), wire::Version::V3)
                .unwrap()
                .length as usize
        };
        assert_eq!(payload_len(&client.transport.sent[2]), map_offset + 65536);
        assert_eq!(&first[map_offset..map_offset + 65536], &[7; 65536]);
        let values = client
            .infer_inner(
                10,
                &vec![0; contract::WARPED_BYTES],
                &[0.; 59],
                Deadline::after(Duration::from_secs(1)).unwrap(),
                false,
            )
            .unwrap();
        assert_eq!(values.len(), 18597);
        assert_eq!(values[18596], 7.);
        crate::adapter::Adapter::for_spec(&spec)
            .unwrap()
            .parse(&values, Deadline::after(Duration::from_secs(1)).unwrap())
            .unwrap();
        let last = &client.transport.sent.last().unwrap()[32..];
        assert_eq!(wire::word(last, 4) & 56, 32);
        assert!(client.last_map_valid());
        assert_eq!(
            payload_len(client.transport.sent.last().unwrap()),
            map_offset
        );
        client.n16_image = || None;
        client
            .infer_inner(
                11,
                &vec![0; contract::WARPED_BYTES],
                &[0.; 59],
                Deadline::after(Duration::from_secs(1)).unwrap(),
                false,
            )
            .unwrap();
        let cleared = &client.transport.sent.last().unwrap()[32..];
        assert_eq!(wire::word(cleared, 4) & 56, 0);
        assert_eq!(
            payload_len(client.transport.sent.last().unwrap()),
            map_offset
        );
        assert!(client.last_n16_map.is_none());
        assert!(!client.last_map_valid());
    }

    #[test]
    fn orin_v2_ready_sends_compact_map_before_navigation() {
        for key in ["n16-kr-v8", "n16-kr-t6w5"] {
            check_orin_v2_map(key);
        }
    }

    fn check_orin_v2_map(key: &str) {
        let cache = tempfile::tempdir().unwrap();
        crate::jetson_pick::save(cache.path(), key).unwrap();
        let spec = crate::jetson_pick::resolve(cache.path())
            .unwrap()
            .unwrap()
            .spec;
        let sha = &spec.sha256;
        let hello = json!({
            "protocol": 2, "backend": "trt", "device": "NVIDIA Orin",
            "carrot_host": "jetson", "loaded": sha, "stateful_v2": true,
            "carrot_nav_u8_v1": true,
        });
        let output = vec![0.; spec.output_count().unwrap()];
        let mut wire = AppWire {
            version: wire::Version::V2,
            replies: [
                json_reply(2, 1, hello),
                json_reply(4, 2, json!({"state":"ready","sha256":sha,"spec":spec})),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        for frame in 0..=10 {
            wire.replies.push_back(reply(3 + frame, frame, 0, &output));
        }
        let mut client = Client::app(wire, cache.path().to_owned());
        client.connect().unwrap();
        let mut packed = vec![0.0_f32; client.session_contract().packed_count()];
        packed[11] = 2.0;
        packed[12] = 3.0;
        client
            .infer(
                10,
                &vec![0; contract::WARPED_BYTES],
                &packed,
                Deadline::after(Duration::from_secs(1)).unwrap(),
                true,
            )
            .unwrap();
        let packet = client.transport.sent.last().unwrap();
        let header =
            Header::decode_version(packet[..32].try_into().unwrap(), wire::Version::V2).unwrap();
        let payload = &packet[32..32 + header.length as usize];
        assert_eq!(wire::word(payload, 4) & NAV_MAP_FLAG, NAV_MAP_FLAG);
        let controls = 8 + contract::WARPED_BYTES;
        let image = controls + 12 * 4;
        let navigation = image + openpilot_mapsd::output::MAP_BYTES;
        assert_eq!(payload.len(), navigation + 47 * 4);
        assert_eq!(&payload[image - 4..image], &2.0_f32.to_le_bytes());
        assert_eq!(&payload[navigation..navigation + 4], &3.0_f32.to_le_bytes());
    }
    #[test]
    fn comma_pick_that_wins_is_requested_downloaded_and_uploaded() {
        let cache = tempfile::tempdir().unwrap();
        let data = b"carrot-n16-onnx-fixture";
        let mut spec =
            crate::model_spec::ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        {
            use sha2::Digest;
            spec.sha256 = format!("{:x}", sha2::Sha256::digest(data));
        }
        spec.nbytes = data.len() as u64;
        // A verified copy is cached already, so no network is touched.
        std::fs::write(cache.path().join(format!("{}.onnx", spec.sha256)), data).unwrap();
        let pick = crate::app_pick::AppPick {
            model: "n16".into(),
            name: "N16 Nav".into(),
            url: "https://invalid.example/big_driving_supercombo.onnx".into(),
            at: 1_700_000_000.,
            spec: spec.clone(),
        };
        crate::app_pick::write(cache.path(), &pick).unwrap();
        let legacy: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        // The App runs Cinque v2 and answers with our pick as the newer one.
        let hello = json!({"protocol":3,"backend":"ort","device":"coreml-Apple M4","runtime_version":"1.22.0","loaded":legacy["sha256"],"pick":{"sha256":spec.sha256,"by":"comma"},"telemetry":{"device_model":"Mac","android_api":"none","backend_requested":"coreml","app_version":"test"}});
        let wire_spec = serde_json::to_value(&spec).unwrap();
        let mut replies: VecDeque<Message> = vec![
            json_reply(2, 1, hello),
            json_reply(4, 2, json!({"state":"need_upload","sha256":spec.sha256})),
            json_reply(
                4,
                3,
                json!({"state":"need_upload","sha256":spec.sha256,"chunk":8}),
            ),
            // chunks go out as 4, 5, 6 with no answer; UPLOAD_DONE is 7
            json_reply(
                4,
                7,
                json!({"state":"ready","sha256":spec.sha256,"spec":wire_spec}),
            ),
        ]
        .into();
        let mut count = spec.output_count().unwrap();
        if spec.stateful() {
            let [start, end] = spec.range("hidden_state").unwrap();
            count -= end - start;
        }
        for frame in 0..10 {
            replies.push_back(reply(8 + frame, frame, 0, &vec![0.; count]));
        }
        let mut client = Client::app(
            AppWire {
                version: wire::Version::V3,
                replies,
                sent: Vec::new(),
                closed: false,
            },
            cache.path().to_owned(),
        );
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        let identity = client.connect().unwrap();
        assert_eq!(identity["artifact_sha256"], spec.sha256);
        let sent: Vec<(Header, Vec<u8>)> = client
            .transport
            .sent
            .iter()
            .map(|bytes| {
                let header =
                    Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V3)
                        .unwrap();
                let length = header.length as usize;
                (header, bytes[32..32 + length].to_vec())
            })
            .collect();
        let first: Value = serde_json::from_slice(&sent[0].1).unwrap();
        assert_eq!(first["client"]["pick"]["ref"], "n16");
        assert_eq!(first["client"]["pick"]["sha256"], spec.sha256);
        let request: Value = serde_json::from_slice(&sent[1].1).unwrap();
        assert_eq!(sent[1].0.kind, 3);
        assert_eq!(request["sha256"], spec.sha256);
        assert_eq!(request["nbytes"], spec.nbytes);
        let uploaded: Vec<u8> = sent
            .iter()
            .filter(|(header, _)| header.kind == 5)
            .flat_map(|(_, payload)| payload[8..].to_vec())
            .collect();
        assert_eq!(uploaded, data);
        // The App keeps its own copy now.
        assert!(!cache.path().join(format!("{}.onnx", spec.sha256)).exists());
        assert_eq!(
            crate::selection::approved(cache.path())
                .unwrap()
                .unwrap()
                .sha256,
            spec.sha256
        );
    }
    #[test]
    fn app_request_release_checks_fresh_loaded_identity() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let parsed =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap();
        crate::selection::remember(cache.path(), &parsed).unwrap();
        let mut transport = app_wire(&spec, 3);
        transport
            .replies
            .push_back(json_reply(13, 15, json!({"loaded":spec["sha256"]})));
        let mut client = Client::app(transport, cache.path().to_owned());
        client.connect().unwrap();
        client.release_app_request().unwrap();
        assert!(!client.app_request_pending);
        assert_eq!(client.transport.sent.len(), 14);
        client.idle().unwrap();
        assert_eq!(client.transport.sent.len(), 14);
        client.idle_at = 0;
        client.idle().unwrap();
        assert!(!client.app_request_pending);
        assert_eq!(client.transport.sent.len(), 15);
        let mut transport = app_wire(&spec, 3);
        transport.replies.pop_back();
        transport.replies.push_back(json_reply(
            2,
            14,
            json!({"protocol":3,"loaded":"b".repeat(64)}),
        ));
        let mut client = Client::app(transport, cache.path().to_owned());
        client.connect().unwrap();
        assert!(client.app_request_pending);
        // Parked: giving the request back finds another model loaded and closes.
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        client.idle_at = 0;
        assert!(client.idle().is_err());
        assert!(client.dead());
        assert_eq!(
            crate::selection::approved(cache.path()).unwrap().unwrap(),
            parsed
        );
    }
    #[test]
    fn engine_request_is_kept_while_driving_and_made_again_after_parking() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut transport = app_wire(&spec, 3);
        let release = transport.replies.pop_back().unwrap();
        // Driving idle: only the state poll (sequence 14).
        transport
            .replies
            .push_back(json_reply(13, 14, json!({"loaded":spec["sha256"]})));
        // Parked idle: release HELLO (15), then the state poll (16).
        transport.replies.push_back(json_reply(
            2,
            15,
            serde_json::from_slice(&release.payload).unwrap(),
        ));
        transport
            .replies
            .push_back(json_reply(13, 16, json!({"loaded":spec["sha256"]})));
        // Next modeld session: state poll (17) and the engine request (18).
        transport
            .replies
            .push_back(json_reply(13, 17, json!({"loaded":spec["sha256"]})));
        transport.replies.push_back(json_reply(
            4,
            18,
            json!({"state":"ready","sha256":spec["sha256"],"spec":spec}),
        ));
        let mut client = Client::app(transport, cache.path().to_owned());
        client.connect().unwrap();
        assert!(client.app_request_pending);
        let connected = client.transport.sent.len();

        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| false);
        client.idle_at = 0;
        client.idle().unwrap();
        assert!(client.app_request_pending);
        assert_eq!(client.transport.sent.len(), connected + 1);
        client.session_start().unwrap();
        assert_eq!(client.transport.sent.len(), connected + 1);

        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        client.idle_at = 0;
        client.idle().unwrap();
        assert!(!client.app_request_pending);
        assert_eq!(client.transport.sent.len(), connected + 3);

        client.session_start().unwrap();
        assert!(client.app_request_pending);
        assert_eq!(client.transport.sent.len(), connected + 5);
        client.session_start().unwrap();
        assert_eq!(client.transport.sent.len(), connected + 5);
    }
    #[test]
    fn android_first_connection_waits_for_app_selection_and_engine_preparation() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut wire = app_wire(&spec, 3);
        for reply in wire.replies.iter_mut().skip(2) {
            reply.header.sequence += 1;
        }
        let mut hello: Value = serde_json::from_slice(&wire.replies[0].payload).unwrap();
        hello["device"] = json!("htp-SM8550");
        hello["telemetry"]["android_api"] = json!(35);
        *wire.replies.back_mut().unwrap() = json_reply(2, 15, hello.clone());
        hello["loaded"] = Value::Null;
        wire.replies[0] = json_reply(2, 1, hello);
        wire.replies
            .insert(2, json_reply(13, 3, json!({"loaded":spec["sha256"]})));
        wire.replies.insert(
            3,
            json_reply(4, 4, json!({"state":"loading","sha256":spec["sha256"]})),
        );
        let mut client = Client::app(wire, cache.path().to_owned());
        let identity = client.connect().unwrap();
        client.release_app_request().unwrap();
        assert_eq!(identity["artifact_sha256"], spec["sha256"]);
        assert!(!client.app_request_pending);
        assert_eq!(client.transport.sent.len(), 15);
        assert_eq!(
            crate::selection::approved(cache.path()).unwrap().unwrap(),
            client.session_contract().spec
        );
    }
    #[test]
    fn model_progress_from_the_host_is_shown_unless_another_step_owns_the_status() {
        let cache = tempfile::tempdir().unwrap();
        let progress =
            |stage: &str, frac: f64| json_reply(7, 0, json!({"stage":stage,"frac":frac,"msg":"x"}));
        let mut client = Client::app(
            AppWire {
                version: wire::Version::V3,
                replies: [].into(),
                sent: vec![],
                closed: false,
            },
            cache.path().to_owned(),
        );
        let mut show = |before: Value, reply: Message| {
            client.transport.replies = [reply, json_reply(4, 9, json!({}))].into();
            *client.status.lock().unwrap() = before;
            client
                .expect_setup(4, 9, Deadline::after(Duration::from_secs(1)).unwrap())
                .unwrap();
            let value = client.status.lock().unwrap()["preparation"].clone();
            value
        };
        let loading = json!({"state":"loading","preparation":{"stage":"hello"}});
        for (stage, frac, expected) in [
            (
                "download",
                0.42,
                json!({"stage":"download","fraction":0.42}),
            ),
            ("parse", 1., json!({"stage":"build","fraction":0.0})),
            ("build", 0.35, json!({"stage":"build","fraction":0.35})),
            ("load", 1., json!({"stage":"hello"})),
            ("build", 1.5, json!({"stage":"hello"})),
        ] {
            assert_eq!(show(loading.clone(), progress(stage, frac)), expected);
        }
        for kept in [
            json!({"state":"loading","preparation":{"stage":"noo-v8"}}),
            json!({"state":"loading","preparation":{"stage":"upload","step":"server-upload"}}),
            json!({"state":"ready","preparation":{"stage":"ready"}}),
        ] {
            assert_eq!(
                show(kept.clone(), progress("build", 0.35)),
                kept["preparation"]
            );
        }
        assert_eq!(model_progress(b"not json"), None);
    }
    #[test]
    fn app_model_selection_onroad_validates_and_persists_new_session() {
        let cache = tempfile::tempdir().unwrap();
        let approved =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap();
        crate::selection::remember(cache.path(), &approved).unwrap();
        let mut next = serde_json::to_value(&approved).unwrap();
        next["sha256"] = json!("b".repeat(64));
        let mut client = Client::app(app_wire(&next, 3), cache.path().to_owned());
        client.connect().unwrap();
        client.release_app_request().unwrap();
        assert_eq!(client.session_contract().spec.sha256, "b".repeat(64));
        assert_eq!(
            crate::selection::approved(cache.path()).unwrap().unwrap(),
            crate::model_spec::ModelSpec::parse(&serde_json::to_vec(&next).unwrap()).unwrap()
        );
    }

    #[test]
    fn v3_rejects_all_n16_models_without_n16_capability_and_never_falls_back_to_cinque() {
        for key in ["n16", "n16-kr-v5", "n16-kr-v8", "n16-kr-t6w5"] {
            for hello in [
                json!({"protocol":3,"backend":"trt","device":"NVIDIA Orin","carrot_host":"jetson","loaded":null}),
                json!({"protocol":3,"backend":"trt","device":"NVIDIA Orin","loaded":null}),
                json!({"protocol":3,"backend":"trt","device":"NVIDIA Orin","ssik_n16":1,"ssikssik_n16":0,"loaded":null}),
            ] {
                let cache = tempfile::tempdir().unwrap();
                crate::jetson_pick::save(cache.path(), key).unwrap();
                let wire = AppWire {
                    version: wire::Version::V3,
                    replies: [json_reply(2, 1, hello.clone())].into(),
                    sent: vec![],
                    closed: false,
                };
                let mut client = Client::app(wire, cache.path().to_owned());
                client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
                let err = client.connect().unwrap_err();
                assert!(
                    err.to_string()
                        .contains("N16 requires the ssikssik Jetlink server"),
                    "key={key} hello={hello} err={err}"
                );
                // Must reject immediately after HELLO, never sending ENGINE_REQ.
                assert_eq!(client.transport.sent.len(), 1, "key={key} hello={hello}");
            }
        }

        // Older ssikssik Jetson V3 server omitting carrot_host and ssikssik_n16:
        // 1. With a non-N16 selection (Fairy Tale), requests Fairy Tale (not Cinque v2).
        let fairy_sha = openpilot_ssikssik::model("default").unwrap().0;
        let cache = tempfile::tempdir().unwrap();
        crate::jetson_pick::save(cache.path(), fairy_sha).unwrap();
        let older_hello =
            json!({"protocol":3,"backend":"trt","device":"NVIDIA Orin","loaded":null});
        let wire = AppWire {
            version: wire::Version::V3,
            replies: [json_reply(2, 1, older_hello.clone())].into(),
            sent: vec![],
            closed: false,
        };
        let mut client = Client::app(wire, cache.path().to_owned());
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        assert!(client.connect().is_err());
        assert_eq!(client.transport.sent.len(), 2);
        let req_pkt = &client.transport.sent[1];
        let hdr =
            Header::decode_version(req_pkt[..32].try_into().unwrap(), wire::Version::V3).unwrap();
        let req: Value = serde_json::from_slice(&req_pkt[32..32 + hdr.length as usize]).unwrap();
        assert_eq!(req["sha256"], fairy_sha);

        // 2. Without an Orin selection (desktop default), rejects instead of falling back to Cinque v2.
        let empty_cache = tempfile::tempdir().unwrap();
        let wire = AppWire {
            version: wire::Version::V3,
            replies: [json_reply(2, 1, older_hello)].into(),
            sent: vec![],
            closed: false,
        };
        let mut client = Client::app(wire, empty_cache.path().to_owned());
        let err = client.connect().unwrap_err();
        assert!(
            err.to_string().contains("Orin model selection required"),
            "{err}"
        );
        assert_eq!(client.transport.sent.len(), 1);
    }

    #[test]
    fn n16_capability_precedence_matches_protocol_spec() {
        assert!(supports_n16(&json!({"ssikssik_n16": 1})));
        assert!(supports_n16(&json!({"ssik_n16": 1})));
        assert!(!supports_n16(&json!({"ssik_n16": 1, "ssikssik_n16": 0})));
        assert!(!supports_n16(&json!({"ssik_n16": 1, "ssikssik_n16": null})));
        assert!(!supports_n16(&json!({})));
    }

    #[test]
    fn v3_rejects_unexpected_nav_map_spec_for_non_n16_orin_selection() {
        let fairy = openpilot_ssikssik::model("default").unwrap();
        let cache = tempfile::tempdir().unwrap();
        crate::jetson_pick::save(cache.path(), fairy.0).unwrap();
        let mut unexpected_nav_spec =
            crate::model_spec::ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        unexpected_nav_spec.sha256 = fairy.0.into();
        unexpected_nav_spec.nbytes = fairy.2;
        let hello = json!({
            "protocol": 3,
            "backend": "trt",
            "device": "NVIDIA Orin",
            "ssikssik_n16": 1,
            "loaded": fairy.0
        });
        let wire = AppWire {
            version: wire::Version::V3,
            replies: [
                json_reply(2, 1, hello),
                json_reply(
                    4,
                    2,
                    json!({"state":"ready","sha256":fairy.0,"spec":unexpected_nav_spec}),
                ),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        let mut client = Client::app(wire, cache.path().to_owned());
        let err = client.connect().unwrap_err();
        assert!(
            err.to_string().contains("unknown navigation model"),
            "{err}"
        );
        assert!(client.transport.closed);
    }

    #[test]
    fn v3_hello_advertises_host_ip_and_parses_top_level_health_telemetry() {
        assert_eq!(
            parse_v3_health(&json!({"temp_c": 61.5})).map(Value::Object),
            Some(json!({"temp_c": 61.5}))
        );
        assert_eq!(
            parse_v3_health(&json!({
                "temp_c": 0,
                "power_w": 0,
                "gpu_load_pct": 0,
                "gpu_clock_mhz": 0,
                "fan_rpm": 0
            }))
            .map(Value::Object),
            Some(json!({"gpu_load_pct": 0, "fan_rpm": 0}))
        );
        assert_eq!(
            parse_v3_health(&json!({
                "temp_c": null,
                "gpu_load_pct": 101,
                "gpu_clock_mhz": 10001,
                "fan_rpm": -1,
                "power_w": true
            })),
            None
        );
        assert_eq!(
            parse_v3_health(&json!({"gpu_clock_mhz": -1})),
            None
        );
        assert_eq!(
            parse_v3_health(&json!({"gpu_clock_mhz": 1173})).map(Value::Object),
            Some(json!({"gpu_clock_mhz": 1173}))
        );
        assert_eq!(
            parse_v3_health(
                &json!({"addresses": ["127.0.0.1", "169.254.1.2", "0.0.0.0", "<invalid>"]})
            )
            .map(Value::Object),
            Some(json!({"addresses": []}))
        );
        assert_eq!(
            parse_v3_health(&json!({"addresses": ["10.0.0.5", "10.0.0.5", null, "192.168.1.9"]}))
                .map(Value::Object),
            Some(json!({"addresses": ["10.0.0.5", "192.168.1.9"]}))
        );

        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut transport = app_wire(&spec, 3);
        transport.replies.push_back(json_reply(
            13,
            15,
            json!({
                "loaded": spec["sha256"],
                "temp_c": 55.5,
                "gpu_load_pct": 0,
                "gpu_clock_mhz": 1173,
                "power_w": 15.4,
                "fan_rpm": 2200,
                "addresses": ["192.168.1.3"],
                "extra": 123
            }),
        ));
        let mut client = Client::app(transport, cache.path().to_owned());
        client.connect().unwrap();
        let hello_pkt = &client.transport.sent[0];
        let hdr =
            Header::decode_version(hello_pkt[..32].try_into().unwrap(), wire::Version::V3).unwrap();
        let sent_hello: Value =
            serde_json::from_slice(&hello_pkt[32..32 + hdr.length as usize]).unwrap();
        assert_eq!(sent_hello["client"]["ssikssik_host_ip"], 1);
        assert_eq!(sent_hello["client"]["ssikssik_n16"], 1);
        assert_eq!(sent_hello["client"]["ssik_n16"], 1);

        client.release_app_request().unwrap();
        client.idle_at = 0;
        client.idle().unwrap();
        let snapshot = client.status.lock().unwrap().clone();
        assert_eq!(snapshot["telemetry"]["temp_c"], 55.5);
        assert_eq!(snapshot["telemetry"]["gpu_load_pct"], 0);
        assert_eq!(snapshot["telemetry"]["gpu_clock_mhz"], 1173);
        assert_eq!(snapshot["telemetry"]["power_w"], 15.4);
        assert_eq!(snapshot["telemetry"]["fan_rpm"], 2200);
        assert_eq!(snapshot["telemetry"]["addresses"], json!(["192.168.1.3"]));
        assert!(snapshot["telemetry"].get("extra").is_none());
        assert_eq!(snapshot["telemetry"]["carrot_health"]["temp_c"], 55.5);
        assert_eq!(snapshot["telemetry"]["carrot_health"]["gpu_load_pct"], 0);
        assert_eq!(snapshot["telemetry"]["carrot_health"]["gpu_clock_mhz"], 1173);
        assert_eq!(snapshot["telemetry"]["carrot_health"]["power_w"], 15.4);
        assert_eq!(snapshot["telemetry"]["carrot_health"]["fan_rpm"], 2200);
        assert_eq!(
            snapshot["telemetry"]["carrot_health"]["addresses"],
            json!([{"address": "192.168.1.3"}])
        );
    }

    struct TcpWire(AppWire);
    impl Transport for TcpWire {
        fn version(&self) -> wire::Version {
            self.0.version
        }
        fn gadget(&self) -> bool {
            false
        }
        fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error> {
            self.0.send(bytes, deadline)
        }
        fn receive(&mut self, deadline: Deadline) -> Result<Message, Error> {
            self.0.receive(deadline)
        }
        fn close(&mut self) {
            self.0.close();
        }
    }

    #[test]
    fn server_version_observation_persists_valid_queued_and_invalid_reports() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("server-version.json");

        observe_server_version_at(dir.path(), Some(&json!("0.10.4-ssikssik-0.5")), 100, false);
        let saved: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(
            saved,
            json!({"version": "0.10.4-ssikssik-0.5", "checked": 100, "automatic": false})
        );

        // Confirming a previously queued version sets `automatic: true` and preserves it.
        std::fs::write(
            &path,
            json!({
                "version": "0.10.4-ssikssik-0.5",
                "checked": 100,
                "queued": "0.10.4-ssikssik-0.6",
                "queued_at": 105,
            })
            .to_string(),
        )
        .unwrap();
        observe_server_version_at(dir.path(), Some(&json!("0.10.4-ssikssik-0.5")), 110, false);
        assert_eq!(read_server_version(&path)["queued"], "0.10.4-ssikssik-0.6");
        observe_server_version_at(dir.path(), Some(&json!("0.10.4-ssikssik-0.6")), 200, false);
        let saved: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(
            saved,
            json!({"version": "0.10.4-ssikssik-0.6", "checked": 200, "automatic": true})
        );
        observe_server_version_at(dir.path(), Some(&json!("0.10.4-ssikssik-0.6")), 250, false);
        let saved: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(
            saved,
            json!({"version": "0.10.4-ssikssik-0.6", "checked": 250, "automatic": true})
        );

        // Switching to a different valid version resets `automatic: false`.
        observe_server_version_at(
            dir.path(),
            Some(&json!("0.10.4-ssikssik-n16.5")),
            300,
            false,
        );
        let saved: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(
            saved,
            json!({"version": "0.10.4-ssikssik-n16.5", "checked": 300, "automatic": false})
        );

        // Missing or invalid versions write `version: null` and `automatic: false`.
        let invalid_cases = [
            None,
            Some(json!(null)),
            Some(json!([])),
            Some(json!("10.6")),
            Some(json!("0.10.4-ssikssik-0.06")),
            Some(json!("0.10.4-ssikssik-0.1234567")),
            Some(json!("0.10.5-ssikssik-n16.1")),
            Some(json!("0.10.4-ssikssik-0.6\n")),
        ];
        for case in &invalid_cases {
            observe_server_version_at(dir.path(), case.as_ref(), 400, false);
            let saved: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
            assert_eq!(
                saved,
                json!({"version": null, "checked": 400, "automatic": false}),
                "case={case:?}"
            );
        }

        // Corrupt existing file recovers cleanly.
        std::fs::write(&path, b"\xff{").unwrap();
        observe_server_version_at(dir.path(), Some(&json!("0.10.4-ssikssik-0.6")), 450, false);
        let saved: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(
            saved,
            json!({"version": "0.10.4-ssikssik-0.6", "checked": 450, "automatic": false})
        );

        // Unwritable path (blocked by a regular file) is non-fatal.
        let blocked = dir.path().join("blocked");
        std::fs::write(&blocked, b"not-a-dir").unwrap();
        observe_server_version_at(&blocked, Some(&json!("0.10.4-ssikssik-0.6")), 500, false);
    }

    fn connect_orin_v3(
        cache: &std::path::Path,
        key: &str,
        update_version: Option<Value>,
        extra_replies: Vec<Message>,
        version_dir: Option<std::path::PathBuf>,
    ) -> (Client<AppWire>, crate::model_spec::ModelSpec) {
        crate::jetson_pick::save(cache, key).unwrap();
        let spec = crate::jetson_pick::resolve(cache).unwrap().unwrap().spec;
        let mut hello = json!({
            "protocol": 3,
            "backend": "trt",
            "device": "NVIDIA Orin",
            "ssikssik_n16": 1,
            "loaded": spec.sha256,
        });
        if let Some(version) = update_version {
            hello["ssikssik_update_v1"] = version;
        }
        let mut count = spec.output_count().unwrap();
        if spec.stateful() {
            let [start, end] = spec.range("hidden_state").unwrap();
            count -= end - start;
        }
        let mut replies = VecDeque::from([
            json_reply(2, 1, hello),
            json_reply(
                4,
                2,
                json!({"state": "ready", "sha256": spec.sha256, "spec": spec}),
            ),
        ]);
        for frame in 0..10 {
            replies.push_back(reply(3 + frame, frame, 0, &vec![0.; count]));
        }
        replies.extend(extra_replies);
        let wire = AppWire {
            version: wire::Version::V3,
            replies,
            sent: Vec::new(),
            closed: false,
        };
        let mut client = Client::app(wire, cache.to_owned());
        if let Some(dir) = version_dir {
            client.set_server_version_dir(dir);
        }
        client.n16_image = || Some(vec![0; 65536]);
        {
            let app = client.app.as_mut().unwrap();
            app.parked = std::sync::Arc::new(|| false);
            app.in_park = std::sync::Arc::new(|| false);
            app.servicing = std::sync::Arc::new(|| false);
        }
        client.connect().unwrap();
        (client, spec)
    }

    #[test]
    fn hello_persists_server_version_for_usb_orin_only_and_ignores_io_errors() {
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        let vdir = root.path().join("version");

        connect_orin_v3(
            &cache,
            "n16-kr-v5",
            Some(json!("0.10.4-ssikssik-0.6")),
            vec![],
            Some(vdir.clone()),
        );
        let saved: Value =
            serde_json::from_slice(&std::fs::read(vdir.join("server-version.json")).unwrap())
                .unwrap();
        assert_eq!(saved["version"], "0.10.4-ssikssik-0.6");
        assert!(saved["checked"].as_u64().unwrap() > 0);
        assert_eq!(saved["automatic"], false);

        // A non-`provision` HELLO without `ssikssik_update_v1` (live Jetson 0.10.4-ssikssik-0.6
        // behavior for `name == "jetlinkd-rs"`) must NOT overwrite the saved version with `null`.
        connect_orin_v3(&cache, "n16-kr-v5", None, vec![], Some(vdir.clone()));
        let saved: Value =
            serde_json::from_slice(&std::fs::read(vdir.join("server-version.json")).unwrap())
                .unwrap();
        assert_eq!(saved["version"], "0.10.4-ssikssik-0.6");

        // While parked (offroad), idle() runs one read-only `provision` HELLO to observe the real
        // version, restores `jetlinkd-rs` with `ssikssik_host_ip: 1`, and marks `released` so
        // `session_start()` re-sends ENGINE_REQ before driving.
        let v5_spec = crate::jetson_pick::resolve(&cache).unwrap().unwrap().spec;
        let base_hello = json!({
            "protocol": 3,
            "backend": "trt",
            "device": "NVIDIA Orin",
            "ssikssik_n16": 1,
            "loaded": v5_spec.sha256,
        });
        let mut versioned_hello = base_hello.clone();
        versioned_hello["ssikssik_update_v1"] = json!("0.10.4-ssikssik-0.6");
        let (mut parked_client, _) = connect_orin_v3(
            &cache,
            "n16-kr-v5",
            None,
            vec![
                json_reply(2, 13, versioned_hello),
                json_reply(2, 14, base_hello.clone()),
                json_reply(13, 15, json!({"loaded": v5_spec.sha256, "temp_c": 45.0})),
                json_reply(13, 16, json!({"loaded": v5_spec.sha256})),
                json_reply(
                    4,
                    17,
                    json!({"state": "ready", "sha256": v5_spec.sha256, "spec": v5_spec}),
                ),
            ],
            Some(vdir.clone()),
        );
        parked_client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        parked_client.idle_at = 0;
        parked_client.idle().unwrap();
        let decode_client = |bytes: &[u8]| -> Value {
            let hdr =
                Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V3).unwrap();
            serde_json::from_slice::<Value>(&bytes[32..32 + hdr.length as usize]).unwrap()["client"]
                .clone()
        };
        assert_eq!(
            decode_client(&parked_client.transport.sent[12])["name"],
            "provision"
        );
        assert!(decode_client(&parked_client.transport.sent[12])
            .get("ssikssik_wifi")
            .is_none());
        assert_eq!(
            decode_client(&parked_client.transport.sent[13])["name"],
            "jetlinkd-rs"
        );
        assert_eq!(
            decode_client(&parked_client.transport.sent[13])["ssikssik_host_ip"],
            1
        );
        let saved: Value =
            serde_json::from_slice(&std::fs::read(vdir.join("server-version.json")).unwrap())
                .unwrap();
        assert_eq!(saved["version"], "0.10.4-ssikssik-0.6");
        parked_client.session_start().unwrap();
        assert_eq!(parked_client.transport.sent.len(), 17);

        // An older Jetson omitting `ssikssik_update_v1` even on `provision` records `version: null`.
        let (mut legacy_client, _) = connect_orin_v3(
            &cache,
            "n16-kr-v5",
            None,
            vec![
                json_reply(2, 13, base_hello.clone()),
                json_reply(2, 14, base_hello),
                json_reply(13, 15, json!({"loaded": v5_spec.sha256})),
            ],
            Some(vdir.clone()),
        );
        legacy_client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        legacy_client.idle_at = 0;
        legacy_client.idle().unwrap();
        let saved: Value =
            serde_json::from_slice(&std::fs::read(vdir.join("server-version.json")).unwrap())
                .unwrap();
        assert_eq!(saved["version"], Value::Null);
        assert_eq!(saved["automatic"], false);

        // Non-fatal on I/O error: connect still succeeds when base dir is blocked by a file.
        let blocked = root.path().join("blocked");
        std::fs::write(&blocked, b"file").unwrap();
        connect_orin_v3(
            &cache,
            "n16-kr-v5",
            Some(json!("0.10.4-ssikssik-0.6")),
            vec![],
            Some(blocked),
        );

        // Non-USB (TCP) transport must not write `server-version.json` even with an Orin HELLO.
        let tcp_vdir = root.path().join("tcp-version");
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut wire = app_wire(&spec, 3);
        let mut hello: Value = serde_json::from_slice(&wire.replies[0].payload).unwrap();
        hello["ssikssik_update_v1"] = json!("0.10.4-ssikssik-0.6");
        wire.replies[0] = json_reply(2, 1, hello);
        let mut tcp_client = Client::app(TcpWire(wire), cache.clone());
        tcp_client.set_server_version_dir(tcp_vdir.clone());
        tcp_client.connect().unwrap();
        assert!(!tcp_vdir.join("server-version.json").exists());

        let orin_tcp_wire = TcpWire(AppWire {
            version: wire::Version::V3,
            replies: [json_reply(
                2,
                1,
                json!({
                    "protocol": 3,
                    "backend": "trt",
                    "device": "NVIDIA Orin",
                    "ssikssik_update_v1": "0.10.4-ssikssik-0.6",
                    "loaded": null,
                }),
            )]
            .into(),
            sent: Vec::new(),
            closed: false,
        });
        let mut orin_tcp = Client::app(orin_tcp_wire, cache.clone());
        orin_tcp.set_server_version_dir(tcp_vdir.clone());
        let _ = orin_tcp.connect();
        assert!(!tcp_vdir.join("server-version.json").exists());
    }

    #[test]
    fn orin_model_change_disconnects_only_while_parked_or_offroad() {
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        let v5_spec = {
            crate::jetson_pick::save(&cache, "n16-kr-v5").unwrap();
            crate::jetson_pick::resolve(&cache).unwrap().unwrap().spec
        };

        // 1. Driving (not offroad, not in_park): changing SsikssikJetlinkModel must NOT disconnect.
        let (mut client, _) = connect_orin_v3(
            &cache,
            "n16-kr-v5",
            Some(json!("0.10.4-ssikssik-0.6")),
            vec![
                json_reply(13, 13, json!({"loaded": v5_spec.sha256})),
                json_reply(13, 14, json!({"loaded": v5_spec.sha256})),
            ],
            None,
        );
        crate::jetson_pick::save(&cache, "n16-kr-v8").unwrap();
        client.idle_at = 0;
        client.idle().unwrap();
        assert!(!client.dead() && !client.transport.closed);
        client.pick_checked_at = 0;
        client.after_reply().unwrap();
        assert!(!client.dead() && !client.transport.closed);

        // 2. Offroad parked with unchanged model stays connected.
        crate::jetson_pick::save(&cache, "n16-kr-v5").unwrap();
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        client.idle_at = 0;
        client.idle().unwrap();
        assert!(!client.dead() && !client.transport.closed);
        client.pick_checked_at = 0;
        client.after_reply().unwrap();
        assert!(!client.dead() && !client.transport.closed);

        // 3. Offroad parked with changed model disconnects in idle().
        crate::jetson_pick::save(&cache, "n16-kr-v8").unwrap();
        let sent_before = client.transport.sent.len();
        client.idle_at = 0;
        let err = client.idle().unwrap_err();
        assert!(err.to_string().contains("Orin model changed"), "{err}");
        assert!(client.dead() && client.transport.closed);
        assert_eq!(client.transport.sent.len(), sent_before);

        // 4. Offroad parked with changed model disconnects in after_reply().
        let (mut client, _) = connect_orin_v3(&cache, "n16-kr-v5", None, vec![], None);
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        crate::jetson_pick::save(&cache, "n16-kr-v8").unwrap();
        client.pick_checked_at = 0;
        let err = client.after_reply().unwrap_err();
        assert!(err.to_string().contains("Orin model changed"), "{err}");
        assert!(client.dead() && client.transport.closed);

        // 5. Onroad in Park (parked=false, in_park=true) with changed model disconnects in idle() & after_reply().
        let (mut client, _) = connect_orin_v3(&cache, "n16-kr-v5", None, vec![], None);
        client.app.as_mut().unwrap().in_park = std::sync::Arc::new(|| true);
        crate::jetson_pick::save(&cache, "n16-kr-v8").unwrap();
        client.idle_at = 0;
        assert!(client.idle().is_err());
        assert!(client.dead() && client.transport.closed);

        let (mut client, _) = connect_orin_v3(&cache, "n16-kr-v5", None, vec![], None);
        client.app.as_mut().unwrap().in_park = std::sync::Arc::new(|| true);
        crate::jetson_pick::save(&cache, "n16-kr-v8").unwrap();
        client.pick_checked_at = 0;
        assert!(client.after_reply().is_err());
        assert!(client.dead() && client.transport.closed);
    }

    #[test]
    fn v3_telemetry_preserves_valid_health_across_empty_replies_and_filters_ncm_subnet() {
        // Composite NCM active: strips internal 192.168.60.x gadget lease while keeping LAN IP.
        assert_eq!(
            parse_v3_health_with(
                &json!({"temp_c": 44.3, "addresses": ["192.168.1.42", "192.168.60.20"]}),
                true
            )
            .map(Value::Object),
            Some(json!({"temp_c": 44.3, "addresses": ["192.168.1.42"]}))
        );
        // Plain USB (no NCM): keeps 192.168.60.x untouched.
        assert_eq!(
            parse_v3_health_with(
                &json!({"addresses": ["192.168.1.42", "192.168.60.20"]}),
                false
            )
            .map(Value::Object),
            Some(json!({"addresses": ["192.168.1.42", "192.168.60.20"]}))
        );

        // Valid telemetry must survive a subsequent empty `{}` reply without wiping or refreshing
        // `telemetry_updated`, and infer polling stays under Jetson TelemetrySampler's 1.0 s maxAge.
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        let (mut client, spec) = connect_orin_v3(
            &cache,
            "n16-kr-t6w5",
            Some(json!("0.10.4-ssikssik-0.6")),
            vec![],
            None,
        );
        client.set_ncm_active(true);
        let count = 2213;
        let mut with_health = reply(13, 10, 0, &vec![0.; count]);
        with_health.payload.extend(
            serde_json::to_vec(&json!({
                "temp_c": 44.3,
                "gpu_load_pct": 99,
                "power_w": 14.2,
                "fan_rpm": 0,
                "addresses": ["192.168.1.42", "192.168.60.20"]
            }))
            .unwrap(),
        );
        with_health.header.length = with_health.payload.len() as u32;
        let mut empty_health = reply(14, 11, 0, &vec![0.; count]);
        empty_health.payload.extend(b"{}");
        empty_health.header.length = empty_health.payload.len() as u32;
        client.transport.replies.push_back(with_health);
        client.transport.replies.push_back(empty_health);
        client
            .transport
            .replies
            .push_back(json_reply(13, 15, json!({"loaded": spec.sha256})));

        let warped = vec![0; contract::WARPED_BYTES];
        let packed = vec![0.; 59];
        let before = crate::now_ns();
        client
            .infer_inner(
                10,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(1)).unwrap(),
                true,
            )
            .unwrap();
        let poll_delta_ns = client.telemetry_at.saturating_sub(before);
        assert!(
            poll_delta_ns <= 600_000_000,
            "telemetry poll interval must stay under 1.0 s maxAge, got {poll_delta_ns} ns"
        );
        let first = client.status.lock().unwrap().clone();
        assert_eq!(first["telemetry"]["carrot_health"]["temp_c"], 44.3);
        assert_eq!(
            first["telemetry"]["carrot_health"]["addresses"],
            json!([{"address": "192.168.1.42"}])
        );
        let first_updated = first["telemetry_updated"].as_f64().unwrap();

        // Force another WANT_STATE frame that receives `{}` from Jetson.
        client.telemetry_at = 0;
        client
            .infer_inner(
                11,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(1)).unwrap(),
                false,
            )
            .unwrap();
        let after_empty = client.status.lock().unwrap().clone();
        assert_eq!(after_empty["telemetry"]["carrot_health"]["temp_c"], 44.3);
        assert_eq!(
            after_empty["telemetry_updated"].as_f64().unwrap(),
            first_updated
        );

        // And a sensorless STATE_RESP during idle() also keeps prior telemetry intact.
        client.idle_at = 0;
        client.idle().unwrap();
        let after_idle = client.status.lock().unwrap().clone();
        assert_eq!(after_idle["telemetry"]["carrot_health"]["temp_c"], 44.3);
        assert_eq!(
            after_idle["telemetry_updated"].as_f64().unwrap(),
            first_updated
        );
    }

    #[test]
    fn shutdown_jetson_sends_fresh_hello_then_shutdown_req_17_and_reads_resp_18() {
        let replies: VecDeque<Message> = vec![
            json_reply(
                2,
                1,
                json!({"protocol": 3, "backend": "trt", "device": "NVIDIA Orin"}),
            ),
            json_reply(
                SHUTDOWN_RESP,
                2,
                json!({"ok": true, "detail": "powering off"}),
            ),
        ]
        .into();
        let mut client = Client::new(AppWire {
            version: wire::Version::V3,
            replies,
            sent: Vec::new(),
            closed: false,
        });
        let resp = client
            .shutdown_jetson("low-battery", Duration::from_secs(2))
            .unwrap();
        assert_eq!(resp, json!({"ok": true, "detail": "powering off"}));
        assert_eq!(client.transport.sent.len(), 2);

        let h1 = Header::decode_version(
            client.transport.sent[0][..32].try_into().unwrap(),
            wire::Version::V3,
        )
        .unwrap();
        assert_eq!((h1.kind, h1.sequence), (1, 1));

        let h2 = Header::decode_version(
            client.transport.sent[1][..32].try_into().unwrap(),
            wire::Version::V3,
        )
        .unwrap();
        assert_eq!((h2.kind, h2.sequence), (SHUTDOWN_REQ, 2));
        let p2: Value =
            serde_json::from_slice(&client.transport.sent[1][32..32 + h2.length as usize]).unwrap();
        assert_eq!(p2, json!({"reason": "low-battery"}));
    }

    #[test]
    fn v3_noo_requires_matching_hello_and_keeps_parallax_history_raw() {
        use crate::noo_v8::{PACKED, PIXELS, SPEED, V3_CAPABILITY, V3_LATERAL};
        use crate::parallax::{FULL_OUTPUTS, PARALLAX_SHA, PREFIX_FLOATS};
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        crate::jetson_pick::save(&cache, PARALLAX_SHA).unwrap();
        let spec: Value = serde_json::from_slice(crate::parallax::PARALLAX_SPEC_JSON).unwrap();
        let length = |packet: &[u8]| {
            Header::decode_version(packet[..32].try_into().unwrap(), wire::Version::V3)
                .unwrap()
                .length as usize
        };
        for capability in [
            None,
            Some(crate::parallax::PARALLAX_SPEC_SHA),
            Some(PARALLAX_SHA),
        ] {
            let mut hello = json!({"protocol":3, "backend":"trt", "device":"NVIDIA Orin",
                "loaded":PARALLAX_SHA});
            if let Some(graph) = capability {
                hello[V3_CAPABILITY] = json!(graph);
            }
            let mut replies = VecDeque::from([
                json_reply(2, 1, hello),
                json_reply(
                    4,
                    2,
                    json!({"state":"ready","sha256":PARALLAX_SHA,"spec":spec}),
                ),
            ]);
            let mut row = vec![0.; FULL_OUTPUTS + V3_LATERAL];
            for i in 0..10 {
                replies.push_back(reply(3 + i, i, 0, &row));
            }
            let mut client = Client::app(
                AppWire {
                    version: wire::Version::V3,
                    replies,
                    sent: vec![],
                    closed: false,
                },
                cache.clone(),
            );
            client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
            let result = client.connect_app_policy(false, true);
            let first = &client.transport.sent[0];
            let hello: Value = serde_json::from_slice(&first[32..32 + length(first)]).unwrap();
            assert_eq!(hello["client"][V3_CAPABILITY], PARALLAX_SHA);
            assert!(hello["client"].get(crate::noo_v8::CAPABILITY).is_none());
            if capability != Some(PARALLAX_SHA) {
                assert!(
                    matches!(result, Err(Error::Contract(message)) if message.contains("V3 Orin"))
                );
                assert_eq!(client.transport.sent.len(), 1);
                continue;
            }
            result.unwrap();
            assert!(client.session_contract().orin_noo_v8());
            assert_eq!(
                client.session_contract().packed_count(),
                PACKED + crate::parallax::WIDE_WORDS
            );
            let warmup = &client.transport.sent[2];
            let controls = 32 + 8 + contract::WARPED_BYTES;
            let pixels = controls + 64 * 4;
            assert_eq!(32 + length(warmup), pixels + 65536);
            assert_eq!(wire::word(warmup, 36) & !3, 64 | 4);
            assert!(warmup[pixels..pixels + 65536].iter().all(|&x| x == 0));
            let mut independent = crate::parallax::HostPolicy::new().unwrap();
            let warped = vec![0; contract::WARPED_BYTES];
            row[..FULL_OUTPUTS].fill(0.02);
            row[66] = -1.8;
            row[132] = 1.8;
            for (i, v) in row[FULL_OUTPUTS..].iter_mut().enumerate() {
                *v = 1. + i as f32;
            }
            let mut packed = vec![0.; PACKED + crate::parallax::WIDE_WORDS];
            for i in 0..31 {
                crate::noo_v8::warmup_input(&mut packed, i);
                packed[SPEED] = 6.;
                packed[SPEED + 4] = 77.;
                packed[SPEED + 5 + 10] = 1.;
                packed[PIXELS] = 0x12abu16 as f32;
                client
                    .transport
                    .replies
                    .push_back(reply(client.sequence + 1, i, 0, &row));
                let out = client
                    .infer_inner(
                        i,
                        &warped,
                        &packed,
                        Deadline::after(Duration::from_secs(2)).unwrap(),
                        i == 0,
                    )
                    .unwrap();
                let packet = client.transport.sent.last().unwrap();
                assert_eq!(wire::word(packet, controls + 12 * 4), 6f32.to_bits());
                assert_eq!(wire::word(packet, controls + 16 * 4), 77f32.to_bits());
                assert_eq!(wire::word(packet, controls + 27 * 4), 1f32.to_bits());
                assert_eq!(&packet[pixels..pixels + 2], &[0xab, 0x12]);
                assert!(client.last_map_valid());
                let expected = independent.reply_wide(
                    &row[..FULL_OUTPUTS],
                    &packed[12..SPEED],
                    &packed[8..10],
                    &packed[PACKED..],
                );
                assert_eq!(&out[PREFIX_FLOATS..], &expected[PREFIX_FLOATS..]);
                if i == 30 {
                    assert_eq!(out[PREFIX_FLOATS], 2.);
                }
                assert_eq!(out[917], 0.02);
                assert_eq!(out[918], 1.);
                assert_eq!(out[921], 34.);
                assert_eq!(out[2062], 166.);
            }
            client.transport.replies.push_back(reply(
                client.sequence + 1,
                31,
                0,
                &row[..FULL_OUTPUTS],
            ));
            assert!(client
                .infer_inner(
                    31,
                    &warped,
                    &packed,
                    Deadline::after(Duration::from_secs(2)).unwrap(),
                    false
                )
                .is_err());
        }
    }

    #[test]
    fn v3_swift_parallax_sets_want_hidden_sends_12_floats_and_runs_host_policy() {
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        crate::jetson_pick::save(&cache, crate::parallax::PARALLAX_SHA).unwrap();
        let spec_val: Value = serde_json::from_slice(crate::parallax::PARALLAX_SPEC_JSON).unwrap();

        let mut replies = VecDeque::new();
        replies.push_back(json_reply(
            2,
            1,
            json!({
                "protocol": 3,
                "backend": "trt",
                "device": "NVIDIA Orin",
                "loaded": crate::parallax::PARALLAX_SHA,
            }),
        ));
        replies.push_back(json_reply(
            4,
            2,
            json!({
                "state": "ready",
                "sha256": crate::parallax::PARALLAX_SHA,
                "spec": spec_val,
            }),
        ));
        // 10 warmup replies (frames 0..10, seq 3..13) returning full 22,040 floats.
        let warmup_row = vec![0.0_f32; crate::parallax::FULL_OUTPUTS];
        for i in 0..10_u32 {
            replies.push_back(reply(3 + i, i, 0, &warmup_row));
        }

        let mut client = Client::app(
            AppWire {
                version: wire::Version::V3,
                replies,
                sent: Vec::new(),
                closed: false,
            },
            cache,
        );
        if let Some(app) = &mut client.app {
            app.parked = std::sync::Arc::new(|| true);
        }
        client.connect().unwrap();
        assert!(!client.parallax_v2);
        assert!(client.parallax_host.is_some());
        assert!(client.omitted_hidden().is_none());
        assert_eq!(
            client.session_contract().packed_count(),
            8487 + crate::parallax::WIDE_WORDS
        );
        assert_eq!(client.session_contract().wire_packed_count().unwrap(), 12);
        assert_eq!(
            client.session_contract().local_output_count().unwrap(),
            2214
        );

        // V3 HELLO must NOT advertise carrot_parallax_v4214_bsd.
        let h_hello = Header::decode_version(
            client.transport.sent[0][..32].try_into().unwrap(),
            wire::Version::V3,
        )
        .unwrap();
        let hello_json: Value =
            serde_json::from_slice(&client.transport.sent[0][32..32 + h_hello.length as usize])
                .unwrap();
        assert!(hello_json["client"]
            .get(crate::parallax::CAPABILITY)
            .is_none());

        assert!(hello_json["client"]
            .get(crate::noo_v8::V3_CAPABILITY)
            .is_none());

        // Check first warmup INFER_REQ: WANT_HIDDEN (4) set and wire payload has 12 floats (48 B), not 8487.
        let h_inf = Header::decode_version(
            client.transport.sent[2][..32].try_into().unwrap(),
            wire::Version::V3,
        )
        .unwrap();
        assert_eq!(h_inf.kind, 8);
        assert_eq!(h_inf.length as usize, 8 + contract::WARPED_BYTES + 12 * 4);
        let flags = wire::word(&client.transport.sent[2], 32 + 4);
        assert_ne!(flags & 4, 0, "V3 Parallax must request WANT_HIDDEN");

        // The Reality View's features leave after the reply, each frame's own.
        let shared = tempfile::tempdir().unwrap();
        let reality = |folder: &std::path::Path| {
            openpilot_reality_view::memory::Features::open(folder).unwrap()
        };
        client.reality = Some(reality(shared.path()));
        let mut seen = reality(shared.path());

        // Feed 31 consecutive frames (0..31) through V3 Swift wire -> local HostPolicy produces forecast at frame 30.
        let warped = vec![0_u8; contract::WARPED_BYTES];
        let mut raw_row = vec![0.02_f32; crate::parallax::FULL_OUTPUTS];
        raw_row[66] = -1.8;
        raw_row[132] = 1.8;
        let mut independent = crate::parallax::HostPolicy::new().unwrap();
        for i in 0..31_u32 {
            let seq = client.sequence + 1;
            client
                .transport
                .replies
                .push_back(reply(seq, i, 0, &raw_row));
            let ts = 20_000_000_000_u64 + u64::from(i) * 50_000_000;
            let motion = crate::parallax::encode_motion(2, 13.0, 0.0, false, false, i, ts);
            let mut packed = vec![0.0_f32; 8487 + crate::parallax::WIDE_WORDS];
            packed[8] = 1.0; // LHD
            packed[12..8487].copy_from_slice(&motion);
            packed[12 + 10] = 1.0; // side strips
            packed[8487..].fill((i + 17) as f32);
            for (j, v) in packed[12 + 11..12 + 6411].iter_mut().enumerate() {
                *v = ((j as u32 * 131 + i * 977) % 65536) as f32;
            }
            let out = client
                .infer_inner(
                    i,
                    &warped,
                    &packed,
                    Deadline::after(Duration::from_secs(2)).unwrap(),
                    i == 0,
                )
                .unwrap();
            let expected = independent.reply_wide(
                &raw_row,
                &packed[12..8487],
                &packed[8..10],
                &packed[8487..],
            );
            assert_eq!(&out[..], &expected[..]);
            assert_eq!(out.len(), crate::parallax::REPLY_FLOATS);
            assert_eq!(seen.frame().unwrap(), i64::from(i.saturating_sub(1)));
            client.share_vision();
            let (at, features) = seen.newest().unwrap();
            assert_eq!(at, i64::from(i));
            let features = features.unwrap();
            assert_eq!(
                features.len(),
                openpilot_reality_view::memory::FEATURE_BYTES
            );
            assert!(features
                .chunks_exact(4)
                .all(|x| x == 0.02_f32.to_le_bytes()));
            assert_eq!(
                &out[..crate::parallax::PREFIX_FLOATS],
                &raw_row[..crate::parallax::PREFIX_FLOATS]
            );
            if i < 30 {
                assert_eq!(
                    &out[crate::parallax::PREFIX_FLOATS..crate::parallax::ACTION_END],
                    &[0.0; 4]
                );
            } else {
                assert_eq!(out[crate::parallax::PREFIX_FLOATS], 2.0);
                assert!(out[crate::parallax::PREFIX_FLOATS + 1].is_finite());
                assert!(out[crate::parallax::PREFIX_FLOATS + 2].is_finite());
                assert_eq!(out.len(), crate::parallax::SCENE_END);
            }
        }
        assert_eq!(
            client
                .parallax_host
                .as_ref()
                .unwrap()
                .runner
                .context
                .last_frame_id,
            Some(30)
        );

        // The side view is encoded before the answer is read: here none comes.
        let mut packed = vec![0.0_f32; 8487 + crate::parallax::WIDE_WORDS];
        packed[8] = 1.0;
        packed[12..8487].copy_from_slice(&crate::parallax::encode_motion(
            2,
            13.0,
            0.0,
            false,
            false,
            31,
            21_550_000_000,
        ));
        packed[12 + 10] = 1.0;
        assert!(client.transport.replies.is_empty());
        assert!(client
            .infer_inner(
                31,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(2)).unwrap(),
                false,
            )
            .is_err());
        let context = &client.parallax_host.as_ref().unwrap().runner.context;
        assert_eq!(context.prepared.as_ref().map(|(id, _)| *id), Some(30));
        assert_eq!(context.last_frame_id, Some(30));

        // session_start() resets parallax_host.
        client.session_start().unwrap();
        assert!(client
            .parallax_host
            .as_ref()
            .unwrap()
            .runner
            .context
            .last_frame_id
            .is_none());

        // Non-finite V3 reply fails and resets parallax_host.
        let mut packed = vec![0.0_f32; 8487 + crate::parallax::WIDE_WORDS];
        packed[8] = 1.0;
        packed[12..8487].copy_from_slice(&crate::parallax::encode_motion(
            2,
            13.0,
            0.0,
            false,
            false,
            50,
            25_000_000_000,
        ));
        let seq = client.sequence + 1;
        client
            .transport
            .replies
            .push_back(reply(seq, 50, 0, &raw_row));
        client
            .infer_inner(
                50,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(2)).unwrap(),
                true,
            )
            .unwrap();
        assert_eq!(
            client
                .parallax_host
                .as_ref()
                .unwrap()
                .runner
                .context
                .last_frame_id,
            Some(50)
        );
        let mut nan_row = raw_row.clone();
        nan_row[20000] = f32::NAN;
        let seq = client.sequence + 1;
        client
            .transport
            .replies
            .push_back(reply(seq, 51, 0, &nan_row));
        assert!(client
            .infer_inner(
                51,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(2)).unwrap(),
                false,
            )
            .is_err());
        assert!(client
            .parallax_host
            .as_ref()
            .unwrap()
            .runner
            .context
            .last_frame_id
            .is_none());
    }

    #[test]
    fn v2_carrot_parallax_negotiates_capability_sends_8487_and_decodes_2214() {
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        crate::jetson_pick::save(&cache, crate::parallax::PARALLAX_SHA).unwrap();
        let spec_val: Value = serde_json::from_slice(crate::parallax::PARALLAX_SPEC_JSON).unwrap();

        // Older hosts share the graph SHA but cannot serve the V4.2.14 policy.
        let mut bad_replies = VecDeque::new();
        bad_replies.push_back(json_reply(
            2,
            1,
            json!({
                "protocol": 2,
                "backend": "trt",
                "device": "NVIDIA Orin",
                "carrot_host": "jetson",
                "stateful_v2": true,
                "carrot_parallax_v420_bsd": crate::parallax::PARALLAX_SPEC_SHA,
                "carrot_parallax_v421_bsd": crate::parallax::PARALLAX_SPEC_SHA,
                "carrot_parallax_v426_bsd": crate::parallax::PARALLAX_SPEC_SHA,
                "carrot_parallax_v413_horn": crate::parallax::PARALLAX_SPEC_SHA,
                "carrot_parallax_v1": crate::parallax::PARALLAX_SPEC_SHA,
                "carrot_parallax_v39": crate::parallax::PARALLAX_SPEC_SHA,
                "carrot_parallax_v404": crate::parallax::PARALLAX_SPEC_SHA,
                "carrot_parallax_v407_grid8": crate::parallax::PARALLAX_SPEC_SHA,
                "loaded": crate::parallax::PARALLAX_SHA,
            }),
        ));
        let mut bad_client = Client::app(
            AppWire {
                version: wire::Version::V2,
                replies: bad_replies,
                sent: Vec::new(),
                closed: false,
            },
            cache.clone(),
        );
        if let Some(app) = &mut bad_client.app {
            app.parked = std::sync::Arc::new(|| true);
        }
        assert!(matches!(
            bad_client.connect(),
            Err(Error::Contract("Jetson Parallax V4.2.14 unavailable"))
        ));

        // V2 server WITH carrot_parallax_v4214_bsd connects, sends 8487 floats, and decodes 2214 directly.
        let mut replies = VecDeque::new();
        replies.push_back(json_reply(
            2,
            1,
            json!({
                "protocol": 2,
                "backend": "trt",
                "device": "NVIDIA Orin",
                "carrot_host": "jetson",
                "stateful_v2": true,
                crate::parallax::CAPABILITY: crate::parallax::PARALLAX_SPEC_SHA,
                "loaded": crate::parallax::PARALLAX_SHA,
            }),
        ));
        replies.push_back(json_reply(
            4,
            2,
            json!({
                "state": "ready",
                "sha256": crate::parallax::PARALLAX_SHA,
                "spec": spec_val,
            }),
        ));
        let warmup_reply = vec![0.0_f32; crate::parallax::REPLY_FLOATS];
        for i in 0..10_u32 {
            replies.push_back(reply(3 + i, i, 0, &warmup_reply));
        }

        let mut client = Client::app(
            AppWire {
                version: wire::Version::V2,
                replies,
                sent: Vec::new(),
                closed: false,
            },
            cache,
        );
        if let Some(app) = &mut client.app {
            app.parked = std::sync::Arc::new(|| true);
        }
        client.connect().unwrap();
        assert!(client.parallax_v2);
        assert!(client.parallax_host.is_none());
        assert_eq!(client.session_contract().packed_count(), 8487);
        assert_eq!(client.session_contract().wire_packed_count().unwrap(), 8487);
        assert_eq!(
            client.session_contract().local_output_count().unwrap(),
            2214
        );

        // V2 HELLO advertised carrot_parallax_v4214_bsd == PARALLAX_SPEC_SHA.
        let h_hello = Header::decode_version(
            client.transport.sent[0][..32].try_into().unwrap(),
            wire::Version::V2,
        )
        .unwrap();
        let hello_json: Value =
            serde_json::from_slice(&client.transport.sent[0][32..32 + h_hello.length as usize])
                .unwrap();
        assert_eq!(
            hello_json["client"]["carrot_parallax_v4214_bsd"],
            crate::parallax::PARALLAX_SPEC_SHA
        );

        // Real V2 frame sends all 8487 floats (33948 B) and receives 2,220 floats directly.
        let mut expected = vec![0.05_f32; crate::parallax::REPLY_FLOATS];
        expected[crate::parallax::PREFIX_FLOATS..crate::parallax::ACTION_END]
            .copy_from_slice(&[2.0, -0.35, 0.004, 0.0]);
        let seq = client.sequence + 1;
        client
            .transport
            .replies
            .push_back(reply(seq, 100, 0, &expected));
        let warped = vec![0_u8; contract::WARPED_BYTES];
        let mut packed = [0.0_f32; 8487];
        packed[8] = 1.0;
        packed[12..].copy_from_slice(&crate::parallax::encode_motion_with_blindspots(
            2,
            15.0,
            0.002,
            false,
            true,
            100,
            30_000_000_000,
            [true, false],
        ));
        let sent_idx = client.transport.sent.len();
        let out = client
            .infer_inner(
                100,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(2)).unwrap(),
                true,
            )
            .unwrap();
        assert_eq!(out, expected);
        let h_inf = Header::decode_version(
            client.transport.sent[sent_idx][..32].try_into().unwrap(),
            wire::Version::V2,
        )
        .unwrap();
        assert_eq!(h_inf.length as usize, 8 + contract::WARPED_BYTES + 8487 * 4);
        let signals = 32 + 8 + contract::WARPED_BYTES + (12 + 3) * 4;
        assert_eq!(
            wire::word(&client.transport.sent[sent_idx], signals),
            6f32.to_bits()
        );
    }

    #[test]
    fn noo_release_is_not_sent_to_a_v3_boot_gate() {
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        let hello = json!({"protocol":3,"carrot_host":"jetson","carrot_boot_update_v1":true});
        let mut client = Client::app(
            AppWire {
                version: wire::Version::V3,
                replies: VecDeque::from([json_reply(2, 1, hello)]),
                sent: vec![],
                closed: false,
            },
            cache,
        );
        assert!(matches!(
            client.connect_app_policy(true, false),
            Err(Error::Contract(
                "NOO v8 release requires a v2 Springbok selection"
            ))
        ));
        assert_eq!(client.transport.sent.len(), 1);
    }

    #[test]
    fn noo_requires_a_distinct_v2_capability_and_compacts_map_pixels() {
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        crate::jetson_pick::save(&cache, openpilot_ssikssik::catalog::SPRINGBOCK_SHA).unwrap();
        let spec: Value = serde_json::from_slice(crate::parallax::PARALLAX_SPEC_JSON).unwrap();
        assert!(
            crate::session_contract::SessionContract::parse(spec.clone(), wire::Version::V3)
                .unwrap()
                .with_noo_v8()
                .is_err()
        );
        for capability in [
            crate::parallax::CAPABILITY,
            "carrot_springbock_noo_v8_px407_grid8",
            crate::noo_v8::CAPABILITY,
        ] {
            let mut hello = json!({"protocol":2,"backend":"trt","device":"NVIDIA Orin",
                "carrot_host":"jetson","stateful_v2":true,"loaded":crate::parallax::PARALLAX_SHA});
            hello[capability] = json!(crate::parallax::PARALLAX_SPEC_SHA);
            let mut replies = VecDeque::from([
                json_reply(2, 1, hello),
                json_reply(
                    4,
                    2,
                    json!({
                        "state":"ready","sha256":crate::parallax::PARALLAX_SHA,"spec":spec
                    }),
                ),
            ]);
            let output = vec![0.; crate::parallax::REPLY_FLOATS];
            for frame in 0..10 {
                replies.push_back(reply(3 + frame, frame, 0, &output));
            }
            let mut client = Client::app(
                AppWire {
                    version: wire::Version::V2,
                    replies,
                    sent: vec![],
                    closed: false,
                },
                cache.clone(),
            );
            client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
            let result = client.connect_app_policy(true, false);
            // USB frames include transport padding after the declared payload.
            let size_of = |frame: &[u8]| {
                32 + Header::decode_version(frame[..32].try_into().unwrap(), wire::Version::V2)
                    .unwrap()
                    .length as usize
            };
            let hello = &client.transport.sent[0];
            let sent: Value = serde_json::from_slice(&hello[32..size_of(hello)]).unwrap();
            assert_eq!(
                sent["client"][crate::noo_v8::CAPABILITY],
                crate::parallax::PARALLAX_SPEC_SHA
            );
            assert!(sent["client"].get(crate::parallax::CAPABILITY).is_none());
            if capability != crate::noo_v8::CAPABILITY {
                assert!(matches!(
                    result,
                    Err(Error::Contract("NOO v8 requires the signed Jetson v2 host"))
                ));
                continue;
            }
            result.unwrap();
            assert!(client.session_contract().noo_v8);
            assert_eq!(
                client.session_contract().wire_packed_count().unwrap(),
                crate::noo_v8::PIXELS
            );
            assert_eq!(
                client.status.lock().unwrap()["model"],
                "Springbok NOO v8 / Parallax V4.2.14"
            );
            assert_eq!(client.status.lock().unwrap()["noo_v8"], true);
            assert!(!client.orin_model_changed());
            let size = 32 + 8 + contract::WARPED_BYTES + crate::noo_v8::PIXELS * 4;
            assert_eq!(size_of(client.transport.sent.last().unwrap()), size);
            let mut packed = vec![0.; client.session_contract().packed_count()];
            packed[crate::noo_v8::SPEED + 4] = 77.;
            packed[crate::noo_v8::PIXELS] = 0x12abu16 as f32;
            client
                .transport
                .replies
                .push_back(reply(client.sequence + 1, 100, 0, &output));
            client
                .infer_inner(
                    100,
                    &vec![0; contract::WARPED_BYTES],
                    &packed,
                    Deadline::after(Duration::from_secs(2)).unwrap(),
                    true,
                )
                .unwrap();
            let request = client.transport.sent.last().unwrap();
            assert_eq!(size_of(request), size + 65536);
            assert!(client.last_map_valid());
            assert_eq!(&request[size..size + 2], &[0xab, 0x12]);
        }
    }

    #[test]
    fn owner_rpc_shared_input_parallax_roundtrip_and_hello_validation() {
        struct MockParallaxBackend {
            contract: crate::session_contract::SessionContract,
        }
        impl Backend for MockParallaxBackend {
            fn session_contract(&self) -> &crate::session_contract::SessionContract {
                &self.contract
            }
            fn connect(&mut self) -> Result<Identity, Error> {
                Ok(Identity::new())
            }
            fn infer(
                &mut self,
                _frame: u32,
                _warped: &[u8],
                packed: &[f32],
                _deadline: Deadline,
                _reset: bool,
            ) -> Result<Vec<f32>, Error> {
                assert_eq!(packed.len(), self.contract.packed_count());
                if self.contract.orin_noo_v8() {
                    assert_eq!(packed[crate::noo_v8::PIXELS], 123.);
                }
                let mut out = vec![0.0_f32; crate::parallax::REPLY_FLOATS];
                out[crate::parallax::PREFIX_FLOATS] = packed[12];
                out[crate::parallax::PREFIX_FLOATS + 1] = -0.25;
                out[crate::parallax::PREFIX_FLOATS + 2] = 0.003;
                out[crate::parallax::PREFIX_FLOATS + 3] = 0.0;
                Ok(out)
            }
            fn dead(&self) -> bool {
                false
            }
            fn close(&mut self) {}
        }

        let dir = tempfile::tempdir().unwrap();
        let sock = dir.path().join("parallax.sock");
        let spec_val: Value = serde_json::from_slice(crate::parallax::PARALLAX_SPEC_JSON).unwrap();
        let contract =
            crate::session_contract::SessionContract::parse(spec_val.clone(), wire::Version::V3)
                .unwrap();
        let mut server =
            crate::owner::Server::spawn(MockParallaxBackend { contract }, &sock).unwrap();
        for _ in 0..100 {
            if server.ready.load(std::sync::atomic::Ordering::Acquire) {
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(server.ready.load(std::sync::atomic::Ordering::Acquire));

        let mut proxy = rpc::ProxyClient::connect(&sock).unwrap();
        assert!(proxy.session.spec.is_parallax());
        assert_eq!(
            proxy.session.packed_count(),
            8487 + crate::parallax::WIDE_WORDS
        );
        let warped = vec![1_u8; contract::WARPED_BYTES];
        let mut packed = vec![0.0_f32; 8487 + crate::parallax::WIDE_WORDS];
        packed[8] = 1.0;
        packed[12..8487].copy_from_slice(&crate::parallax::encode_motion(
            2,
            12.0,
            0.0,
            false,
            false,
            7,
            21_000_000_000,
        ));
        let out = proxy
            .infer(
                7,
                &warped,
                &packed,
                Deadline::after(Duration::from_millis(120)).unwrap(),
                true,
            )
            .unwrap();
        assert_eq!(out.len(), crate::parallax::REPLY_FLOATS);
        assert_eq!(
            &out[crate::parallax::PREFIX_FLOATS..crate::parallax::ACTION_END],
            &[2.0, -0.25, 0.003, 0.0]
        );
        proxy.close();
        server.stop(Duration::from_secs(2)).unwrap();

        let contract =
            crate::session_contract::SessionContract::parse(spec_val.clone(), wire::Version::V3)
                .unwrap();
        assert!(contract
            .clone()
            .with_orin_noo_v8(crate::parallax::PARALLAX_SPEC_SHA)
            .is_err());
        let contract = contract
            .with_orin_noo_v8(crate::parallax::PARALLAX_SHA)
            .unwrap();
        let sock = dir.path().join("v8.sock");
        let mut server =
            crate::owner::Server::spawn(MockParallaxBackend { contract }, &sock).unwrap();
        for _ in 0..100 {
            if server.ready.load(std::sync::atomic::Ordering::Acquire) {
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        let mut proxy = rpc::ProxyClient::connect(&sock).unwrap();
        assert!(proxy.session.orin_noo_v8());
        assert_eq!(
            proxy.session.packed_count(),
            crate::noo_v8::PACKED + crate::parallax::WIDE_WORDS
        );
        let mut packed = vec![0.; crate::noo_v8::PACKED + crate::parallax::WIDE_WORDS];
        crate::noo_v8::warmup_input(&mut packed, 7);
        packed[crate::noo_v8::SPEED + 4] = 1.;
        packed[crate::noo_v8::PIXELS] = 123.;
        let out = proxy
            .infer(
                7,
                &warped,
                &packed,
                Deadline::after(Duration::from_millis(120)).unwrap(),
                true,
            )
            .unwrap();
        assert_eq!(out[crate::parallax::PREFIX_FLOATS], 2.);
        proxy.close();
        server.stop(Duration::from_secs(2)).unwrap();

        // ProxyClient rejects a Parallax Hello that lacks `carrot_parallax_v4214_bsd`.
        let (mut server_stream, client_stream) = std::os::unix::net::UnixStream::pair().unwrap();
        let handle = std::thread::spawn(move || {
            let dl = Deadline::after(Duration::from_secs(2)).unwrap();
            let req = rpc::recv_packet(&mut server_stream, dl).unwrap();
            assert_eq!(req, b"H");
            let bad_hello = rpc::Hello {
                ready: true,
                generation: rpc::encode_generation([0xaa; 16]),
                spec: spec_val,
                identity: Identity::new(),
                protocol: 3,
                shared_input: false,
                map_status_v1: false,
                parallax: None,
                noo_v8: None,
                ssikssik_noo_v8: None,
            };
            let mut reply = vec![b'J'];
            reply.extend(serde_json::to_vec(&bad_hello).unwrap());
            rpc::send_packet(&mut server_stream, &reply, dl).unwrap();
        });
        assert!(rpc::ProxyClient::from_stream(client_stream).is_err());
        handle.join().unwrap();
    }
}
