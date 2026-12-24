//! Parked USB requests for the Jetson's own JetPack upgrade. The Jetson does
//! all the work. The comma asks for it once and then only reads its state.
use super::{
    relay::{self, Relay},
    update::trt11_peer,
    Client, Transport,
};
use crate::Error;
use base64::{engine::general_purpose::STANDARD, Engine};
use openpilot_ssikssik::{
    jetpack::{self, Report},
    jetson_version,
};
use serde_json::{json, Value};
use std::{
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, AtomicU64, Ordering},
    time::Duration,
};

const CHECK_NS: u64 = 2_000_000_000;
const RECONNECT_NS: u64 = 30_000_000_000;
/// Enough for the reboot, when the Jetson cannot answer.
const AWAKE_NS: u64 = 900_000_000_000;
/// Both outlive a client: every step here ends in a new connection.
static CHECK_AT: AtomicU64 = AtomicU64::new(0);
static ACTIVE_AT: AtomicU64 = AtomicU64::new(0);
/// The user accepted cellular data for this upgrade. Survives a reconnect.
static CELLULAR_OK: AtomicBool = AtomicBool::new(false);

fn unix_now() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs()
}

/// Keep the USB owner awake for a pressed button and until the Jetson is back.
pub fn stay_awake() -> bool {
    let now = crate::now_ns();
    let active = ACTIVE_AT.load(Ordering::Acquire);
    (active != 0 && now.saturating_sub(active) < AWAKE_NS)
        || jetpack::requested(Path::new(jetpack::REQUEST_PATH), now)
}

impl<T: Transport> Client<T> {
    fn jetpack_record(&self) -> Option<(PathBuf, Value)> {
        let path = self.server_version_root()?.join(jetpack::RECORD);
        let record = super::read_server_version(&path);
        Some((path, record))
    }

    /// While its packages change, the old server may still answer. Drive on
    /// the internal model until the Jetson has restarted with the new one.
    pub(super) fn jetpack_in_the_way(&self, hello: &Value) -> bool {
        self.update_gate.is_some()
            && !trt11_peer(hello)
            && self
                .jetpack_record()
                .is_some_and(|(_, record)| jetpack::changing(&record, unix_now()))
    }

    /// The upgrade is served during HELLO, so it needs a new connection.
    pub(super) fn jetpack_due(&self) -> bool {
        let now = crate::now_ns();
        if !self.orin_peer
            || self.provisioning
            || now < CHECK_AT.load(Ordering::Acquire)
            || self.check_update_window().is_err()
        {
            return false;
        }
        let due = self.jetpack_record().is_some_and(|(path, record)| {
            let server = super::read_server_version(&path.with_file_name("server-version.json"));
            server["version"]
                .as_str()
                .is_some_and(jetson_version::jetpack)
                && ((jetpack::active(&record) && !jetpack::declined(&path, &record))
                    || jetpack::requested(Path::new(jetpack::REQUEST_PATH), now))
        });
        let wait = if due { RECONNECT_NS } else { CHECK_NS };
        CHECK_AT.store(now.saturating_add(wait), Ordering::Release);
        due
    }

    pub(super) fn serve_jetpack(&mut self, version: &str, trt11: bool) -> Result<(), Error> {
        self.serve_jetpack_with(version, trt11, Path::new(jetpack::REQUEST_PATH))
    }

    /// Every packet requires the parked window, so polling is also what tells
    /// the Jetson that it may install and reboot now.
    pub(super) fn serve_jetpack_with(
        &mut self,
        version: &str,
        trt11: bool,
        request: &Path,
    ) -> Result<(), Error> {
        if !jetson_version::jetpack(version) {
            return Ok(());
        }
        let Some((path, mut record)) = self.jetpack_record() else {
            return Ok(());
        };
        if trt11 && jetpack::finished(&record) {
            jetpack::clear_request(request);
            return Ok(());
        }
        let usb = jetson_version::jetpack_usb(version);
        let mut line = if usb {
            jetpack::STATUS_USB
        } else {
            jetpack::STATUS
        };
        loop {
            let reply = self.update_packet(line)?;
            let report = match Report::parse(&reply) {
                Some(report) => report,
                None if reply == "failed" => Report::failed(&record),
                // The Jetson builds an engine. Ask again on the next connection.
                None => return Ok(()),
            };
            Self::note_jetpack(&path, &mut record, &report)?;
            let requested = jetpack::requested(request, crate::now_ns());
            let next = jetpack::next(line, &report, trt11, requested);
            if let Some(start @ (jetpack::START | jetpack::START_USB)) = next {
                line = start;
                continue;
            }
            if !requested && jetpack::declined(&path, &record) {
                // Drive on: the Jetson only waits, and gives up by itself.
                ACTIVE_AT.store(0, Ordering::Release);
                return Ok(());
            }
            // A press during "confirm" can be the consent. The relay takes it.
            if report.phase != "confirm" {
                jetpack::clear_request(request);
            }
            let Some(next) = next else {
                return Ok(());
            };
            line = next;
            self.report("loading", "jetpack", None, None);
            if let Ok(mut status) = self.status.lock() {
                status["preparation"]["message"] = json!("JetPack 7.2.2 업데이트 중");
            }
            if report.usb {
                self.relay_jetpack(&path, &mut record, request)?;
            }
            for _ in 0..20 {
                std::thread::sleep(Duration::from_millis(100));
                self.check_update_window()?;
            }
        }
    }
    fn note_jetpack(path: &Path, record: &mut Value, report: &Report) -> Result<(), Error> {
        let next = report.record(unix_now());
        // Do not write the flash for every poll of a long step.
        let changed = ["l4t", "phase", "percent", "error", "mb"]
            .iter()
            .any(|key| next[*key] != record[*key]);
        if changed || next["checked"].as_u64() >= record["checked"].as_u64().map(|v| v + 60) {
            super::write_server_version(path, &next)?;
            *record = next;
        }
        let active = report.active();
        ACTIVE_AT.store(if active { crate::now_ns() } else { 0 }, Ordering::Release);
        if !active {
            CELLULAR_OK.store(false, Ordering::Release);
        }
        Ok(())
    }

    /// Carry the Jetson's downloads until it no longer needs them. Leaving
    /// Park, or any other end of the update window, drops every connection.
    fn relay_jetpack(
        &mut self,
        path: &Path,
        record: &mut Value,
        request: &Path,
    ) -> Result<(), Error> {
        let mut relay = Relay::default();
        let mut reply = self.update_packet("start jetpack-net-1")?;
        loop {
            // "failed": the helper ended. The normal poll decides what is next.
            let Some(report) = Report::parse(&reply) else {
                return Ok(());
            };
            Self::note_jetpack(path, record, &report)?;
            if !report.usb {
                return Ok(());
            }
            if jetpack::declined(path, record) {
                return Ok(());
            }
            let cellular = relay::cellular();
            if report.phase == "confirm" {
                if jetpack::accepted_cellular(request, crate::now_ns()) {
                    CELLULAR_OK.store(true, Ordering::Release);
                }
                // A plain start only opens the question again.
                jetpack::clear_request(request);
                if !cellular || CELLULAR_OK.load(Ordering::Acquire) {
                    self.update_packet("approve")?;
                }
            }
            // The package lists are small. Everything else needs the consent.
            relay
                .allow(!cellular || report.phase == "check" || CELLULAR_OK.load(Ordering::Acquire));
            let end = crate::now_ns() + CHECK_NS;
            while crate::now_ns() < end {
                let line = format!("net {}", STANDARD.encode(relay.collect()));
                let reply = self.update_packet(&line)?;
                let Some(data) = reply.strip_prefix("net ") else {
                    return Ok(());
                };
                let data = STANDARD
                    .decode(data)
                    .map_err(|_| Error::Contract("invalid Jetson relay data"))?;
                relay.handle(&data)?;
            }
            reply = self.update_packet("status")?;
        }
    }
}
