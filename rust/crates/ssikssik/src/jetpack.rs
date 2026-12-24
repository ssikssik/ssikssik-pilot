//! The JetPack 7.2.2 button: one request file from the web to the USB owner,
//! and the Jetson's last answer on the way back.
use crate::jetson_version;
use serde_json::{json, Value};
use std::{fs, path::Path};

pub const REQUEST_PATH: &str = "/dev/shm/ssikssik-jetpack-request";
/// Next to server-version.json.
pub const RECORD: &str = "jetpack.json";
/// Next to the record: the user declined the cellular download. The Jetson
/// gives up by itself after ten minutes without the consent.
const DECLINED: &str = "jetpack-declined";
pub const STATUS: &str = "start jetpack-status-1";
pub const START: &str = "start jetpack-7.2.2-1";
/// The same for a server that can download through the comma.
pub const STATUS_USB: &str = "start jetpack-status-2";
pub const START_USB: &str = "start jetpack-7.2.2-2";
pub const TARGET: &str = "7.2.2";
const TARGET_L4T: &str = "39.2.2";
const REQUEST_NS: u64 = 600_000_000_000;
/// Without news for this long the Jetson is no longer assumed to be busy.
const STALE_S: u64 = 7200;
const PHASES: [&str; 7] = [
    "check", "confirm", "download", "ready", "install", "reboot", "finish",
];
const ERRORS: [&str; 10] = [
    "board", "version", "space", "network", "data", "plan", "packages", "server", "install",
    "internal",
];

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Report {
    pub l4t: String,
    pub phase: String,
    pub percent: u16,
    pub error: String,
    /// The Jetson wants the comma's connection.
    pub usb: bool,
    /// Still to download, for the user's consent.
    pub mb: u32,
}

fn release(l4t: &str) -> Option<&'static str> {
    match l4t {
        "39.2.1" => Some("7.2.1"),
        TARGET_L4T => Some(TARGET),
        _ => None,
    }
}

fn is_active(phase: &str) -> bool {
    PHASES.contains(&phase)
}

impl Report {
    /// `jetpack <L4T> <phase> <permille> <reason> [<usb|-> <MB>]`.
    pub fn parse(reply: &str) -> Option<Self> {
        let mut parts = reply.strip_prefix("jetpack ")?.split(' ');
        let (l4t, phase, permille, error) =
            (parts.next()?, parts.next()?, parts.next()?, parts.next()?);
        let version =
            l4t == "-" || (l4t.len() <= 20 && l4t.bytes().all(|b| b.is_ascii_digit() || b == b'.'));
        let (usb, mb) = match (parts.next(), parts.next()) {
            (None, _) => (false, 0),
            (Some(route), Some(mb)) if matches!(route, "usb" | "-") => {
                (route == "usb", mb.parse().ok().filter(|v| *v <= 1_000_000)?)
            }
            _ => return None,
        };
        if parts.next().is_some()
            || !version
            || !(is_active(phase) || matches!(phase, "idle" | "done" | "failed"))
        {
            return None;
        }
        Some(Self {
            l4t: l4t.into(),
            phase: phase.into(),
            percent: permille.parse::<u16>().ok().filter(|v| *v <= 1000)? / 10,
            error: if ERRORS.contains(&error) { error } else { "" }.into(),
            usb,
            mb,
        })
    }

    pub fn failed(record: &Value) -> Self {
        Self {
            l4t: record["l4t"].as_str().unwrap_or("-").into(),
            phase: "failed".into(),
            percent: 0,
            error: "internal".into(),
            usb: false,
            mb: 0,
        }
    }

    pub fn active(&self) -> bool {
        is_active(&self.phase)
    }

    pub fn record(&self, checked: u64) -> Value {
        json!({"l4t": self.l4t, "phase": self.phase, "percent": self.percent, "error": self.error, "mb": self.mb, "checked": checked})
    }
}

/// The Jetson still has work to do, as far as the comma knows.
pub fn active(record: &Value) -> bool {
    record["phase"].as_str().is_some_and(is_active)
}

/// Its packages are being replaced. No model may run on it now.
pub fn changing(record: &Value, now: u64) -> bool {
    matches!(
        record["phase"].as_str(),
        Some("install" | "reboot" | "finish")
    ) && fresh(record, now)
}

/// The TensorRT 11 server runs and the Jetson has confirmed the end.
pub fn finished(record: &Value) -> bool {
    record["l4t"] == TARGET_L4T && !active(record)
}

fn fresh(record: &Value, now: u64) -> bool {
    record["checked"]
        .as_u64()
        .is_some_and(|at| now.abs_diff(at) < STALE_S)
}

/// The open question was answered with no. Only a new press asks again.
pub fn declined(path: &Path, record: &Value) -> bool {
    (record["phase"] == "confirm" || (record["phase"] == "failed" && record["error"] == "data"))
        && path.with_file_name(DECLINED).exists()
}

/// `path` is the record or a file next to it.
pub fn decline(path: &Path, declined: bool) -> std::io::Result<()> {
    let path = path.with_file_name(DECLINED);
    if declined {
        return fs::write(path, "");
    }
    match fs::remove_file(path) {
        Err(error) if error.kind() != std::io::ErrorKind::NotFound => Err(error),
        _ => Ok(()),
    }
}

/// `now_ns` is the monotonic clock both processes share. Only `cellular`
/// agrees to the download over the comma's mobile data.
pub fn request(path: &Path, now_ns: u64, cellular: bool) -> std::io::Result<()> {
    let tmp = path.with_extension("tmp");
    fs::write(
        &tmp,
        format!("{now_ns}{}", if cellular { " cellular" } else { "" }),
    )?;
    fs::rename(tmp, path)
}

pub fn accepted_cellular(path: &Path, now_ns: u64) -> bool {
    requested(path, now_ns)
        && fs::read_to_string(path).is_ok_and(|text| text.ends_with(" cellular"))
}

pub fn requested(path: &Path, now_ns: u64) -> bool {
    fs::read_to_string(path)
        .ok()
        .and_then(|text| text.split(' ').next()?.trim().parse::<u64>().ok())
        .and_then(|at| now_ns.checked_sub(at))
        .is_some_and(|age| age < REQUEST_NS)
}

pub fn clear_request(path: &Path) {
    let _ = fs::remove_file(path);
}

/// The next packet after `report` answered `line`, or None to go on with the
/// model. A press starts the work once: it never outlives another answer.
pub fn next(line: &str, report: &Report, trt11: bool, requested: bool) -> Option<&'static str> {
    let (status, start) = if matches!(line, STATUS_USB | START_USB) {
        (STATUS_USB, START_USB)
    } else {
        (STATUS, START)
    };
    if report.active() {
        Some(status)
    } else {
        (line == status && requested && !trt11).then_some(start)
    }
}

/// What the web shows below the server version. `server` is server-version.json.
pub fn view(
    record: &Value,
    server: &Value,
    requested: bool,
    declined: bool,
    now: u64,
) -> Option<Value> {
    let trt11 = server["trt11"] == true;
    if !jetson_version::jetpack(server["version"].as_str()?) {
        return None;
    }
    let version = release(record["l4t"].as_str().unwrap_or_default());
    let running = active(record) && !declined;
    let state = if running && fresh(record, now) {
        record["phase"].as_str()?
    } else if trt11 {
        return Some(
            json!({"state": "current", "version": TARGET, "target": TARGET, "can_start": false}),
        );
    } else if requested {
        "requested"
    } else if running {
        "lost"
    } else if record["phase"] == "failed" && !declined {
        "failed"
    } else if version.is_some() {
        "available"
    } else {
        // Another JetPack release, or not reported yet.
        return None;
    };
    Some(json!({
        "state": state,
        "version": version,
        "target": TARGET,
        "percent": record["percent"],
        "error": record["error"],
        "mb": record["mb"],
        "can_start": matches!(state, "available" | "failed" | "lost") || (state == "confirm" && !requested),
        "can_cancel": state == "confirm" && !requested,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    const SERVER: &str = "0.11.2-ssikssik-0.9.4e";

    #[test]
    fn only_complete_known_answers_are_accepted() {
        let report = Report::parse("jetpack 39.2.1 download 456 -").unwrap();
        assert!(report.active() && report.percent == 45 && report.error.is_empty());
        let report = Report::parse("jetpack 39.2.1 failed 0 space").unwrap();
        assert!(!report.active() && report.error == "space");
        assert_eq!(Report::parse("jetpack - idle 0 other").unwrap().error, "");
        let report = Report::parse("jetpack 39.2.1 confirm 0 - usb 2900").unwrap();
        assert!(report.active() && report.usb && report.record(1)["mb"] == 2900);
        assert!(!Report::parse("jetpack 39.2.1 check 0 - - 0").unwrap().usb);
        for bad in [
            "",
            "failed",
            "busy",
            "jetpack 39.2.1 idle 0",
            "jetpack 39.2.1 idle 0 - x",
            "jetpack 39.2.1 idle 1001 -",
            "jetpack 39.2.1 idle x -",
            "jetpack 39.2.1 erase 0 -",
            "jetpack <b> idle 0 -",
            "jetpack 39.2.1 confirm 0 - usb",
            "jetpack 39.2.1 confirm 0 - lte 5",
            "jetpack 39.2.1 confirm 0 - usb -5",
            "jetpack 39.2.1 confirm 0 - usb 5 x",
        ] {
            assert_eq!(Report::parse(bad), None, "{bad}");
        }
    }

    #[test]
    fn a_press_starts_once_and_running_work_is_followed_to_the_end() {
        let idle = Report::parse("jetpack 39.2.1 idle 0 -").unwrap();
        let busy = Report::parse("jetpack 39.2.1 ready 0 -").unwrap();
        let failed = Report::failed(&json!({"l4t": "39.2.1"}));
        assert_eq!(next(STATUS, &idle, false, false), None);
        assert_eq!(next(STATUS, &idle, false, true), Some(START));
        assert_eq!(next(STATUS, &failed, false, true), Some(START));
        assert_eq!(next(STATUS, &idle, true, true), None);
        assert_eq!(next(START, &failed, false, true), None);
        for line in [STATUS, START] {
            assert_eq!(next(line, &busy, false, true), Some(STATUS));
        }
        assert_eq!(next(STATUS_USB, &idle, false, true), Some(START_USB));
        assert_eq!(next(START_USB, &idle, false, true), None);
        assert_eq!(next(START_USB, &busy, false, true), Some(STATUS_USB));
    }

    #[test]
    fn a_request_expires_and_never_survives_a_clock_reset() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("request");
        assert!(!requested(&path, 5));
        request(&path, 1000, false).unwrap();
        assert!(!accepted_cellular(&path, 1000));
        assert!(requested(&path, 1000) && requested(&path, 999 + REQUEST_NS));
        assert!(!requested(&path, 1000 + REQUEST_NS) && !requested(&path, 999));
        request(&path, 1000, true).unwrap();
        assert!(requested(&path, 1000) && accepted_cellular(&path, 1000));
        assert!(!accepted_cellular(&path, 1000 + REQUEST_NS));
        clear_request(&path);
        assert!(!requested(&path, 1000) && !accepted_cellular(&path, 1000));
    }

    #[test]
    fn declining_mobile_data_offers_the_start_again() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(RECORD);
        let server = json!({"version": SERVER});
        let record = |reply: &str, checked| Report::parse(reply).unwrap().record(checked);
        let confirm = record("jetpack 39.2.1 confirm 0 - usb 4300", 100);
        let shown = |record: &Value, asked, now| {
            let v = view(record, &server, asked, declined(&path, record), now).unwrap();
            (
                v["state"].as_str().unwrap().to_owned(),
                v["can_start"] == true,
                v["can_cancel"] == true,
            )
        };
        assert_eq!(shown(&confirm, false, 100), ("confirm".into(), true, true));
        assert_eq!(shown(&confirm, true, 100), ("confirm".into(), false, false));
        decline(&path, true).unwrap();
        let expired = record("jetpack 39.2.1 failed 0 data - 0", 100);
        for record in [&confirm, &expired] {
            for now in [100, 100 + STALE_S] {
                assert_eq!(shown(record, false, now), ("available".into(), true, false));
            }
        }
        assert_eq!(shown(&confirm, true, 100).0, "requested");
        // It answers only that question.
        for (reply, state) in [
            ("jetpack 39.2.1 download 10 -", "download"),
            ("jetpack 39.2.1 failed 0 space", "failed"),
        ] {
            assert_eq!(shown(&record(reply, 100), false, 100).0, state);
        }
        decline(&path, false).unwrap();
        decline(&path, false).unwrap();
        assert_eq!(shown(&confirm, false, 100).0, "confirm");
    }

    #[test]
    fn web_offers_the_upgrade_only_when_the_jetson_can_take_it() {
        let server = json!({"version": SERVER});
        let record = |l4t: &str, phase: &str| {
            Report {
                l4t: l4t.into(),
                phase: phase.into(),
                percent: 7,
                error: String::new(),
                usb: false,
                mb: 0,
            }
            .record(100)
        };
        let state = |record: &Value, server: &Value, asked, now| {
            view(record, server, asked, false, now).map(|v| {
                (
                    v["state"].as_str().unwrap().to_owned(),
                    v["can_start"] == true,
                )
            })
        };
        let row = |name: &str, start| Some((name.to_owned(), start));
        let idle = record("39.2.1", "idle");
        assert_eq!(
            view(&idle, &server, false, false, 100).unwrap()["version"],
            "7.2.1"
        );
        assert_eq!(state(&idle, &server, false, 100), row("available", true));
        assert_eq!(state(&idle, &server, true, 100), row("requested", false));
        assert_eq!(state(&json!({}), &server, false, 100), None);
        assert_eq!(state(&record("39.3.0", "idle"), &server, false, 100), None);
        assert_eq!(
            state(
                &idle,
                &json!({"version": "0.11.2-ssikssik-0.9.4c"}),
                false,
                100
            ),
            None
        );
        assert_eq!(state(&idle, &json!({"version": null}), false, 100), None);
        assert_eq!(
            state(&record("39.2.1", "failed"), &server, false, 100),
            row("failed", true)
        );
        // The new packages without the new server: the button repeats the end.
        assert_eq!(
            state(&record("39.2.2", "failed"), &server, false, 100),
            row("failed", true)
        );
        for phase in PHASES {
            let running = record("39.2.1", phase);
            assert_eq!(state(&running, &server, true, 100), row(phase, false));
            assert_eq!(
                state(&running, &server, false, 100),
                row(phase, phase == "confirm")
            );
            assert_eq!(
                state(&running, &server, false, 100 + STALE_S),
                row("lost", true)
            );
            assert_eq!(
                changing(&running, 100),
                matches!(phase, "install" | "reboot" | "finish")
            );
            assert!(!changing(&running, 100 + STALE_S));
        }
        let new = json!({"version": "0.11.2-ssikssik-0.9.4f", "trt11": true});
        assert_eq!(
            state(&record("39.2.2", "finish"), &new, false, 100),
            row("finish", false)
        );
        assert_eq!(
            state(&record("39.2.2", "done"), &new, false, 100),
            row("current", false)
        );
        assert_eq!(state(&json!({}), &new, false, 100), row("current", false));
    }
}
