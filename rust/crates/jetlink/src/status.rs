//! Source display status: saved HELLO is identity; only fresh telemetry is health.
use crate::peer::{self, Kind};
use serde::Serialize;
use serde_json::{json, Value};
use std::{fs, net::IpAddr, path::Path};
pub const LINK_STATUS: &str = "/dev/shm/carrot-jetlink.json";
pub const MODEL_STATUS: &str = "/dev/shm/carrot-jetlink-model.json";
pub const RECOVERY_STATUS: &str = "/dev/shm/carrot-egpu-recovery.json";
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Badge {
    pub text: String,
    pub style: String,
}
impl Badge {
    fn new(text: impl Into<String>, style: &str) -> Self {
        Self {
            text: text.into(),
            style: style.into(),
        }
    }
}
fn numeric(value: &Value) -> Option<f64> {
    value
        .as_f64()
        .or_else(|| value.as_bool().map(|value| if value { 1. } else { 0. }))
}
fn float(value: &Value) -> Option<f64> {
    numeric(value).or_else(|| openpilot_runtime_core::python_float::parse(value.as_str()?))
}
fn truth(value: &Value) -> bool {
    match value {
        Value::Null => false,
        Value::Bool(value) => *value,
        Value::Number(_) => numeric(value) != Some(0.),
        Value::String(value) => !value.is_empty(),
        Value::Array(value) => !value.is_empty(),
        Value::Object(value) => !value.is_empty(),
    }
}
fn text(value: &Value) -> String {
    match value {
        Value::String(value) => value.clone(),
        Value::Null => "None".into(),
        Value::Bool(true) => "True".into(),
        Value::Bool(false) => "False".into(),
        _ => value.to_string(),
    }
}
fn limited(value: &Value) -> String {
    text(value).chars().take(240).collect()
}
pub fn read_json(path: &Path) -> Value {
    fs::read(path)
        .ok()
        .and_then(|data| serde_json::from_slice::<Value>(&data).ok())
        .filter(Value::is_object)
        .unwrap_or_else(|| json!({}))
}
/// Written within the last 3 s. Callers sample `now` before reading, so a
/// concurrent atomic replacement can carry a timestamp up to that read later
/// than `now` (carrot d3268a253); such a report is fresh, not stale. Status
/// files live in /dev/shm, so no earlier boot's clock can appear here.
pub fn fresh(value: &Value, now: f64) -> bool {
    numeric(&value["updated"]).is_some_and(|updated| (-1. ..3.).contains(&(now - updated)))
}
pub fn read_fresh(path: &Path, now: f64) -> Value {
    let value = read_json(path);
    if fresh(&value, now) {
        value
    } else {
        json!({})
    }
}
/// Whether the Jetlink model is the one driving now.
pub fn model_active(path: &Path, now: f64) -> bool {
    read_fresh(path, now)["active"] == true
}
pub fn read_recovery(path: &Path, now: f64) -> Value {
    let value = read_fresh(path, now);
    if matches!(
        value["state"].as_str(),
        Some("waiting" | "recovering" | "ready" | "stopped")
    ) {
        value
    } else {
        json!({})
    }
}
pub fn read_delivery(cache: &Path) -> Value {
    let value = read_json(&cache.join("status.json"));
    if numeric(&value["schema_version"]) == Some(1.)
        && matches!(
            value["state"].as_str(),
            Some(
                "checking"
                    | "downloading"
                    | "verifying"
                    | "ready"
                    | "waiting_for_ignition"
                    | "compiling"
                    | "compiled"
                    | "error"
                    | "waiting_for_network"
                    | "installing"
                    | "installed"
            )
        )
    {
        value
    } else {
        json!({})
    }
}
pub fn recovery_badge(value: &Value) -> Option<Badge> {
    Some(match value["state"].as_str()? {
        "waiting" | "recovering" => Badge::new("eGPU RETRY", "loading"),
        "ready" => Badge::new("eGPU READY", "ready"),
        "stopped" => Badge::new("eGPU ERROR", "error"),
        _ => return None,
    })
}
pub fn delivery_badge(value: &Value) -> Option<Badge> {
    Some(match value["state"].as_str()? {
        "waiting_for_network" => Badge::new(
            if value["error_code"] == "clock" {
                "eGPU CLOCK"
            } else {
                "eGPU NET"
            },
            "loading",
        ),
        "downloading" | "verifying" | "installing" => Badge::new("eGPU SETUP", "loading"),
        "installed" => Badge::new("eGPU NEXT", "ready"),
        "error" => Badge::new(
            if value["error_code"] == "rejected" {
                "eGPU FILE"
            } else {
                "eGPU ERROR"
            },
            "error",
        ),
        _ => return None,
    })
}
pub fn update_badge(value: &Value) -> Badge {
    match value["state"].as_str() {
        Some("waiting_internet") => {
            Badge::new("Jetson 업데이트 필요 · 인터넷 연결 대기", "loading")
        }
        Some("downloading") => {
            let percent = numeric(&value["fraction"])
                .filter(|value| (0. ..=1.).contains(value))
                .map_or_else(String::new, |value| {
                    format!(
                        " {:.0}%",
                        if value == 0. {
                            0.
                        } else {
                            (value * 100.).trunc()
                        }
                    )
                });
            Badge::new(format!("Jetson 업데이트 다운로드 중{percent}"), "loading")
        }
        Some("verifying") => Badge::new("Jetson 업데이트 검증·적용 중", "loading"),
        Some("failed") => Badge::new("Jetson 업데이트 실패 · 재시도 대기", "error"),
        _ => Badge::new("Jetson 업데이트 확인 중", "loading"),
    }
}
pub fn model_name(sha256: &str) -> String {
    match sha256 {
        "09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec" => "Cinque v2".into(),
        crate::contract::SHA256 => "Native Cinque v3".into(),
        _ => openpilot_ssikssik::catalog::model_with_additions(None, sha256)
            .filter(|entry| entry.sha == sha256)
            .map(|entry| entry.name)
            .unwrap_or_else(|| {
                format!("App model {}", sha256.chars().take(12).collect::<String>())
            }),
    }
}

pub fn host_label(value: &Value, mode: &str) -> &'static str {
    if !value.is_object() {
        return "Jetlink";
    }
    let mode = if mode == "auto" {
        match peer::classify(value, "usb") {
            Some(Kind::Mac) => "usb",
            Some(Kind::Android) => "android",
            _ => "auto",
        }
    } else {
        mode
    };
    if mode == "ios" && peer::classify(value, "tcp") == Some(Kind::Ios) {
        return "iOS";
    }
    if mode == "android" && peer::classify(value, "usb") == Some(Kind::Android) {
        return "Android";
    }
    match value["carrot_host"].as_str() {
        Some("jetson") => return "jetSON",
        Some("mac") => return "MAC",
        _ => {}
    }
    if value["backend"] == "trt"
        && text(value.get("device").unwrap_or(&Value::String(String::new())))
            .to_lowercase()
            .contains("orin")
    {
        return "jetSON";
    }
    if mode == "usb" && peer::classify(value, "usb") == Some(Kind::Mac) {
        return "MAC";
    }
    "Jetlink"
}
#[derive(Clone, Debug, Serialize)]
pub struct Diagnostics {
    pub label: String,
    pub state: String,
    pub severity: String,
    pub reason: String,
    pub addresses: Vec<String>,
    pub reports_ip: bool,
    pub temp_c: Option<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gpu_load_pct: Option<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gpu_clock_mhz: Option<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub power_w: Option<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fan_rpm: Option<Value>,
    pub active: bool,
    pub fresh: bool,
    /// The model the host serves or prepares, for the web's model library.
    pub sha256: Option<String>,
    /// The connected session negotiated NOO v8. The SHA is the same without it.
    pub noo_v8: bool,
    /// Download/upload/build progress while preparing it.
    pub preparation: Value,
}
pub fn diagnostics(saved: &Value, link: &Value, model: &Value, now: f64) -> Option<Diagnostics> {
    if !truth(&saved["peer"])
        && !matches!(
            saved["state"].as_str(),
            Some("connecting" | "loading" | "retrying" | "blocked")
        )
        && !truth(&model["active"])
    {
        return None;
    }
    let mut result = Diagnostics {
        label: host_label(&saved["peer"], saved["transport"].as_str().unwrap_or("usb")).into(),
        state: link["state"].as_str().unwrap_or("disconnected").into(),
        severity: "unknown".into(),
        reason: String::new(),
        addresses: Vec::new(),
        reports_ip: false,
        temp_c: None,
        gpu_load_pct: None,
        gpu_clock_mhz: None,
        power_w: None,
        fan_rpm: None,
        active: truth(&model["active"]),
        fresh: false,
        sha256: link["sha256"]
            .as_str()
            .filter(|sha| sha.len() == 64 && sha.bytes().all(|b| b.is_ascii_hexdigit()))
            .map(str::to_owned),
        noo_v8: link["state"] == "ready" && link["noo_v8"] == true,
        preparation: if link["state"] == "loading" {
            let item = &link["preparation"];
            serde_json::json!({
                "stage": item["stage"].as_str().map(|v| v.chars().take(40).collect::<String>()),
                "step": item["step"].as_str().filter(|v| matches!(*v, "download" | "build" | "check" | "server-download" | "server-upload")),
                "fraction": item["fraction"].as_f64().filter(|v| (0. ..=1.).contains(v)),
                "message": item["message"].as_str().map(|v| v.chars().take(200).collect::<String>()),
                "elapsed_s": item["started"].as_f64().map(|v| now - v).filter(|v| *v >= 0.).map(|v| v as u64),
                "limit_s": item["limit_s"].as_u64(),
            })
        } else {
            Value::Null
        },
    };
    if link["state"] == "updating" && result.label == "jetSON" {
        let badge = update_badge(&link["host_update"]);
        result.severity = if badge.style == "error" {
            "error"
        } else {
            "warning"
        }
        .into();
        result.reason = badge.text;
        result.fresh = true;
        result.active = false;
        return Some(result);
    }
    let error = if !truth(&model["active"]) && truth(&model["error"]) {
        limited(&model["error"])
    } else {
        String::new()
    };
    if !error.is_empty() {
        result.severity = "error".into();
        result.reason = error.clone();
    }
    if link["state"] == "waiting" && !truth(&model["active"]) && error.is_empty() {
        result.reason = "Host not connected".into();
        return Some(result);
    }
    if matches!(
        result.state.as_str(),
        "retrying" | "stopped" | "disconnected" | "waiting" | "blocked"
    ) {
        result.severity = "error".into();
        result.reason = if truth(&link["error"]) {
            limited(&link["error"])
        } else {
            "Host connection unavailable".into()
        };
        return Some(result);
    }
    let health = &link["telemetry"]["carrot_health"];
    let fresh_health = float(&link["telemetry_updated"])
        .zip(float(&health["age_s"]))
        .is_some_and(|(updated, health_age)| {
            health_age.is_finite()
                && health_age >= 0.
                && updated.is_finite()
                && now - updated >= -1.
                && (-1. ..3.).contains(&(now - updated + health_age))
        });
    if !fresh_health {
        return Some(result);
    }
    result.fresh = true;
    result.severity = health["severity"]
        .as_str()
        .filter(|value| matches!(*value, "ok" | "warning" | "error" | "unknown"))
        .unwrap_or("unknown")
        .into();
    result.reason = health.get("reason").map_or_else(String::new, limited);
    if numeric(&health["temp_c"])
        .is_some_and(|value| value.is_finite() && (-20. ..=150.).contains(&value))
    {
        result.temp_c = Some(health["temp_c"].clone());
    }
    if health["gpu_load_pct"]
        .as_f64()
        .is_some_and(|value| value.is_finite() && (0. ..=100.).contains(&value))
    {
        result.gpu_load_pct = Some(health["gpu_load_pct"].clone());
    }
    if health["gpu_clock_mhz"]
        .as_f64()
        .is_some_and(|value| value.is_finite() && value > 0. && value <= 10000.)
    {
        result.gpu_clock_mhz = Some(health["gpu_clock_mhz"].clone());
    }
    if health["power_w"]
        .as_f64()
        .is_some_and(|value| value.is_finite() && value > 0. && value <= 500.)
    {
        result.power_w = Some(health["power_w"].clone());
    }
    if health["fan_rpm"]
        .as_f64()
        .is_some_and(|value| value.is_finite() && (0. ..=50000.).contains(&value))
    {
        result.fan_rpm = Some(health["fan_rpm"].clone());
    }
    result.reports_ip = health.get("addresses").is_some();
    if let Some(entries) = health["addresses"].as_array() {
        for entry in entries.iter().take(8) {
            let address = entry["address"]
                .as_str()
                .and_then(|value| value.parse::<IpAddr>().ok())
                .or_else(|| {
                    entry["address"]
                        .as_u64()
                        .and_then(|value| u32::try_from(value).ok())
                        .map(|value| IpAddr::V4(value.into()))
                });
            if let Some(address) = address {
                let local = match address {
                    IpAddr::V4(value) => value.is_link_local(),
                    IpAddr::V6(value) => value.is_unicast_link_local(),
                };
                if !address.is_loopback() && !address.is_unspecified() && !local {
                    result.addresses.push(address.to_string());
                }
            }
        }
    }
    if !error.is_empty() {
        result.severity = "error".into();
        result.reason = error;
    }
    Some(result)
}
pub fn badge(saved: &Value, link: &Value, model: &Value, now: f64) -> Option<Badge> {
    let mut label =
        host_label(&link["peer"], link["transport"].as_str().unwrap_or("usb")).to_owned();
    if link["state"] == "updating" && label == "jetSON" {
        return Some(update_badge(&link["host_update"]));
    }
    if let Some(health) = diagnostics(saved, link, model, now) {
        label = health.label;
        if link["state"] == "retrying" {
            return Some(Badge::new(format!("{label} RETRY"), "error"));
        }
        if health.state == "waiting" && health.severity == "unknown" {
            return None;
        }
        if health.severity == "error" {
            return Some(Badge::new(format!("{label} ERROR"), "error"));
        }
        if health.severity == "warning" {
            return Some(Badge::new(format!("{label} HOT"), "loading"));
        }
        if label == "jetSON"
            && link["state"] == "ready"
            && (!health.fresh || health.severity == "unknown")
        {
            return Some(Badge::new(format!("{label} DATA?"), "loading"));
        }
    }
    if truth(&model["active"]) {
        return Some(Badge::new(label, "active"));
    }
    Some(match link["state"].as_str()? {
        "ready" => Badge::new(format!("{label} READY"), "ready"),
        "connecting" | "loading" => Badge::new(format!("{label} WAIT"), "loading"),
        "retrying" => Badge::new(format!("{label} RETRY"), "error"),
        _ => return None,
    })
}
pub fn write(path: &Path, value: &Value) -> std::io::Result<()> {
    let temporary = path.with_extension("tmp");
    fs::write(&temporary, serde_json::to_vec(value)?)?;
    fs::rename(temporary, path)
}

#[cfg(test)]
mod freshness_tests {
    use super::{diagnostics, fresh, model_name};
    use serde_json::json;

    #[test]
    fn a_report_written_after_the_reader_sampled_its_clock_is_fresh() {
        // carrot d3268a253: the read follows the clock sample, so `updated`
        // can be slightly newer than `now`.
        assert!(fresh(&json!({"updated": 100.2}), 100.));
        assert!(fresh(&json!({"updated": 100.}), 102.9));
        assert!(!fresh(&json!({"updated": 100.}), 103.));
        assert!(!fresh(&json!({"updated": 105.}), 100.));
        assert!(!fresh(&json!({}), 100.));
    }

    #[test]
    fn model_name_resolves_ssikssik_catalog_before_fallback() {
        assert_eq!(
            model_name("be6030a8b0c6a5a0d8b77675c6f1bd652ccfc32c818fbb914b2bc4a8799345b7"),
            "Fairy Tale v1.1"
        );
        assert_eq!(model_name(crate::jetson_pick::N16_SHA), "N16 Nav");
        assert_eq!(model_name(crate::jetson_pick::KR_V5_SHA), "N16 KR v5");
        assert_eq!(model_name(crate::jetson_pick::KR_V8_SHA), "N16 KR v8");
        assert_eq!(
            model_name(crate::jetson_pick::T6W5_SHA),
            "N16 KR T6w5 (v9)"
        );
        assert_eq!(
            model_name("09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec"),
            "Cinque v2"
        );
        assert_eq!(model_name(crate::contract::SHA256), "Native Cinque v3");
        // Aliases like "default" or unknown hashes fall back to "App model <prefix>".
        assert_eq!(model_name("default"), "App model default");
        assert_eq!(
            model_name("abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789"),
            "App model abcdef012345"
        );
    }

    #[test]
    fn diagnostics_reports_noo_preparation_time_only_while_loading() {
        let mut link = json!({
            "state": "loading",
            "transport": "usb",
            "peer": {"protocol": 3, "backend": "trt", "device": "Orin-sm87"},
            "preparation": {"stage": "noo-v8", "started": 100.0, "limit_s": 2400}
        });
        let show = |link: &serde_json::Value, now| {
            diagnostics(link, link, &json!({}), now)
                .unwrap()
                .preparation
        };
        assert_eq!(show(&link, 292.9)["elapsed_s"], 192);
        assert_eq!(show(&link, 292.9)["limit_s"], 2400);
        assert_eq!(show(&link, 99.)["elapsed_s"], json!(null));
        link["preparation"]["step"] = json!("download");
        link["preparation"]["fraction"] = json!(0.423);
        assert_eq!(show(&link, 292.9)["step"], "download");
        assert_eq!(show(&link, 292.9)["fraction"], 0.423);
        for step in ["server-download", "server-upload"] {
            link["preparation"]["step"] = json!(step);
            assert_eq!(show(&link, 292.9)["step"], step);
        }
        link["preparation"] = json!({"stage": "noo-v8", "step": "other"});
        assert!(show(&link, 292.9)["step"].is_null());
        assert_eq!(show(&link, 292.9)["elapsed_s"], json!(null));
        link["state"] = json!("ready");
        assert!(show(&link, 292.9).is_null());
    }

    #[test]
    fn diagnostics_reads_v3_health_metrics_and_addresses() {
        let link = json!({
            "state": "ready",
            "transport": "usb",
            "peer": {"protocol": 3, "backend": "trt", "device": "NVIDIA Orin"},
            "telemetry_updated": 100.0,
            "telemetry": {
                "carrot_health": {
                    "age_s": 0.0,
                    "severity": "ok",
                    "temp_c": 55.5,
                    "gpu_load_pct": 0,
                    "gpu_clock_mhz": 1173,
                    "power_w": 15.4,
                    "fan_rpm": 2200,
                    "addresses": [{"address": "192.168.1.3"}]
                }
            }
        });
        let diag = diagnostics(&link, &link, &json!({"active": true}), 100.5).unwrap();
        assert!(diag.fresh);
        assert_eq!(diag.label, "jetSON");
        assert_eq!(diag.severity, "ok");
        assert_eq!(diag.temp_c, Some(json!(55.5)));
        assert_eq!(diag.gpu_load_pct, Some(json!(0)));
        assert_eq!(diag.gpu_clock_mhz, Some(json!(1173)));
        assert_eq!(diag.power_w, Some(json!(15.4)));
        assert_eq!(diag.fan_rpm, Some(json!(2200)));
        assert_eq!(serde_json::to_value(&diag).unwrap()["gpu_clock_mhz"], 1173);

        // Zero or out-of-range GPU clock is omitted.
        let mut zero_clock = link.clone();
        zero_clock["telemetry"]["carrot_health"]["gpu_clock_mhz"] = json!(0);
        let diag_zero_clock = diagnostics(&zero_clock, &zero_clock, &json!({"active": true}), 100.5).unwrap();
        assert_eq!(diag_zero_clock.gpu_clock_mhz, None);
        assert!(serde_json::to_value(&diag_zero_clock).unwrap().get("gpu_clock_mhz").is_none());
        assert_eq!(diag.addresses, vec!["192.168.1.3"]);
        assert!(diag.reports_ip);
        assert_eq!(serde_json::to_value(&diag).unwrap()["reports_ip"], true);

        // Present empty addresses still reports IP capability (`reports_ip: true`).
        let mut empty_addr = link.clone();
        empty_addr["telemetry"]["carrot_health"]["addresses"] = json!([]);
        let diag_empty = diagnostics(&empty_addr, &empty_addr, &json!({"active": true}), 100.5).unwrap();
        assert!(diag_empty.fresh);
        assert!(diag_empty.addresses.is_empty());
        assert!(diag_empty.reports_ip);
        assert_eq!(serde_json::to_value(&diag_empty).unwrap()["reports_ip"], true);

        // Absent addresses field reports `reports_ip: false`.
        let mut no_addr = link.clone();
        no_addr["telemetry"]["carrot_health"]
            .as_object_mut()
            .unwrap()
            .remove("addresses");
        let diag_absent = diagnostics(&no_addr, &no_addr, &json!({"active": true}), 100.5).unwrap();
        assert!(diag_absent.fresh);
        assert!(diag_absent.addresses.is_empty());
        assert!(!diag_absent.reports_ip);
        assert_eq!(serde_json::to_value(&diag_absent).unwrap()["reports_ip"], false);

        // Stale telemetry never claims `reports_ip: true`.
        let diag_stale = diagnostics(&link, &link, &json!({"active": true}), 105.0).unwrap();
        assert!(!diag_stale.fresh);
        assert!(!diag_stale.reports_ip);
        assert_eq!(serde_json::to_value(&diag_stale).unwrap()["reports_ip"], false);

        // Concurrent atomic write slightly newer than `now` stays fresh, while
        // negative peer `age_s` or timestamps >1 s in the future are rejected.
        let diag_concurrent = diagnostics(&link, &link, &json!({"active": true}), 99.99).unwrap();
        assert!(diag_concurrent.fresh);
        assert_eq!(diag_concurrent.severity, "ok");

        let diag_far_future = diagnostics(&link, &link, &json!({"active": true}), 98.5).unwrap();
        assert!(!diag_far_future.fresh);

        let mut negative_age = link.clone();
        negative_age["telemetry"]["carrot_health"]["age_s"] = json!(-0.1);
        let diag_neg = diagnostics(&negative_age, &negative_age, &json!({"active": true}), 100.5).unwrap();
        assert!(!diag_neg.fresh);
    }

    #[test]
    fn badge_reports_retry_before_generic_error_and_hides_waiting_absence() {
        use super::{badge, Badge};
        let saved_orin = json!({
            "state": "ready",
            "transport": "usb",
            "peer": {"protocol": 3, "backend": "trt", "device": "NVIDIA Orin"},
        });

        // Retrying returns "<label> RETRY" with style "error" (matching
        // origin/main jetlink_status.py and C3 HUD; C4 HUD maps RETRY + error
        // to orange) BEFORE the generic health.severity == "error" check.
        let retrying = json!({
            "state": "retrying",
            "transport": "usb",
            "error": "link lost",
        });
        assert_eq!(
            badge(&saved_orin, &retrying, &json!({"active": false}), 100.0),
            Some(Badge::new("jetSON RETRY", "error"))
        );

        // Waiting with no active error confirms the optional host is absent
        // (e.g. unplugged or link_disabled()) and returns None, NOT READY.
        let waiting = json!({
            "state": "waiting",
            "transport": "usb",
        });
        assert_eq!(
            badge(&saved_orin, &waiting, &json!({"active": false}), 100.0),
            None
        );

        // Waiting with an active model error still shows "<label> ERROR".
        assert_eq!(
            badge(
                &saved_orin,
                &waiting,
                &json!({"active": false, "error": "timeout"}),
                100.0
            ),
            Some(Badge::new("jetSON ERROR", "error"))
        );

        // Waiting without saved peer (e.g. link_disabled()) returns None.
        assert_eq!(badge(&json!({}), &waiting, &json!({}), 100.0), None);

        // Ready returns "<label> READY" (with fresh ok telemetry for jetSON,
        // or directly for a generic peer).
        let ready_orin = json!({
            "state": "ready",
            "transport": "usb",
            "peer": {"protocol": 3, "backend": "trt", "device": "NVIDIA Orin"},
            "telemetry_updated": 100.0,
            "telemetry": {
                "carrot_health": {
                    "age_s": 0.0,
                    "severity": "ok",
                }
            }
        });
        assert_eq!(
            badge(&saved_orin, &ready_orin, &json!({"active": false}), 100.5),
            Some(Badge::new("jetSON READY", "ready"))
        );
        let ready_generic = json!({
            "state": "ready",
            "transport": "usb",
        });
        assert_eq!(
            badge(&json!({}), &ready_generic, &json!({}), 100.0),
            Some(Badge::new("Jetlink READY", "ready"))
        );

        // Empty/stale link with no saved peer produces None.
        assert_eq!(badge(&json!({}), &json!({}), &json!({}), 100.0), None);
    }
}
