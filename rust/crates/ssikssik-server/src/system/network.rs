use super::wifi;
use crate::{params::Backend, Error, Value};
use std::{
    path::PathBuf,
    process::{Command, Stdio},
    sync::Mutex,
    time::Duration,
};

pub struct Network {
    pub program: PathBuf,
    cache: Mutex<Option<Value>>,
    job: Mutex<Option<Job>>,
}

/// The last requested change. The browser usually loses its connection while
/// one runs and reads the outcome after it is back.
#[derive(Clone, Copy)]
struct Job {
    id: i64,
    action: &'static str,
    state: &'static str,
}

pub struct Probe {
    wifi: Value,
    address: String,
    tethering: bool,
}

impl Default for Network {
    fn default() -> Self {
        Self::new("nmcli".into())
    }
}

impl Network {
    pub fn new(program: PathBuf) -> Self {
        Self {
            program,
            cache: Mutex::new(None),
            job: Mutex::new(None),
        }
    }

    fn output(&self, args: &[&str], seconds: u64) -> String {
        let captured = (|| {
            let mut child = Command::new(&self.program)
                .args(args)
                .stdout(Stdio::piped())
                .stderr(Stdio::piped())
                .spawn()?;
            openpilot_process_supervision::capture_output(&mut child, Duration::from_secs(seconds))
        })();
        match captured {
            Ok(output) if output.status.success() => String::from_utf8_lossy(&output.stdout)
                .replace("\r\n", "\n")
                .replace('\r', "\n"),
            Ok(_) | Err(_) => String::new(),
        }
    }

    pub fn snapshot(&self, params: &Backend) -> Result<Value, Error> {
        let mut value = self
            .cache
            .lock()
            .map_err(|_| Error::Source("network cache lock poisoned".into()))?
            .clone()
            .unwrap_or_else(|| {
                Value::object([
                    ("wifi", Value::Array(Vec::new())),
                    ("ip_address", Value::text("")),
                    ("tethering_enabled", Value::Bool(false)),
                ])
            });
        self.current(&mut value, params)?;
        Ok(value)
    }

    pub fn refresh(&self, params: &Backend) -> Result<Value, Error> {
        self.publish(self.probe(), params)
    }

    pub fn probe(&self) -> Probe {
        // A read-only background viewer, not a request to scan: while the
        // other interface serves a Jetson, read only the station's cache.
        let mut arguments = vec![
            "-t",
            "-f",
            "ACTIVE,SSID,SECURITY,SIGNAL",
            "dev",
            "wifi",
            "list",
        ];
        if direct_ap_active() {
            arguments.extend(["ifname", "wlan0", "--rescan", "no"]);
        } else {
            arguments.extend(["--rescan", "auto"]);
        }
        let wifi = self.output(&arguments, 3);
        let address = self.output(&["-t", "-f", "IP4.ADDRESS", "dev", "show", "wlan0"], 2);
        let active = self.output(&["-t", "-f", "NAME,DEVICE", "con", "show", "--active"], 2);
        Probe {
            wifi: wifi::networks(&wifi),
            address: wifi::address(&address),
            tethering: wifi::tethering(&active),
        }
    }

    /// Claims the single change slot; `None` while another change runs.
    pub fn begin(&self, action: &'static str) -> Result<Option<i64>, Error> {
        let mut job = self.job()?;
        if job.is_some_and(|job| job.state == "running") {
            return Ok(None);
        }
        let id = job.map_or(1, |job| job.id + 1);
        *job = Some(Job {
            id,
            action,
            state: "running",
        });
        Ok(Some(id))
    }

    pub fn finish(&self, succeeded: bool) -> Result<(), Error> {
        if let Some(job) = self.job()?.as_mut() {
            job.state = if succeeded { "done" } else { "failed" };
        }
        Ok(())
    }

    fn job(&self) -> Result<std::sync::MutexGuard<'_, Option<Job>>, Error> {
        self.job
            .lock()
            .map_err(|_| Error::Source("network job lock poisoned".into()))
    }

    pub fn publish(&self, probe: Probe, params: &Backend) -> Result<Value, Error> {
        let mut value = Value::object([
            ("wifi", probe.wifi),
            ("ip_address", Value::text(&probe.address)),
            ("tethering_enabled", Value::Bool(probe.tethering)),
        ]);
        self.current(&mut value, params)?;
        *self
            .cache
            .lock()
            .map_err(|_| Error::Source("network cache lock poisoned".into()))? =
            Some(value.clone());
        Ok(value)
    }

    /// Settings and the change in progress are never served from the cache.
    fn current(&self, value: &mut Value, params: &Backend) -> Result<(), Error> {
        let Value::Object(fields) = value else {
            return Ok(());
        };
        let job = self.job()?.map_or(Value::Null, |job| {
            Value::object([
                ("id", Value::integer(job.id)),
                ("action", Value::text(job.action)),
                ("state", Value::text(job.state)),
            ])
        });
        let cellular = cellular_enabled(params, &crate::params_http::device_type());
        let used = match cellular {
            Value::Null => Value::Null,
            _ => Value::integer(crate::sms::usage::month_used(
                &params.state().join("lte_usage.json"),
            )),
        };
        for (name, current) in [
            (
                "tethering_ssid",
                Value::text(&super::network_change::tethering_ssid(params)),
            ),
            ("cellular_enabled", cellular),
            ("data_limit_mb", Value::integer(data_limit(params))),
            ("data_used", used),
            (
                "roaming_enabled",
                params.get("GsmRoaming", &Value::Bool(false)),
            ),
            ("gsm_metered", params.get("GsmMetered", &Value::Bool(false))),
            (
                "rust_split_download",
                params.get("SsikssikSplitDownload", &Value::Bool(false)),
            ),
            ("apn", params.get("GsmApn", &Value::text(""))),
            ("job", job),
        ] {
            let points: Vec<_> = name.chars().map(u32::from).collect();
            if let Some((_, previous)) = fields.iter_mut().find(|(key, _)| *key == points) {
                *previous = current;
            } else {
                fields.push((points, current));
            }
        }
        Ok(())
    }
}

/// A damaged value is no limit, as in the meter. `Backend::get` would end the server.
fn data_limit(params: &Backend) -> u64 {
    params
        .native_params()
        .and_then(|params| params.get("GsmDataLimit").ok().flatten())
        .and_then(|raw| String::from_utf8(raw).ok()?.trim().parse().ok())
        .unwrap_or(0)
}

/// Null on C3: ModemManager owns that modem and does not read the switch.
fn cellular_enabled(params: &Backend, device_type: &str) -> Value {
    if openpilot_runtime_core::uses_qmi_modem(device_type) {
        return Value::Null;
    }
    let raw = params
        .native_params()
        .and_then(|params| params.get("GsmEnabled").ok().flatten());
    Value::Bool(raw.as_deref() != Some(b"0"))
}

/// carrot's `common/wifi_coexistence.py`: jetlinkd's Wi-Fi direct helper is
/// serving a Jetson HUD from a private access point right now.
fn direct_ap_active() -> bool {
    let Some(value) = std::fs::read_to_string("/dev/shm/carrot-jetlink-direct-wifi.json")
        .ok()
        .and_then(|text| serde_json::from_str::<serde_json::Value>(&text).ok())
    else {
        return false;
    };
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    let now = now.tv_sec as f64 + now.tv_nsec as f64 * 1e-9;
    value["state"] == "active"
        && value["interface"] == "wljetson0"
        && value["updated"]
            .as_f64()
            .is_some_and(|updated| (0. ..8.).contains(&(now - updated)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn snapshots_keep_scan_results_but_refresh_settings_without_running_nmcli() {
        let tmp = tempfile::tempdir().unwrap();
        let native = openpilot_params::Params::open(tmp.path(), "d").unwrap();
        let params = Backend::native(native.clone(), tmp.path().into());
        let network = Network::new(tmp.path().join("missing-nmcli"));
        let snapshot = || {
            let bytes = network.snapshot(&params).unwrap().encode().unwrap();
            serde_json::from_str::<serde_json::Value>(&bytes).unwrap()
        };
        let empty = snapshot();
        assert_eq!(empty["wifi"], json!([]));
        assert_eq!(empty["ip_address"], "");

        // Same nmcli fixture as Python's get_wifi_networks / get_wifi_ip_address.
        let scan = Probe {
            wifi: wifi::networks(concat!(
                "yes:  한국\\:테스트 :WPA2:26\nno:guest:--:55\nno:hidden::xx\n",
                "no:guest:--:77\nyes:foo:WPA3:0\ninvalid\nno::test:20\n",
            )),
            address: wifi::address("IP4.ADDRESS[1]:192.0.2.33/24\n"),
            tethering: wifi::tethering("home:wlan0\nHotspot:wlan0\n"),
        };
        network.publish(scan, &params).unwrap();
        native.put("DongleId", b"ba6764154a28e13a").unwrap();
        native.put_bool("GsmRoaming", true).unwrap();
        native.put_bool("GsmMetered", true).unwrap();
        native.put("GsmApn", b"test").unwrap();
        native.put("GsmDataLimit", b"1500").unwrap();
        let since = (chrono::Utc::now() + chrono::Duration::hours(9)).format("%Y-%m-%d");
        std::fs::write(
            tmp.path().join("lte_usage.json"),
            format!(r#"{{"since":"{since}","rx":1200,"tx":34,"links":{{"ppp0":{{"id":"a:1","rx":1,"tx":1}}}}}}"#),
        )
        .unwrap();
        let current = snapshot();
        assert_eq!(
            current,
            json!({
                "wifi": [
                    {"ssid":"한국:테스트","connected":true,"security":"WPA2","signal":26,"secure":true},
                    {"ssid":"foo","connected":true,"security":"WPA3","signal":0,"secure":true},
                    {"ssid":"guest","connected":false,"security":"--","signal":77,"secure":false},
                    {"ssid":"hidden","connected":false,"security":"","signal":null,"secure":false}
                ],
                "ip_address":"192.0.2.33",
                "tethering_enabled":true, "tethering_ssid":"weedle-ba67",
                "rust_split_download":false,
                "cellular_enabled":true, "data_limit_mb":1500, "data_used":1234, "roaming_enabled":true, "gsm_metered":true, "apn":"test", "job":null,
            })
        );
        native.put_bool("SsikssikSplitDownload", true).unwrap();
        assert_eq!(snapshot()["rust_split_download"], true);
        native.put_bool("GsmEnabled", false).unwrap();
        assert_eq!(snapshot()["cellular_enabled"], false);
        assert!(matches!(cellular_enabled(&params, "tici"), Value::Null));
        native.put("GsmDataLimit", b"abc").unwrap();
        assert_eq!(snapshot()["data_limit_mb"], 0);
        network.refresh(&params).unwrap();
        let offline = snapshot();
        assert_eq!(offline["wifi"], json!([]));
        assert_eq!(offline["ip_address"], "");
        assert_eq!(offline["apn"], "test");
        assert_eq!(offline["tethering_enabled"], false);

        // One change at a time; its outcome stays readable afterwards.
        assert_eq!(network.begin("hidden").unwrap(), Some(1));
        assert_eq!(network.begin("tethering").unwrap(), None);
        assert_eq!(
            snapshot()["job"],
            json!({"id":1, "action":"hidden", "state":"running"})
        );
        network.finish(false).unwrap();
        assert_eq!(snapshot()["job"]["state"], "failed");
        assert_eq!(network.begin("tethering").unwrap(), Some(2));
    }
}
