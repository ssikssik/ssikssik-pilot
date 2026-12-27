//! Network settings the web can change, matching the on-device network page.
use crate::{http::Application, params::Backend, Error, Value};
use num_traits::ToPrimitive;
use openpilot_wifi::Control;
use std::{process::Command, sync::Arc, time::Duration};

const MAX_LIMIT_MB: i64 = 1_000_000;

#[derive(Debug, PartialEq)]
pub enum Change {
    Apn(String),
    DataLimit(i64),
    Tethering(bool),
    TetheringPassword(String),
    Hidden { ssid: String, password: String },
}

fn passphrase(value: &str) -> bool {
    (8..=63).contains(&value.len()) && value.bytes().all(|byte| (0x20..0x7f).contains(&byte))
}

impl Change {
    /// The error is a code the web translates.
    pub fn parse(body: &Value) -> Result<Self, &'static str> {
        let text = |key: &str| match body.get(key) {
            value @ Value::Text(_) => value.string().map_err(|_| "bad_request"),
            _ => Err("bad_request"),
        };
        match text("action")?.as_str() {
            "apn" => {
                let apn = text("apn")?.trim().to_owned();
                // The modem puts this inside a quoted AT command.
                let valid = apn.len() <= 100
                    && apn
                        .bytes()
                        .all(|byte| byte.is_ascii_alphanumeric() || b".-_".contains(&byte));
                valid.then_some(Self::Apn(apn)).ok_or("invalid_apn")
            }
            "data_limit" => match body.get("mb") {
                Value::Integer(mb) => mb
                    .to_i64()
                    .filter(|mb| (0..=MAX_LIMIT_MB).contains(mb))
                    .map(Self::DataLimit)
                    .ok_or("invalid_data_limit"),
                _ => Err("invalid_data_limit"),
            },
            "tethering" => match body.get("enabled") {
                Value::Bool(enabled) => Ok(Self::Tethering(*enabled)),
                _ => Err("bad_request"),
            },
            "tethering_password" => {
                let password = text("password")?;
                passphrase(&password)
                    .then_some(Self::TetheringPassword(password))
                    .ok_or("invalid_password")
            }
            "hidden" => {
                let (ssid, password) = (text("ssid")?, text("password")?);
                if !(1..=32).contains(&ssid.len()) || ssid.contains('\0') {
                    return Err("invalid_ssid");
                }
                if !password.is_empty() && !passphrase(&password) {
                    return Err("invalid_password");
                }
                Ok(Self::Hidden { ssid, password })
            }
            _ => Err("bad_request"),
        }
    }

    fn action(&self) -> &'static str {
        match self {
            Self::Apn(_) => "apn",
            Self::DataLimit(_) => "data_limit",
            Self::Tethering(_) => "tethering",
            Self::TetheringPassword(_) => "tethering_password",
            Self::Hidden { .. } => "hidden",
        }
    }
}

pub fn tethering_ssid(params: &Backend) -> String {
    let dongle = params.get("DongleId", &Value::text("")).string().ok();
    openpilot_wifi::tethering_ssid(dongle.as_deref())
}

/// As on the device: tethered clients may only use the owner's own SIM. The
/// raw value matters, because an unset number would read as 0 (own SIM).
fn shares_cellular(params: &Backend) -> bool {
    let kind = params
        .native_params()
        .and_then(|params| params.get("PrimeType").ok().flatten());
    matches!(kind.as_deref(), Some(b"0" | b"2"))
}

/// Saves the APN or data limit now, or starts a Wi-Fi change in the background. `false`
/// means another change is still running.
pub fn start(app: &Arc<Application>, change: Change) -> Result<bool, Error> {
    let mut params = app
        .params
        .lock()
        .map_err(|_| Error::Source("Params lock poisoned".into()))?;
    if let Change::Apn(apn) = &change {
        if apn.is_empty() {
            params.remove("GsmApn")?;
        } else {
            params.put("GsmApn", &Value::text(apn), None)?;
        }
        return Ok(true);
    }
    if let Change::DataLimit(mb) = &change {
        params.put("GsmDataLimit", &Value::integer(*mb), None)?;
        return Ok(true);
    }
    let ssid = tethering_ssid(&params);
    let share = shares_cellular(&params);
    drop(params);
    if app.system.network.begin(change.action())?.is_none() {
        return Ok(false);
    }
    let app = Arc::clone(app);
    std::thread::spawn(move || {
        // Let the reply reach the browser before its network goes away.
        std::thread::sleep(Duration::from_secs(1));
        let result = apply(&change, &ssid, share);
        if let Err(error) = &result {
            eprintln!("[device_network] {} failed: {error}", change.action());
        }
        let probe = app.system.network.probe();
        let published = app
            .params
            .lock()
            .map_err(|_| Error::Source("Params lock poisoned".into()))
            .and_then(|params| app.system.network.publish(probe, &params));
        if let Err(error) = published.and_then(|_| app.system.network.finish(result.is_ok())) {
            eprintln!("[device_network] {error}");
        }
    });
    Ok(true)
}

fn apply(change: &Change, hotspot: &str, share: bool) -> Result<(), openpilot_wifi::Error> {
    let control = Control::open()?;
    let result = match change {
        Change::Apn(_) | Change::DataLimit(_) => return Ok(()),
        Change::Tethering(enabled) => control.set_tethering(hotspot, *enabled),
        Change::TetheringPassword(password) => control.set_tethering_password(hotspot, password),
        Change::Hidden { ssid, password } => control.connect_hidden(ssid, password),
    };
    // NetworkManager turns forwarding on with every hotspot start, including
    // one that only brings the hotspot back after a failed change.
    if !share && control.tethering_active() {
        if let Err(error) = block_forwarding() {
            control.set_tethering(hotspot, false)?;
            return Err(error.into());
        }
    }
    result
}

fn block_forwarding() -> std::io::Result<()> {
    let status = Command::new("sudo")
        .args(["sysctl", "net.ipv4.ip_forward=0"])
        .status()?;
    if !status.success() {
        return Err(std::io::Error::other(format!("ip_forward: {status}")));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(text: &str) -> Result<Change, &'static str> {
        Change::parse(&Value::parse(text).unwrap())
    }

    #[test]
    fn accepts_what_the_device_page_accepts() {
        assert_eq!(
            parse(r#"{"action":"apn","apn":" lte.sktelecom.com "}"#),
            Ok(Change::Apn("lte.sktelecom.com".into()))
        );
        assert_eq!(
            parse(r#"{"action":"data_limit","mb":1500}"#),
            Ok(Change::DataLimit(1500))
        );
        assert_eq!(
            parse(r#"{"action":"apn","apn":""}"#),
            Ok(Change::Apn(String::new()))
        );
        assert_eq!(
            parse(r#"{"action":"tethering","enabled":true}"#),
            Ok(Change::Tethering(true))
        );
        assert_eq!(
            parse(r#"{"action":"hidden","ssid":"우리집 5G","password":""}"#),
            Ok(Change::Hidden {
                ssid: "우리집 5G".into(),
                password: String::new()
            })
        );
    }

    #[test]
    fn an_unknown_sim_is_never_shared() {
        let dir = tempfile::tempdir().unwrap();
        let native = openpilot_params::Params::open(dir.path(), "d").unwrap();
        let params = Backend::native(native.clone(), dir.path().into());
        assert!(!shares_cellular(&params));
        for (kind, shared) in [("-1", false), ("0", true), ("1", false), ("2", true)] {
            native.put("PrimeType", kind.as_bytes()).unwrap();
            assert_eq!(shares_cellular(&params), shared, "{kind}");
        }
    }

    #[test]
    fn rejects_values_the_modem_or_wifi_cannot_take() {
        for (body, code) in [
            (r#"{"action":"data_limit","mb":-1}"#, "invalid_data_limit"),
            (
                r#"{"action":"data_limit","mb":1000001}"#,
                "invalid_data_limit",
            ),
            (r#"{"action":"data_limit","mb":1.5}"#, "invalid_data_limit"),
            (r#"{"action":"data_limit","mb":true}"#, "invalid_data_limit"),
            (r#"{"action":"apn","apn":"a\",\"b"}"#, "invalid_apn"),
            (r#"{"action":"apn","apn":"a\rAT+CFUN=0"}"#, "invalid_apn"),
            (r#"{"action":"tethering","enabled":1}"#, "bad_request"),
            (
                r#"{"action":"tethering_password","password":"short"}"#,
                "invalid_password",
            ),
            (
                r#"{"action":"tethering_password","password":"비밀번호비밀번호"}"#,
                "invalid_password",
            ),
            (
                r#"{"action":"hidden","ssid":"","password":""}"#,
                "invalid_ssid",
            ),
            (
                r#"{"action":"hidden","ssid":"home","password":"1234"}"#,
                "invalid_password",
            ),
            (r#"{"action":"forget"}"#, "bad_request"),
            (r#"[]"#, "bad_request"),
        ] {
            assert_eq!(parse(body), Err(code), "{body}");
        }
    }
}
