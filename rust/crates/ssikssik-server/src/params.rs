use crate::param_coercion::{bool_value, python_float, rounded};
pub use crate::param_coercion::{coerce_inferred, infer_type};
use crate::{native, Error, Value};
use num_traits::ToPrimitive;
use openpilot_params::{metadata, Params};
use openpilot_ssikssik::USB;
use std::{borrow::Cow, collections::HashMap, fs, io::Write, path::PathBuf};
#[path = "param_read.rs"]
mod read;
pub use read::BackupSchema;

pub fn internal_session(name: &str) -> bool {
    matches!(
        name,
        "DriverMonitoringSessionDisabled"
            | "JetsonLegacyUpdatePending"
            | "GsmDataBlocked"
            | "SsikssikJetlinkWifi"
            | "SsikssikJetlinkWifiStatus"
    )
}

pub fn secret_param(name: &str) -> bool {
    matches!(
        name,
        "AccessToken"
            | "AssistNowToken"
            | "SsikssikExceptionDiscordWebhookUrl"
            | "CarrotExceptionDiscordWebhookUrl"
            | "CarrotDiscordWebhookUrl"
            | "CarrotDiscordWebhookURL"
            | "DiscordWebhookUrl"
            | "DiscordWebhookURL"
            | "CarrotParamValueCfId"
            | "CarrotParamValueCfSecret"
            | "GithubSshKeys"
            | "MapboxSecretKey"
    )
}

// Keep previously stored values intact for Python installations. Never translate
// MapboxStyle into a ShowNavMap value: even their zero modes are different.
pub(crate) fn unsupported_setting(name: &str) -> bool {
    matches!(
        name,
        "MapboxStyle"
            | "CanfdAprkDiag"
            | "TeslaSpeedSync"
            | "TeslaWheelHoldAction"
            | "TeslaStalkHoldAction"
            | "TeslaWheelLeftTap"
            | "TeslaWheelRightTap"
            | "TeslaWheelLeftHold"
            | "TeslaWheelRightHold"
            | "TeslaStalkHalfTap"
            | "TeslaStalkFullTap"
    )
}

pub fn backup_excluded(name: &str) -> bool {
    internal_session(name)
        || unsupported_setting(name)
        || secret_param(name)
        || matches!(
            name,
            "DriverMonitoringEnabled"
                | "ModelVSignalDecel"
                | "SignalPaintStop"
                | "LaneCenterEnable"
                | "LaneCenterMinSpeed"
                | "LaneCenterThreshold"
                | "LaneCenterGain"
                | "LaneAvoidanceMode"
                | "LatEntryLead"
                | "SteerActuatorDelayAutoMigrated"
                | "CruiseAccelDefaultsMigrated"
                | "CpuClockMode"
                | "GpuClockMode"
        )
}

pub(crate) const LEGACY_USB: &str = "SsikJetlinkUSB";

pub(crate) fn canonical_ssikssik_key(name: Vec<u32>) -> Vec<u32> {
    openpilot_params::legacy_ssikssik_keys()
        .find(|(old, _)| name.iter().copied().eq(old.chars().map(u32::from)))
        .map_or(name, |(_, new)| new.chars().map(u32::from).collect())
}

pub(crate) fn backup_aliases() -> impl Iterator<Item = (&'static str, &'static str)> {
    openpilot_params::legacy_ssikssik_keys().chain([(LEGACY_USB, USB)])
}

/// Keep an explicit current value, even when it is false.
pub(crate) fn canonical_backup(mut values: Cow<'_, Value>) -> Cow<'_, Value> {
    for (old, new) in backup_aliases() {
        if !values.has(old) {
            continue;
        }
        let has_current = values.has(new);
        if let Value::Object(fields) = values.to_mut() {
            if let Some(index) = fields
                .iter()
                .position(|(key, _)| key.iter().copied().eq(old.chars().map(u32::from)))
            {
                let (_, legacy) = fields.remove(index);
                if !has_current {
                    fields.push((new.chars().map(u32::from).collect(), legacy));
                }
            }
        }
    }
    values
}

pub fn filter_backup(values: &Value) -> Result<Value, Error> {
    let values = canonical_backup(Cow::Borrowed(values));
    let Value::Object(fields) = values.as_ref() else {
        return Err(Error::Source("bad json format (must be object)".into()));
    };
    Ok(Value::Object(
        fields
            .iter()
            .filter(|(key, _)| {
                !Value::Text(key.clone())
                    .string()
                    .is_ok_and(|name| backup_excluded(&name))
            })
            .cloned()
            .collect(),
    ))
}

pub struct Backend {
    native: Option<Params>,
    memory: HashMap<String, String>,
    state: PathBuf,
}

fn default_value(default: &Value) -> Value {
    if matches!(default, Value::Null) {
        Value::text("")
    } else {
        default.clone()
    }
}

impl Backend {
    pub fn native(params: Params, state: PathBuf) -> Self {
        Self {
            native: Some(params),
            memory: HashMap::new(),
            state,
        }
    }

    pub fn memory(state: PathBuf) -> Self {
        Self {
            native: None,
            memory: HashMap::new(),
            state,
        }
    }

    pub fn has_params(&self) -> bool {
        self.native.is_some()
    }

    pub fn state(&self) -> &std::path::Path {
        &self.state
    }

    pub fn native_params(&self) -> Option<&Params> {
        self.native.as_ref()
    }

    pub fn remove(&mut self, name: &str) -> Result<(), Error> {
        let Some(params) = &self.native else {
            self.memory.remove(name);
            return Ok(());
        };
        if metadata(name).is_none() {
            return Err(crate::param_native::unknown(name));
        }
        match params.remove(name) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }

    fn custom_value(&self, name: &str) -> Option<Value> {
        if name != "GitPullTime" {
            return None;
        }
        let source = fs::read_to_string(self.state.join("git.json")).ok()?;
        let data = Value::parse(&source).ok()?;
        let value = data.get("git_pull_time");
        if matches!(value, Value::Null) {
            return None;
        }
        Some(Value::text(value.string().ok()?.trim()))
    }

    fn raw_unknown(params: &Params, name: &str) -> Result<PathBuf, Error> {
        if name.is_empty()
            || !name.is_ascii()
            || !name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
        {
            return Err(Error::Source(format!("invalid param name: {name}")));
        }
        Ok(params.directory().join(name))
    }

    pub fn get(&self, name: &str, default: &Value) -> Value {
        if let Some(value) = self.custom_value(name) {
            return value;
        }
        let Some(params) = &self.native else {
            return self
                .memory
                .get(name)
                .map_or_else(|| default.clone(), |value| Value::text(value));
        };
        if let Some(info) = metadata(name) {
            let bytes = params.get(name).ok().flatten().unwrap_or_default();
            if info.kind == 1 {
                return Value::Bool(bytes == b"1");
            }
            if info.kind == 2 {
                match openpilot_beepd::integer(&bytes) {
                    Ok(value) => return Value::integer(value),
                    Err(error) => crate::param_native::fatal(name, &error),
                }
            }
            if info.kind == 3 {
                match openpilot_calibrationd::parameters::parse_float(&bytes) {
                    Ok(value) => return Value::Float(value),
                    Err(error) => crate::param_native::fatal(name, &error),
                }
            }
            if bytes.is_empty() {
                return default_value(default);
            }
            if info.kind == 6 {
                return Value::text(&String::from_utf8_lossy(&bytes));
            }
            let Ok(text) = String::from_utf8(bytes) else {
                return default_value(default);
            };
            if info.kind == 4 {
                return crate::param_time::read(&text).unwrap_or_else(|| default_value(default));
            }
            let value = match info.kind {
                2 => Value::text(&text).int().map(Value::Integer),
                3 => Value::text(&text).float().map(Value::Float),
                5 => Value::parse(&text),
                _ => return Value::text(&text),
            };
            return value
                .and_then(|value| {
                    if matches!(value, Value::Null) {
                        Ok(default_value(default))
                    } else {
                        value.py_string()
                    }
                })
                .unwrap_or_else(|_| default_value(default));
        }
        let value = Self::raw_unknown(params, name).and_then(|path| Ok(fs::read(path)?));
        let Ok(bytes) = value else {
            return default_value(default);
        };
        let text = String::from_utf8_lossy(&bytes).into_owned();
        let raw = Value::text(&text);
        match default {
            Value::Bool(_) => bool_value(&raw).map(Value::Bool),
            Value::Integer(_) => rounded(&raw).map(Value::Integer),
            Value::Float(_) => raw.float().map(Value::Float).map_err(Error::from),
            Value::Array(_) | Value::Object(_) => Value::parse(&text).map_err(Error::from),
            Value::Null | Value::Text(_) => return raw,
        }
        .unwrap_or_else(|_| default_value(default))
    }

    pub fn maximum_gap_levels(&self) -> i64 {
        if self.native.is_none() {
            return 4;
        }
        self.get("LongitudinalPersonalityMax", &Value::integer(0))
            .int()
            .ok()
            .and_then(|v| v.to_i64())
            .filter(|value| matches!(value, 3 | 4))
            .unwrap_or(3)
    }

    pub fn ray_pedal_control(&self) -> bool {
        crate::settings_brand::Vehicle::read(self).ray_pedal_control
    }

    pub fn vehicle_brand(&self) -> String {
        crate::settings_brand::Vehicle::read(self).brand
    }

    pub fn put(&mut self, name: &str, value: &Value, setting: Option<&Value>) -> Result<(), Error> {
        if unsupported_setting(name) {
            return Err(Error::Source(format!(
                "{name} is unsupported on this runtime"
            )));
        }
        if internal_session(name) {
            return Err(Error::Source(format!("{name} is controlled internally")));
        }
        let Some(params) = &self.native else {
            self.memory.insert(name.into(), value.string()?);
            return Ok(());
        };
        let kind = metadata(name).map(|info| info.kind);
        let inferred = setting.map(infer_type).unwrap_or("string");
        let raw = match kind {
            Some(1) => if bool_value(value)? { "1" } else { "0" }.into(),
            Some(2) => {
                let number = rounded(value)?.to_i64().ok_or_else(|| {
                    Error::Source("Python int too large to convert to C long".into())
                })?;
                let number = i32::try_from(number)
                    .map_err(|_| Error::Source("value too large to convert to int".into()))?;
                number.to_string()
            }
            Some(3) => native::float_text(python_float(value)? as f32),
            Some(4) => {
                return Err(crate::param_native::mismatch(
                    name,
                    ("TIME", 4),
                    &value.py_string()?,
                ))
            }
            Some(5) => {
                let value = if matches!(value, Value::Text(_)) {
                    Value::parse(&value.string()?)?
                } else {
                    value.clone()
                };
                if !matches!(value, Value::Array(_) | Value::Object(_)) {
                    return Err(crate::param_native::mismatch(name, ("JSON", 5), &value));
                }
                value.encode()?
            }
            Some(6) => {
                return Err(crate::param_native::mismatch(
                    name,
                    ("BYTES", 6),
                    &value.py_string()?,
                ))
            }
            Some(_) => value.string()?,
            None => match inferred {
                "bool" => if bool_value(value)? { "1" } else { "0" }.into(),
                "int" => rounded(value)?.to_string(),
                "float" => Value::Float(python_float(value)?).string()?,
                _ => value.string()?,
            },
        };
        if kind.is_some() {
            // Original Cython registered puts discard the C++ filesystem status.
            match params.put(name, raw.as_bytes()) {
                Ok(()) | Err(openpilot_params::Error::Io(_)) => {}
                Err(error) => return Err(error.into()),
            }
            if name == "DriverMonitoringEnabled"
                && !bool_value(value)?
                && params.get("IsOnroad").ok().flatten().as_deref() != Some(b"1")
            {
                self.remove("Offroad_DriverMonitoringUncertain")?;
            }
            return Ok(());
        }
        if setting.is_none() {
            return Err(crate::param_native::unknown(name));
        }
        let destination = Self::raw_unknown(params, name)?;
        let parent = params
            .directory()
            .parent()
            .ok_or_else(|| Error::Source("invalid Params directory".into()))?;
        let mut temporary = tempfile::Builder::new()
            .prefix(".tmp_value_")
            .tempfile_in(parent)?;
        temporary.write_all(raw.as_bytes())?;
        temporary.as_file().sync_all()?;
        temporary
            .persist(destination)
            .map_err(|error| Error::Io(error.error))?;
        if let Ok(directory) = fs::File::open(params.directory()) {
            let _ = directory.sync_all();
        }
        Ok(())
    }
}
