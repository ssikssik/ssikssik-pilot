use super::{projection::Data, Input};
use crate::models::EnergyGaugeLabel;
use capnp::{message::ReaderOptions, serialize};
use openpilot_cereal::{car_capnp::car_params, log_capnp::event};
#[cfg(feature = "device")]
use openpilot_jetlink::status;
use openpilot_params::Params;
use openpilot_ui_core::numeric;
#[cfg(feature = "device")]
use std::path::Path;

pub(super) struct Settings {
    pub persistent: Params,
    pub memory: Option<Params>,
    pub egpu: bool,
    pub external_compute_label: String,
    next_egpu: f64,
}
impl Settings {
    pub fn new(persistent: Params, memory: Option<Params>) -> Self {
        Self {
            persistent,
            memory,
            egpu: false,
            external_compute_label: String::new(),
            next_egpu: 0.0,
        }
    }
    pub fn refresh_egpu(&mut self, now: f64) {
        if now >= self.next_egpu {
            self.egpu = self.persistent.get_bool("UsbGpuActive").unwrap_or(false);
            // The phone HUD is the external compute itself: no comma link files.
            #[cfg(feature = "device")]
            {
                self.external_compute_label = self.read_jetlink_label(
                    Path::new(status::LINK_STATUS),
                    Path::new(status::MODEL_STATUS),
                    now,
                );
            }
            self.next_egpu = now + 1.0;
        }
    }
    #[cfg(feature = "device")]
    fn read_jetlink_label(&self, link_path: &Path, model_path: &Path, now: f64) -> String {
        if !self.persistent.get_bool("SsikssikJetlinkUSB").unwrap_or(false) {
            return String::new();
        }
        let saved = status::read_json(link_path);
        let link = status::read_fresh(link_path, now);
        let model = status::read_fresh(model_path, now);
        status::badge(&saved, &link, &model, now)
            .filter(|badge| badge.style == "active")
            .map_or_else(String::new, |badge| badge.text)
    }
    pub fn float(&self, key: &str, scale: f64) -> Option<f64> {
        let bytes = self.persistent.get(key).ok().flatten().unwrap_or_default();
        let value = numeric::float(&bytes).unwrap_or_else(|| fatal_numeric(key)) * scale;
        value.is_finite().then_some(value)
    }
    pub fn integer(&self, key: &str, fallback: i64) -> i64 {
        let bytes = self.persistent.get(key).ok().flatten().unwrap_or_default();
        i64::from(numeric::integer(&bytes).unwrap_or_else(|| fatal_numeric(key))).max(fallback)
    }
    pub fn event<T>(
        &self,
        key: &str,
        service: &str,
        project: impl FnOnce(Data<'_>) -> Option<T>,
    ) -> Option<T> {
        let bytes = self.persistent.get(key).ok().flatten()?;
        let message = serialize::read_message(&mut &bytes[..], ReaderOptions::new()).ok()?;
        let event = message.get_root::<event::Reader<'_>>().ok()?;
        let capnp::dynamic_value::Reader::Struct(event) = event.into() else {
            return None;
        };
        let field = event.which().ok().flatten()?;
        if field.get_proto().get_name().ok()?.to_str().ok()? != service {
            return None;
        }
        project(Data(event.get(field).ok()?))
    }
}
fn fatal_numeric(key: &str) -> ! {
    eprintln!("[cluster] fatal malformed numeric Params value: {key}");
    std::process::abort()
}
impl Input {
    pub fn attach_params(&mut self, params: Params, memory: Option<Params>) {
        if !self.load_car_params(&params) {
            // Only the display identity is usable from the previous drive.
            self.load_car_identity(&params);
        }
        if let Some(bytes) = params.get("CalibrationParams").ok().flatten() {
            if let Ok(message) = serialize::read_message(&mut &bytes[..], ReaderOptions::new()) {
                if let Ok(event) = message.get_root::<event::Reader<'_>>() {
                    if let Ok(event::LiveCalibration(Ok(calibration))) = event.which() {
                        self.projection.apply_data(
                            "liveCalibration",
                            calibration.into(),
                            0.0,
                            event.get_valid(),
                        );
                    }
                }
            }
        }
        self.params = Some(Settings::new(params, memory));
    }
    pub(super) fn reload_car_params(&mut self) {
        if let Some(params) = self.params.as_ref().map(|params| params.persistent.clone()) {
            self.load_car_params(&params);
        }
    }
    fn load_car_params(&mut self, params: &Params) -> bool {
        let Some(bytes) = params.get("CarParams").ok().flatten() else {
            return false;
        };
        let Ok(message) = serialize::read_message(&mut &bytes[..], ReaderOptions::new()) else {
            return false;
        };
        let Ok(cp) = message.get_root::<car_params::Reader<'_>>() else {
            return false;
        };
        let data = Data(cp.into());
        self.projection.apply_data("carParams", data.0, 0.0, true);
        self.energy_label = if data.field("brand").text().as_deref() == Some("hyundai")
            && data
                .field("flags")
                .uint()
                .is_some_and(|flags| flags & (1 << 11) != 0)
        {
            EnergyGaugeLabel::Battery
        } else {
            EnergyGaugeLabel::Fuel
        };
        self.max_lateral_accel = data
            .field("maxLateralAccel")
            .float()
            .filter(|value| *value > 0.0)
            .unwrap_or(3.0);
        data.field("carFingerprint")
            .text()
            .is_some_and(|name| !name.is_empty())
    }
    fn load_car_identity(&mut self, params: &Params) {
        let Some(bytes) = params.get("CarParamsPersistent").ok().flatten() else {
            return;
        };
        let Ok(message) = serialize::read_message(&mut &bytes[..], ReaderOptions::new()) else {
            return;
        };
        if let Ok(cp) = message.get_root::<car_params::Reader<'_>>() {
            self.projection.state.car_fingerprint = Data(cp.into())
                .field("carFingerprint")
                .text()
                .unwrap_or_default();
        }
    }
}

#[cfg(all(test, feature = "device"))]
mod tests {
    use super::{status, Params, Settings};
    use serde_json::json;

    #[test]
    fn jetlink_label_requires_usb_param_and_formats_active_jetson() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "params").unwrap();
        let link_path = dir.path().join("carrot-jetlink.json");
        let model_path = dir.path().join("carrot-jetlink-model.json");
        let now = 100.5;

        status::write(
            &link_path,
            &json!({
                "state": "ready",
                "transport": "usb",
                "updated": 100.0,
                "peer": {"protocol": 3, "backend": "trt", "device": "NVIDIA Orin"},
                "telemetry_updated": 100.0,
                "telemetry": {
                    "carrot_health": {
                        "age_s": 0.0,
                        "severity": "ok"
                    }
                }
            }),
        )
        .unwrap();
        status::write(&model_path, &json!({"active": true, "updated": 100.2})).unwrap();

        let settings = Settings::new(params.clone(), None);

        // Disabled by default: badge is hidden even while link/model status files are fresh.
        assert_eq!(settings.read_jetlink_label(&link_path, &model_path, now), "");

        // Keep the active host label in sync with jetlink_adapter.badge().
        params.put_bool("SsikssikJetlinkUSB", true).unwrap();
        assert_eq!(
            settings.read_jetlink_label(&link_path, &model_path, now),
            "jetSON"
        );

        // Disabling SsikssikJetlinkUSB hides the badge immediately without waiting 3s for staleness.
        params.put_bool("SsikssikJetlinkUSB", false).unwrap();
        assert_eq!(settings.read_jetlink_label(&link_path, &model_path, now), "");

        // Non-active style ("ready") returns empty string even when USB is enabled.
        params.put_bool("SsikssikJetlinkUSB", true).unwrap();
        status::write(&model_path, &json!({"active": false, "updated": 100.2})).unwrap();
        assert_eq!(settings.read_jetlink_label(&link_path, &model_path, now), "");

        // Non-jetSON active host (e.g. MAC) preserves its active label unchanged.
        status::write(
            &link_path,
            &json!({
                "state": "ready",
                "transport": "usb",
                "updated": 100.0,
                "peer": {"carrot_host": "mac"}
            }),
        )
        .unwrap();
        status::write(&model_path, &json!({"active": true, "updated": 100.2})).unwrap();
        assert_eq!(
            settings.read_jetlink_label(&link_path, &model_path, now),
            "MAC"
        );
    }
}
