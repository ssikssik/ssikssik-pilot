use crate::{params::Read, Error};
use serde::{Deserialize, Serialize};
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RealtimeParams {
    pub record_audio: bool,
    pub is_metric: bool,
    pub always_on_dm: bool,
}
impl RealtimeParams {
    pub fn read(params: &impl Read) -> Result<Self, Error> {
        Ok(Self {
            record_audio: params.boolean("RecordAudio")?,
            is_metric: params.boolean("IsMetric")?,
            always_on_dm: params.boolean("AlwaysOnDM")?,
        })
    }
}
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct CarConfig {
    pub alpha_longitudinal_available: bool,
    pub max_lateral_accel: f64,
    pub openpilot_longitudinal_control: bool,
}
impl CarConfig {
    pub fn decode(bytes: &[u8]) -> Result<Self, Error> {
        let reader =
            capnp::serialize::read_message(&mut std::io::Cursor::new(bytes), Default::default())?;
        let cp = reader.get_root::<openpilot_cereal::car_capnp::car_params::Reader<'_>>()?;
        Ok(Self {
            alpha_longitudinal_available: cp.get_alpha_longitudinal_available(),
            max_lateral_accel: f64::from(cp.get_max_lateral_accel()),
            openpilot_longitudinal_control: cp.get_openpilot_longitudinal_control(),
        })
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Badge {
    pub text: String,
    pub style: String,
}
impl From<openpilot_jetlink::status::Badge> for Badge {
    fn from(value: openpilot_jetlink::status::Badge) -> Self {
        Self {
            text: value.text,
            style: value.style,
        }
    }
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ModelStatus {
    pub compiled: bool,
    pub compile_pending: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delivery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recovery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jetlink_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jetlink_temperature_badge: Option<(String, [u8; 3])>,
}
#[derive(Clone, Debug, Serialize)]
pub struct SlowParams {
    pub car: Option<CarConfig>,
    pub has_longitudinal_control: bool,
    pub show_debug_ui: i32,
    pub show_date_time: i32,
    pub show_radar_info: i32,
    pub parallax_horn: bool,
    pub reality_view: bool,
    pub show_brightness_ratio: f64,
    pub screen_on: bool,
    pub show_model_view: i32,
    pub share_data: bool,
    pub show_camera_with_cluster: bool,
    pub usbgpu_present: bool,
    pub usbgpu_compiled: bool,
    pub usbgpu_compile_pending: bool,
    pub usbgpu_loading: bool,
    pub usbgpu_active: bool,
    pub usbgpu_startup_failed: bool,
    /// `ObdBleDongle`: the compact guidance panel leaves room for OBD values.
    pub obd_ble_dongle: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delivery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recovery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jetlink_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jetlink_temperature_badge: Option<(String, [u8; 3])>,
    /// A non-default internal model running (white) or chosen but not loaded
    /// (red); none for CD210.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub internal_model_badge: Option<Badge>,
}

impl Default for SlowParams {
    fn default() -> Self {
        Self {
            car: None,
            has_longitudinal_control: false,
            show_debug_ui: 0,
            show_date_time: 0,
            show_radar_info: 0,
            parallax_horn: false,
            reality_view: false,
            show_brightness_ratio: 0.0,
            screen_on: true,
            show_model_view: 0,
            share_data: false,
            show_camera_with_cluster: false,
            usbgpu_present: false,
            usbgpu_compiled: false,
            usbgpu_compile_pending: false,
            usbgpu_loading: false,
            usbgpu_active: false,
            usbgpu_startup_failed: false,
            obd_ble_dongle: false,
            delivery_badge: None,
            recovery_badge: None,
            jetlink_badge: None,
            jetlink_temperature_badge: None,
            internal_model_badge: None,
        }
    }
}

fn read_bool_with_default(params: &impl Read, key: &str, default: bool) -> Result<bool, Error> {
    Ok(match params.bytes(key)?.as_deref() {
        None | Some([]) => openpilot_params::metadata(key)
            .and_then(|item| item.default)
            .map_or(default, |value| value == "1"),
        Some(bytes) => bytes == b"1".as_slice(),
    })
}

/// The badge for drivingd's InternalDrivingModelStatus (ids such as cheddar
/// or popv2; the badge shows the id in capitals).
fn internal_model_badge(bytes: Option<&[u8]>) -> Option<Badge> {
    let status: serde_json::Value = serde_json::from_slice(bytes?).ok()?;
    let badge = |text: String, style: &str| Badge {
        text,
        style: style.into(),
    };
    let selected = status["selected"].as_str().unwrap_or("cd210");
    let running = status["running"].as_str().unwrap_or("cd210");
    if running != selected && selected != "cd210" {
        Some(badge(format!("{} ERROR", selected.to_uppercase()), "error"))
    } else if running != "cd210" {
        Some(badge(running.to_uppercase(), "ready"))
    } else {
        None
    }
}

impl SlowParams {
    pub fn refresh(&mut self, params: &impl Read, models: ModelStatus) -> Result<(), Error> {
        self.refresh_phase(params, models, None)
    }

    /// Matches `ui_state.py:update_params(phase=...)`: periodic ticks alternate
    /// phase 0 (vehicle/display params) and phase 1 (eGPU/Jetlink/model badges)
    /// 2.5 s apart (5 s per group) while startup (`None`) refreshes both.
    pub fn refresh_phase(
        &mut self,
        params: &impl Read,
        models: ModelStatus,
        phase: Option<u8>,
    ) -> Result<(), Error> {
        if phase.is_none() || phase == Some(0) {
            if let Some(bytes) = params.bytes("CarParamsPersistent")? {
                let car = CarConfig::decode(&bytes)?;
                self.has_longitudinal_control = if car.alpha_longitudinal_available {
                    params.boolean("AlphaLongitudinalEnabled")?
                } else {
                    car.openpilot_longitudinal_control
                };
                self.car = Some(car);
            }
            self.show_debug_ui = params.integer("ShowDebugUI")?;
            self.show_date_time = params.integer("ShowDateTime")?;
            self.show_radar_info = params.integer("ShowRadarInfo")?;
            self.parallax_horn = params.boolean("ParallaxHorn").unwrap_or(false);
            self.reality_view = params.boolean("RealityView").unwrap_or(false);
            self.show_brightness_ratio =
                f64::from(params.integer("ShowCustomBrightness")?) / 100.0;
            self.screen_on = read_bool_with_default(params, "ScreenOn", true)?;
            self.show_model_view = params.integer("ShowModelView")?;
            self.share_data = params.boolean("ShareData")?;
            self.show_camera_with_cluster = params.integer("ShowCameraWithCluster")? == 1;
            // Optional panel spacing: a read failure must not stop the other refreshes.
            self.obd_ble_dongle = params.boolean("ObdBleDongle").unwrap_or(false);
        }
        if phase.is_none() || phase == Some(1) {
            self.usbgpu_present = params.boolean("UsbGpuPresent")?;
            self.usbgpu_compiled = models.compiled;
            self.usbgpu_compile_pending = models.compile_pending;
            self.delivery_badge = models.delivery_badge;
            self.recovery_badge = models.recovery_badge;
            // Like the source, no Jetlink badge while its USB link is off: a
            // stale status file must not keep an old badge.
            let jetlink_usb = params.boolean("SsikssikJetlinkUSB").unwrap_or(false);
            self.jetlink_badge = if jetlink_usb {
                models.jetlink_badge
            } else {
                None
            };
            self.jetlink_temperature_badge = if jetlink_usb {
                models.jetlink_temperature_badge
            } else {
                None
            };
            self.usbgpu_loading = params.boolean("UsbGpuLoading")?;
            self.usbgpu_active = params.boolean("UsbGpuActive")?;
            self.usbgpu_startup_failed = params.boolean("UsbGpuStartupFailed")?;
            self.internal_model_badge =
                internal_model_badge(params.bytes("InternalDrivingModelStatus")?.as_deref());
        }
        Ok(())
    }
}

#[cfg(test)]
mod internal_model_badge_tests {
    use super::internal_model_badge;

    fn badge(json: &str) -> Option<(String, String)> {
        internal_model_badge(Some(json.as_bytes())).map(|badge| (badge.text, badge.style))
    }

    #[test]
    fn shows_cheddar_and_a_failed_choice_but_not_cd210() {
        assert_eq!(
            badge(r#"{"selected":"cheddar","running":"cheddar","error":null}"#),
            Some(("CHEDDAR".into(), "ready".into()))
        );
        assert_eq!(
            badge(r#"{"selected":"cheddar","running":"cd210","error":"load: x"}"#),
            Some(("CHEDDAR ERROR".into(), "error".into()))
        );
        assert_eq!(
            badge(r#"{"selected":"cd210","running":"cd210","error":null}"#),
            None
        );
        assert_eq!(
            badge(r#"{"selected":"popv2","running":"popv2","error":null}"#),
            Some(("POPV2".into(), "ready".into()))
        );
        assert_eq!(
            badge(r#"{"selected":"popv2","running":"cd210","error":"model files: x"}"#),
            Some(("POPV2 ERROR".into(), "error".into()))
        );
        assert_eq!(internal_model_badge(None).map(|badge| badge.text), None);
    }

    #[test]
    fn screen_on_defaults_to_true_and_tracks_param_value() {
        use super::{ModelStatus, SlowParams};
        let tmp = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(tmp.path(), "ui").unwrap();

        let mut slow = SlowParams::default();
        assert!(slow.screen_on);

        slow.refresh(&params, ModelStatus::default()).unwrap();
        assert!(slow.screen_on);

        params.put("ScreenOn", b"").unwrap();
        slow.refresh(&params, ModelStatus::default()).unwrap();
        assert!(slow.screen_on);

        params.put_bool("ScreenOn", false).unwrap();
        slow.refresh(&params, ModelStatus::default()).unwrap();
        assert!(!slow.screen_on);

        params.put_bool("ScreenOn", true).unwrap();
        slow.refresh(&params, ModelStatus::default()).unwrap();
        assert!(slow.screen_on);

        params.remove("ScreenOn").unwrap();
        slow.refresh(&params, ModelStatus::default()).unwrap();
        assert!(slow.screen_on);
    }
}
