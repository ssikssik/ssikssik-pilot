//! Read-only context for the web menu. Keep every visibility decision on
//! the same CarParamsPersistent snapshot, including the CarName fallback.
use crate::{params::Backend, Value};
use num_traits::ToPrimitive;
use openpilot_cereal::car_capnp::car_params::{self, lateral_tuning, SteerControlType};
use std::{collections::HashMap, sync::OnceLock};

#[derive(Default)]
pub(crate) struct Vehicle {
    pub brand: String,
    pub ray_pedal_control: bool,
    pub(super) hda1_ccnc: bool,
    pub(crate) fingerprint: String,
    pub(super) angle: bool,
    pub(crate) oem_rear_bsm: bool,
    pub(super) torque: bool,
    pub(super) hidden: Vec<&'static str>,
    /// Developer `ShowUsb2canSettings`: list the `usb2can_only` settings.
    pub(super) usb2can: bool,
    /// Device tab `ExternalHudEnabled` is explicitly off: drop the HUD menu.
    pub(super) external_hud_off: bool,
}

const CANFD: u32 = 1 << 13;
const CAMERA_SCC: u32 = 1 << 3;
const HDA2: u32 = 1;
const LEGACY: u32 = 1 << 18;
const CC_ONLY: u32 = 1 << 31;
const PEDAL: u32 = 1 << 29;

// Reuse the existing platform data without importing a vehicle service.
// Only menu visibility needs the two fields below.
fn platform(fingerprint: &str) -> Option<(u32, bool)> {
    static MODELS: OnceLock<HashMap<String, (u32, bool)>> = OnceLock::new();
    MODELS
        .get_or_init(|| {
            let mut models = HashMap::new();
            if let Ok(data) = Value::parse(include_str!("../../../card/data/vehicle.json")) {
                if let Value::Array(items) = data.get("platforms") {
                    for item in items.iter().filter(|v| v.get("brand").text_eq("hyundai")) {
                        if let (Ok(name), Some(flags), Ok(speed)) = (
                            item.get("candidate").string(),
                            item.get("flags").int().ok().and_then(|v| v.to_u32()),
                            item.get("min_steer_speed").float(),
                        ) {
                            models.insert(name, (flags, speed != 0.0));
                        }
                    }
                }
            }
            // This Python platform is newer than the bundled registry.
            models
                .entry("GENESIS_GV80_PE".into())
                .or_insert((CANFD, false));
            models
        })
        .get(fingerprint)
        .copied()
}

impl Vehicle {
    pub(crate) fn brand_from_params(params: Option<&openpilot_params::Params>) -> String {
        let Some(native) = params else {
            return String::new();
        };
        if let Ok(Some(bytes)) = native.get("CarParamsPersistent") {
            if let Some(context) = Self::decode(&bytes) {
                return context.brand;
            }
        }
        let car = native
            .get("CarName")
            .ok()
            .flatten()
            .map(|bytes| String::from_utf8_lossy(&bytes).trim().to_uppercase())
            .unwrap_or_default();
        if ["HYUNDAI", "KIA", "GENESIS"]
            .iter()
            .any(|prefix| car.starts_with(prefix))
        {
            return "hyundai".into();
        }
        String::new()
    }

    pub(crate) fn read(params: &Backend) -> Self {
        let Some(native) = params.native_params() else {
            return Self::default();
        };
        // A developer menu switch, independent of the vehicle snapshot.
        let usb2can = native
            .get("ShowUsb2canSettings")
            .ok()
            .flatten()
            .is_some_and(|value| value == b"1");
        let external_hud_off = native
            .get("ExternalHudEnabled")
            .ok()
            .flatten()
            .is_some_and(|value| value == b"0");
        Self {
            usb2can,
            external_hud_off,
            ..Self::identify(params, native)
        }
    }

    fn identify(params: &Backend, native: &openpilot_params::Params) -> Self {
        if let Ok(Some(bytes)) = native.get("CarParamsPersistent") {
            if let Some(context) = Self::decode(&bytes) {
                return context;
            }
        }
        let car = params
            .get("CarName", &Value::text(""))
            .string()
            .unwrap_or_default()
            .trim()
            .to_uppercase();
        if ["HYUNDAI", "KIA", "GENESIS"]
            .iter()
            .any(|prefix| car.starts_with(prefix))
        {
            return Self {
                brand: "hyundai".into(),
                ..Self::default()
            };
        }
        Self::default()
    }

    fn decode(bytes: &[u8]) -> Option<Self> {
        let message =
            capnp::serialize::read_message(&mut std::io::Cursor::new(bytes), Default::default())
                .ok()?;
        let cp = message.get_root::<car_params::Reader<'_>>().ok()?;
        let brand = cp.get_brand().ok()?.to_str().ok()?.trim().to_lowercase();
        if brand.is_empty() || brand == "mock" || cp.get_not_car() {
            return None;
        }
        let fingerprint = cp
            .get_car_fingerprint()
            .ok()?
            .to_str()
            .ok()?
            .trim()
            .to_owned();
        let flags = cp.get_flags();
        let hyundai = brand == "hyundai";
        let angle = cp.get_steer_control_type() == Ok(SteerControlType::Angle);
        let switchable =
            brand == "gm" && matches!(fingerprint.as_str(), "CHEVROLET_VOLT" | "CADILLAC_CT6_ACC");
        let torque = cp.get_steer_control_type() == Ok(SteerControlType::Torque)
            && (switchable
                || matches!(
                    cp.get_lateral_tuning().which(),
                    Ok(lateral_tuning::Torque(_))
                ));
        let mut vehicle = Self {
            ray_pedal_control: hyundai
                && fingerprint == "KIA_RAY_EV"
                && cp.get_openpilot_longitudinal_control()
                && flags & (CC_ONLY | PEDAL) == CC_ONLY | PEDAL,
            hda1_ccnc: hyundai && flags & (CANFD | CAMERA_SCC | HDA2) == CANFD | CAMERA_SCC,
            oem_rear_bsm: openpilot_ssikssik::peripherals::has_oem_rear_bsm(
                &brand,
                flags,
                cp.get_ext_flags(),
                cp.get_enable_bsm(),
            ),
            brand,
            fingerprint,
            angle,
            torque,
            hidden: Vec::new(),
            usb2can: false,
            external_hud_off: false,
        };
        if !vehicle.fingerprint.is_empty() {
            vehicle.hide_unavailable(cp);
        }
        Some(vehicle)
    }

    fn hide_unavailable(&mut self, cp: car_params::Reader<'_>) {
        if self.brand != "hyundai" {
            self.hidden.extend([
                "IsLdwsCar",
                "MaxAngleFrames",
                "CommaPedalEnabled",
                "Ioniq9ClusterTest",
                "PalisadeBlinkerTest",
                "CanfdReverseBvmSide",
            ]);
            return;
        }
        let Some((model_flags, has_minimum)) = platform(&self.fingerprint) else {
            return;
        };
        let flags = model_flags | cp.get_flags();
        let canfd = flags & CANFD != 0;
        if !has_minimum && cp.get_min_steer_speed() == 0.0 {
            self.hidden.push("DisableMinSteerSpeed");
        }
        if canfd {
            self.hidden.push("IsLdwsCar");
        } else {
            self.hidden.push("CanfdReverseBvmSide");
        }
        if self.angle {
            self.hidden.push("MaxAngleFrames");
        }
        if self.fingerprint != "KIA_RAY_EV"
            || flags & (CC_ONLY | CANFD | LEGACY | CAMERA_SCC) != CC_ONLY
        {
            self.hidden.push("CommaPedalEnabled");
        }
        let dashed = matches!(
            self.fingerprint.as_str(),
            "HYUNDAI_IONIQ_5_PE" | "HYUNDAI_AZERA_7TH_GEN" | "KIA_EV4"
        );
        if !canfd || flags & CAMERA_SCC == 0 || !cp.get_openpilot_longitudinal_control() || dashed {
            self.hidden.push("Ioniq9ClusterTest");
        }
        let palisade = cp.get_safety_configs().is_ok_and(|configs| {
            configs
                .iter()
                .last()
                .is_some_and(|last| last.get_safety_param() & 0x8000 != 0)
        });
        if canfd || !palisade {
            self.hidden.push("PalisadeBlinkerTest");
        }
    }
}
