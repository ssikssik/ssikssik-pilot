use serde::{Deserialize, Serialize};

const fn default_true() -> bool {
    true
}
const fn default_one() -> f64 {
    1.0
}
const fn default_three() -> f64 {
    3.0
}
const fn default_stock_city_distance() -> f64 {
    500.0
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Settings {
    #[serde(default, rename = "is_ev4")]
    pub turn_apex_enabled: bool,
    #[serde(default, skip_serializing)]
    pub gps_speed_ratio: f64,
    pub bump_speed: f64,
    pub bump_time: f64,
    pub bump_end_distance: f64,
    pub control_end: f64,
    pub rear_hold_distance: f64,
    pub control_mode: i64,
    pub vehicle_can_control: i64,
    pub school_control: bool,
    #[serde(default)]
    pub vehicle_curve_control: bool,
    #[serde(default = "default_true")]
    pub vehicle_curve_mpp_control: bool,
    #[serde(default = "default_true")]
    pub vehicle_ramp_curve_control: bool,
    #[serde(default = "default_one")]
    pub vehicle_curve_speed_factor: f64,
    #[serde(default = "default_three")]
    pub vehicle_curve_control_end: f64,
    #[serde(default)]
    pub vehicle_junction_assist: bool,
    #[serde(default)]
    pub vehicle_navi_route_drive: bool,
    #[serde(default)]
    pub vehicle_navi_allow_without_long: bool,
    pub camera_control_mode: i64,
    pub safety_factor: f64,
    pub deceleration: f64,
    pub countdown_mode: i64,
    pub turn_speed_mode: i64,
    pub map_turn_factor: f64,
    pub auto_turn_speed: f64,
    #[serde(default)]
    pub auto_turn_highway_speed: f64,
    #[serde(default)]
    pub use_hipass: bool,
    pub auto_turn_map_change: i64,
    pub auto_turn_control: i64,
    pub auto_turn_end: f64,
    #[serde(default = "default_stock_city_distance")]
    pub stock_city_distance: f64,
    #[serde(default)]
    pub stock_city_pre_lane: bool,
    /// AtcLaneCount (default off): start ATC lane changes earlier on wide roads.
    #[serde(default)]
    pub atc_lane_count: bool,
    /// AtcTurnPointShift (default off): where the car turns, not TMAP's point
    /// (left turns start before it, right turns after it); see turn.rs.
    #[serde(default)]
    pub atc_turn_point_shift: bool,
    /// AtcLaneChangeTime (s per lane, default 8): travel allowed per ATC lane
    /// change before a turn or fork at the road limit; 0 when unset in tests
    /// means turn::LANE_CHANGE_S.
    #[serde(default)]
    pub atc_lane_change_time: f64,
    /// AtcGapSeek (default off): ease off while a blind-spot car blocks an
    /// ATC lane change toward a turn; see gap.rs.
    #[serde(default)]
    pub atc_gap_seek: bool,
    /// AtcMerge (default off): one ATC lane change from an on-ramp into the
    /// main line where the node-link's ramp meets it; see merge.rs.
    #[serde(default)]
    pub atc_merge: bool,
    pub curve_lower_limit: f64,
    /// AutoCurveSpeedTurnLowerLimit (km/h, 0 = off): the vision and route
    /// curve floor near an intersection turn, in place of curve_lower_limit.
    #[serde(default)]
    pub turn_lower_limit: f64,
    pub is_metric: bool,
    pub road_limit_offset: f64,
    pub curve_factor: f64,
    #[serde(default = "default_one")]
    pub curve_response: f64,
    pub language: String,
}

impl Settings {
    pub fn curve_factor(params: &openpilot_params::Params) -> Result<f64, crate::Error> {
        let value = match params.get("AutoCurveSpeedFactor")? {
            Some(raw) if !raw.is_empty() => openpilot_beepd::integer(&raw)
                .map_err(|_| crate::Error::Contract("invalid curve factor"))?,
            _ => 100,
        };
        Ok(f64::from(value) * 0.01)
    }
    pub fn curve_response(params: &openpilot_params::Params) -> Result<f64, crate::Error> {
        let value = match params.get("AutoCurveSpeedResponse")? {
            Some(raw) if !raw.is_empty() => openpilot_beepd::integer(&raw)
                .map_err(|_| crate::Error::Contract("invalid curve response"))?,
            _ => 10,
        };
        Ok(if value > 0 {
            f64::from(value) * 0.1
        } else {
            1.0
        })
    }
    pub fn read(params: &openpilot_params::Params) -> Result<Self, crate::Error> {
        let integer_or = |key: &str, default: i64| -> Result<i64, crate::Error> {
            match params.get(key)? {
                Some(bytes) if !bytes.is_empty() => openpilot_beepd::integer(&bytes)
                    .map(i64::from)
                    .map_err(|_| crate::Error::Contract("invalid integer Params")),
                _ => Ok(default),
            }
        };
        let value_or = |key: &str, default: i64| -> Result<f64, crate::Error> {
            num_traits::ToPrimitive::to_f64(&integer_or(key, default)?)
                .ok_or(crate::Error::Contract("integer Params conversion"))
        };
        let bool_or = |key: &str, default: bool| -> Result<bool, crate::Error> {
            Ok(match params.get(key)? {
                Some(bytes) if !bytes.is_empty() => bytes.as_slice() == b"1",
                _ => default,
            })
        };
        let map_turn = match params.get("MapTurnSpeedFactor")? {
            Some(bytes) if !bytes.is_empty() => openpilot_calibrationd::parameters::parse_float(&bytes)
                .map_err(|_| crate::Error::Contract("invalid float Params"))?,
            _ => 100.0,
        };
        let language = match params.get("LanguageSetting") {
            Ok(Some(value)) if !value.is_empty() => Some(value),
            Ok(_) => params.get("lang").ok().flatten(),
            Err(_) => None,
        };
        let language = language.as_deref().map(String::from_utf8_lossy);
        let language = match language.as_deref().map(str::trim) {
            Some("main_ko" | "ko") => "ko",
            Some("main_zh-CHS" | "zh" | "zh-CHS") => "zh",
            _ => "en",
        };
        let curve_lower = match params.get("AutoCurveSpeedLowerLimit")? {
            Some(bytes) if !bytes.is_empty() => std::str::from_utf8(&bytes)
                .map_err(|_| crate::Error::Contract("invalid curve lower limit"))?
                .trim()
                .parse::<i64>()
                .map_err(|_| crate::Error::Contract("invalid curve lower limit"))?,
            _ => 30,
        };
        let opt_bool = |key: &str| -> bool { params.get_bool(key).unwrap_or(false) };
        let opt_int = |key: &str, default: i64| -> i64 {
            match params.get(key) {
                Ok(Some(v)) if !v.is_empty() => openpilot_beepd::integer(&v)
                    .map(i64::from)
                    .unwrap_or(default),
                _ => default,
            }
        };
        let turn_apex_enabled = params.get("CarName").ok().flatten().is_some_and(|v| {
            std::str::from_utf8(&v)
                .is_ok_and(|name| openpilot_drive_profiles::drive_profile(name).turn_apex)
        });
        let stock_city_distance = (opt_int("AtcCityPreLaneChangeDistance", 500).clamp(0, 1000)) as f64;
        let stock_city_pre_lane = opt_bool("AtcPreLaneChange") && stock_city_distance > 0.;
        Ok(Self {
            turn_apex_enabled,
            gps_speed_ratio: if bool_or("GpsSpeedCalib", false)? {
                params
                    .get("GpsSpeedRatio")?
                    .as_deref()
                    .map_or(0., crate::speed_calib::parse_f64)
            } else {
                0.
            },
            bump_speed: value_or("AutoNaviSpeedBumpSpeed", 35)?,
            bump_time: value_or("AutoNaviSpeedBumpTime", 1)?,
            bump_end_distance: value_or("AutoNaviSpeedBumpEndDistance", 200)?.clamp(0., 5000.) * 0.01,
            control_end: value_or("AutoNaviSpeedCtrlEnd", 6)?,
            rear_hold_distance: value_or("AutoNaviRearCameraHoldDistance", 100)?.clamp(0., 300.),
            control_mode: integer_or("AutoNaviSpeedCtrlMode", 2)?,
            vehicle_can_control: integer_or("VehicleNaviCanControl", 0)?.clamp(0, 3),
            school_control: bool_or("VehicleNaviSchoolZoneControl", false)?,
            vehicle_curve_control: bool_or("VehicleNaviCurveControl", false)?,
            vehicle_curve_mpp_control: params
                .get("VehicleNaviCurveMppControl")?
                .is_none_or(|v| v.is_empty() || v.as_slice() != b"0"),
            vehicle_ramp_curve_control: params
                .get("VehicleNaviRampCurveControl")?
                .is_none_or(|v| v.is_empty() || v.as_slice() != b"0"),
            vehicle_curve_speed_factor: {
                let raw = integer_or("VehicleNaviCurveSpeedFactor", 100)?;
                let factor = if raw <= 0 { 100 } else { raw };
                (factor as f64 * 0.01).clamp(0.5, 3.0)
            },
            vehicle_curve_control_end: value_or("VehicleNaviCurveCtrlEnd", 3)?.max(0.),
            vehicle_junction_assist: bool_or("VehicleNaviJunctionAssist", false)?,
            vehicle_navi_route_drive: opt_bool("VehicleNaviRouteDrive"),
            vehicle_navi_allow_without_long: opt_bool("VehicleNaviAllowWithoutLong"),
            camera_control_mode: integer_or("VehicleSpeedCameraControlMode", 1)?.clamp(0, 3),
            safety_factor: value_or("AutoNaviSpeedSafetyFactor", 105)? * 0.01,
            deceleration: value_or("AutoNaviSpeedDecelRate", 120)? * 0.01,
            countdown_mode: integer_or("AutoNaviCountDownMode", 2)?,
            turn_speed_mode: integer_or("TurnSpeedControlMode", 1)?,
            map_turn_factor: map_turn * 0.01,
            auto_turn_speed: value_or("AutoTurnControlSpeedTurn", 20)?,
            auto_turn_highway_speed: (opt_int("AutoTurnControlHighwaySpeed", 0).clamp(0, 120)) as f64,
            use_hipass: opt_bool("UseHiPass"),
            auto_turn_map_change: integer_or("AutoTurnMapChange", 0)?,
            auto_turn_control: integer_or("AutoTurnControl", 0)?,
            auto_turn_end: value_or("AutoTurnControlTurnEnd", 6)?,
            stock_city_distance,
            stock_city_pre_lane,
            atc_lane_count: integer_or("AtcLaneCount", 0)? == 1,
            atc_turn_point_shift: integer_or("AtcTurnPointShift", 0)? == 1,
            atc_lane_change_time: params
                .get("AtcLaneChangeTime")?
                .and_then(|v| std::str::from_utf8(&v).ok()?.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(8.)
                .clamp(3., 15.),
            atc_gap_seek: integer_or("AtcGapSeek", 0)? == 1,
            atc_merge: integer_or("AtcMerge", 0)? == 1,
            curve_lower_limit: num_traits::ToPrimitive::to_f64(&curve_lower)
                .ok_or(crate::Error::Contract("curve lower limit conversion"))?,
            // Unset or unreadable means off: the ordinary floor everywhere.
            turn_lower_limit: params
                .get("AutoCurveSpeedTurnLowerLimit")?
                .and_then(|v| std::str::from_utf8(&v).ok()?.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(0.)
                .clamp(0., 200.),
            is_metric: bool_or("IsMetric", true)?,
            road_limit_offset: value_or("AutoRoadSpeedLimitOffset", -1)?,
            curve_factor: value_or("AutoCurveSpeedFactor", 100)? * 0.01,
            curve_response: Self::curve_response(params)?,
            language: language.into(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::Settings;
    use openpilot_params::Params;

    fn test_params() -> (tempfile::TempDir, Params) {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        params.put("AutoCurveSpeedLowerLimit", b"25").unwrap();
        (dir, params)
    }

    #[test]
    fn vehicle_curve_speed_factor_clamps_up_to_three() {
        let (_dir, params) = test_params();
        for (raw, expected) in [
            (&b"250"[..], 2.5),
            (&b"350"[..], 3.0),
            (&b"20"[..], 0.5),
            (&b"0"[..], 1.0),
        ] {
            params.put("VehicleNaviCurveSpeedFactor", raw).unwrap();
            let settings = Settings::read(&params).unwrap();
            assert!(
                (settings.vehicle_curve_speed_factor - expected).abs() < 1e-9,
                "raw={:?} got={} expected={expected}",
                std::str::from_utf8(raw),
                settings.vehicle_curve_speed_factor
            );
        }
    }

    #[test]
    fn language_setting_trims_whitespace_and_matches_short_codes() {
        let (_dir, params) = test_params();
        for (raw, expected) in [
            (&b"  main_ko \n"[..], "ko"),
            (&b" ko\r\n"[..], "ko"),
            (&b" main_zh-CHS\n"[..], "zh"),
            (&b"\tzh "[..], "zh"),
            (&b" zh-CHS\n"[..], "zh"),
            (&b" main_en "[..], "en"),
            (&b""[..], "en"),
        ] {
            params.put("LanguageSetting", raw).unwrap();
            let settings = Settings::read(&params).unwrap();
            assert_eq!(
                settings.language,
                expected,
                "raw={:?}",
                std::str::from_utf8(raw)
            );
        }
    }

    #[test]
    fn vehicle_navi_and_highway_atc_settings_defaults_and_clamps() {
        let (_dir, params) = test_params();
        let defaults = Settings::read(&params).unwrap();
        assert!(!defaults.turn_apex_enabled);
        assert!(!defaults.vehicle_navi_route_drive);
        assert!(!defaults.vehicle_navi_allow_without_long);
        assert_eq!(defaults.auto_turn_highway_speed, 0.0);
        assert!(!defaults.use_hipass);
        assert_eq!(defaults.stock_city_distance, 500.0);
        assert!(!defaults.stock_city_pre_lane);

        params.put("CarName", b"KIA_EV4").unwrap();
        params.put("VehicleNaviRouteDrive", b"1").unwrap();
        params.put("VehicleNaviAllowWithoutLong", b"1").unwrap();
        params.put("AutoTurnControlHighwaySpeed", b"150").unwrap();
        params.put("UseHiPass", b"1").unwrap();
        params.put("AtcPreLaneChange", b"1").unwrap();
        params.put("AtcCityPreLaneChangeDistance", b"1200").unwrap();
        let clamped_hi = Settings::read(&params).unwrap();
        assert!(clamped_hi.turn_apex_enabled);
        assert!(clamped_hi.vehicle_navi_route_drive);
        assert!(clamped_hi.vehicle_navi_allow_without_long);
        assert_eq!(clamped_hi.auto_turn_highway_speed, 120.0);
        assert!(clamped_hi.use_hipass);
        assert_eq!(clamped_hi.stock_city_distance, 1000.0);
        assert!(clamped_hi.stock_city_pre_lane);

        params.put("CarName", b"KIA_EV6").unwrap();
        params.put("AutoTurnControlHighwaySpeed", b"-10").unwrap();
        params.put("AtcCityPreLaneChangeDistance", b"0").unwrap();
        let clamped_lo = Settings::read(&params).unwrap();
        assert!(!clamped_lo.turn_apex_enabled);
        assert_eq!(clamped_lo.auto_turn_highway_speed, 0.0);
        assert_eq!(clamped_lo.stock_city_distance, 0.0);
        assert!(!clamped_lo.stock_city_pre_lane);
    }

    #[test]
    fn empty_params_dir_uses_params_keys_defaults() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();

        assert!((Settings::curve_factor(&params).unwrap() - 1.0).abs() < 1e-9);
        assert!((Settings::curve_response(&params).unwrap() - 1.0).abs() < 1e-9);
        let s = Settings::read(&params).unwrap();
        assert!(!s.turn_apex_enabled);
        assert_eq!(s.gps_speed_ratio, 0.0);
        assert_eq!(s.bump_speed, 35.0);
        assert_eq!(s.bump_time, 1.0);
        assert!((s.bump_end_distance - 2.0).abs() < 1e-9);
        assert_eq!(s.control_end, 6.0);
        assert_eq!(s.rear_hold_distance, 100.0);
        assert_eq!(s.control_mode, 2);
        assert_eq!(s.vehicle_can_control, 0);
        assert!(!s.school_control);
        assert!(!s.vehicle_curve_control);
        assert!(s.vehicle_curve_mpp_control);
        assert!(s.vehicle_ramp_curve_control);
        assert!((s.vehicle_curve_speed_factor - 1.0).abs() < 1e-9);
        assert_eq!(s.vehicle_curve_control_end, 3.0);
        assert!(!s.vehicle_junction_assist);
        assert!(!s.vehicle_navi_route_drive);
        assert_eq!(s.camera_control_mode, 1);
        assert!((s.safety_factor - 1.05).abs() < 1e-9);
        assert!((s.deceleration - 1.20).abs() < 1e-9);
        assert_eq!(s.countdown_mode, 2);
        assert_eq!(s.turn_speed_mode, 1);
        assert!((s.map_turn_factor - 1.0).abs() < 1e-9);
        assert_eq!(s.auto_turn_speed, 20.0);
        assert_eq!(s.auto_turn_highway_speed, 0.0);
        assert!(!s.use_hipass);
        assert_eq!(s.auto_turn_map_change, 0);
        assert_eq!(s.auto_turn_control, 0);
        assert_eq!(s.auto_turn_end, 6.0);
        assert_eq!(s.stock_city_distance, 500.0);
        assert!(!s.stock_city_pre_lane);
        assert!(!s.atc_lane_count);
        assert!(!s.atc_turn_point_shift);
        assert_eq!(s.atc_lane_change_time, 8.0);
        assert!(!s.atc_gap_seek);
        assert!(!s.atc_merge);
        assert_eq!(s.curve_lower_limit, 30.0);
        assert_eq!(s.turn_lower_limit, 0.0);
        assert!(s.is_metric);
        assert_eq!(s.road_limit_offset, -1.0);
        assert!((s.curve_factor - 1.0).abs() < 1e-9);
        assert!((s.curve_response - 1.0).abs() < 1e-9);
        assert_eq!(s.language, "en");

        // Empty files must also fall back to params_keys.h defaults rather than 0/false/Err.
        for key in [
            "AutoCurveSpeedLowerLimit",
            "AutoRoadSpeedLimitOffset",
            "IsMetric",
            "MapTurnSpeedFactor",
            "AutoCurveSpeedFactor",
            "AutoCurveSpeedResponse",
            "AutoNaviSpeedCtrlMode",
            "VehicleSpeedCameraControlMode",
            "AtcLaneCount",
            "AtcTurnPointShift",
            "AtcMerge",
        ] {
            params.put(key, b"").unwrap();
        }
        assert!((Settings::curve_factor(&params).unwrap() - 1.0).abs() < 1e-9);
        assert!((Settings::curve_response(&params).unwrap() - 1.0).abs() < 1e-9);
        let empty = Settings::read(&params).unwrap();
        assert_eq!(empty.curve_lower_limit, 30.0);
        assert_eq!(empty.road_limit_offset, -1.0);
        assert!(empty.is_metric);
        assert!((empty.map_turn_factor - 1.0).abs() < 1e-9);
        assert!((empty.curve_factor - 1.0).abs() < 1e-9);
        assert!((empty.curve_response - 1.0).abs() < 1e-9);
        assert_eq!(empty.control_mode, 2);
        assert_eq!(empty.camera_control_mode, 1);
        assert!(!empty.atc_lane_count);
        assert!(!empty.atc_turn_point_shift);
        assert!(!empty.atc_merge);

        // Opting in explicitly enables each Rust-only ATC feature.
        for key in ["AtcLaneCount", "AtcTurnPointShift", "AtcMerge"] {
            params.put(key, b"1").unwrap();
        }
        let opted_in = Settings::read(&params).unwrap();
        assert!(opted_in.atc_lane_count);
        assert!(opted_in.atc_turn_point_shift);
        assert!(opted_in.atc_merge);
    }

    #[test]
    fn curve_response_scales_tenths_and_defaults_non_positive() {
        let (_dir, params) = test_params();
        for (raw, expected) in [
            (&b"5"[..], 0.5),
            (&b"10"[..], 1.0),
            (&b"15"[..], 1.5),
            (&b"30"[..], 3.0),
            (&b"0"[..], 1.0),
            (&b"-5"[..], 1.0),
            (&b""[..], 1.0),
        ] {
            params.put("AutoCurveSpeedResponse", raw).unwrap();
            let direct = Settings::curve_response(&params).unwrap();
            let settings = Settings::read(&params).unwrap();
            assert!(
                (direct - expected).abs() < 1e-9,
                "raw={:?} got={direct} expected={expected}",
                std::str::from_utf8(raw),
            );
            assert!((settings.curve_response - expected).abs() < 1e-9);
        }
    }
}
