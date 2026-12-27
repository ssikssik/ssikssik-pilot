use crate::{state::Settings, Error};
use openpilot_desire::types::Config;
use openpilot_params::Params;

pub fn open() -> Result<Params, Error> {
    Ok(Params::for_runtime()?)
}

fn present(params: &Params, key: &str) -> Result<Option<Vec<u8>>, Error> {
    Ok(params.get(key)?.filter(|bytes| !bytes.is_empty()))
}

pub fn float(params: &Params, key: &str) -> Result<f64, Error> {
    let Some(bytes) = present(params, key)? else {
        return Ok(0.0);
    };
    openpilot_platform::number::strtof(&bytes)
        .map(f64::from)
        .ok_or(Error::Contract("invalid float parameter"))
}

pub fn integer(params: &Params, key: &str) -> Result<i32, Error> {
    let Some(bytes) = present(params, key)? else {
        return Ok(0);
    };
    let value = openpilot_platform::number::strtol(&bytes)
        .ok_or(Error::Contract("invalid integer parameter"))?;
    i32::try_from(value).map_err(|_| Error::Contract("integer parameter out of range"))
}

pub fn use_wide(params: &Params) -> Result<bool, Error> {
    bool_or_default(params, "UseWideCamera", true)
}

pub(crate) fn bool_or_default(params: &Params, key: &str, default: bool) -> Result<bool, Error> {
    let bytes = params.get(key)?.filter(|bytes| !bytes.is_empty());
    Ok(match bytes {
        Some(value) => value == b"1",
        None => default,
    })
}

pub fn jetlink_join_driving(params: &Params) -> Result<bool, Error> {
    if present(params, "JetlinkJoinDriving")?.is_none() {
        return Ok(true);
    }
    Ok(integer(params, "JetlinkJoinDriving")? == 1)
}

fn float_or_default(params: &Params, key: &str, default: f64) -> Result<f64, Error> {
    if present(params, key)?.is_none() {
        return Ok(default);
    }
    float(params, key)
}

fn clamped_int_or_default(
    params: &Params,
    key: &str,
    default: i32,
    min: i32,
    max: i32,
) -> Result<i32, Error> {
    if present(params, key)?.is_none() {
        return Ok(default.clamp(min, max));
    }
    match integer(params, key) {
        Ok(value) => Ok(value.clamp(min, max)),
        Err(Error::Contract(_)) => Ok(default.clamp(min, max)),
        Err(error) => Err(error),
    }
}

/// Match common/stopping_params.py without writing to Params on the frame thread.
pub fn stopping_speed(params: &Params) -> Result<f64, Error> {
    if present(params, "VEgoStopping")?.is_none() {
        return Ok(0.5);
    }
    match float(params, "VEgoStopping") {
        Ok(raw) if raw.is_finite() => Ok(raw.max(10.) * 0.01),
        Ok(_) | Err(Error::Contract("invalid float parameter")) => Ok(0.5),
        Err(error) => Err(error),
    }
}

pub fn settings(params: &Params) -> Result<Settings, Error> {
    Ok(Settings {
        custom_lateral_delay: float_or_default(params, "SteerActuatorDelay", 0.0)? * 0.01,
        lateral_smooth: float_or_default(params, "LatSmoothSec", 13.0)? * 0.01,
        longitudinal_delay: float_or_default(params, "LongActuatorDelay", 20.0)? * 0.01,
        v_ego_stopping: stopping_speed(params)?,
        camera_yaw_trim: float(params, "CameraYawTrimDeg")? * 0.01,
        jetlink_join_driving: jetlink_join_driving(params)?,
    })
}

#[cfg(test)]
fn desire_config(params: &Params, ev4: bool) -> Result<Config, Error> {
    desire_config_for(params, ev4, false)
}

#[cfg(test)]
fn desire_config_for(
    params: &Params,
    ev4: bool,
    kick_supported: bool,
) -> Result<Config, Error> {
    let profile = if ev4 {
        openpilot_drive_profiles::drive_profile("KIA_EV4")
    } else {
        openpilot_drive_profiles::Profile::default()
    };
    desire_config_for_profile(params, profile, kick_supported)
}

pub fn desire_config_for_profile(
    params: &Params,
    profile: openpilot_drive_profiles::Profile,
    kick_supported: bool,
) -> Result<Config, Error> {
    let kick = params.get_bool("CanfdBlinkerKick")?;
    let model_mode_ok = integer(params, "CanfdBlinkerKickModelMode")? != 1;
    let mode2 = integer(params, "AutoBlinkerControl")? == 2;
    let legacy_control = params.get_bool("CanfdBlinkerControl")?;
    Ok(Config {
        ev4: openpilot_desire::ev4::Settings {
            kick_model: kick && model_mode_ok,
            city_signal: Some(
                (kick_supported || (profile.hyundai_city_signal && model_mode_ok)) && kick && mode2 && !legacy_control,
            ),
            pre_lane: params.get_bool("AtcPreLaneChange")?,
            pre_lane_distance: clamped_int_or_default(
                params,
                "AtcPreLaneChangeDistance",
                2000,
                0,
                3500,
            )?,
            city_pre_lane_distance: clamped_int_or_default(
                params,
                "AtcCityPreLaneChangeDistance",
                500,
                0,
                1000,
            )?,
            // Python shares AtcPreLaneChange across navigation sources.
            separate: false,
            sensor_lane_fallback: profile.lane_clear_s > 0. && !profile.hyundai_wrapped_nav,
            lane_clear_s: profile.lane_clear_s,
            prefer_second: profile.prefer_second_lane
                && bool_or_default(params, "PreferSecondLane", false)?,
            keep_right_time: clamped_int_or_default(params, "KeepRightLaneTime", 30, 0, 120)?,
            stock_pre_lane: false,
            return_after_pass: bool_or_default(params, "AutoOvertakeReturnEnabled", true)?,
            pass: bool_or_default(params, "AutoOvertakeEnabled", true)?,
            min_speed: clamped_int_or_default(params, "AutoOvertakeMinSpeed", 60, 40, 110)?,
            drop: clamped_int_or_default(params, "AutoOvertakeSpeedDropPct", 10, 5, 30)?,
            max_drop: clamped_int_or_default(params, "AutoOvertakeMaxDropPct", 30, 0, 70)?,
            fast_diff: clamped_int_or_default(params, "AutoOvertakeFastSpeedDiff", 20, 0, 50)?,
            slow_time: clamped_int_or_default(params, "AutoOvertakeSlowTime", 10, 3, 30)?,
            cooldown: clamped_int_or_default(params, "AutoOvertakeCooldown", 30, 5, 120)?,
            junction_assist: bool_or_default(params, "VehicleNaviJunctionAssist", false)?,
            centerline_return_guard: bool_or_default(params, "CenterlineReturnGuard", true)?,
        },
        need_torque: integer(params, "LaneChangeNeedTorque")?,
        bsd: integer(params, "LaneChangeBsd")?,
        // default 0: without BSD seen this drive, an ATC change into an existing lane
        // waits for the driver's nudge; cars without BSD set 1 (driver watches).
        atc_without_bsd: integer(params, "AtcLaneChangeNoBsd")? == 1,
        line_check: integer(params, "LaneLineCheck")?,
        // default 0: on the 12-09 drive the NOO model read "solid" on 70-100 % of
        // automatic lane change requests and held them (00000d14)
        noo_line_guard: integer(params, "NooLaneLineGuard")?,
        delay_tenths: float(params, "LaneChangeDelay")?,
        latched_turn: f64::from(integer(params, "BlinkerLatchedTurn")?) * (1. / 3.6),
        lever_wait: params
            .get("LaneChangeLeverWait")?
            .is_some_and(|value| value == b"1"),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lane_support_and_native_signals_are_independent() {
        let tmp = tempfile::tempdir().unwrap();
        let params = Params::open(tmp.path(), "lane-profile").unwrap();
        params.put("PreferSecondLane", b"1").unwrap();
        params.put("AutoBlinkerControl", b"2").unwrap();
        params.put("CanfdBlinkerKick", b"1").unwrap();
        let mut profile = openpilot_drive_profiles::Profile {
            lane_clear_s: 1.1,
            ..Default::default()
        };
        let config = desire_config_for_profile(&params, profile, false).unwrap();
        assert_eq!(config.ev4.lane_clear_s, 1.1);
        assert!(config.ev4.sensor_lane_fallback);
        for (id, enabled) in [("GENESIS_GV80", true), ("KIA_EV4", false), ("", false)] {
            let profile = openpilot_drive_profiles::drive_profile(id);
            let cfg = desire_config_for_profile(&params, profile, false).unwrap();
            assert_eq!(cfg.ev4.sensor_lane_fallback, enabled);
        }
        assert!(!config.ev4.prefer_second);
        profile.prefer_second_lane = true;
        let config = desire_config_for_profile(&params, profile, false).unwrap();
        assert!(config.ev4.prefer_second);
        assert_eq!(config.ev4.city_signal, Some(false));
        let helper = openpilot_desire::helper::DesireHelper::default()
            .with_lane_support(profile.lane_clear_s > 0., profile.hyundai_city_signal);
        assert!(helper.ev4_enabled && !helper.native_city_signal);
    }

    #[test]
    fn ev4_model_startup_and_reload_use_the_shared_atc_setting() {
        let tmp = tempfile::tempdir().unwrap();
        let params = Params::open(tmp.path(), "ev4-camera").unwrap();
        use_wide(&params).unwrap();
        settings(&params).unwrap();
        desire_config(&params, false).unwrap();
        assert!(!desire_config(&params, true).unwrap().ev4.pre_lane);

        // A stale key left over from an old installation must not select a
        // different policy when stock navigation becomes the active source.
        for key in [
            "VehicleNaviAtcSeparateSettings",
            "VehicleNaviAtcPreLaneChange",
        ] {
            std::fs::write(params.directory().join(key), b"1").unwrap();
        }
        for enabled in [true, false] {
            params
                .put("AtcPreLaneChange", if enabled { b"1" } else { b"0" })
                .unwrap();
            let cfg = desire_config(&params, true).unwrap();
            assert_eq!(cfg.ev4.pre_lane, enabled);
            assert!(!cfg.ev4.separate);
        }
    }

    #[test]
    fn non_ev4_desire_config_loads_shared_overtake_and_keep_right_while_keeping_ev4_only_off() {
        let tmp = tempfile::tempdir().unwrap();
        let params = Params::open(tmp.path(), "non-ev4").unwrap();
        params.put("CanfdBlinkerKick", b"1").unwrap();
        params.put("CanfdBlinkerKickModelMode", b"0").unwrap();
        params.put("AutoBlinkerControl", b"2").unwrap();
        params.put("CanfdBlinkerControl", b"0").unwrap();
        params.put("AtcPreLaneChange", b"1").unwrap();
        params.put("AutoOvertakeEnabled", b"1").unwrap();
        params.put("AutoOvertakeReturnEnabled", b"1").unwrap();
        params.put("AutoOvertakeMinSpeed", b"75").unwrap();
        params.put("AutoOvertakeSpeedDropPct", b"12").unwrap();
        params.put("AutoOvertakeMaxDropPct", b"0").unwrap();
        params.put("AutoOvertakeFastSpeedDiff", b"25").unwrap();
        params.put("AutoOvertakeSlowTime", b"8").unwrap();
        params.put("AutoOvertakeCooldown", b"45").unwrap();
        params.put("KeepRightLaneTime", b"40").unwrap();
        assert!(!desire_config(&params, true).unwrap().ev4.prefer_second);
        params.put("PreferSecondLane", b"1").unwrap();
        assert!(desire_config(&params, true).unwrap().ev4.prefer_second);
        params.put("VehicleNaviJunctionAssist", b"1").unwrap();

        let non_ev4 = desire_config(&params, false).unwrap();
        assert!(non_ev4.ev4.kick_model);
        assert_eq!(non_ev4.ev4.city_signal, Some(false));
        assert!(non_ev4.ev4.pre_lane);
        assert_eq!(non_ev4.ev4.city_pre_lane_distance, 500);
        assert!(non_ev4.ev4.centerline_return_guard);
        assert!(non_ev4.ev4.pass);
        assert!(non_ev4.ev4.return_after_pass);
        assert_eq!(non_ev4.ev4.min_speed, 75);
        assert_eq!(non_ev4.ev4.drop, 12);
        assert_eq!(non_ev4.ev4.max_drop, 0);
        assert_eq!(non_ev4.ev4.fast_diff, 25);
        assert_eq!(non_ev4.ev4.slow_time, 8);
        assert_eq!(non_ev4.ev4.cooldown, 45);
        assert_eq!(non_ev4.ev4.keep_right_time, 40);
        assert!(!non_ev4.ev4.prefer_second);
        assert!(non_ev4.ev4.junction_assist);

        let non_ev4_kick = desire_config_for(&params, false, true).unwrap();
        assert!(non_ev4_kick.ev4.kick_model);
        assert_eq!(non_ev4_kick.ev4.city_signal, Some(true));

        let ev4 = desire_config(&params, true).unwrap();
        assert!(ev4.ev4.kick_model);
        assert_eq!(ev4.ev4.city_signal, Some(true));
        assert!(ev4.ev4.pre_lane);
        assert_eq!(ev4.ev4.pre_lane_distance, 2000);
    }

    #[test]
    fn unset_and_corrupt_params_fall_back_to_params_keys_defaults() {
        let tmp = tempfile::tempdir().unwrap();
        let params = Params::open(tmp.path(), "defaults").unwrap();

        let s = settings(&params).unwrap();
        assert!((s.custom_lateral_delay - 0.0).abs() < 1e-9);
        assert!((s.lateral_smooth - 0.13).abs() < 1e-9);
        assert!((s.longitudinal_delay - 0.20).abs() < 1e-9);
        assert!((s.v_ego_stopping - 0.50).abs() < 1e-9);
        assert!(s.jetlink_join_driving);
        assert!(jetlink_join_driving(&params).unwrap());
        params.put("JetlinkJoinDriving", b"0").unwrap();
        assert!(!settings(&params).unwrap().jetlink_join_driving);
        assert!(!jetlink_join_driving(&params).unwrap());
        params.put("JetlinkJoinDriving", b"1").unwrap();
        assert!(settings(&params).unwrap().jetlink_join_driving);
        assert!(jetlink_join_driving(&params).unwrap());

        for ev4 in [false, true] {
            let cfg = desire_config(&params, ev4).unwrap();
            assert!(cfg.ev4.pass);
            assert!(cfg.ev4.return_after_pass);
            assert_eq!(cfg.ev4.min_speed, 60);
            assert_eq!(cfg.ev4.drop, 10);
            assert_eq!(cfg.ev4.max_drop, 30);
            assert_eq!(cfg.ev4.fast_diff, 20);
            assert_eq!(cfg.ev4.slow_time, 10);
            assert_eq!(cfg.ev4.cooldown, 30);
            assert_eq!(cfg.ev4.keep_right_time, 30);
            assert_eq!(cfg.ev4.pre_lane_distance, 2000);
            assert_eq!(cfg.ev4.city_pre_lane_distance, 500);
            assert!(!cfg.ev4.junction_assist);
            assert!(cfg.ev4.centerline_return_guard);
        }

        params.put("CenterlineReturnGuard", b"0").unwrap();
        assert!(!desire_config(&params, false).unwrap().ev4.centerline_return_guard);
        params.put("AtcCityPreLaneChangeDistance", b"1500").unwrap();
        assert_eq!(
            desire_config(&params, false).unwrap().ev4.city_pre_lane_distance,
            1000
        );

        // Corrupt integer strings fall back to Python defaults rather than aborting reload.
        for key in [
            "AutoOvertakeMinSpeed",
            "AutoOvertakeSpeedDropPct",
            "AutoOvertakeMaxDropPct",
            "AutoOvertakeFastSpeedDiff",
            "AutoOvertakeSlowTime",
            "AutoOvertakeCooldown",
            "KeepRightLaneTime",
            "AtcPreLaneChangeDistance",
        ] {
            params.put(key, b"corrupt").unwrap();
        }
        let recovered = desire_config(&params, true).unwrap();
        assert_eq!(recovered.ev4.min_speed, 60);
        assert_eq!(recovered.ev4.drop, 10);
        assert_eq!(recovered.ev4.max_drop, 30);
        assert_eq!(recovered.ev4.fast_diff, 20);
        assert_eq!(recovered.ev4.slow_time, 10);
        assert_eq!(recovered.ev4.cooldown, 30);
        assert_eq!(recovered.ev4.keep_right_time, 30);
        assert_eq!(recovered.ev4.pre_lane_distance, 2000);

        // Explicit custom distance clamps to 0..=3500.
        params.put("AtcPreLaneChangeDistance", b"4200").unwrap();
        assert_eq!(desire_config(&params, true).unwrap().ev4.pre_lane_distance, 3500);
        params.put("AtcPreLaneChangeDistance", b"-50").unwrap();
        assert_eq!(desire_config(&params, true).unwrap().ev4.pre_lane_distance, 0);
    }
}
