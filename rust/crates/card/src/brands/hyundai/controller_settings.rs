use super::{limits::TorqueLimits, parameters::setting_int, Error};
use openpilot_params::Params;

/// Safety bounds matching HYUNDAI_STEERING_LIMITS in safety_hyundai.h (and 11-bit CAN torque packing).
pub const HYUNDAI_CUSTOM_STEER_MAX: i32 = 512;
pub const HYUNDAI_CUSTOM_STEER_DELTA_MAX: i32 = 10;

pub struct Settings {
    pub limits: TorqueLimits,
    original_max: f64,
    original: [f64; 2],
    delta: [f64; 4],
    pub max_angle_frames: i32,
    pub ev4_shudder: bool,
    pub soft_hold_mode: u8,
    pub haptic: i32,
    pub spam: [i32; 3],
    pub speed_from_pcm: i32,
    pub debug: i32,
    pub reverse_side: i32,
    pub camera: i32,
    pub corner: i32,
    pub paddle: i32,
    pub stop_go_assist: i32,
    pub stop_go_start_strength: i32,
    pub ldws: bool,
    pub cruise_decel: f64,
    pub cruise_atc_decel: f64,
}

impl Settings {
    pub fn new(limits: TorqueLimits, params: &Params) -> Result<Self, Error> {
        Ok(Self {
            original_max: limits.max,
            original: [limits.delta_up, limits.delta_down],
            delta: [
                limits.delta_up,
                limits.delta_down,
                limits.delta_up,
                limits.delta_down,
            ],
            limits,
            max_angle_frames: 89,
            ev4_shudder: true,
            soft_hold_mode: 2,
            haptic: 0,
            spam: [8, 30, 1],
            speed_from_pcm: 0,
            debug: 0,
            reverse_side: 0,
            camera: setting_int(params, "HyundaiCameraSCC")?,
            corner: 0,
            paddle: setting_int(params, "PaddleMode")?,
            stop_go_assist: 0,
            stop_go_start_strength: 5,
            ldws: params.get_bool("IsLdwsCar")?,
            cruise_decel: super::settings_float::read(params, "SsikssikCruiseDecel")?,
            cruise_atc_decel: super::settings_float::read(params, "SsikssikCruiseAtcDecel")?,
        })
    }

    pub fn refresh_cruise_decel(&mut self, params: &Params) -> Result<(), Error> {
        self.cruise_decel = super::settings_float::read(params, "SsikssikCruiseDecel")?;
        self.cruise_atc_decel = super::settings_float::read(params, "SsikssikCruiseAtcDecel")?;
        Ok(())
    }

    pub fn refresh(&mut self, params: &Params) -> Result<(), Error> {
        self.ev4_shudder = setting_int(params, "EV4ShudderDamping")? != 0;
        self.max_angle_frames = setting_int(params, "MaxAngleFrames")?;
        let max = setting_int(params, "CustomSteerMax")?;
        self.limits.max = if max > 0 {
            f64::from(max.min(HYUNDAI_CUSTOM_STEER_MAX))
        } else {
            self.original_max
        };
        let up = setting_int(params, "CustomSteerDeltaUp")?;
        let down = setting_int(params, "CustomSteerDeltaDown")?;
        self.delta[0] = if up > 0 {
            f64::from(up.min(HYUNDAI_CUSTOM_STEER_DELTA_MAX))
        } else {
            self.original[0]
        };
        self.delta[1] = if down > 0 {
            f64::from(down.min(HYUNDAI_CUSTOM_STEER_DELTA_MAX))
        } else {
            self.original[1]
        };
        let up_lc = setting_int(params, "CustomSteerDeltaUpLC")?;
        let down_lc = setting_int(params, "CustomSteerDeltaDownLC")?;
        self.delta[2] = if up_lc > 0 {
            f64::from(up_lc.min(HYUNDAI_CUSTOM_STEER_DELTA_MAX))
        } else {
            self.delta[0]
        };
        self.delta[3] = if down_lc > 0 {
            f64::from(down_lc.min(HYUNDAI_CUSTOM_STEER_DELTA_MAX))
        } else {
            self.delta[1]
        };
        self.soft_hold_mode = if setting_int(params, "AutoCruiseControl")? > 1 {
            1
        } else {
            2
        };
        self.haptic = setting_int(params, "HapticFeedbackWhenSpeedCamera")?;
        self.spam = [
            setting_int(params, "CruiseButtonTest1")?,
            setting_int(params, "CruiseButtonTest2")?,
            setting_int(params, "CruiseButtonTest3")?,
        ];
        self.speed_from_pcm = setting_int(params, "SpeedFromPCM")?;
        self.debug = setting_int(params, "CanfdDebug")?;
        self.reverse_side = setting_int(params, "CanfdReverseBvmSide")?;
        self.camera = setting_int(params, "HyundaiCameraSCC")?;
        self.corner = setting_int(params, "EnableCornerRadar")?;
        self.paddle = setting_int(params, "PaddleMode")?;
        self.stop_go_assist = setting_int(params, "StopGoLongAssist")?;
        self.stop_go_start_strength = match params.get("StopGoStartStrength")? {
            Some(bytes) if !bytes.is_empty() => {
                setting_int(params, "StopGoStartStrength")?.clamp(0, 10)
            }
            _ => 5,
        };
        Ok(())
    }

    pub fn lane_change(&mut self, desire: i16) {
        let index = if matches!(desire, 3 | 4) { 2 } else { 0 };
        self.limits.delta_up = self.delta[index];
        self.limits.delta_down = self.delta[index + 1];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::flags as f;

    fn set_int(params: &Params, key: &str, value: i32) {
        params.put(key, value.to_string().as_bytes()).unwrap();
    }

    #[test]
    fn custom_steer_max_passthrough_clamp_and_zero_restore() {
        for (candidate, flags, expected_org, expected_applied_max) in [
            ("HYUNDAI_GRANDEUR_IG", f::LEGACY | f::CLUSTER_GEARS, 409.0, 512.0),
            ("KIA_EV6", f::CANFD | f::CAMERA_SCC, 270.0, 512.0),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let params = Params::open(dir.path(), "d").unwrap();
            let limits = TorqueLimits::new(candidate, flags);
            assert_eq!(limits.max, expected_org);

            let mut settings = Settings::new(limits, &params).unwrap();
            set_int(&params, "CustomSteerMax", 250);
            settings.refresh(&params).unwrap();
            assert_eq!(settings.limits.max, 250.0);

            // Clamps excessive values to HYUNDAI_CUSTOM_STEER_MAX (512) so 11-bit CAN packing never overflows,
            // and apply_classic_limits keeps classic CAN strictly within Panda safety (512).
            set_int(&params, "CustomSteerMax", 30_000);
            settings.refresh(&params).unwrap();
            assert_eq!(settings.limits.max, f64::from(HYUNDAI_CUSTOM_STEER_MAX));
            assert_eq!(settings.limits.max, 512.0);
            settings.limits.apply_classic_limits(flags);
            assert_eq!(settings.limits.max, expected_applied_max);

            // Resetting CustomSteerMax=0 (or negative) restores original platform STEER_MAX.
            set_int(&params, "CustomSteerMax", 0);
            settings.refresh(&params).unwrap();
            assert_eq!(settings.limits.max, expected_org);

            set_int(&params, "CustomSteerMax", -50);
            settings.refresh(&params).unwrap();
            assert_eq!(settings.limits.max, expected_org);
        }
    }

    #[test]
    fn custom_steer_delta_passthrough_clamp_lc_fallback_and_zero_restore() {
        for (candidate, flags, org_up, org_down, cap_up, cap_down) in [
            ("HYUNDAI_GRANDEUR_IG", f::LEGACY | f::CLUSTER_GEARS, 3.0, 7.0, 10.0, 10.0),
            ("KIA_EV6", f::CANFD | f::CAMERA_SCC, 2.0, 3.0, 10.0, 10.0),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let params = Params::open(dir.path(), "d").unwrap();
            let limits = TorqueLimits::new(candidate, flags);
            assert_eq!([limits.delta_up, limits.delta_down], [org_up, org_down]);

            let mut settings = Settings::new(limits, &params).unwrap();

            // Values above HYUNDAI_CUSTOM_STEER_DELTA_MAX (10) are clamped to 10; classic CAN keeps Panda safety cap (10, 10).
            set_int(&params, "CustomSteerDeltaUp", 25);
            set_int(&params, "CustomSteerDeltaDown", 30);
            set_int(&params, "CustomSteerDeltaUpLC", 15);
            set_int(&params, "CustomSteerDeltaDownLC", 20);
            settings.refresh(&params).unwrap();
            settings.lane_change(0);
            assert_eq!([settings.limits.delta_up, settings.limits.delta_down], [10.0, 10.0]);
            settings.limits.apply_classic_limits(flags);
            assert_eq!([settings.limits.delta_up, settings.limits.delta_down], [cap_up, cap_down]);
            settings.lane_change(3);
            assert_eq!([settings.limits.delta_up, settings.limits.delta_down], [10.0, 10.0]);
            settings.limits.apply_classic_limits(flags);
            assert_eq!([settings.limits.delta_up, settings.limits.delta_down], [cap_up, cap_down]);

            // Values within 1..=10 pass through; LC=0 falls back to base deltas.
            set_int(&params, "CustomSteerDeltaUp", 4);
            set_int(&params, "CustomSteerDeltaDown", 8);
            set_int(&params, "CustomSteerDeltaUpLC", 0);
            set_int(&params, "CustomSteerDeltaDownLC", 0);
            settings.refresh(&params).unwrap();
            settings.lane_change(0);
            assert_eq!([settings.limits.delta_up, settings.limits.delta_down], [4.0, 8.0]);
            settings.lane_change(4);
            assert_eq!([settings.limits.delta_up, settings.limits.delta_down], [4.0, 8.0]);

            // Resetting all to 0 restores original platform deltas.
            set_int(&params, "CustomSteerDeltaUp", 0);
            set_int(&params, "CustomSteerDeltaDown", 0);
            settings.refresh(&params).unwrap();
            settings.lane_change(0);
            assert_eq!([settings.limits.delta_up, settings.limits.delta_down], [org_up, org_down]);
            settings.lane_change(3);
            assert_eq!([settings.limits.delta_up, settings.limits.delta_down], [org_up, org_down]);
        }
    }
}
