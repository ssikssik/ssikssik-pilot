use super::{Error, AUTO_SPEED_LIMIT, FSD_14, HAS_VEHICLE_BUS, MISSING_DAS_SETTINGS};
use crate::{
    core::Message,
    firmware::{Ecu, Firmware},
    vehicle_params::{self, FinishOptions},
};
use openpilot_cereal::car_capnp::car_params::{self, SafetyModel, SteerControlType};
use openpilot_params::Params;

pub struct ParamsInput<'a> {
    pub candidate: &'a str,
    pub fingerprints: &'a [(u8, Vec<(u32, usize)>)],
    pub firmware: &'a [Firmware],
    pub alpha_long: bool,
    pub settings: &'a Params,
}
fn contains(fingerprints: &[(u8, Vec<(u32, usize)>)], bus: u8, address: u32) -> bool {
    size(fingerprints, bus, address).is_some()
}
fn size(fingerprints: &[(u8, Vec<(u32, usize)>)], bus: u8, address: u32) -> Option<usize> {
    fingerprints
        .iter()
        .filter(|(b, _)| *b == bus)
        .flat_map(|(_, frames)| frames.iter())
        .find(|(a, _)| *a == address)
        .map(|(_, len)| *len)
}
pub fn parameters(input: ParamsInput<'_>) -> Result<Message, Error> {
    let mut message = vehicle_params::baseline(input.candidate)?;
    let platform = vehicle_params::platform(input.candidate)?;
    let mut cp = message.get_root::<car_params::Builder>()?;
    cp.set_brand("tesla");
    cp.set_steer_limit_timer(0.4);
    cp.set_steer_actuator_delay(0.1);
    cp.set_steer_at_standstill(true);
    cp.set_steer_control_type(SteerControlType::Angle);
    let mut flags = cp.reborrow_as_reader().get_flags();
    let mut safety = 0;
    // carrot 9518ffdc: only the observed Model Y Gen2 body protocol. Other buses
    // reuse 0x399 with other lengths; a car with UI_warning (0x311, 7 bytes) stays legacy.
    let fp = input.fingerprints;
    let hw4_gen2 = input.candidate == "TESLA_MODEL_Y"
        && size(fp, 2, 0x399) == Some(8)
        && size(fp, 0, 0x1e5) == Some(8)
        && size(fp, 0, 0x311) != Some(7);
    if hw4_gen2 {
        flags |= super::HW4_GEN2;
        safety |= super::SAFETY_HW4_GEN2;
        if [0x3f5, 0x40a].iter().all(|&a| size(fp, 1, a) == Some(8)) {
            flags |= super::HW4_GEN2_VEHICLE_BUS;
        }
    } else if !contains(fp, 2, 0x293) {
        flags |= MISSING_DAS_SETTINGS;
    }
    cp.set_radar_unavailable(hw4_gen2 || !contains(fp, 1, 0x410) || platform.dbc_radar.is_none());
    let vehicle = contains(input.fingerprints, 1, 0x3df);
    if vehicle {
        flags |= HAS_VEHICLE_BUS;
        if matches!(input.candidate, "TESLA_MODEL_3" | "TESLA_MODEL_Y")
            && input.settings.get_bool("TeslaAutoTurnSignals")?
        {
            flags |= super::AUTO_TURN_SIGNALS;
            safety |= 8; // TeslaSafetyFlags.AUTO_TURN_SIGNALS
        }
    }
    cp.set_alpha_longitudinal_available(true);
    if input.alpha_long {
        cp.set_openpilot_longitudinal_control(true);
        safety |= 1;
        if matches!(input.candidate, "TESLA_MODEL_3" | "TESLA_MODEL_Y")
            && input.settings.get_bool("TeslaCanTrafficStop")?
        {
            flags |= super::CAN_TRAFFIC_STOP;
        }
        if matches!(input.candidate, "TESLA_MODEL_3" | "TESLA_MODEL_Y")
            && input.settings.get_bool("TeslaDashSpeed")?
        {
            flags |= super::DASH_SPEED;
        }
        if vehicle && input.settings.get_bool("TeslaAutoSpeedLimit")? {
            flags |= AUTO_SPEED_LIMIT;
            safety |= 4;
        }
        cp.set_v_ego_stopping(0.1);
        cp.set_v_ego_starting(0.1);
        cp.set_stopping_decel_rate(0.3);
    }
    let versions: &[&[u8]] = match input.candidate {
        "TESLA_MODEL_3" => &[
            b"TeMYG4_Main_0.0.0 (77),E4HP015.04.5",
            b"TeMYG4_Main_0.0.0 (78),E4HP015.05.0",
        ],
        "TESLA_MODEL_Y" => &[
            b"TeMYG4_Legacy3Y_0.0.0 (6),Y4003.04.0",
            b"TeMYG4_Main_0.0.0 (77),Y4003.05.4",
        ],
        _ => &[],
    };
    if input
        .firmware
        .iter()
        .any(|fw| fw.ecu == Ecu::Eps && versions.contains(&fw.fw_version.as_slice()))
    {
        flags |= FSD_14;
        safety |= 2;
    }
    cp.set_flags(flags);
    cp.set_dashcam_only(input.candidate == "TESLA_MODEL_X");
    let mut config = cp.reborrow().init_safety_configs(1).get(0);
    config.set_safety_model(SafetyModel::Tesla);
    config.set_safety_param(safety);
    vehicle_params::finish(
        cp,
        input.settings,
        FinishOptions {
            firmware: input.firmware,
        },
    )?;
    Ok(message)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::tesla::{AUTO_TURN_SIGNALS, CAN_TRAFFIC_STOP, DASH_SPEED};

    fn build(
        candidate: &str,
        has_vehicle_bus: bool,
        alpha_long: bool,
        auto_speed_limit: bool,
        auto_turn_signals: bool,
        can_traffic_stop: bool,
        dash_speed: bool,
    ) -> (u32, u16) {
        let dir = tempfile::tempdir().unwrap();
        let settings = Params::open(dir.path(), "d").unwrap();
        settings
            .put_bool("TeslaAutoSpeedLimit", auto_speed_limit)
            .unwrap();
        settings
            .put_bool("TeslaAutoTurnSignals", auto_turn_signals)
            .unwrap();
        settings
            .put_bool("TeslaCanTrafficStop", can_traffic_stop)
            .unwrap();
        settings.put_bool("TeslaDashSpeed", dash_speed).unwrap();
        let fp = if has_vehicle_bus {
            vec![(1, vec![(0x3df, 8)])]
        } else {
            vec![]
        };
        let msg = parameters(ParamsInput {
            candidate,
            fingerprints: &fp,
            firmware: &[],
            alpha_long,
            settings: &settings,
        })
        .unwrap();
        let cp = msg.get_root_as_reader::<car_params::Reader>().unwrap();
        (
            cp.get_flags(),
            cp.get_safety_configs().unwrap().get(0).get_safety_param(),
        )
    }

    #[test]
    fn dash_speed_requires_alpha_long_and_does_not_grant_tx() {
        for model in ["TESLA_MODEL_3", "TESLA_MODEL_Y"] {
            for (alpha_long, enabled) in [(true, true), (true, false), (false, true)] {
                let (flags, safety) = build(model, false, alpha_long, false, false, false, enabled);
                assert_eq!(flags & DASH_SPEED != 0, alpha_long && enabled);
                assert_eq!(safety, u16::from(alpha_long));
            }
        }
    }

    #[test]
    fn tesla_tx_flags_require_vehicle_bus_alpha_long_and_settings() {
        // Default off: vehicle bus + alpha_long alone must NOT unlock AUTO_SPEED_LIMIT or AUTO_TURN_SIGNALS.
        let (flags, safety) = build("TESLA_MODEL_Y", true, true, false, false, false, false);
        assert_eq!(flags & AUTO_SPEED_LIMIT, 0);
        assert_eq!(flags & AUTO_TURN_SIGNALS, 0);
        assert_eq!(flags & CAN_TRAFFIC_STOP, 0);
        assert_eq!(safety & (4 | 8), 0);

        // Missing vehicle bus (0x3DF): neither AUTO_TURN_SIGNALS nor AUTO_SPEED_LIMIT may be unlocked.
        let (flags, safety) = build("TESLA_MODEL_Y", false, true, true, true, true, false);
        assert_eq!(flags & AUTO_SPEED_LIMIT, 0);
        assert_eq!(flags & AUTO_TURN_SIGNALS, 0);
        assert_eq!(safety & (4 | 8), 0);
        assert_ne!(flags & CAN_TRAFFIC_STOP, 0);

        // Without alpha_long: CAN_TRAFFIC_STOP and AUTO_SPEED_LIMIT stay off; AUTO_TURN_SIGNALS still allowed with vehicle bus.
        let (flags, safety) = build("TESLA_MODEL_3", true, false, true, true, true, false);
        assert_eq!(flags & AUTO_SPEED_LIMIT, 0);
        assert_eq!(flags & CAN_TRAFFIC_STOP, 0);
        assert_eq!(safety & 4, 0);
        assert_ne!(flags & AUTO_TURN_SIGNALS, 0);
        assert_ne!(safety & 8, 0);

        // All guards satisfied on Model Y: all three flags + safety bits 1|4|8 set.
        let (flags, safety) = build("TESLA_MODEL_Y", true, true, true, true, true, false);
        assert_ne!(flags & AUTO_SPEED_LIMIT, 0);
        assert_ne!(flags & AUTO_TURN_SIGNALS, 0);
        assert_ne!(flags & CAN_TRAFFIC_STOP, 0);
        assert_eq!(safety & (1 | 4 | 8), 1 | 4 | 8);
    }
}
