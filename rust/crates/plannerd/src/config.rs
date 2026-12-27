use crate::{lateral_planner, longitudinal_planner, Error};
use capnp::{message::ReaderOptions, serialize};
use openpilot_cereal::car_capnp::car_params;
use openpilot_control_policy::math::maximum;

pub struct Config {
    pub brand: String,
    pub car_fingerprint: String,
    pub is_ev4: bool,
    pub longitudinal: longitudinal_planner::Vehicle,
    pub lateral: lateral_planner::Vehicle,
    pub radar_unavailable: bool,
    pub front_delay: f64,
}

impl Config {
    pub fn decode(bytes: &[u8]) -> Result<Self, Error> {
        let message = serialize::read_message(bytes, ReaderOptions::new())?;
        let cp = message.get_root::<car_params::Reader<'_>>()?;
        let brand = cp.get_brand()?.to_str()?.to_owned();
        let meb = brand == "volkswagen" && cp.get_flags() & 16 != 0;
        let tesla_traffic_stop = brand == "tesla"
            && cp.get_openpilot_longitudinal_control()
            && !cp.get_dashcam_only()
            && cp.get_flags() & crate::tesla_traffic_stop::CAN_TRAFFIC_STOP != 0;
        let car_fingerprint = cp.get_car_fingerprint()?.to_str()?.to_owned();
        let is_ev4 = car_fingerprint == "KIA_EV4";
        let smooth_lead_stop_car = matches!(
            car_fingerprint.as_str(),
            "KIA_K8_HEV_1ST_GEN" | "KIA_K8_HEV_PE" | "KIA_EV4"
        );
        Ok(Self {
            brand,
            car_fingerprint,
            is_ev4,
            longitudinal: longitudinal_planner::Vehicle {
                longitudinal_control: cp.get_openpilot_longitudinal_control(),
                volkswagen_meb: meb,
                tesla_traffic_stop,
                is_ev4,
                smooth_lead_stop_car,
                passive: cp.get_passive(),
                not_car: cp.get_not_car(),
            },
            lateral: lateral_planner::Vehicle {
                wheelbase: f64::from(cp.get_wheelbase()),
                center_to_front: f64::from(cp.get_center_to_front()),
                mass: f64::from(cp.get_mass()),
                tire_stiffness_front: f64::from(cp.get_tire_stiffness_front()),
                tire_stiffness_rear: f64::from(cp.get_tire_stiffness_rear()),
            },
            radar_unavailable: cp.get_radar_unavailable(),
            front_delay: if meb {
                0.
            } else {
                maximum(0., f64::from(cp.get_radar_delay()))
            },
        })
    }
    pub fn live_tracks(&self, configured_mode: i32) -> bool {
        self.brand == "hyundai" && configured_mode >= 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn encoded_car_params(fingerprint: &str) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_car_fingerprint(fingerprint);
        cp.set_openpilot_longitudinal_control(true);
        serialize::write_message_to_words(&message)
    }

    #[test]
    fn decode_populates_is_ev4_for_longitudinal_vehicle() -> Result<(), Error> {
        let ev4 = Config::decode(&encoded_car_params("KIA_EV4"))?;
        assert_eq!(ev4.car_fingerprint, "KIA_EV4");
        assert!(ev4.is_ev4);
        assert!(ev4.longitudinal.is_ev4);
        assert!(ev4.longitudinal.smooth_lead_stop_car);

        for name in ["KIA_K8_HEV_1ST_GEN", "KIA_K8_HEV_PE"] {
            let k8 = Config::decode(&encoded_car_params(name))?;
            assert_eq!(k8.car_fingerprint, name);
            assert!(!k8.is_ev4);
            assert!(!k8.longitudinal.is_ev4);
            assert!(k8.longitudinal.smooth_lead_stop_car);
        }

        let other = Config::decode(&encoded_car_params("HYUNDAI_IONIQ_5"))?;
        assert_eq!(other.car_fingerprint, "HYUNDAI_IONIQ_5");
        assert!(!other.is_ev4);
        assert!(!other.longitudinal.is_ev4);
        assert!(!other.longitudinal.smooth_lead_stop_car);
        assert!(!other.longitudinal.passive);
        assert!(!other.longitudinal.not_car);
        Ok(())
    }

    #[test]
    fn course_session_capability_decodes_independent_of_fingerprint() -> Result<(), Error> {
        use crate::signal::course::CourseSession;

        for fingerprint in [
            "HYUNDAI_IONIQ_5_PE",
            "TOYOTA_RAV4",
            "TESLA_MODEL_3",
            "OTHER",
        ] {
            for (long_ctrl, passive, not_car, expected) in [
                (true, false, false, true),
                (false, false, false, false),
                (true, true, false, false),
                (true, false, true, false),
            ] {
                let mut message = capnp::message::Builder::new_default();
                let mut cp = message.init_root::<car_params::Builder<'_>>();
                cp.set_car_fingerprint(fingerprint);
                cp.set_openpilot_longitudinal_control(long_ctrl);
                cp.set_passive(passive);
                cp.set_not_car(not_car);
                let bytes = serialize::write_message_to_words(&message);
                let cfg = Config::decode(&bytes)?;
                assert_eq!(cfg.longitudinal.longitudinal_control, long_ctrl);
                assert_eq!(cfg.longitudinal.passive, passive);
                assert_eq!(cfg.longitudinal.not_car, not_car);
                assert_eq!(
                    CourseSession::for_vehicle(
                        cfg.longitudinal.longitudinal_control,
                        cfg.longitudinal.passive,
                        cfg.longitudinal.not_car,
                    )
                    .is_some(),
                    expected
                );
            }
        }
        Ok(())
    }
}
