use super::{CarrotPlanner, EventName, Input, Navigation, XState};
use openpilot_control_policy::math::minimum;

const CURVE_DECEL_MAX_KPH: f64 = 80.;
const CURVE_DECEL_START_KPH: f64 = 3.;
const CURVE_DECEL_END_KPH: f64 = 1.;

impl CarrotPlanner {
    pub(super) fn navigation(
        &mut self,
        input: &Input<'_>,
        navigation: Option<&Navigation>,
        cruise: f64,
        clock: &mut impl FnMut() -> f64,
    ) -> (f64, bool) {
        let Some(navigation) = navigation else {
            self.traffic_state_carrot = 0;
            self.carrot_stay_stop = false;
            self.active_carrot = 0;
            self.distance_to_turn = 0.;
            self.atc_type.clear();
            self.navi_decel_active = false;
            self.curve_decel_active = false;
            return (cruise, false);
        };
        let traffic = if self.signal_detection_suspended {
            0
        } else {
            navigation.traffic_state
        };
        self.carrot_stay_stop = false;
        let trigger = if matches!(navigation.atc_type.as_str(), "turn left" | "atc left")
            || input.car.left_blinker
        {
            if self.traffic_state_carrot == 1 && traffic == 3 {
                true
            } else {
                self.carrot_stay_stop = matches!(traffic, 1 | 2);
                false
            }
        } else {
            self.traffic_state_carrot == 1 && traffic == 2
        };
        self.traffic_state_carrot = traffic;
        if trigger {
            if self.soft_hold_active > 0 {
                self.add_signal_event(EventName::TrafficSignChanged, clock);
            } else if matches!(self.x_state, XState::E2eStop | XState::E2eStopped) {
                self.x_state = XState::E2eCruise;
                self.traffic_starting_count = 200;
            }
        }
        self.active_carrot = navigation.active_carrot;
        self.distance_to_turn = navigation.x_dist_to_turn;
        let active = (self.active_carrot > 1 || navigation.x_turn_info > 0)
            && 0. < self.distance_to_turn
            && self.distance_to_turn < 100.;
        self.atc_type.clone_from(&navigation.atc_type);
        self.curve_decel_active = self.curve_decel(input, navigation, cruise);
        self.navi_decel_active = matches!(
            navigation.desired_source.as_str(),
            "hda" | "hda_bump" | "cam" | "bump" | "hda_section" | "section" | "school"
        ) && navigation.desired_speed <= cruise
            && !input.car.gas_pressed
            && !input.car.standstill
            || self.curve_decel_active;
        (minimum(cruise, navigation.desired_speed), active)
    }

    /// Vision curve slowing uses the quicker cap response only for a clear excess
    /// before a tight curve. Fast, gentle curves keep the ordinary response.
    fn curve_decel(&self, input: &Input<'_>, navigation: &Navigation, cruise: f64) -> bool {
        // The planner converts displayed targets with the same ratio.
        let ratio = if input.car.v_clu_ratio.is_finite() && input.car.v_clu_ratio > 0.5 {
            input.car.v_clu_ratio
        } else {
            1.
        };
        let excess = input.car.v_ego * 3.6 - navigation.desired_speed * ratio;
        navigation.desired_source == "vturn"
            && navigation.desired_speed <= cruise.min(CURVE_DECEL_MAX_KPH)
            && excess
                > if self.curve_decel_active {
                    CURVE_DECEL_END_KPH
                } else {
                    CURVE_DECEL_START_KPH
                }
            && !input.car.gas_pressed
            && !input.car.standstill
    }

    pub(super) fn eco_control(&mut self, ego_kph: f64, cruise: f64) -> f64 {
        let mut apply = cruise;
        if self.config.eco_over_speed > 0 {
            if self.eco_target_speed > 0. {
                if self.eco_target_speed < cruise {
                    self.eco_target_speed = cruise;
                } else if self.eco_target_speed > cruise {
                    self.eco_target_speed = 0.;
                }
            } else if self.eco_target_speed == 0. && ego_kph + 3. < cruise && cruise > 20. {
                self.eco_target_speed = cruise;
            }
            if self.eco_target_speed != 0. {
                if ego_kph > self.eco_target_speed {
                    self.eco_target_speed = 0.;
                } else {
                    apply = self.eco_target_speed + f64::from(self.config.eco_over_speed);
                }
            }
        } else {
            self.eco_target_speed = 0.;
        }
        apply
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        car_state::CarState, model::Model, parameters::Parameters, radar::Radar,
        types::Personality, Error,
    };

    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(if key == "MyDrivingMode" { 3 } else { 0 })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }

    #[test]
    fn atc_active_checks_turn_info_alongside_active_carrot() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        let car = CarState::default();
        let model = Model::default();
        let radar = Radar::default();
        let input = Input {
            car: &car,
            model: &model,
            radar: &radar,
            personality: Personality::Standard,
            navigation: None,
            navigation_receive_time: None,
            mode_checks: false,
            lane_valid: false,
            model_ns: 0,
            radar_ns: 0,
            car_ns: 0,
            live_tracks_ns: 0,
            sensors_valid: false,
            pose_ns: 0,
            pose_valid: false,
            yaw_rate: 0.,
        };
        for (active_carrot, x_turn_info, dist, expected) in [
            (1, 2, 50., true),
            (0, 1, 99.9, true),
            (1, 0, 50., false),
            (1, -1, 50., false),
            (2, 0, 50., true),
            (1, 2, 0., false),
            (1, 2, 100., false),
        ] {
            let nav = Navigation {
                active_carrot,
                x_turn_info,
                x_dist_to_turn: dist,
                desired_speed: 60.,
                ..Navigation::default()
            };
            let (speed, active) = planner.navigation(&input, Some(&nav), 80., &mut || 100.);
            assert_eq!(speed, 60.);
            assert_eq!(
                active, expected,
                "active_carrot={active_carrot} x_turn_info={x_turn_info} dist={dist}"
            );
        }
    }

    #[test]
    fn navi_decel_active_tracks_speed_cap_sources_and_overrides() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        let model = Model::default();
        let radar = Radar::default();
        let run = |planner: &mut CarrotPlanner,
                   car: &CarState,
                   nav: Option<&Navigation>,
                   cruise: f64| {
            let input = Input {
                car,
                model: &model,
                radar: &radar,
                personality: Personality::Standard,
                navigation: nav,
                navigation_receive_time: None,
                mode_checks: false,
                lane_valid: false,
                model_ns: 0,
                radar_ns: 0,
                car_ns: 0,
                live_tracks_ns: 0,
                sensors_valid: false,
                pose_ns: 0,
                pose_valid: false,
                yaw_rate: 0.,
            };
            planner.navigation(&input, nav, cruise, &mut || 100.)
        };

        let mut car = CarState::default();
        for source in [
            "hda",
            "hda_bump",
            "cam",
            "bump",
            "hda_section",
            "section",
            "school",
        ] {
            let nav = Navigation {
                desired_speed: 60.,
                desired_source: source.into(),
                ..Navigation::default()
            };
            let _ = run(&mut planner, &car, Some(&nav), 80.);
            assert!(planner.navi_decel_active, "{source}");
        }
        // Non-cap sources or higher desired speed do not activate navi_decel_active.
        for (source, desired) in [("road", 60.), ("vturn", 60.), ("cam", 90.)] {
            let nav = Navigation {
                desired_speed: desired,
                desired_source: source.into(),
                ..Navigation::default()
            };
            let _ = run(&mut planner, &car, Some(&nav), 80.);
            assert!(!planner.navi_decel_active, "{source}/{desired}");
        }
        // Gas override, standstill, or missing navigation clears navi_decel_active.
        let cam = Navigation {
            desired_speed: 60.,
            desired_source: "cam".into(),
            ..Navigation::default()
        };
        car.gas_pressed = true;
        let _ = run(&mut planner, &car, Some(&cam), 80.);
        assert!(!planner.navi_decel_active);
        car.gas_pressed = false;
        car.standstill = true;
        let _ = run(&mut planner, &car, Some(&cam), 80.);
        assert!(!planner.navi_decel_active);
        car.standstill = false;
        let _ = run(&mut planner, &car, Some(&cam), 80.);
        assert!(planner.navi_decel_active);
        let _ = run(&mut planner, &car, None, 80.);
        assert!(!planner.navi_decel_active);
    }

    #[test]
    fn vision_curve_uses_quick_response_only_for_a_clear_excess_before_a_tight_curve() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        let model = Model::default();
        let radar = Radar::default();
        // Slowing for another source does not lower the starting threshold.
        planner.navi_decel_active = true;
        let mut run = |kph: f64, desired: f64, cruise: f64, gas: bool, standstill: bool| {
            let car = CarState {
                v_ego: kph / 3.6,
                gas_pressed: gas,
                standstill,
                ..CarState::default()
            };
            let nav = Navigation {
                desired_speed: desired,
                desired_source: "vturn".into(),
                ..Navigation::default()
            };
            let input = Input {
                car: &car,
                model: &model,
                radar: &radar,
                personality: Personality::Standard,
                navigation: Some(&nav),
                navigation_receive_time: None,
                mode_checks: false,
                lane_valid: false,
                model_ns: 0,
                radar_ns: 0,
                car_ns: 0,
                live_tracks_ns: 0,
                sensors_valid: false,
                pose_ns: 0,
                pose_valid: false,
                yaw_rate: 0.,
            };
            planner.navigation(&input, Some(&nav), cruise, &mut || 100.);
            planner.navi_decel_active
        };
        assert!(!run(62.9, 60., 80., false, false));
        assert!(run(63.1, 60., 80., false, false));
        assert!(run(61.1, 60., 80., false, false));
        assert!(!run(60.9, 60., 80., false, false));
        assert!(!run(62., 60., 80., false, false));
        assert!(!run(100., 81., 110., false, false));
        assert!(!run(70., 60., 50., false, false));
        assert!(!run(70., 60., 80., true, false));
        assert!(!run(70., 60., 80., false, true));
    }
}
