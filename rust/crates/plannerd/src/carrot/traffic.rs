use super::{CarrotPlanner, EventName, Input, TrafficState, XState};
use crate::{traffic_stop::entry_allowed, Error};
use openpilot_control_policy::math::{interp, maximum, minimum};

impl CarrotPlanner {
    pub(super) fn check_stopping(
        &mut self,
        input: &Input<'_>,
        cruise: f64,
        resumed: bool,
        paddle_moving_lead: bool,
    ) -> Result<(), Error> {
        if !input.car.is_forward_driving() {
            self.stop_sign_count = 0;
            self.start_sign_count = 0;
            self.traffic_state = TrafficState::Off;
            return Ok(());
        }
        let velocities = &input.model.velocity.x;
        let last_v = *velocities
            .last()
            .ok_or(Error::Contract("missing traffic model velocity"))?;
        let first_v = velocities[0];
        let model_x = *input
            .model
            .position
            .x
            .last()
            .ok_or(Error::Contract("missing traffic model position"))?;
        // Resuming detection clears the velocity window in signal_policy.
        if self.model_updated || resumed {
            self.velocity_filter.push(last_v);
        }
        let model_v = self.velocity_filter.mean()?;
        let start = model_v > 5. || model_v > first_v + 2.;
        let speed_kph = input.car.v_ego * 3.6;
        let stop = if speed_kph < 1. {
            model_x < 20. && model_v < 10.
        } else if speed_kph < 82. {
            let distance = if input.traffic_lead() && !paddle_moving_lead {
                input.radar.lead_one.d_rel
            } else {
                1000.
            };
            let y = *input
                .model
                .position
                .y
                .last()
                .ok_or(Error::Contract("missing traffic model lateral position"))?;
            model_x < distance - 3.
                && model_x < interp(first_v * 3.6, &[60., 80.], &[120., 150.])?
                && (model_v < 3. || model_v < first_v * 0.7)
                && y.abs() < 5.
                && !(cruise != 0. && self.x_state == XState::E2eCruise && input.car.a_ego < -1.)
        } else {
            false
        };
        // A changed radar or car observation may still veto a start immediately.
        if !stop {
            self.stop_sign_count = 0;
        } else if self.model_updated || self.stop_sign_count == 0 {
            self.stop_sign_count = self.stop_sign_count.saturating_add(1);
        }
        if !start || stop {
            self.start_sign_count = 0;
        } else if self.model_updated {
            self.start_sign_count = self.start_sign_count.saturating_add(1);
        }
        self.traffic_state = if self.stop_sign_count > 0 {
            TrafficState::Red
        } else if self.start_sign_count > 4 {
            TrafficState::Green
        } else {
            TrafficState::Off
        };
        Ok(())
    }

    pub(super) fn transition(
        &mut self,
        input: &Input<'_>,
        cruise: &mut f64,
        stop: [f64; 2],
        stop_model: &mut f64,
        (previous_traffic, stop_hold, paddle_moving_lead): (TrafficState, bool, bool),
        clock: &mut impl FnMut() -> f64,
    ) -> Result<(), Error> {
        let [stop_raw, stop_rl] = stop;
        let car = input.car;
        let forward_driving = car.is_forward_driving();
        let lead_present = input.traffic_lead();
        let follow = input.lead_in_stop_range(stop_raw);
        if car.gas_pressed || car.brake_pressed {
            self.user_stop_distance = -1.;
        }
        if self.soft_hold_active > 0 {
            self.signal_stop_owned = false;
            self.x_state = XState::E2eStopped;
            if matches!(previous_traffic, TrafficState::Off | TrafficState::Red)
                && self.traffic_state == TrafficState::Green
            {
                self.add_signal_event(EventName::TrafficSignChanged, clock);
            }
        } else {
            match self.x_state {
                XState::E2eStopped => {
                    if car.gas_pressed {
                        self.x_state = XState::E2eCruise;
                    } else if follow {
                        self.x_state = XState::Lead;
                    } else if self.stopping_count == 0
                        && self.traffic_state == TrafficState::Green
                        && !self.carrot_stay_stop
                        && !car.left_blinker
                        && self.config.traffic_light_mode != 1
                        && forward_driving
                    {
                        self.x_state = XState::E2eCruise;
                        self.add_signal_event(EventName::TrafficSignGreen, clock);
                    }
                    if self.model_updated {
                        self.stopping_count = self.stopping_count.saturating_sub(1);
                    }
                    *cruise = 0.;
                }
                XState::E2eStop => {
                    self.stopping_count = 0;
                    if car.gas_pressed {
                        self.x_state = XState::E2eCruise;
                        self.traffic_starting_count = 200;
                    } else if follow && !paddle_moving_lead {
                        self.x_state = XState::Lead;
                    } else if self.traffic_state == TrafficState::Green
                        && !stop_hold
                        && forward_driving
                    {
                        self.add_signal_event(EventName::TrafficSignGreen, clock);
                        self.x_state = XState::E2eCruise;
                    } else {
                        self.comfort_brake =
                            minimum(self.comfort_brake, self.config.comfort_brake * 0.9);
                        let ratio = interp(car.v_ego * 3.6, &[0., 100.], &[1., 0.7])?;
                        let stop = stop_rl * interp(stop_rl, &[0., 50.], &[1., ratio])?;
                        if stop_hold || self.red_stop.retaining {
                            // Refine the line only if the raw model still plans a stop.
                            let v = &input.model.velocity.x;
                            let planned_stop = match (v.first(), v.last()) {
                                (Some(first), Some(last)) => *last < maximum(3., first * 0.7),
                                _ => false,
                            };
                            if !self.red_stop.retaining
                                && self.model_updated
                                && planned_stop
                                && self.actual_stop_distance > 10.
                            {
                                if let Some(&x) = input.model.position.x.get(31) {
                                    let hold = x * interp(x, &[0., 50.], &[1., ratio])?;
                                    self.actual_stop_distance +=
                                        0.1 * (hold - self.actual_stop_distance);
                                }
                            }
                        } else if self.model_updated && stop > 10. {
                            self.actual_stop_distance = stop;
                        }
                        *stop_model = 0.;
                        self.fake_cruise_distance = if self.actual_stop_distance > 10. {
                            0.
                        } else {
                            10.
                        };
                        if car.v_ego < 0.3 {
                            // No residual speed request on the first stopped tick.
                            *cruise = 0.;
                            self.stopping_count = 10;
                            self.x_state = XState::E2eStopped;
                        }
                    }
                }
                XState::E2ePrepare => {
                    if lead_present {
                        self.x_state = XState::Lead;
                    } else if self.atc_active {
                        if car.gas_pressed {
                            self.x_state = XState::E2eCruise;
                        }
                    } else if !self.signal_detection_suspended
                        && car.v_ego * 3.6 < 5.
                        && self.traffic_state != TrafficState::Green
                    {
                        self.x_state = XState::E2eStop;
                        self.actual_stop_distance = 5.;
                    } else if car.v_ego * 3.6 > 5. {
                        self.x_state = XState::E2eCruise;
                    }
                }
                XState::Lead | XState::Cruise | XState::E2eCruise | XState::E2eStopPrepare => {
                    if self.model_updated {
                        self.traffic_starting_count = self.traffic_starting_count.saturating_sub(1);
                    }
                    if lead_present
                        && !(paddle_moving_lead && self.traffic_state == TrafficState::Red)
                    {
                        self.x_state = XState::Lead;
                    } else if self.traffic_state == TrafficState::Red
                        && entry_allowed(car.steering_angle_deg)
                        && self.traffic_starting_count == 0
                        && !car.gas_pressed
                        && forward_driving
                    {
                        self.add_signal_event(EventName::TrafficStopping, clock);
                        self.x_state = XState::E2eStop;
                        self.actual_stop_distance = stop_rl;
                    } else {
                        self.x_state = XState::E2eCruise;
                    }
                }
            }
        }
        Ok(())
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
    fn held_gas_blocks_e2e_stop_entry_without_arming_red_ignore() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.x_state = XState::E2eCruise;
        planner.traffic_state = TrafficState::Red;
        let model = Model::default();
        let radar = Radar::default();
        let mut car = CarState {
            v_ego: 12.,
            gas_pressed: true,
            ..CarState::default()
        };

        // Two consecutive ticks with gas held must stay in E2eCruise and keep starting_count == 0.
        for _ in 0..2 {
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
            let (mut cruise, mut stop_model) = (20., 35.);
            planner
                .transition(
                    &input,
                    &mut cruise,
                    [35., 35.],
                    &mut stop_model,
                    (TrafficState::Red, false, false),
                    &mut || 100.,
                )
                .unwrap();
            assert_eq!(planner.x_state, XState::E2eCruise);
            assert_eq!(planner.traffic_starting_count, 0);
            assert!(planner.events.is_empty());
        }

        // Releasing gas immediately allows entry into E2eStop.
        car.gas_pressed = false;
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
        let (mut cruise, mut stop_model) = (20., 35.);
        planner
            .transition(
                &input,
                &mut cruise,
                [35., 35.],
                &mut stop_model,
                (TrafficState::Red, false, false),
                &mut || 100.,
            )
            .unwrap();
        assert_eq!(planner.x_state, XState::E2eStop);
        assert_eq!(planner.actual_stop_distance, 35.);
        assert!(planner.events.contains(&EventName::TrafficStopping));
    }

    fn make_input<'a>(car: &'a CarState, model: &'a Model, radar: &'a Radar) -> Input<'a> {
        Input {
            car,
            model,
            radar,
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
        }
    }

    #[test]
    fn parked_or_parking_brake_suppresses_traffic_stopping_and_green_events() {
        let model = Model::default();
        let radar = Radar::default();
        for car in [
            CarState {
                v_ego: 0.,
                non_forward_gear: true,
                ..CarState::default()
            },
            CarState {
                v_ego: 0.,
                parking_brake: true,
                ..CarState::default()
            },
            CarState {
                v_ego: 0.,
                non_forward_gear: true,
                parking_brake: true,
                ..CarState::default()
            },
        ] {
            let input = make_input(&car, &model, &radar);

            // Red signal while parked must not emit TrafficStopping or enter E2eStop.
            let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
            planner.x_state = XState::E2eCruise;
            planner.traffic_state = TrafficState::Red;
            let (mut cruise, mut stop_model) = (20., 35.);
            planner
                .transition(
                    &input,
                    &mut cruise,
                    [35., 35.],
                    &mut stop_model,
                    (TrafficState::Red, false, false),
                    &mut || 100.,
                )
                .unwrap();
            assert_eq!(planner.x_state, XState::E2eCruise);
            assert!(!planner.events.contains(&EventName::TrafficStopping));

            // Green signal while parked in E2eStopped or E2eStop must not emit TrafficSignGreen.
            for initial_state in [XState::E2eStopped, XState::E2eStop] {
                let mut state_car = car.clone();
                if initial_state == XState::E2eStop {
                    // Above 0.3 m/s so the else branch does not promote to E2eStopped.
                    state_car.v_ego = 5.;
                }
                let state_input = make_input(&state_car, &model, &radar);
                let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
                planner.x_state = initial_state;
                planner.stopping_count = 0;
                planner.traffic_state = TrafficState::Green;
                let (mut cruise, mut stop_model) = (0., 0.);
                planner
                    .transition(
                        &state_input,
                        &mut cruise,
                        [0., 0.],
                        &mut stop_model,
                        (TrafficState::Green, false, false),
                        &mut || 100.,
                    )
                    .unwrap();
                assert_eq!(planner.x_state, initial_state);
                assert!(!planner.events.contains(&EventName::TrafficSignGreen));
            }
        }
    }

    #[test]
    fn check_stopping_clears_counts_when_not_forward_driving() {
        let mut model = Model::default();
        model.position.x = vec![5.; 33];
        model.position.y = vec![0.; 33];
        model.velocity.x = vec![0.; 33];
        let radar = Radar::default();
        let car = CarState {
            v_ego: 0.,
            non_forward_gear: true,
            ..CarState::default()
        };
        let input = make_input(&car, &model, &radar);
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.stop_sign_count = 5;
        planner.start_sign_count = 7;
        planner.traffic_state = TrafficState::Red;
        planner.model_updated = true;
        planner.check_stopping(&input, 0., false, false).unwrap();
        assert_eq!(planner.stop_sign_count, 0);
        assert_eq!(planner.start_sign_count, 0);
        assert_eq!(planner.traffic_state, TrafficState::Off);
    }

    #[test]
    fn forward_driving_standstill_keeps_traffic_events() {
        let model = Model::default();
        let radar = Radar::default();
        let car = CarState {
            v_ego: 0.,
            standstill: true,
            parking_brake: false,
            non_forward_gear: false,
            ..CarState::default()
        };
        let input = make_input(&car, &model, &radar);

        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.x_state = XState::E2eStopped;
        planner.stopping_count = 0;
        planner.traffic_state = TrafficState::Green;
        let (mut cruise, mut stop_model) = (0., 0.);
        planner
            .transition(
                &input,
                &mut cruise,
                [0., 0.],
                &mut stop_model,
                (TrafficState::Green, false, false),
                &mut || 100.,
            )
            .unwrap();
        assert_eq!(planner.x_state, XState::E2eCruise);
        assert!(planner.events.contains(&EventName::TrafficSignGreen));

        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.x_state = XState::E2eCruise;
        planner.traffic_state = TrafficState::Red;
        let (mut cruise, mut stop_model) = (0., 10.);
        planner
            .transition(
                &input,
                &mut cruise,
                [10., 10.],
                &mut stop_model,
                (TrafficState::Red, false, false),
                &mut || 100.,
            )
            .unwrap();
        assert_eq!(planner.x_state, XState::E2eStop);
        assert!(planner.events.contains(&EventName::TrafficStopping));
    }
}
