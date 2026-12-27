use super::{CarState, CarrotServ};

const BUMP_GAS_FLOOR_RESUME_MAX_KPH: f64 = 60.;

impl CarrotServ {
    pub fn gas_floor(
        &mut self,
        car: &CarState,
        desired: f64,
        source: &str,
        road_changed: bool,
        now: f64,
    ) -> (f64, String) {
        let rising = car.gas_pressed && !self.speed.event_gas_pressed;
        self.speed.event_gas_pressed = car.gas_pressed;
        let ego_kph = car.v_ego * 3.6;
        if matches!(source, "hda" | "hda_section" | "hda_bump" | "school") {
            let floor_active = source == "hda_bump" || self.settings.camera_control_mode == 2;
            if !floor_active {
                self.speed.gas_override = 0.;
            } else {
                if source != self.speed.last_source
                    || car.v_ego < 0.1
                    || desired > 150.
                    || car.brake_pressed
                    || road_changed
                {
                    self.speed.gas_override = 0.;
                }
                if self.speed.gas_override <= 0. {
                    if rising
                        && !car.brake_pressed
                        && car.v_ego >= 0.1
                        && desired <= 150.
                        && desired < ego_kph
                    {
                        self.speed.gas_override = ego_kph;
                    }
                } else if car.gas_pressed {
                    self.speed.gas_override = ego_kph.max(self.speed.gas_override);
                }
            }
            self.speed.last_source = source.into();
            let overriding = floor_active && desired < self.speed.gas_override;
            if source == "school" {
                if !overriding {
                    self.speed.school_override_since = None;
                } else if let Some(since) = self.speed.school_override_since {
                    if now - since >= 3. {
                        self.speed.school_suppressed = true;
                    }
                } else {
                    self.speed.school_override_since = Some(now);
                }
            } else if !self.speed.school_suppressed {
                self.speed.school_override_since = None;
            }
            return if overriding {
                (self.speed.gas_override, "gas".into())
            } else {
                (desired, source.into())
            };
        }
        if source == "route" || (source == "hda_atc" && matches!(self.nav.turn_info, 1 | 2)) {
            // Successive bends and turns share a source. Only the current
            // pedal may override the live approach speed.
            self.speed.gas_override = if car.gas_pressed && !car.brake_pressed && car.v_ego >= 0.1 {
                ego_kph
            } else {
                0.
            };
            self.speed.gas_pressed_state = car.gas_pressed;
            self.speed.last_source = source.into();
            return if desired < self.speed.gas_override {
                (self.speed.gas_override, "gas".into())
            } else {
                (desired, source.into())
            };
        }
        if source != self.speed.last_source {
            self.speed.gas_override = 0.;
            self.speed.gas_pressed_state = car.gas_pressed;
        }
        if car.v_ego < 0.1
            || desired > 150.
            || matches!(source, "cam" | "section" | "police")
            || car.brake_pressed
            || road_changed
        {
            self.speed.gas_override = 0.;
        } else if source == "bump" {
            if self.speed.gas_override <= 0. {
                if rising && desired < ego_kph {
                    self.speed.gas_override = ego_kph;
                }
            } else if car.gas_pressed {
                self.speed.gas_override = ego_kph.max(self.speed.gas_override);
            }
        } else if car.gas_pressed && !self.speed.gas_pressed_state {
            self.speed.gas_override = ego_kph.max(self.speed.gas_override);
        } else {
            self.speed.gas_pressed_state = false;
        }
        self.speed.last_source = source.into();
        if desired < self.speed.gas_override {
            (self.speed.gas_override, "gas".into())
        } else {
            (desired, source.into())
        }
    }

    // A retained gas floor can mask a bump even if the selected source
    // was a turn. Only resume it at local-road speeds after pedal release.
    pub(super) fn resume_bump(
        car: &CarState,
        target: (f64, String),
        bump: (f64, &str),
    ) -> (f64, String) {
        if target.1 == "gas"
            && !car.gas_pressed
            && bump.0 < target.0
            && car.v_ego <= BUMP_GAS_FLOOR_RESUME_MAX_KPH / 3.6
            && !car.navi_motorway
            && !car.vehicle_navi_controlled_access_road
            && !car.vehicle_navi_curve_road_allowed
        {
            (bump.0, bump.1.into())
        } else {
            target
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{CarState, CarrotServ};

    fn serv(turn_info: i64, distance: f64) -> CarrotServ {
        let settings = serde_json::from_value(serde_json::json!({"bump_speed":0.,"bump_time":0.,"bump_end_distance":0.,"control_end":0.,"rear_hold_distance":0.,"control_mode":0,"vehicle_can_control":0,"school_control":false,"camera_control_mode":0,"safety_factor":0.,"deceleration":0.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":0.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"en"})).unwrap();
        let mut s = CarrotServ::new(settings);
        s.nav.turn_info = turn_info;
        s.nav.x_turn_distance = distance;
        s
    }

    fn at(s: &mut CarrotServ, kph: f64, gas: bool, cap: f64) -> (f64, String) {
        let car = CarState {
            v_ego: kph / 3.6,
            gas_pressed: gas,
            ..CarState::default()
        };
        s.gas_floor(&car, cap, "vturn", false, 0.)
    }

    /// 58 km/h under a vision cap: the pedal pressed once, then released.
    fn pressed(turn_info: i64, distance: f64) -> CarrotServ {
        let mut s = serv(turn_info, distance);
        at(&mut s, 58., false, 57.);
        assert_eq!(at(&mut s, 58., true, 55.), (58., "gas".into()));
        s
    }

    #[test]
    fn curve_gas_floor_stays_until_source_change_or_brake_even_near_turn() {
        let mut s = pressed(2, 140.);
        assert_eq!(at(&mut s, 58., false, 50.), (58., "gas".into()));
        s.nav.x_turn_distance = 60.;
        assert_eq!(at(&mut s, 56., false, 40.), (58., "gas".into()));
        s.nav.x_turn_distance = 28.;
        assert_eq!(at(&mut s, 50., false, 30.), (58., "gas".into()));
        // Brake clears the retained gas floor.
        let brake_car = CarState {
            v_ego: 50. / 3.6,
            brake_pressed: true,
            ..CarState::default()
        };
        assert_eq!(
            s.gas_floor(&brake_car, 30., "vturn", false, 0.3),
            (30., "vturn".into())
        );
    }

    #[test]
    fn route_gas_override_lasts_only_while_pedal_is_pressed() {
        let mut s = serv(2, 80.);
        let mut car = CarState {
            v_ego: 65. / 3.6,
            gas_pressed: true,
            ..CarState::default()
        };
        assert_eq!(
            s.gas_floor(&car, 48.8, "route", false, 0.),
            (65., "gas".into())
        );
        // Releasing the accelerator immediately resumes the route speed ceiling.
        car.gas_pressed = false;
        assert_eq!(
            s.gas_floor(&car, 48.8, "route", false, 0.1),
            (48.8, "route".into())
        );
        assert_eq!(s.speed.gas_override, 0.);
    }

    #[test]
    fn stock_turn_releases_gas_floor_on_first_frame() {
        let mut s = serv(2, 100.);
        let mut car = CarState {
            v_ego: 58. / 3.6,
            gas_pressed: false,
            ..CarState::default()
        };
        assert_eq!(
            s.gas_floor(&car, 55., "hda_atc", false, 0.),
            (55., "hda_atc".into())
        );
        car.gas_pressed = true;
        assert_eq!(
            s.gas_floor(&car, 50., "hda_atc", false, 0.1),
            (58., "gas".into())
        );
        car.gas_pressed = false;
        s.nav.x_turn_distance = 50.;
        assert_eq!(
            s.gas_floor(&car, 30., "hda_atc", false, 0.2),
            (30., "hda_atc".into())
        );
        assert_eq!(s.speed.gas_override, 0.);
    }
}
