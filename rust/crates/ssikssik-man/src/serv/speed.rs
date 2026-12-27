use super::{CarState, CarrotServ, RearEvent};

pub fn current_speed(distance: f64, target: (f64, f64), deceleration: f64) -> f64 {
    let (safe_kph, safe_time) = target;
    let safe_ms = safe_kph / 3.6;
    let distance = distance - safe_ms * safe_time;
    if distance <= 0. {
        return safe_kph;
    }
    let temp = safe_ms.powi(2) + 2. * deceleration * distance;
    let speed = if temp < 0. { safe_ms } else { temp.sqrt() };
    safe_kph.max(250_f64.min(speed * 3.6))
}

pub fn countdown(distance: f64, previous: (f64, i64), v_ego: f64) -> (i64, f64, bool) {
    if distance <= 0. {
        return (100, 0., false);
    }
    let calculated = num_traits::ToPrimitive::to_i64(
        &(((distance - v_ego).max(1.) / v_ego.max(1.)) + 0.5).trunc(),
    )
    .unwrap_or(i64::MAX);
    let new_target = previous.0 > 0. && distance - previous.0 > 20_f64.max(v_ego * 2.);
    let rearmed = new_target && previous.1 <= 11;
    let left = if new_target {
        calculated
    } else {
        previous.1.min(calculated)
    };
    (if rearmed { 100 } else { left }, distance, rearmed)
}

#[derive(Clone, Debug)]
pub(super) struct BumpHold {
    distance: f64,
    expires: f64,
    last: f64,
}

impl CarrotServ {
    // The stored GPS/ego ratio converts enforcement targets to cluster km/h.
    // A disabled or unlearned ratio and the 250 sentinel pass through.
    pub(super) fn camera_target(&self, target: f64, car: Option<&CarState>) -> f64 {
        let ratio = car.map_or(0., |c| c.v_clu_ratio);
        crate::speed_calib::camera_target_kph(target, self.settings.gps_speed_ratio, ratio)
    }

    // As in ssikssik_serv._effective_vehicle_bump_distance, take the hold
    // first so every rejection drops it, including loss of the car stream.
    pub(super) fn bump_distance(&mut self, car: Option<&CarState>, delta: f64, now: f64) -> f64 {
        let old = self.bump_hold.take();
        let Some(car) = car else { return 0. };
        if self.speed.external_active
            || self.settings.vehicle_can_control == 0
            || self.settings.control_mode < 2
        {
            return 0.;
        }
        let raised = self.last_bump_cruise > 0. && car.v_cruise > self.last_bump_cruise + 0.5;
        self.last_bump_cruise = car.v_cruise;
        let moving = car.v_ego > 2. && !car.gas_pressed && !car.brake_pressed;
        let raw = car.speed_bump_distance;
        if !raw.is_finite() || !now.is_finite() {
            return 0.;
        }
        if raw > 0. {
            if moving && raw <= 80. && self.vehicle_bump(car) {
                self.bump_hold = Some(BumpHold {
                    distance: raw,
                    expires: now + 1.8,
                    last: now,
                });
            }
            return raw;
        }
        if let Some(mut hold) = old {
            if moving && !raised && car.steering_angle_deg.abs() < 45. && now >= hold.last {
                // A stalled process must not extend the hold past its deadline.
                hold.distance -= delta.max(0.);
                hold.last = now;
                if now < hold.expires && self.bump_active(hold.distance) {
                    let distance = hold.distance;
                    self.bump_hold = Some(hold);
                    return distance;
                }
            }
        }
        0.
    }

    pub fn external_safety(&self) -> bool {
        if !self.speed.external_active || self.settings.control_mode <= 0 || self.off_route {
            return false;
        }
        if self.nav.speed_type >= 0
            && self.nav.speed_limit > 0.
            && (self.nav.speed_distance > 0.
                || (matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance > -250.))
        {
            return true;
        }
        self.settings.rear_hold_distance > 0.
            && self
                .speed
                .rear_events
                .iter()
                .any(|e| e.target + self.settings.rear_hold_distance > self.speed.total_distance)
    }
    pub fn bump_active(&self, distance: f64) -> bool {
        distance > self.settings.bump_end_distance
    }
    pub fn vehicle_camera(&self, car: &CarState) -> bool {
        !self.speed.external_active
            && self.settings.camera_control_mode > 0
            && car.speed_limit > 0.
            && car.speed_limit_distance > 0.
            && !(car.school_zone_active && self.speed.school_suppressed)
            && !(self.settings.camera_control_mode == 3 && car.gas_pressed)
    }
    pub fn vehicle_bump(&self, car: &CarState) -> bool {
        !self.speed.external_active
            && self.settings.vehicle_can_control != 0
            && self.settings.control_mode >= 2
            && self.bump_active(car.speed_bump_distance)
    }
    pub fn vehicle_school(&mut self, car: &CarState) -> bool {
        if !car.school_zone_active {
            self.speed.school_override_since = None;
            self.speed.school_suppressed = false;
            return false;
        }
        !self.speed.external_active
            && self.settings.school_control
            && self.settings.camera_control_mode > 0
            && !self.speed.school_suppressed
            && !(self.settings.camera_control_mode == 3 && car.gas_pressed)
    }
    pub fn vehicle_section(&self, car: &CarState) -> bool {
        !self.speed.external_active
            && self.settings.vehicle_can_control != 0
            && self.settings.camera_control_mode > 0
            && car.vehicle_navi_section_active
            && car.vehicle_navi_speed > 0.
            && !(self.settings.camera_control_mode == 3 && car.gas_pressed)
    }
    pub fn vehicle_curve_available(car: &CarState) -> bool {
        let route_active = car.vehicle_navi_curve_route_active;
        let route_state = car.vehicle_navi_curve_route_state;
        car.vehicle_navi_curve_road_allowed
            && (route_active || matches!(route_state, 0 | 1)
                || (route_state == 2 && car.vehicle_navi_curve_is_ramp))
            && car.vehicle_navi_curve_speed > 0.
            && car.vehicle_navi_curve_curvature.abs() >= 1e-7
    }
    pub fn vehicle_curve_enabled(&self, car: &CarState) -> bool {
        Self::curve_allowed(
            car, self.speed.external_active, self.settings.vehicle_curve_control,
            self.settings.vehicle_ramp_curve_control, self.settings.vehicle_curve_mpp_control,
        )
    }
    pub fn curve_allowed(car: &CarState, external: bool, curve: bool, ramp: bool, mpp: bool) -> bool {
        if external || !Self::vehicle_curve_available(car) {
            return false;
        }
        let is_ramp = car.vehicle_navi_curve_is_ramp;
        let enabled = if is_ramp { ramp } else { curve };
        enabled && (car.vehicle_navi_curve_route_active || (mpp && (car.vehicle_navi_curve_route_state == 0
            || (is_ramp && car.vehicle_navi_curve_route_state == 2))))
    }
    pub fn vehicle_curve_calculated_speed(&self, car: &CarState) -> f64 {
        if self.speed.external_active || !Self::vehicle_curve_available(car) {
            return 0.;
        }
        if car.vehicle_navi_curve_is_ramp && !self.settings.vehicle_ramp_curve_control {
            return 0.;
        }
        let target_speed = self
            .settings
            .curve_lower_limit
            .max(car.vehicle_navi_curve_speed * self.settings.vehicle_curve_speed_factor);
        current_speed(
            car.vehicle_navi_curve_distance,
            (target_speed, self.settings.vehicle_curve_control_end),
            self.settings.deceleration,
        )
    }
    pub fn vehicle_curve_speed(&self, car: &CarState) -> f64 {
        if !self.vehicle_curve_enabled(car) {
            return 250.;
        }
        self.vehicle_curve_calculated_speed(car)
    }
    pub fn vehicle_curve_display(&self, car: Option<&CarState>) -> (f64, bool) {
        let Some(car) = car else {
            return (0., false);
        };
        let speed = self.vehicle_curve_calculated_speed(car);
        // Match _vehicle_navi_curve_display_speed. A distant curve may still
        // constrain the plan later, so filter only the displayed value.
        let ego = car.v_ego.max(0.) * 3.6;
        let cruise = car.cruise_speed_cluster.max(0.) * 3.6;
        if !(speed > 0. && speed < 250.) || (ego > 5. && speed > ego.max(cruise) + 20.) {
            return (0., false);
        }
        (speed, car.vehicle_navi_curve_is_ramp)
    }
    pub fn vehicle_junction_display(&self, car: Option<&CarState>) -> (u8, u8, i32) {
        let Some(car) = car else {
            return (0, 0, 0);
        };
        if self.speed.external_active {
            return (0, 0, 0);
        }
        let jtype = car.vehicle_navi_junction_type;
        if !matches!(jtype, 1 | 2) {
            return (0, 0, 0);
        }
        let jside = car.vehicle_navi_junction_side;
        let jdist = num_traits::ToPrimitive::to_i32(&car.vehicle_navi_junction_distance.round())
            .unwrap_or(0)
            .max(0);
        (jtype, jside, jdist)
    }
    pub fn vehicle_display(&self, car: Option<&CarState>) -> (bool, i64, bool) {
        let Some(car) = car else {
            return (false, 0, false);
        };
        if self.speed.external_active
            || self.settings.vehicle_can_control == 0
            || !car.vehicle_navi_active
        {
            return (false, 0, false);
        }
        let speed = if car.school_zone_active {
            30.
        } else if car.vehicle_navi_speed > 0. {
            car.vehicle_navi_speed * self.settings.safety_factor
        } else if self.bump_active(car.speed_bump_distance) {
            self.settings.bump_speed
        } else {
            0.
        };
        let speed = num_traits::ToPrimitive::to_i64(&speed.trunc()).unwrap_or(0);
        (speed > 0, speed, car.vehicle_navi_section_active)
    }
    pub fn update_external(&mut self) -> bool {
        let active =
            self.navi_active || self.nav.active_count > 0 || self.nav.active_kisa_count > 0;
        let changed = active != self.speed.external_active;
        self.speed.external_active = active;
        if changed {
            self.speed.rear_events.clear();
            self.bump_hold = None;
            self.speed.speed_countdown_distance = 0.;
            self.speed.turn_countdown_distance = 0.;
            self.speed.left_speed_seconds = 100;
            self.speed.left_turn_seconds = 100;
            self.speed.gas_override = 0.;
            self.speed.school_override_since = None;
            self.speed.school_suppressed = false;
        }
        changed
    }
    pub fn rear_camera(&mut self, car: Option<&CarState>, delta: f64) -> (f64, f64) {
        let hold = self.settings.rear_hold_distance;
        if car.is_none()
            || delta < 0.
            || !self.speed.external_active
            || self.settings.control_mode <= 0
            || hold <= 0.
            || self.off_route
        {
            self.speed.rear_events.clear();
            return (250., 0.);
        }
        self.speed
            .rear_events
            .retain(|e| e.target + hold > self.speed.total_distance);
        if self.nav.active_carrot > 1
            && matches!(self.nav.speed_type, 75 | 76)
            && self.nav.speed_distance > 0.
            && self.nav.speed_distance <= 50.
            && self.nav.speed_limit > 0.
        {
            let target = self.speed.total_distance + self.nav.speed_distance;
            if let Some(event) = self
                .speed
                .rear_events
                .iter_mut()
                .find(|e| (e.target - target).abs() <= 40.)
            {
                event.speed = event.speed.min(self.nav.speed_limit);
            } else {
                self.speed.rear_events.push(RearEvent {
                    target,
                    speed: self.nav.speed_limit,
                });
            }
        }
        self.speed
            .rear_events
            .iter()
            .min_by(|a, b| a.speed.total_cmp(&b.speed))
            .map_or((250., 0.), |e| {
                (
                    e.speed,
                    (e.target + hold - self.speed.total_distance).max(0.),
                )
            })
    }
    pub fn countdown_distance(&self, car: Option<&CarState>) -> f64 {
        let mut distance = f64::INFINITY;
        if self.speed.external_active
            && self.nav.speed_distance > 0.
            && !(self.nav.speed_type == 22 && self.settings.countdown_mode == 1)
        {
            distance = self.nav.speed_distance;
        }
        if let Some(car) = car.filter(|c| {
            !self.speed.external_active
                && self.settings.vehicle_can_control != 0
                && c.vehicle_navi_active
        }) {
            if car.speed_limit_distance > 0. {
                distance = distance.min(car.speed_limit_distance);
            }
            if self.settings.countdown_mode >= 2 && car.speed_bump_distance > 0. {
                distance = distance.min(car.speed_bump_distance);
            }
        }
        if distance.is_infinite() {
            0.
        } else {
            distance
        }
    }
    pub fn countdown_alert(&mut self, left: i64, source: &str, ego_kph: f64) {
        if left > 11 {
            self.speed.left_seconds = 100;
            self.speed.max_left_seconds = 100;
            self.speed.carrot_left_seconds = 100;
            self.speed.sdi_inform = false;
            return;
        }
        self.speed.sdi_inform = matches!(source, "cam" | "hda");
        self.speed.max_left_seconds =
            (num_traits::ToPrimitive::to_i64(&(ego_kph / 10.).trunc()).unwrap_or(0) + 1)
                .clamp(6, 11);
        if left != self.speed.left_seconds {
            if left == self.speed.max_left_seconds && self.speed.sdi_inform {
                self.speed.carrot_left_seconds = 11;
            } else if (1..self.speed.max_left_seconds).contains(&left)
                || (left == 0 && self.speed.left_seconds == 1)
            {
                self.speed.carrot_left_seconds = left;
            }
            self.speed.left_seconds = left;
        }
    }
}

#[cfg(test)]
mod vehicle_curve_tests {
    use super::{CarState, CarrotServ};
    use crate::serv::settings::Settings;

    fn serv(curve_on: bool, mpp: bool, ramp: bool) -> CarrotServ {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({
            "bump_speed": 0., "bump_time": 0., "bump_end_distance": 0.,
            "control_end": 0., "rear_hold_distance": 0., "control_mode": 0,
            "vehicle_can_control": 0, "school_control": false, "camera_control_mode": 0,
            "safety_factor": 1., "deceleration": 1.2, "countdown_mode": 0,
            "turn_speed_mode": 0, "map_turn_factor": 1., "auto_turn_speed": 0.,
            "auto_turn_map_change": 0, "auto_turn_control": 0, "auto_turn_end": 0.,
            "curve_lower_limit": 30., "is_metric": true, "road_limit_offset": 0.,
            "curve_factor": 1., "language": "ko"
        }))
        .unwrap();
        settings.vehicle_curve_control = curve_on;
        settings.vehicle_curve_mpp_control = mpp;
        settings.vehicle_ramp_curve_control = ramp;
        CarrotServ::new(settings)
    }

    fn navigation() -> CarrotServ {
        let mut s = serv(true, true, true);
        s.settings.vehicle_can_control = 1;
        s.settings.control_mode = 2;
        s.settings.camera_control_mode = 1;
        s.settings.countdown_mode = 2;
        s.settings.bump_end_distance = 2.;
        s.settings.school_control = true;
        s
    }

    fn frame(tick: u32, car: CarState) -> crate::serv::TickInput {
        crate::serv::TickInput {
            now: 1. + f64::from(tick) * 0.05,
            car: Some(car),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        }
    }

    #[test]
    fn successive_route_caps_resume_on_the_first_released_frame() {
        let mut s = navigation();
        s.settings.turn_speed_mode = 3;
        for (i, (gas, brake, cap, target, source)) in [
            (false, false, 58., 58., "route"),
            (true, false, 50., 65., "gas"),
            (true, false, 42., 65., "gas"),
            (false, false, 35., 35., "route"),
            (true, true, 30., 30., "route"),
            (false, false, 55., 55., "route"),
        ]
        .into_iter()
        .enumerate()
        {
            let mut input = frame(
                i as u32,
                CarState {
                    v_ego: 65. / 3.6,
                    gas_pressed: gas,
                    brake_pressed: brake,
                    ..CarState::default()
                },
            );
            input.route_speed = cap;
            let d = s.tick(input);
            assert_eq!(
                (d.source.as_str(), d.desired_speed),
                (source, target),
                "frame {i}"
            );
        }
    }

    #[test]
    fn bump_after_gas_release_obeys_source_speed_and_road_class() {
        for external in [false, true] {
            for road in 0..5 {
                let mut s = navigation();
                s.settings.bump_speed = 30.;
                s.settings.bump_time = 5.;
                if external {
                    s.nav.active_count = 6;
                    s.nav.active_sdi_count = 6;
                    s.nav.speed_type = 22;
                    s.nav.speed_limit = 30.;
                    s.nav.speed_distance = 20.;
                }
                let kph = if road == 4 { 61. } else { 60. };
                let mut car = CarState {
                    v_ego: kph / 3.6,
                    speed_bump_distance: 20.,
                    navi_motorway: road == 1,
                    vehicle_navi_controlled_access_road: road == 2,
                    vehicle_navi_curve_road_allowed: road == 3,
                    ..CarState::default()
                };
                let label = if external { "bump" } else { "hda_bump" };
                assert_eq!(s.tick(frame(0, car.clone())).source, label);
                car.gas_pressed = true;
                assert_eq!(s.tick(frame(1, car.clone())).source, "gas");
                car.gas_pressed = false;
                let d = s.tick(frame(2, car));
                let expected = if road == 0 {
                    (label, 30.)
                } else {
                    ("gas", kph)
                };
                assert_eq!(d.source, expected.0, "external={external} road={road}");
                assert!((d.desired_speed - expected.1).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn recalc_and_external_session_expiry_reset_stock_candidates() {
        let mut s = navigation();
        s.settings.vehicle_curve_control_end = 2.;
        s.settings.vehicle_curve_speed_factor = 1.;
        let mut car = curve_car(false, 2, true);
        car.vehicle_navi_curve_distance = 30.;
        let ramp = s.tick(frame(0, car.clone()));
        assert_eq!(
            (ramp.source.as_str(), ramp.desired_speed),
            ("hda_ramp", 70.)
        );
        car.vehicle_navi_curve_is_ramp = false;
        assert_ne!(s.tick(frame(1, car.clone())).source, "hda_curve");
        car.vehicle_navi_section_active = true;
        car.vehicle_navi_speed = 50.;
        car.speed_limit = 50.;
        car.speed_limit_distance = 1.;
        s.settings.control_end = 2.;
        s.nav.active_count = 2;
        s.nav.active_kisa_count = 20;
        s.off_route = true;
        assert!(s.tick(frame(2, car.clone())).desired_speed > 50.);
        let restored = s.tick(frame(3, car));
        assert_eq!(
            (restored.source.as_str(), restored.desired_speed),
            ("hda_section", 50.)
        );
    }

    #[test]
    fn a_connected_source_owns_even_an_empty_or_off_route_interval() {
        let car = CarState {
            speed_limit: 50.,
            speed_limit_distance: 90.,
            speed_bump_distance: 30.,
            vehicle_navi_active: true,
            vehicle_navi_section_active: true,
            vehicle_navi_speed: 50.,
            school_zone_active: true,
            ..CarState::default()
        };
        for source in 0..3 {
            let mut s = navigation();
            assert!(s.vehicle_camera(&car) && s.vehicle_bump(&car));
            assert!(s.vehicle_section(&car) && s.vehicle_school(&car));
            assert_eq!(s.countdown_distance(Some(&car)), 30.);
            s.navi_active = source == 0;
            s.nav.active_count = i64::from(source == 1);
            s.nav.active_kisa_count = i64::from(source == 2);
            assert!(s.update_external());
            for lost in [false, true] {
                s.off_route = lost;
                assert!(!s.vehicle_camera(&car) && !s.vehicle_bump(&car));
                assert!(!s.vehicle_section(&car) && !s.vehicle_school(&car));
                assert_eq!(s.vehicle_display(Some(&car)), (false, 0, false));
                assert_eq!(s.countdown_distance(Some(&car)), 0.);
            }
            s.navi_active = false;
            s.nav.active_count = 0;
            s.nav.active_kisa_count = 0;
            assert!(s.update_external());
            assert!(s.vehicle_camera(&car) && s.vehicle_bump(&car));
        }
    }

    #[test]
    fn enforcement_uses_only_a_valid_learned_scale_and_a_cluster_ratio() {
        let mut s = navigation();
        let mut car = CarState {
            v_clu_ratio: 0.96,
            ..CarState::default()
        };
        for k in [0., 0.89, 1.06, f64::NAN] {
            s.settings.gps_speed_ratio = k;
            assert_eq!(s.camera_target(60., Some(&car)), 60.);
        }
        for k in [0.90, 0.98, 1.05] {
            s.settings.gps_speed_ratio = k;
            assert_eq!(s.camera_target(60., Some(&car)), 60. / (k * 0.96));
            assert_eq!(s.camera_target(250., Some(&car)), 250.);
            assert_eq!(s.camera_target(60., None), 60.);
        }
        for ratio in [0., 0.5, f64::INFINITY, f64::NAN] {
            car.v_clu_ratio = ratio;
            assert_eq!(s.camera_target(60., Some(&car)), 60.);
        }
    }

    #[test]
    fn only_a_nearby_bump_bridges_a_short_dropout() {
        let mut s = navigation();
        let mut car = CarState {
            v_ego: 10.,
            speed_bump_distance: 80.,
            v_cruise: 60.,
            ..CarState::default()
        };
        assert_eq!(s.bump_distance(Some(&car), 0., 1.), 80.);
        car.speed_bump_distance = 0.;
        for i in 1..=17 {
            let moved = f64::from(i);
            assert_eq!(
                s.bump_distance(Some(&car), 1., 1. + moved * 0.1),
                80. - moved
            );
        }
        assert_eq!(s.bump_distance(Some(&car), 1., 2.81), 0.);
        car.speed_bump_distance = 35.;
        s.bump_distance(Some(&car), 0., 2.9);
        car.speed_bump_distance = 0.;
        assert_eq!(s.bump_distance(Some(&car), 0., 5.), 0.);
        car.speed_bump_distance = 81.;
        assert_eq!(s.bump_distance(Some(&car), 1., 3.), 81.);
        car.speed_bump_distance = 0.;
        assert_eq!(s.bump_distance(Some(&car), 1., 3.1), 0.);
        car.speed_bump_distance = 4.;
        s.bump_distance(Some(&car), 0., 4.);
        car.speed_bump_distance = 0.;
        assert_eq!(s.bump_distance(Some(&car), 2., 4.1), 0.);
    }

    #[test]
    fn a_cancelled_bump_cannot_reappear_without_a_new_observation() {
        for cancel in 0..9 {
            let mut s = navigation();
            let mut car = CarState {
                v_ego: 10.,
                v_cruise: 60.,
                speed_bump_distance: 25.,
                ..CarState::default()
            };
            s.bump_distance(Some(&car), 0., 1.);
            car.speed_bump_distance = 0.;
            let mut lost = car.clone();
            match cancel {
                0 => lost.gas_pressed = true,
                1 => lost.brake_pressed = true,
                2 => lost.steering_angle_deg = -45.,
                3 => lost.v_cruise = 61.,
                4 => lost.v_ego = 2.,
                5 => s.settings.control_mode = 1,
                6 => s.settings.vehicle_can_control = 0,
                7 => {
                    s.navi_active = true;
                    s.update_external();
                }
                _ => (),
            }
            assert_eq!(s.bump_distance((cancel != 8).then_some(&lost), 0., 1.1), 0.);
            s.settings.control_mode = 2;
            s.settings.vehicle_can_control = 1;
            s.navi_active = false;
            s.update_external();
            assert_eq!(s.bump_distance(Some(&car), 0., 1.2), 0.);
        }
    }

    #[test]
    fn switching_sources_discards_the_bump_and_calibrates_only_enforcement() {
        let mut s = navigation();
        s.settings.gps_speed_ratio = 0.95;
        s.settings.bump_speed = 25.;
        s.settings.bump_time = 5.;
        s.settings.control_end = 4.;
        let mut car = CarState {
            v_ego: 10.,
            v_cruise: 60.,
            speed_bump_distance: 20.,
            speed_limit_distance: 35.,
            speed_limit: 50.,
            v_clu_ratio: 0.96,
            ..CarState::default()
        };
        let input = |cs: &CarState, now| crate::serv::TickInput {
            now,
            car: Some(cs.clone()),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        };
        let first = s.tick(input(&car, 1.));
        assert_eq!(
            (first.source.as_str(), first.desired_speed),
            ("hda_bump", 25.)
        );
        car.speed_bump_distance = 0.;
        assert_eq!(s.tick(input(&car, 1.05)).source, "hda_bump");
        s.navi_active = true;
        let connected = s.tick(input(&car, 1.10));
        assert_eq!(
            (connected.source.as_str(), connected.desired_speed),
            ("road", 200.)
        );
        s.navi_active = false;
        let stock = s.tick(input(&car, 1.15));
        assert_eq!(stock.source, "hda");
        assert!((stock.desired_speed - 50. / (0.95 * 0.96)).abs() < 1e-6);
    }

    fn curve_car(route_active: bool, route_state: u8, is_ramp: bool) -> CarState {
        CarState {
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_route_active: route_active,
            vehicle_navi_curve_route_state: route_state,
            vehicle_navi_curve_speed: 70.,
            vehicle_navi_curve_curvature: 0.005,
            vehicle_navi_curve_distance: 80.,
            vehicle_navi_curve_is_ramp: is_ramp,
            ..CarState::default()
        }
    }

    #[test]
    fn distant_curve_display_uses_cluster_cruise_without_changing_control() {
        let mut s = serv(true, true, true);
        s.settings.vehicle_curve_speed_factor = 1.;
        let mut car = curve_car(true, 1, true);
        car.vehicle_navi_curve_distance = 0.;
        car.vehicle_navi_curve_speed = 92.;
        car.v_ego = 15.; // 54 km/h
        car.cruise_speed = 30.; // raw cruise must not relax the display threshold
        assert_eq!(s.vehicle_curve_display(Some(&car)), (0., false));
        assert_eq!(s.vehicle_curve_speed(&car), 92.);
        car.cruise_speed_cluster = 20.; // 72 km/h, exactly 20 below the target
        assert_eq!(s.vehicle_curve_display(Some(&car)), (92., true));
        car.vehicle_navi_curve_speed = 92.1;
        assert_eq!(s.vehicle_curve_display(Some(&car)), (0., false));
        car.v_ego = 21.;
        assert_eq!(s.vehicle_curve_display(Some(&car)), (92.1, true));
        s.speed.external_active = true;
        assert_eq!(s.vehicle_curve_display(Some(&car)), (0., false));
        assert_eq!(s.vehicle_curve_speed(&car), 250.);
    }

    #[test]
    fn low_speed_curve_display_still_rejects_the_no_limit_sentinel() {
        let mut s = serv(true, true, true);
        s.settings.vehicle_curve_speed_factor = 1.;
        let mut car = curve_car(true, 1, false);
        car.vehicle_navi_curve_distance = 0.;
        car.v_ego = 5. / 3.6;
        assert_eq!(s.vehicle_curve_display(Some(&car)), (70., false));
        car.v_ego = 5.01 / 3.6;
        assert_eq!(s.vehicle_curve_display(Some(&car)), (0., false));
        car.v_ego = 0.;
        car.vehicle_navi_curve_speed = 250.;
        assert_eq!(s.vehicle_curve_display(Some(&car)), (0., false));
    }

    #[test]
    fn curve_control_respects_master_mpp_ramp_and_external_nav() {
        let car_route = curve_car(true, 1, false);
        assert_eq!(
            serv(false, true, true).vehicle_curve_speed(&car_route),
            250.
        );
        assert!(serv(true, true, true).vehicle_curve_speed(&car_route) < 250.);

        let car_mpp = curve_car(false, 0, false);
        assert!(serv(true, true, true).vehicle_curve_speed(&car_mpp) < 250.);
        assert_eq!(serv(true, false, true).vehicle_curve_speed(&car_mpp), 250.);

        let handoff = curve_car(false, 2, true);
        assert!(serv(false,true,true).vehicle_curve_enabled(&handoff));
        assert!(!serv(true,false,true).vehicle_curve_enabled(&handoff));
        assert!(!serv(true,true,false).vehicle_curve_enabled(&handoff));
        assert!(!serv(true,true,true).vehicle_curve_enabled(&curve_car(false,2,false)));
        let car_ramp = curve_car(true, 1, true);
        assert!(serv(true, true, true).vehicle_curve_speed(&car_ramp) < 250.);
        assert_eq!(serv(true, true, false).vehicle_curve_speed(&car_ramp), 250.);

        let mut ext = serv(true, true, true);
        ext.speed.external_active = true;
        assert_eq!(ext.vehicle_curve_speed(&car_route), 250.);
    }

    #[test]
    fn junction_display_suppresses_when_external_nav_active() {
        let car = CarState {
            vehicle_navi_junction_type: 1,
            vehicle_navi_junction_side: 2,
            vehicle_navi_junction_distance: 149.6,
            ..CarState::default()
        };
        let mut s = serv(true, true, true);
        assert_eq!(s.vehicle_junction_display(Some(&car)), (1, 2, 150));
        s.speed.external_active = true;
        assert_eq!(s.vehicle_junction_display(Some(&car)), (0, 0, 0));
    }
}
