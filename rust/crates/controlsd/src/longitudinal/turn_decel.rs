//! Positive propulsion only. Mirrors controls/lib/turn_decel.py.
use crate::inputs::Inputs;

#[derive(Default)]
pub(super) struct TurnDecel {
    cue: Option<(u8, f64, u64)>,
    start: u64,
    decel_start: u64,
    braking: u64,
}

fn city_turn(s: &Inputs) -> Option<(u8, f64, u64)> {
    let nav = &s.carrot;
    let cs = &s.car;
    let now = (s.now * 1e9).round() as u64;
    if !s.carrot_fresh
        || nav.desired_source != "hda_atc"
        || !(0. < nav.desired && nav.desired <= 40.)
        || s.times.nav == 0
        || now.checked_sub(s.times.nav)? > 200_000_000
        || s.times.car == 0
        || now.checked_sub(s.times.car)? > 100_000_000
        || nav.external_route_active
        || nav.vehicle_navi_atc_blocked
        || !cs.navi_available
        || cs.navi_turn_source != 1
        || cs.navi_turn_distance_unconfirmed
        || cs.navi_motorway
        || cs.navi_controlled_access
        || cs.navi_mainline
        || cs.navi_tunnel
        || cs.navi_roundabout
    {
        return None;
    }
    let icon = cs.navi_turn_display_type;
    let distance = match (icon, cs.navi_turn_info) {
        (0x43, 2) | (0x46, 1)
            if nav.vehicle_navi_atc_active
                && nav.turn_info == i32::from(cs.navi_turn_info)
                && nav.turn_distance > 0.
                && (nav.turn_distance - cs.navi_turn_distance).abs() <= 5. =>
        {
            cs.navi_turn_distance
        }
        // Speed-only notices must not inherit a held turn from the previous intersection.
        _ if nav.vehicle_navi_atc_active || nav.turn_info != -1 || nav.turn_distance != 0. => {
            return None
        }
        (0x44, 12) => cs.navi_turn_distance,
        // A 10 o'clock notice has no directional ATC distance.
        (0x45, -1) if cs.navi_notice_speed_valid => cs.navi_notice_distance,
        _ => return None,
    };
    (distance > 0. && distance <= 40.).then_some((icon, distance, now))
}

impl TurnDecel {
    pub(super) fn limit(&mut self, s: &Inputs, available: bool, last: f64) -> f64 {
        let cue = available.then(|| city_turn(s)).flatten();
        let Some((icon, distance, now)) = cue else {
            *self = Self::default();
            return f64::INFINITY;
        };
        let cs = &s.car;
        let plan = &s.longitudinal;
        if !cs.can_valid
            || cs.can_timeout
            || !cs.drive
            || !(3. ..=12.5).contains(&cs.speed)
            || cs.gas
            || cs.brake
            || cs.paddle_pause
            || cs.regen_braking
            || cs.brake_hold
            || cs.parking_brake
            || cs.standstill
            || cs.cruise_standstill
            || cs.carrot_cruise
            || plan.stop
            || plan.fcw
            || !matches!(plan.x_state, 1 | 2 | 3 | 6)
            || plan.has_lead
            || s.transition.smooth_stop
            || plan.coast_target > 0.
            || !plan.cruise_source
            || !matches!(plan.signal_observation_color, 0 | 1)
            || s.transition.signal_action > 2
            || !s.radar_current
            || s.radar.radar_fault
            || s.radar.lead.status
            || s.radar.lead_two
            || s.radar.cut_in
            || ![plan.acceleration, plan.jerk, plan.speed, cs.accel, last]
                .into_iter()
                .all(f64::is_finite)
        {
            *self = Self::default();
            return f64::INFINITY;
        }
        if self.cue.is_none_or(|(prior, d, t)| {
            prior != icon || distance > d + 3. || !(1..=50_000_000).contains(&now.saturating_sub(t))
        }) {
            *self = Self::default();
        }
        self.cue = cue;
        let stopping = matches!(plan.x_state, 3 | 6);
        if !stopping || plan.acceleration > -0.05 {
            self.decel_start = 0;
        } else if self.decel_start == 0 {
            self.decel_start = now;
        }
        if stopping {
            if self.start == 0 {
                self.start = now;
            }
            if now - self.start >= 150_000_000 {
                if plan.acceleration < 0. {
                    if self.decel_start > 0 && now - self.decel_start >= 100_000_000 {
                        self.braking = now;
                    } else if self.braking == 0 {
                        return (last - 0.015).max(0.);
                    }
                } else if self.braking == 0 && plan.jerk < 0. && plan.acceleration < 0.3 {
                    // Ease positive speed feedback out as a stop plan crosses zero.
                    return (2. * plan.acceleration).max(last - 0.015);
                }
            }
        } else {
            self.start = 0;
        }
        if self.braking == 0 {
            return f64::INFINITY;
        }
        let elapsed = (now - self.braking) as f64 * 1e-9;
        if elapsed >= 4. {
            self.braking = 0;
            return f64::INFINITY;
        }
        // Never add braking. At most 2 s of hold, then 1 m/s³ back to normal.
        (last - 0.015).max(0.).max(elapsed - 2.)
    }
}

#[cfg(test)]
pub(super) fn approach() -> Inputs {
    let mut s = Inputs::default();
    s.now = 1.;
    s.times.nav = 1_000_000_000;
    s.times.car = s.times.nav;
    s.carrot_fresh = true;
    s.carrot.desired = 25.;
    s.carrot.turn_info = -1;
    s.carrot.desired_source = "hda_atc".into();
    s.car.navi_available = true;
    s.car.navi_turn_source = 1;
    s.car.navi_turn_display_type = 0x45;
    s.car.navi_turn_info = -1;
    s.car.navi_notice_speed_valid = true;
    s.car.navi_notice_distance = 20.;
    s.car.drive = true;
    s.car.can_valid = true;
    s.car.speed = 5.156;
    s.car.cruise = 50.;
    s.longitudinal.speed = s.car.speed;
    s.longitudinal.acceleration = -0.5;
    s.longitudinal.jerk = 0.35;
    s.longitudinal.cruise_source = true;
    s.longitudinal.x_state = 3;
    s.longitudinal.cruise_target = 25.;
    s.transition.current = true;
    s.transition.allow_throttle = true;
    s.radar_current = true;
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tick(g: &mut TurnDecel, s: &mut Inputs, n: usize) -> f64 {
        let mut result = f64::INFINITY;
        for _ in 0..n {
            s.now += 0.01;
            s.times.nav = (s.now * 1e9).round() as u64;
            s.times.car = s.times.nav;
            result = g.limit(s, true, 0.);
        }
        result
    }

    #[test]
    fn live_distance_for_notice_and_directional_turns_only() {
        let mut s = approach();
        assert!(city_turn(&s).is_some());
        s.car.navi_notice_speed_valid = false;
        assert!(city_turn(&s).is_none());
        s.car.navi_turn_display_type = 0x44;
        s.car.navi_turn_info = 12;
        s.car.navi_turn_distance = 27.;
        assert!(city_turn(&s).is_some());
        for (icon, info) in [(0x43, 2), (0x46, 1)] {
            s.car.navi_turn_display_type = icon;
            s.car.navi_turn_info = info;
            s.carrot.turn_info = i32::from(info);
            s.carrot.vehicle_navi_atc_active = true;
            s.carrot.turn_distance = 33.;
            assert!(city_turn(&s).is_none());
            s.carrot.turn_distance = 29.;
            assert!(city_turn(&s).is_some());
        }
        s.times.nav -= 200_000_001;
        assert!(city_turn(&s).is_none());
        s.times.nav = s.times.car + 1;
        assert!(city_turn(&s).is_none());
    }

    #[test]
    fn speed_only_notice_cannot_inherit_another_maneuver() {
        for (icon, info, prior) in [(0x45, -1, 2), (0x44, 12, 1)] {
            for (active, turn, dist) in [
                (true, -1, 0.),
                (false, prior, 0.),
                (false, -1, 100.),
                (true, prior, 100.),
            ] {
                let mut s = approach();
                let mut guard = TurnDecel::default();
                s.car.navi_turn_display_type = icon;
                s.car.navi_turn_info = info;
                if icon == 0x44 {
                    s.car.navi_turn_distance = 20.;
                }
                assert_eq!(tick(&mut guard, &mut s, 25), 0.);
                s.longitudinal.x_state = 2;
                s.carrot.vehicle_navi_atc_active = active;
                s.carrot.turn_info = turn;
                s.carrot.turn_distance = dist;
                assert!(tick(&mut guard, &mut s, 1).is_infinite());
                assert_eq!(guard.braking, 0);
            }
        }
    }

    #[test]
    fn discarded_approach_cannot_be_reused() {
        let changes: &[fn(&mut Inputs)] = &[
            |s| s.car.brake = true,
            |s| s.car.gas = true,
            |s| s.car.navi_turn_distance_unconfirmed = true,
            |s| s.car.navi_notice_distance = 24.,
            |s| s.car.navi_roundabout = true,
            |s| s.carrot.external_route_active = true,
            |s| s.carrot.vehicle_navi_atc_blocked = true,
            |s| s.car.can_timeout = true,
            |s| s.longitudinal.signal_observation_color = 2,
            |s| s.transition.signal_action = 3,
            |s| s.longitudinal.fcw = true,
            |s| s.radar.lead.status = true,
            |s| s.radar.cut_in = true,
            |s| s.radar_current = false,
            |s| s.now += 0.051,
            |s| s.now -= 0.010,
        ];
        for change in changes {
            let mut guard = TurnDecel::default();
            let mut s = approach();
            assert_eq!(tick(&mut guard, &mut s, 25), 0.);
            s.longitudinal.x_state = 2;
            assert_eq!(tick(&mut guard, &mut s, 1), 0.);
            change(&mut s);
            assert!(tick(&mut guard, &mut s, 1).is_infinite());
            assert!(guard.braking == 0);
        }
    }

    #[test]
    fn short_braking_impulse_cannot_arm_and_sustained_approach_expires() {
        let mut s = approach();
        let mut guard = TurnDecel::default();
        s.longitudinal.acceleration = 0.2;
        tick(&mut guard, &mut s, 25);
        s.longitudinal.acceleration = -0.1;
        tick(&mut guard, &mut s, 5);
        s.longitudinal.x_state = 2;
        assert!(tick(&mut guard, &mut s, 1).is_infinite());
        s.longitudinal.x_state = 3;
        assert_eq!(tick(&mut guard, &mut s, 25), 0.);
        s.longitudinal.x_state = 2;
        assert_eq!(tick(&mut guard, &mut s, 200), 0.);
        assert!((tick(&mut guard, &mut s, 1) - 0.01).abs() < 1e-6);
        assert!(tick(&mut guard, &mut s, 200).is_infinite());
    }
}
