//! Ease positive speed feedback after a communications fault. No stale
//! target or vehicle measurement is carried across the interruption.
use crate::inputs::Inputs;

#[derive(Default)]
pub(super) struct BrakeRecovery {
    last: u64,
    since: u64,
    release: u64,
    car: u64,
    state: u64,
}

impl BrakeRecovery {
    pub(super) fn update(
        &mut self,
        s: &Inputs,
        previous: f64,
        available: bool,
        ready: bool,
    ) -> f64 {
        let state = &s.selfdrive;
        if self.last == 0 && !state.soft_disabling {
            return 0.;
        }
        let cs = &s.car;
        let plan = &s.longitudinal;
        let now = (s.now * 1e9).round() as u64;
        let fresh =
            |stamp| stamp > 0 && now.checked_sub(stamp).is_some_and(|age| age <= 50_000_000);
        if !available
            || !state.current
            || !state.enabled
            || !state.active
            || !s.transition.motion_valid
            || !fresh(s.times.car)
            || !fresh(s.times.selfdrive)
            || !cs.can_valid
            || cs.can_timeout
            || !cs.drive
            || cs.brake
            || cs.gas
            || cs.regen_braking
            || cs.parking_brake
            || cs.brake_hold
            || cs.paddle_pause
            || cs.standstill
            || cs.cruise_standstill
            || cs.soft_hold
            || cs.carrot_cruise
            || !(5. ..80.).contains(&cs.speed)
            || plan.fcw
            || plan.coast_target != 0.
            || ![cs.accel, previous, plan.acceleration, plan.speed, plan.jerk]
                .into_iter()
                .all(f64::is_finite)
        {
            *self = Self::default();
            return 0.;
        }
        let continuous =
            |stamp: u64, last| stamp.checked_sub(last).is_some_and(|d| d <= 50_000_000);
        if !(1..=50_000_000).contains(&now.saturating_sub(self.last))
            || !continuous(s.times.car, self.car)
            || !continuous(s.times.selfdrive, self.state)
        {
            *self = Self::default();
        }
        // Radar can be the failed service. Only observe actual braking here.
        // The alert string alone can outlive the soft-disabling state.
        if state.soft_disabling {
            if state.alert_type != "commIssue/softDisable" || cs.accel.max(previous) > -0.3 {
                *self = Self::default();
                return 0.;
            }
            if self.release != 0 || self.since == 0 {
                self.since = now;
                self.release = 0;
            }
            self.last = now;
            self.car = s.times.car;
            self.state = s.times.selfdrive;
            return 0.;
        }
        // Repeated inputs cannot earn braking time.
        if !ready
            || !s.radar_current
            || self.since == 0
            || self.car.min(self.state).saturating_sub(self.since) < 300_000_000
        {
            *self = Self::default();
            return 0.;
        }
        if self.release == 0 {
            self.release = now;
        }
        self.last = now;
        self.car = s.times.car;
        self.state = s.times.selfdrive;
        let age = now - self.release;
        if age >= 6_000_000_000 {
            *self = Self::default();
            return 0.;
        }
        0.75 * ((6_000_000_000 - age) as f64 / 2e9).min(1.)
    }
}

// Keep feedforward and ordinary corrections intact. Blend only the
// overshoot back in over the last two seconds.
pub(super) fn limit(weight: f64, target: f64, error: f64, output: f64) -> f64 {
    if weight > 0. && target > 0. && error > 0. && output.is_finite() {
        let knee = (target + 0.3).max(1.1);
        if output > knee {
            return output - weight * (output - knee);
        }
    }
    f64::INFINITY
}

#[cfg(test)]
mod tests {
    use super::*;

    fn step(s: &mut Inputs, history: &mut BrakeRecovery, time: u64, braking: bool) -> f64 {
        s.now = time as f64 / 1000.;
        s.times.selfdrive = time * 1_000_000;
        s.times.car = s.times.selfdrive;
        s.selfdrive.soft_disabling = braking;
        s.radar_current = !braking;
        history.update(s, -0.6, true, !braking)
    }

    fn braking(ms: u64) -> (Inputs, BrakeRecovery) {
        let mut history = BrakeRecovery::default();
        let mut s = Inputs::default();
        s.transition.motion_valid = true;
        s.selfdrive.enabled = true;
        s.selfdrive.active = true;
        s.selfdrive.current = true;
        s.selfdrive.alert_type = "commIssue/softDisable".into();
        s.car.drive = true;
        s.car.can_valid = true;
        s.car.speed = 18.;
        s.car.accel = -0.7;
        for t in (1000..=1000 + ms).step_by(10) {
            assert_eq!(step(&mut s, &mut history, t, true), 0.);
        }
        (s, history)
    }

    #[test]
    fn duration_fade_and_repeated_comm_issue() {
        let (mut s, mut h) = braking(290);
        assert_eq!(step(&mut s, &mut h, 1300, false), 0.);
        let (mut s, mut h) = braking(300);
        for age in (0..=6010).step_by(10) {
            let weight = step(&mut s, &mut h, 1310 + age, false);
            assert!((weight - 0.75 * ((6000. - age as f64) / 2000.).clamp(0., 1.)).abs() < 1e-8);
        }
        assert_eq!(h.last, 0);
        let (mut s, mut h) = braking(300);
        assert_eq!(step(&mut s, &mut h, 1310, false), 0.75);
        assert_eq!(step(&mut s, &mut h, 1320, true), 0.);
        assert_eq!(step(&mut s, &mut h, 1330, false), 0.);
    }

    #[test]
    fn driver_sensor_and_time_interruptions_discard_history() {
        let changes: &[fn(&mut Inputs)] = &[
            |s| s.car.can_valid = false,
            |s| s.car.can_timeout = true,
            |s| s.transition.motion_valid = false,
            |s| s.selfdrive.current = false,
            |s| s.selfdrive.enabled = false,
            |s| s.selfdrive.active = false,
            |s| s.car.drive = false,
            |s| s.car.speed = 4.99,
            |s| s.car.accel = f64::NAN,
            |s| s.car.gas = true,
            |s| s.car.brake = true,
            |s| s.car.regen_braking = true,
            |s| s.car.standstill = true,
            |s| s.car.brake_hold = true,
            |s| s.car.cruise_standstill = true,
            |s| s.car.parking_brake = true,
            |s| s.car.paddle_pause = true,
            |s| s.car.carrot_cruise = true,
            |s| s.car.soft_hold = true,
            |s| s.longitudinal.fcw = true,
            |s| s.longitudinal.coast_target = 1.,
            |s| s.longitudinal.jerk = f64::NAN,
        ];
        for change in changes {
            let (mut s, mut h) = braking(300);
            change(&mut s);
            assert_eq!(step(&mut s, &mut h, 1310, false), 0.);
            assert_eq!(h.last, 0);
        }
        for t in [1299, 1300, 1351] {
            let (mut s, mut h) = braking(300);
            assert_eq!(step(&mut s, &mut h, t, false), 0.);
            assert_eq!(h.last, 0);
        }
        let (mut s, mut h) = braking(300);
        s.selfdrive.alert_type = "driverDistracted/softDisable".into();
        assert_eq!(step(&mut s, &mut h, 1310, true), 0.);
        assert_eq!(step(&mut s, &mut h, 1320, false), 0.);
        for (prev, accel) in [(-0.29, -0.5), (-0.5, -0.29), (f64::NAN, -1.)] {
            let (mut s, mut h) = braking(300);
            s.now = 1.31;
            s.car.accel = accel;
            assert_eq!(h.update(&s, prev, true, false), 0.);
            assert_eq!(h.last, 0);
        }
    }

    #[test]
    fn observed_source_time_not_repeated_control_calls_earns_braking_time() {
        for car in [true, false] {
            for stamps in [[1280, 1280, 1280], [1280, 1270, 1300], [1260, 1290, 1300]] {
                let (mut s, mut h) = braking(270);
                for (t, stamp) in [1280, 1290, 1300].into_iter().zip(stamps) {
                    s.now = t as f64 / 1000.;
                    s.times.car = if car { stamp } else { t } * 1_000_000;
                    s.times.selfdrive = if car { t } else { stamp } * 1_000_000;
                    assert_eq!(h.update(&s, -0.7, true, false), 0.);
                }
                assert_eq!(step(&mut s, &mut h, 1310, false), 0.);
                assert_eq!(h.last, 0);
            }
        }
    }

    #[test]
    fn fresh_after_release_and_small_corrections_untouched() {
        for (now, car, state, ready, radar) in [
            (1.31, 1209, 1300, true, true),
            (1.31, 1300, 1311, true, true),
            (1.31, 1300, 1300, false, true),
            (1.31, 1300, 1300, true, false),
        ] {
            let (mut s, mut h) = braking(300);
            s.selfdrive.soft_disabling = false;
            s.now = now;
            s.times.car = car * 1_000_000;
            s.times.selfdrive = state * 1_000_000;
            s.radar_current = radar;
            assert_eq!(h.update(&s, -0.6, true, ready), 0.);
            assert_eq!(h.last, 0);
        }
        for target in [-1., 0., 0.3, 0.8, 1.2, 1.6] {
            for err in [-2., -0.1, 0., 0.3, 1.2] {
                for output in [-3., -0.1, 0., 0.3, 0.9, 1.1, 1.3, 1.8] {
                    let hi = limit(0.75, target, err, output);
                    if output <= (target + 0.3).max(1.1) || target <= 0. || err <= 0. {
                        assert!(hi.is_infinite());
                    } else {
                        assert!(hi >= 1.1 && hi >= target + 0.3 && hi < output);
                    }
                }
            }
        }
    }
}
