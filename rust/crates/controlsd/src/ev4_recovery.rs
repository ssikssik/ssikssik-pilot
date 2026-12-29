//! EV4 GT only. Mirror controls/lib/ev4_recovery.py.
#[derive(Default)]
pub struct Recovery {
    pending: bool,
    start: u64,
    last: u64,
    anchor: f64,
    stable_since: u64,
    low: f64,
    high: f64,
}

impl Recovery {
    pub fn update(
        &mut self,
        now: u64,
        speed: f64,
        angle: f64,
        temporary: bool,
        invalid: bool,
        pressed: bool,
    ) -> bool {
        if temporary && (!speed.is_finite() || speed.abs() <= 30. / 3.6) {
            self.pending = true;
        }
        if !self.pending {
            return true;
        }
        if temporary || invalid || !speed.is_finite() || !angle.is_finite() || now == 0 {
            self.start = 0;
            self.last = 0;
            self.stable_since = 0;
            return false;
        }
        // steeringRateDeg can stay zero during unwind. Compare measured angles directly.
        if self.start == 0 || !matches!(now.checked_sub(self.last), Some(1..=30_000_000)) {
            self.start = now;
            self.anchor = angle;
            self.stable_since = 0;
        }
        self.last = now;
        if pressed || angle.abs() > 150. {
            self.stable_since = 0;
            return false;
        }
        // The minimum wait never overrides a driver still steering. Measure
        // excursion over continuous valid samples, including a change of direction.
        self.low = self.low.min(angle);
        self.high = self.high.max(angle);
        if self.stable_since == 0 || self.high - self.low > 10. {
            self.stable_since = now;
            self.low = angle;
            self.high = angle;
        }
        let delay = if (angle - self.anchor).abs() > 10. {
            350_000_000
        } else {
            200_000_000
        };
        if now - self.start >= delay && now - self.stable_since >= 100_000_000 {
            self.pending = false;
        }
        !self.pending
    }
}

#[test]
fn recovery_only_delays_low_speed_reentry() {
    let mut g = Recovery::default();
    assert!(g.update(1, 10., 0., true, false, false));
    for (angle, ticks) in [(0., 20), (150., 35)] {
        assert!(!g.update(1, 5., 0., true, false, false));
        for i in 0..=ticks {
            assert_eq!(
                g.update(
                    (i + 1) * 10_000_000,
                    5.,
                    if i == 0 { 0. } else { angle },
                    false,
                    false,
                    false
                ),
                i == ticks
            );
        }
    }
}

#[test]
fn reentry_needs_fresh_stable_angle_after_driver_releases() {
    let tick = 10_000_000;
    for (angle, pressed) in [
        (330.7, true),
        (-448.1, false),
        (151., false),
        (0., true),
        (f64::NAN, false),
    ] {
        let mut gate = Recovery::default();
        assert!(!gate.update(1, 2., angle, true, false, false));
        for i in 1..=100 {
            assert!(!gate.update(i * tick, 2., angle, false, false, pressed));
        }
        for i in 101..=160 {
            let angle = 150. - (i - 101) as f64 * 2.;
            assert!(!gate.update(i * tick, 2., angle, false, false, false));
        }
        for i in 161..=170 {
            // Dropouts, repeated timestamps and new intervention restart the dwell.
            assert!(!gate.update(i * tick, 2., 32., false, i == 164, i == 168));
        }
        assert!(!gate.update(170 * tick, 2., 32., false, false, false));
        for i in 171..=190 {
            assert_eq!(
                gate.update(i * tick, 2., 32., false, false, false),
                i == 190
            );
        }
    }
}
