//! Side-independent rear gap evidence. Positions in decimetres, time in nanoseconds.
#[derive(Default)]
pub struct RearOpening {
    samples: [(u64, i32, i32); 21],
    len: usize,
}

impl RearOpening {
    pub fn update(&mut self, now: u64, target: Option<(i32, i32)>) {
        let Some((gap, lateral)) = target else {
            self.len = 0;
            return;
        };
        if self.len > 0 {
            let (stamp, previous, offset) = self.samples[self.len - 1];
            if !(65_000_000..=135_000_000).contains(&now.saturating_sub(stamp))
                || !(1..=10).contains(&(gap - previous))
                || (lateral - offset).abs() > 5
            {
                self.len = 0;
            }
        }
        if self.len == self.samples.len() {
            self.samples.copy_within(1.., 0);
        } else {
            self.len += 1;
        }
        self.samples[self.len - 1] = (now, gap, lateral);
    }

    pub fn confirmed(&self) -> bool {
        if self.len < 21 {
            return false;
        }
        let (now, gap, _) = self.samples[20];
        // Require sustained opening on long and short baselines.
        gap >= 320
            && now - self.samples[0].0 >= 1_900_000_000
            && [(5, 12), (10, 17), (20, 17)].iter().all(|&(age, minimum)| {
                let (stamp, previous, _) = self.samples[20 - age];
                (gap - previous) as u64 * 1_000_000_000 >= minimum * (now - stamp)
            })
    }
}

/// Source-local ID, signed longitudinal distance, absolute lateral distance, relative speed.
/// Positive relative speed closes a rear gap. An opening never overrides other vetoes.
pub type Observation = (i64, f64, f64, f64);

#[derive(Default)]
pub struct SignedRearGap {
    track: RearOpening,
    last: u64,
    empty_since: u64,
    active: bool,
    blocked: bool,
    previous: Option<(u64, Observation)>,
}

impl SignedRearGap {
    pub fn blocked(&self) -> bool {
        self.blocked
    }

    pub fn invalidate(&mut self) -> bool {
        self.track.update(0, None);
        self.previous = None;
        self.last = 0;
        self.empty_since = 0;
        self.blocked = self.active;
        self.blocked
    }

    pub fn update(&mut self, stamp: u64, objects: impl IntoIterator<Item = Observation>) -> bool {
        let mut candidate = None;
        let mut occupied = false;
        let mut ambiguous = false;
        for obj @ (_, x, y, v) in objects {
            if !x.is_finite() || !y.is_finite() || !v.is_finite() {
                self.active = true;
                return self.invalidate();
            }
            if !(-80.0..=30.0).contains(&x) || !(0.5..=5.5).contains(&y) {
                continue;
            }
            occupied |= x < 0. && (x >= -50. || x + v.max(0.) * 3. >= -15.);
            ambiguous |= candidate.is_some_and(|old| old != obj);
            candidate = Some(obj);
        }
        self.active |= occupied;
        if !self.active {
            return false;
        }
        if stamp == 0 || stamp < self.last {
            return self.invalidate();
        }
        if stamp == self.last {
            if !self.blocked
                && (ambiguous
                    || candidate.is_none()
                    || candidate != self.previous.map(|(_, obj)| obj))
            {
                return self.invalidate();
            }
            return self.blocked;
        }
        if stamp - self.last > 150_000_000 {
            self.invalidate();
        }
        self.last = stamp;
        if !occupied {
            // Loss before exiting the monitored range is not an observed opening.
            if !self.blocked {
                let observed_exit = !ambiguous
                    && candidate.zip(self.previous).is_some_and(
                        |((id, x, _, v), (_, (old, px, _, _)))| {
                            id == old
                                && (-51.5..-50.).contains(&x)
                                && v <= -1.7
                                && (x - px).abs() <= 1.5
                        },
                    );
                self.blocked = !observed_exit;
                self.active = self.blocked;
            }
            self.track.update(stamp, None);
            self.previous = None;
            if !self.active {
                self.empty_since = 0;
            } else if self.empty_since == 0 {
                self.empty_since = stamp;
            }
            if stamp - self.empty_since >= 2_000_000_000 {
                self.active = false;
                self.blocked = false;
            }
            return self.blocked;
        }
        self.empty_since = 0;
        let Some(obj @ (key, x, y, v)) = candidate else {
            return self.invalidate();
        };
        if ambiguous
            || key < 0
            || !(-50.0..=-20.0).contains(&x)
            || !(2.0..=5.0).contains(&y)
            || !(-10.0..=-1.7).contains(&v)
        {
            return self.invalidate();
        }
        if let Some((t, (old, px, py, pv))) = self.previous {
            if key != old
                || x > px
                || (y - py).abs() > 0.5
                || (v - pv).abs() > 2.
                || (x - px - pv * (stamp - t) as f64 * 1e-9).abs() > 0.5
            {
                self.track.update(stamp, None);
            }
        }
        self.previous = Some((stamp, obj));
        if self.track.len == 0 || stamp - self.track.samples[self.track.len - 1].0 >= 65_000_000 {
            self.track.update(
                stamp,
                Some(((-x * 10.).round() as i32, (y * 10.).round() as i32)),
            );
        }
        self.blocked = x > -32. || !self.track.confirmed();
        self.blocked
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signed_tracks_require_identity_speed_and_freshness() {
        for conflict in [
            None,
            Some((1, -32.1, 3.5, 1.)),
            Some((2, -32.1, 3.5, -2.)),
            Some((1, -31.9, 3.5, -2.)),
        ] {
            let mut gap = SignedRearGap::default();
            for i in 0..=40 {
                let obs = (1, -28. - i as f64 / 10., 3.5, -2.);
                assert_eq!(gap.update((100 + i) * 50_000_000, [obs, obs]), i < 40);
            }
            assert!(gap.update(7_050_000_000, conflict));
            for i in 0..=40 {
                assert_eq!(gap.update((200 + i) * 50_000_000, []), i < 40);
            }
            assert!(gap.update(12_050_000_000, [(10, -60., 3., 16.)]));
        }
    }

    #[test]
    fn require_continuity_and_drop_on_first_conflict() {
        for next in [
            None,
            Some((319, 35)),
            Some((320, 35)),
            Some((332, 35)),
            Some((322, 42)),
        ] {
            let mut track = RearOpening::default();
            for i in 0..=20 {
                track.update(i * 100_000_000, Some((280 + 2 * i as i32, 35)));
                assert_eq!(track.confirmed(), i == 20);
            }
            track.update(2_100_000_000, next);
            assert!(!track.confirmed());
        }
    }

    #[test]
    fn reject_slow_opening_short_gaps_and_sparse_history() {
        for (initial, step, period) in [(280, 1, 100), (260, 2, 100), (280, 2, 150), (280, 2, 85)] {
            let mut track = RearOpening::default();
            for i in 0..30 {
                track.update(
                    i * period * 1_000_000,
                    Some((initial + step * i as i32, 35)),
                );
                assert!(!track.confirmed());
            }
        }
    }
}
