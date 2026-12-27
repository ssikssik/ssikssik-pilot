//! Side-independent rear gap evidence. Positions in decimetres, time in nanoseconds.
#[derive(Default)]
pub(crate) struct RearOpening {
    samples: [(u64, i32, i32); 21],
    len: usize,
}

impl RearOpening {
    pub(crate) fn update(&mut self, now: u64, target: Option<(i32, i32)>) {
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

    pub(crate) fn confirmed(&self) -> bool {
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

#[cfg(test)]
mod tests {
    use super::*;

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
