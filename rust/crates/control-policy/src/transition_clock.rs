//! Clock for acceleration transitions that consume MONOTONIC publications.
//! CAN sample times stay on their own BOOTTIME clock.

/// A task preempted between clock reads must not confuse that latency with
/// sleep. Retry once and reject the pair if it is still ambiguous.
pub fn read_pair(
    mut monotonic: impl FnMut() -> u64,
    mut boottime: impl FnMut() -> u64,
) -> (u64, u64) {
    let mut end = 0;
    for _ in 0..2 {
        let start = monotonic();
        let boot = boottime();
        end = monotonic();
        if end.checked_sub(start).is_some_and(|dt| dt <= 1_000_000) {
            return (end, boot);
        }
    }
    (end, 0)
}

#[derive(Default)]
pub struct TransitionClock {
    last: u64,
    offset: Option<i128>,
    quiet_until: u64,
}

impl TransitionClock {
    /// Zero discards transitions across sleep until even the 20 Hz
    /// liveness windows have expired. Sleep before startup is harmless.
    pub fn sample(&mut self, mono_ns: u64, boot_ns: u64) -> u64 {
        let offset = i128::from(boot_ns) - i128::from(mono_ns);
        if boot_ns == 0
            || mono_ns == 0
            || self
                .offset
                .is_some_and(|last| mono_ns <= self.last || offset.abs_diff(last) > 5_000_000)
        {
            self.quiet_until = mono_ns.saturating_add(500_000_000);
            self.offset = None;
        }
        self.offset.get_or_insert(offset);
        self.last = mono_ns;
        if mono_ns > self.quiet_until {
            mono_ns
        } else {
            0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preemption_retries_once_without_dropping_the_existing_limit() {
        let mut c = TransitionClock::default();
        let start = 10_000_000_000;
        assert_eq!(c.sample(start, start), start);
        let mut mono = [1, 6_000_002, 6_000_003, 6_000_005].into_iter();
        let mut boot = [1, 6_000_004].into_iter();
        let (now, boot) = read_pair(
            || start + mono.next().unwrap(),
            || start + boot.next().unwrap(),
        );
        assert_eq!(c.sample(now, boot), start + 6_000_005);
        let mut stalled = [7, 9, 9, 12].into_iter();
        let (now, boot) = read_pair(
            || start + stalled.next().unwrap() * 1_000_000,
            || start + 10_000_000,
        );
        assert_eq!(c.sample(now, boot), 0);
    }

    #[test]
    fn detect_new_sleep_without_rejecting_a_prior_offset() {
        for sleep in [0, 85_000_000, 147_000_000, 36_000_000_000_000] {
            let mut c = TransitionClock::default();
            let start = 10_000_000_000;
            assert_eq!(c.sample(start, start + sleep), start);
            let next = start + 10_000_000;
            assert_eq!(c.sample(next, next + sleep + 1_000), next);
            let resume = next + 10_000_000;
            let offset = sleep + 2_000_000_000;
            for dt in [0, 10_000_000, 200_000_001, 500_000_000] {
                assert_eq!(c.sample(resume + dt, resume + dt + offset), 0);
            }
            let now = resume + 500_000_001;
            assert_eq!(c.sample(now, now + offset), now);
            assert_eq!(c.sample(now, now + offset), 0);
            assert_eq!(c.sample(start, start + sleep), 0);
        }
    }
}
