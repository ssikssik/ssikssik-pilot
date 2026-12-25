//! Bounded eGPU retry policy while native publications remain healthy.
use serde::{Deserialize, Serialize};
pub const DELAYS: [f64; 3] = [10., 30., 60.];
/// A cold GPU can need minutes before its PCIe link trains, and a load that
/// yields to the internal model says nothing about the eGPU. These retries do
/// not use the three failure attempts above: ten in all, about ten minutes.
pub const PATIENT_ATTEMPTS: usize = 7;
/// Loads that may yield to the internal model before recovery gives up.
pub const MAX_DELAYED: usize = 3;
pub const HEALTH_SECONDS: f64 = 3.;
pub const MAX_PUBLICATION_GAP: f64 = 0.1;
pub const MAX_INTERNAL_WORK: f64 = 0.05;
pub const TASK_SECONDS: f64 = 150.;
pub const READY_SECONDS: f64 = 30.;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum State {
    Idle,
    Waiting,
    Recovering,
    Ready,
    Stopped,
}
#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Budget {
    /// Failures, at most `DELAYS.len()`.
    pub attempts: usize,
    /// Patient retries, at most `PATIENT_ATTEMPTS`.
    #[serde(default)]
    pub waits: usize,
    pub stopped: bool,
}
/// Why a preparation ended without a handover.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    Permanent,
    Retryable,
    /// The PCIe link is still down.
    Patient,
    /// The load yielded to a late internal model.
    Delayed,
}
impl Budget {
    pub fn exhausted() -> Self {
        Self {
            attempts: DELAYS.len(),
            waits: 0,
            stopped: true,
        }
    }
    pub fn used(&self) -> usize {
        self.attempts + self.waits
    }
    pub fn limit(&self) -> usize {
        DELAYS.len() + if self.waits > 0 { PATIENT_ATTEMPTS } else { 0 }
    }
    fn delay(&self) -> f64 {
        DELAYS[self.used().min(DELAYS.len() - 1)]
    }
    /// Damaged persisted state must never create another retry budget.
    pub fn parse(bytes: &[u8]) -> Self {
        serde_json::from_slice::<Self>(bytes)
            .ok()
            .filter(|v| v.attempts <= DELAYS.len() && v.waits <= PATIENT_ATTEMPTS)
            .unwrap_or_else(Self::exhausted)
    }
}
pub struct Policy {
    pub state: State,
    pub reason: &'static str,
    pub budget: Budget,
    pub next_attempt: f64,
    first_start: bool,
    /// The running attempt was charged to the budget.
    charged: bool,
    delayed: usize,
    healthy_since: Option<f64>,
    last_publication: Option<f64>,
}
impl Policy {
    pub fn new(budget: Budget) -> Self {
        Self {
            state: State::Idle,
            reason: "",
            budget,
            next_attempt: 0.,
            first_start: false,
            charged: false,
            delayed: 0,
            healthy_since: None,
            last_publication: None,
        }
    }
    pub(crate) fn can_start(&self) -> bool {
        !self.budget.stopped && self.budget.attempts < DELAYS.len()
    }
    pub fn startup(&mut self) {
        if !self.can_start() {
            self.stop("attempts_exhausted");
        } else {
            self.first_start = true;
            self.state = State::Waiting;
        }
    }
    /// The next attempt is the drive's first eGPU start, not a recovery retry.
    pub fn starting(&self) -> bool {
        self.first_start
    }
    pub fn stop(&mut self, reason: &'static str) {
        if self.state == State::Stopped {
            return;
        }
        self.state = State::Stopped;
        self.reason = reason;
        self.budget.stopped = true;
    }
    pub fn failed(&mut self, now: f64, retryable: bool, rejected: bool, generic: bool) {
        self.healthy_since = None;
        self.last_publication = None;
        if self.budget.stopped || self.budget.attempts >= DELAYS.len() || !retryable {
            self.stop(if !retryable {
                "not_retryable"
            } else {
                "attempts_exhausted"
            });
        } else if rejected || !generic {
            self.stop("not_retryable");
        } else {
            self.state = State::Waiting;
            self.reason = "";
            self.next_attempt = now + self.budget.delay();
        }
    }
    pub fn healthy(&self, now: f64) -> bool {
        self.last_publication
            .is_some_and(|last| (0. ..=MAX_PUBLICATION_GAP).contains(&(now - last)))
    }
    /// Caller cancels any in-flight preparation when this returns true.
    pub fn observe(
        &mut self,
        now: f64,
        published: bool,
        work: f64,
        dropped: bool,
        task: bool,
    ) -> bool {
        let good = published
            && (0. ..=MAX_INTERNAL_WORK).contains(&work)
            && !dropped
            && self
                .last_publication
                .is_none_or(|last| (0. ..=MAX_PUBLICATION_GAP).contains(&(now - last)));
        self.last_publication = published.then_some(now);
        if !good {
            self.healthy_since = None;
            return task;
        } else if self.healthy_since.is_none() {
            self.healthy_since = Some(now);
        }
        false
    }
    pub fn healthy_for_preparation(&self, now: f64) -> bool {
        self.healthy(now)
            && self
                .healthy_since
                .is_some_and(|start| now - start >= HEALTH_SECONDS)
    }
    /// Persist the resulting budget before spawning the candidate worker.
    pub fn begin(&mut self, now: f64, present: bool, task: bool) -> bool {
        if self.state != State::Waiting
            || task
            || !present
            || !self.healthy(now)
            || !self
                .healthy_since
                .is_some_and(|start| now - start >= HEALTH_SECONDS)
            || now < self.next_attempt
        {
            return false;
        }
        self.charged = !std::mem::take(&mut self.first_start);
        if self.charged {
            self.budget.attempts += 1;
        }
        self.state = State::Recovering;
        true
    }
    pub fn completed(&mut self, now: f64, failure: Failure) {
        let charged = std::mem::take(&mut self.charged);
        if self.state == State::Stopped {
            return;
        }
        if failure == Failure::Delayed {
            self.delayed += 1;
        }
        if charged
            && matches!(failure, Failure::Patient | Failure::Delayed)
            && self.budget.waits < PATIENT_ATTEMPTS
        {
            self.budget.attempts -= 1;
            self.budget.waits += 1;
        }
        if self.delayed >= MAX_DELAYED {
            self.stop("internal_delayed");
        } else if !self.can_start() || failure == Failure::Permanent {
            self.stop(if !self.can_start() {
                "attempts_exhausted"
            } else {
                "probe_failed"
            });
        } else {
            self.state = State::Waiting;
            self.next_attempt = now + self.budget.delay();
        }
    }
}

#[cfg(test)]
mod budget_tests {
    use super::*;
    #[test]
    fn cold_load_failure_does_not_reopen_exhausted_or_corrupt_budget() {
        for saved in [
            Budget {
                stopped: true,
                ..Budget::default()
            },
            Budget {
                attempts: 3,
                ..Budget::default()
            },
            Budget::parse(b"bad"),
        ] {
            let mut policy = Policy::new(saved);
            policy.completed(1., Failure::Retryable);
            assert_eq!(policy.state, State::Stopped);
            assert!(policy.budget.stopped);
        }
    }

    /// Publish healthy frames until the next attempt begins.
    fn attempt(policy: &mut Policy, now: &mut f64) {
        for _ in 0..2000 {
            *now += 0.05;
            policy.observe(*now, true, 0.02, false, false);
            if policy.begin(*now, true, false) {
                return;
            }
        }
        panic!("no attempt was started");
    }

    #[test]
    fn link_down_is_retried_for_about_ten_minutes_then_stops() {
        let mut policy = Policy::new(Budget::default());
        let mut now = 100.;
        policy.startup();
        attempt(&mut policy, &mut now);
        policy.completed(now, Failure::Patient);
        assert_eq!(policy.budget.used(), 0, "the first start is not a retry");
        let started = now;
        for used in 1..=10 {
            attempt(&mut policy, &mut now);
            assert_eq!(policy.budget.used(), used, "charged before launch");
            policy.completed(now, Failure::Patient);
        }
        assert!(
            (500. ..660.).contains(&(now - started)),
            "{}",
            now - started
        );
        assert_eq!(policy.state, State::Stopped);
        assert_eq!(policy.reason, "attempts_exhausted");
        assert_eq!((policy.budget.used(), policy.budget.limit()), (10, 10));
    }

    #[test]
    fn link_down_does_not_refill_other_failures() {
        let mut policy = Policy::new(Budget::default());
        let mut now = 100.;
        policy.failed(now, true, false, true);
        for failure in [
            Failure::Retryable,
            Failure::Patient,
            Failure::Retryable,
            Failure::Patient,
            Failure::Retryable,
        ] {
            attempt(&mut policy, &mut now);
            policy.completed(now, failure);
        }
        assert_eq!(policy.state, State::Stopped);
        assert_eq!((policy.budget.attempts, policy.budget.waits), (3, 2));
    }

    #[test]
    fn a_load_yields_to_the_internal_model_twice_before_giving_up() {
        let mut policy = Policy::new(Budget::default());
        let mut now = 100.;
        policy.failed(now, true, false, true);
        for count in 1..=MAX_DELAYED {
            attempt(&mut policy, &mut now);
            assert!(policy.observe(now + 0.05, true, 0.02, true, true));
            assert_eq!(policy.state, State::Recovering);
            policy.completed(now, Failure::Delayed);
            assert_eq!(policy.state == State::Stopped, count == MAX_DELAYED);
        }
        assert_eq!(policy.reason, "internal_delayed");
    }

    #[test]
    fn saved_waits_are_optional_and_bounded() {
        let old = Budget::parse(br#"{"attempts":1,"stopped":false}"#);
        assert_eq!((old.attempts, old.waits, old.stopped), (1, 0, false));
        assert!(!Budget::parse(br#"{"attempts":0,"waits":7,"stopped":false}"#).stopped);
        assert!(Budget::parse(br#"{"attempts":0,"waits":8,"stopped":false}"#).stopped);
        assert!(Budget::parse(br#"{"attempts":0,"waits":-1,"stopped":false}"#).stopped);
    }
}
