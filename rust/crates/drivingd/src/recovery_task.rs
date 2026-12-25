//! A recovery candidate is prepared and destroyed off the camera/frame thread.
use crate::recovery_policy::{MAX_PUBLICATION_GAP, READY_SECONDS, TASK_SECONDS};
use std::{
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        Arc, Mutex, TryLockError,
    },
    thread,
    time::{Duration, Instant},
};

pub const INTERNAL_DELAYED: &str = "internal model publication delayed";
/// `openpilot_usbgpu::Error::Cancelled` as text.
pub const CANCELLED: &str = "GPU check cancelled";

pub struct Health {
    origin: Instant,
    published: AtomicU64,
    good: AtomicBool,
}
impl Default for Health {
    fn default() -> Self {
        Self {
            origin: Instant::now(),
            published: AtomicU64::new(0),
            good: AtomicBool::new(false),
        }
    }
}
impl Health {
    pub fn observe(&self, good: bool) {
        self.published.store(
            self.origin.elapsed().as_nanos().min(u128::from(u64::MAX)) as u64,
            Ordering::Release,
        );
        self.good.store(good, Ordering::Release);
    }
    fn healthy(&self) -> bool {
        self.good.load(Ordering::Acquire)
            && self
                .origin
                .elapsed()
                .as_nanos()
                .saturating_sub(u128::from(self.published.load(Ordering::Acquire)))
                <= (MAX_PUBLICATION_GAP * 1e9) as u128
    }
}
pub trait Candidate: Send + 'static {
    fn alive(&mut self) -> bool;
}
impl Candidate for crate::usb_model::UsbModel {
    fn alive(&mut self) -> bool {
        self.client.alive()
    }
}
struct Shared<T> {
    candidate: Option<T>,
    ready_at: Option<Instant>,
    error: Option<String>,
    claimed: bool,
}
pub struct Task<T: Candidate> {
    shared: Arc<Mutex<Shared<T>>>,
    pub cancelled: Arc<AtomicBool>,
    health: Arc<Health>,
    done: Arc<AtomicBool>,
    claimed: Arc<AtomicBool>,
    /// The first eGPU start of a drive: once loaded, the idle worker is kept
    /// until the vehicle allows the handover, instead of expiring after
    /// READY_SECONDS and loading the whole model again.
    pub hold: bool,
}
impl<T: Candidate> Task<T> {
    pub fn start(
        health: Arc<Health>,
        prepare: impl FnOnce(Arc<AtomicBool>) -> Result<T, String> + Send + 'static,
    ) -> Self {
        Self::start_with_schedule(health, prepare, background_scheduling, false)
    }
    pub fn start_held(
        health: Arc<Health>,
        prepare: impl FnOnce(Arc<AtomicBool>) -> Result<T, String> + Send + 'static,
    ) -> Self {
        Self::start_with_schedule(health, prepare, background_scheduling, true)
    }
    pub fn start_with_schedule(
        health: Arc<Health>,
        prepare: impl FnOnce(Arc<AtomicBool>) -> Result<T, String> + Send + 'static,
        schedule: impl FnOnce() -> std::io::Result<()> + Send + 'static,
        hold: bool,
    ) -> Self {
        let shared = Arc::new(Mutex::new(Shared {
            candidate: None,
            ready_at: None,
            error: None,
            claimed: false,
        }));
        let cancelled = Arc::new(AtomicBool::new(false));
        let done = Arc::new(AtomicBool::new(false));
        let worker_shared = Arc::clone(&shared);
        let worker_cancel = Arc::clone(&cancelled);
        let worker_done = Arc::clone(&done);
        let watch_health = Arc::clone(&health);
        let launched = thread::Builder::new()
            .name("egpu-recovery".into())
            .spawn(move || {
                let started = Instant::now();
                if let Err(error) = schedule() {
                    worker_shared.lock().unwrap().error = Some(error.to_string());
                    worker_done.store(true, Ordering::Release);
                    return;
                }
                let watch_shared = Arc::clone(&worker_shared);
                let watch_cancel = Arc::clone(&worker_cancel);
                let watch_done = Arc::clone(&worker_done);
                let watching = thread::Builder::new()
                    .name("egpu-recovery-health".into())
                    .spawn(move || {
                        while !watch_done.load(Ordering::Acquire) {
                            {
                                let mut state = watch_shared.lock().unwrap();
                                if state.claimed {
                                    return;
                                }
                                // A held, loaded worker is idle: it no longer
                                // competes with the internal model or times out.
                                let held = hold && state.ready_at.is_some();
                                let error = if !watch_health.healthy() && !held {
                                    Some(INTERNAL_DELAYED)
                                } else if started.elapsed().as_secs_f64() >= TASK_SECONDS
                                    && state.ready_at.is_none()
                                {
                                    Some("eGPU recovery task timed out")
                                } else if !hold
                                    && state.ready_at.is_some_and(|ready| {
                                        ready.elapsed().as_secs_f64() >= READY_SECONDS
                                    })
                                {
                                    Some("eGPU ready wait expired")
                                } else {
                                    None
                                };
                                if let Some(error) = error {
                                    // Keep an earlier failure of the worker itself.
                                    state.error.get_or_insert_with(|| error.into());
                                    watch_cancel.store(true, Ordering::Release);
                                    return;
                                }
                            }
                            thread::sleep(Duration::from_millis(20));
                        }
                    });
                if let Err(error) = watching {
                    worker_shared.lock().unwrap().error = Some(error.to_string());
                    worker_cancel.store(true, Ordering::Release);
                    worker_done.store(true, Ordering::Release);
                    return;
                }
                let prepared = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    prepare(Arc::clone(&worker_cancel))
                }))
                .unwrap_or_else(|_| Err("eGPU recovery preparation panicked".into()));
                match prepared {
                    Ok(candidate) => {
                        if worker_cancel.load(Ordering::Acquire) {
                            drop(candidate);
                        } else {
                            let mut state = worker_shared.lock().unwrap();
                            state.candidate = Some(candidate);
                            state.ready_at = Some(Instant::now());
                        }
                    }
                    Err(error) => {
                        let mut state = worker_shared.lock().unwrap();
                        // A cancellation only echoes the late internal model.
                        // Any other failure wins.
                        if state.error.is_none()
                            || (state.error.as_deref() == Some(INTERNAL_DELAYED)
                                && error != CANCELLED)
                        {
                            state.error = Some(error);
                        }
                        worker_cancel.store(true, Ordering::Release);
                    }
                }
                loop {
                    let cleanup = {
                        let mut state = worker_shared.lock().unwrap();
                        if state.claimed {
                            break;
                        }
                        if state
                            .candidate
                            .as_mut()
                            .is_some_and(|candidate| !candidate.alive())
                        {
                            state.error = Some("eGPU prepared worker exited".into());
                            worker_cancel.store(true, Ordering::Release);
                        }
                        if worker_cancel.load(Ordering::Acquire) {
                            Some(state.candidate.take())
                        } else {
                            None
                        }
                    };
                    if let Some(candidate) = cleanup {
                        drop(candidate);
                        break;
                    }
                    thread::sleep(Duration::from_millis(20));
                }
                worker_done.store(true, Ordering::Release);
            });
        if let Err(error) = launched {
            shared.lock().unwrap().error = Some(error.to_string());
            cancelled.store(true, Ordering::Release);
            done.store(true, Ordering::Release);
        }
        Self {
            shared,
            cancelled,
            health,
            done,
            claimed: Arc::new(AtomicBool::new(false)),
            hold,
        }
    }
    /// A busy worker never stalls the frame thread. The caller also applies the
    /// fresh source vehicle-state join gate immediately before taking ownership.
    pub fn claim(&self) -> Option<T> {
        let mut state = self.shared.try_lock().ok()?;
        if self.cancelled.load(Ordering::Acquire)
            || !self.health.healthy()
            || state
                .ready_at
                .is_none_or(|ready| !self.hold && ready.elapsed().as_secs_f64() >= READY_SECONDS)
        {
            return None;
        }
        let model = state.candidate.take()?;
        state.claimed = true;
        self.claimed.store(true, Ordering::Release);
        Some(model)
    }
    pub fn ready(&self) -> bool {
        !self.cancelled.load(Ordering::Acquire)
            && self
                .shared
                .try_lock()
                .is_ok_and(|state| state.candidate.is_some() && state.ready_at.is_some())
    }
    pub fn finished(&self) -> bool {
        self.done.load(Ordering::Acquire)
    }
    /// The error of a finished task, or `None` while it runs or its watcher
    /// still holds the lock. The frame thread asks again instead of waiting.
    pub fn outcome(&self) -> Option<Option<String>> {
        if !self.finished() {
            return None;
        }
        match self.shared.try_lock() {
            Ok(state) => Some(state.error.clone()),
            Err(TryLockError::Poisoned(state)) => Some(state.into_inner().error.clone()),
            Err(TryLockError::WouldBlock) => None,
        }
    }
}
impl<T: Candidate> Drop for Task<T> {
    fn drop(&mut self) {
        if !self.claimed.load(Ordering::Acquire) {
            self.cancelled.store(true, Ordering::Release);
        }
    }
}
pub(crate) fn background_scheduling() -> std::io::Result<()> {
    // The current thread drops inherited realtime scheduling before spawning inference.
    openpilot_platform::scheduler::other(0)?;
    let mut cores = rustix::thread::CpuSet::new();
    for core in 0..4 {
        cores.set(core);
    }
    rustix::thread::sched_setaffinity(None, &cores).map_err(std::io::Error::from)?;
    rustix::process::setpriority_process(None, 10)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{Candidate, Health, Task};
    use std::{sync::Arc, thread, time::Duration};

    struct Worker;
    impl Candidate for Worker {
        fn alive(&mut self) -> bool {
            true
        }
    }

    fn wait_until(mut check: impl FnMut() -> bool) {
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        while !check() {
            assert!(
                std::time::Instant::now() < deadline,
                "recovery worker timed out"
            );
            thread::sleep(Duration::from_millis(2));
        }
    }

    fn error_of(task: &Task<Worker>) -> Option<String> {
        wait_until(|| task.outcome().is_some());
        task.outcome().unwrap()
    }

    #[test]
    fn a_contended_outcome_is_read_later_instead_of_blocking() {
        let task = Task::<Worker>::start_with_schedule(
            Arc::new(Health::default()),
            |_| Err("link down".into()),
            || Ok(()),
            false,
        );
        wait_until(|| task.finished());
        let held = task.shared.lock().unwrap();
        assert_eq!(task.outcome(), None);
        drop(held);
        assert!(error_of(&task).is_some());
    }

    #[test]
    fn health_loss_before_loading_still_cancels_a_held_worker() {
        let task = Task::start_with_schedule(
            Arc::new(Health::default()),
            |cancelled| {
                wait_until(|| cancelled.load(std::sync::atomic::Ordering::Acquire));
                Ok(Worker)
            },
            || Ok(()),
            true,
        );
        wait_until(|| task.finished());
        assert_eq!(
            error_of(&task).as_deref(),
            Some("internal model publication delayed")
        );
        assert!(!task.ready());
        assert!(task.claim().is_none());
    }

    #[test]
    fn a_permanent_failure_outranks_the_cancellation() {
        for error in ["checksum mismatch", super::CANCELLED] {
            let task = Task::<Worker>::start_with_schedule(
                Arc::new(Health::default()),
                move |cancelled| {
                    wait_until(|| cancelled.load(std::sync::atomic::Ordering::Acquire));
                    Err(error.into())
                },
                || Ok(()),
                false,
            );
            wait_until(|| task.finished());
            let expected = if error == super::CANCELLED {
                super::INTERNAL_DELAYED
            } else {
                error
            };
            assert_eq!(error_of(&task).as_deref(), Some(expected));
        }
    }

    #[test]
    fn a_held_startup_worker_survives_while_it_waits_for_handover() {
        // Health loss during preparation must cancel both kinds of worker.
        // Exercise loss *after* loading, independent of watcher thread scheduling.
        let health = Arc::new(Health::default());
        health.observe(true);
        let start =
            |hold| Task::start_with_schedule(Arc::clone(&health), |_| Ok(Worker), || Ok(()), hold);
        let held = start(true);
        let retry = start(false);
        wait_until(|| {
            health.observe(true);
            held.ready() && retry.ready()
        });
        health.observe(false);
        wait_until(|| retry.finished());
        wait_until(|| held.ready());
        assert!(!held.finished());
        assert!(
            !retry.ready(),
            "a recovery retry still yields to the internal model"
        );
        assert!(retry.finished());
        // Handover itself still requires a healthy internal model.
        assert!(held.claim().is_none());
    }
}
