//! Exact display_scheduling.py sweep/order and verified SCHED_OTHER bootstrap.
use std::{collections::BTreeSet, io};
mod bridge;
mod native;
pub use native::Native;
pub trait Platform {
    fn online(&mut self, core: usize) -> bool;
    fn threads(&mut self, pid: Option<i32>) -> io::Result<Vec<i32>>;
    fn policy(&mut self, tid: i32) -> io::Result<i32>;
    fn set_other(&mut self, tid: i32) -> io::Result<()>;
    fn priority(&mut self, tid: i32) -> io::Result<i32>;
    fn set_priority(&mut self, tid: i32, value: i32) -> io::Result<()>;
    fn affinity(&mut self, tid: i32) -> io::Result<BTreeSet<usize>>;
    fn set_affinity(&mut self, tid: i32, cores: &BTreeSet<usize>) -> io::Result<()>;
}
#[derive(Clone, Copy)]
pub struct Request {
    pub onroad: bool,
    pub force: bool,
    pub child_pid: Option<i32>,
    pub now: f64,
}
/// The external HUD shares the model core at SCHED_OTHER / nice 19.
pub const CLUSTER_ONROAD_CORE: usize = 7;
const ACTIVE_CHECK_INTERVAL_S: f64 = 0.5;
const STEADY_CHECK_INTERVAL_S: f64 = 2.0;

pub struct Scheduler {
    pub enabled: bool,
    pub core: usize,
    pub include_little: bool,
    pub extra_onroad_cores: Vec<usize>,
    pub onroad: Option<bool>,
    pub next_check: f64,
    last_big_cores: Option<BTreeSet<usize>>,
    last_tids: Option<BTreeSet<i32>>,
}
impl Scheduler {
    pub fn new(enabled: bool) -> Self {
        Self {
            enabled: enabled && cfg!(target_os = "linux"),
            core: 6,
            include_little: false,
            extra_onroad_cores: Vec::new(),
            onroad: None,
            next_check: 0.0,
            last_big_cores: None,
            last_tids: None,
        }
    }
    pub fn for_ui(enabled: bool, device_type: &str) -> Self {
        let mut value = Self::new(enabled);
        // Allow onroad UI (SCHED_OTHER/nice 19) to spill from core 6 onto little
        // cores on both C3/C3X and C4; only C3/C3X may also use core 7.
        value.include_little = enabled;
        if enabled && matches!(device_type, "tici" | "tizi") {
            value.extra_onroad_cores.push(7);
        }
        value
    }
    pub fn update(&mut self, request: Request, platform: &mut impl Platform) -> io::Result<()> {
        if !self.enabled {
            return Ok(());
        }
        if !request.force && Some(request.onroad) == self.onroad && request.now < self.next_check {
            return Ok(());
        }
        let prev_onroad = self.onroad;
        self.onroad = Some(request.onroad);
        self.next_check = request.now + ACTIVE_CHECK_INTERVAL_S;
        let big: BTreeSet<_> = std::iter::once(self.core)
            .chain(self.extra_onroad_cores.iter().copied())
            .filter(|core| request.onroad && platform.online(*core))
            .collect();
        let low_priority = !big.is_empty() || (request.onroad && self.include_little);
        let mut cores = if big.is_empty() {
            little()
        } else {
            big.clone()
        };
        if request.onroad && self.include_little {
            cores.extend(little());
        }
        let mut workers = platform.threads(None)?;
        if let Some(pid) = request.child_pid {
            workers.extend(platform.threads(Some(pid))?);
        }
        let mut adjusted = false;
        for &tid in &workers {
            match worker(
                platform,
                tid,
                Placement {
                    cores: &cores,
                    big: low_priority,
                },
            ) {
                Ok(changed) => adjusted |= changed,
                Err(error) if error.raw_os_error() == Some(3) => adjusted = true,
                Err(error) => return Err(error),
            }
        }
        let tids: BTreeSet<i32> = workers.into_iter().collect();
        let steady = !request.force
            && Some(request.onroad) == prev_onroad
            && !adjusted
            && self.last_big_cores.as_ref() == Some(&big)
            && self.last_tids.as_ref() == Some(&tids);
        self.last_big_cores = Some(big);
        self.last_tids = Some(tids);
        if steady {
            self.next_check = request.now + STEADY_CHECK_INTERVAL_S;
        }
        Ok(())
    }
}
fn little() -> BTreeSet<usize> {
    BTreeSet::from([0, 1, 2, 3])
}
struct Placement<'a> {
    cores: &'a BTreeSet<usize>,
    big: bool,
}
fn worker(platform: &mut impl Platform, tid: i32, placement: Placement<'_>) -> io::Result<bool> {
    let Placement { cores, big } = placement;
    let mut adjusted = false;
    if platform.policy(tid)? != 0 {
        platform.set_other(tid)?;
        adjusted = true;
    }
    if big && platform.priority(tid)? != 19 {
        platform.set_priority(tid, 19)?;
        adjusted = true;
    }
    if platform.affinity(tid)? != *cores {
        adjusted = true;
        if platform.set_affinity(tid, cores).is_err() {
            platform.set_affinity(tid, &little())?;
        }
    }
    if !big && platform.priority(tid)? != 0 {
        match platform.set_priority(tid, 0) {
            Ok(()) => adjusted = true,
            Err(error) if error.kind() == io::ErrorKind::PermissionDenied => {}
            Err(error) => return Err(error),
        }
    }
    Ok(adjusted)
}
pub fn bootstrap(platform: &mut impl Platform, board: bool) -> io::Result<()> {
    if !board {
        return Ok(());
    }
    platform.set_affinity(0, &BTreeSet::from([0]))?;
    for _ in 0..2 {
        if platform.set_other(0).is_ok() && platform.policy(0).is_ok_and(|policy| policy == 0) {
            return Ok(());
        }
    }
    Err(io::Error::other(
        "UI must run SCHED_OTHER (realtime preemption contract)",
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    struct FakePlatform {
        online: BTreeSet<usize>,
        tids: Vec<i32>,
        policies: BTreeMap<i32, i32>,
        priorities: BTreeMap<i32, i32>,
        affinities: BTreeMap<i32, BTreeSet<usize>>,
        thread_queries: usize,
    }

    impl FakePlatform {
        fn new(tids: &[i32]) -> Self {
            let mut policies = BTreeMap::new();
            let mut priorities = BTreeMap::new();
            let mut affinities = BTreeMap::new();
            for &tid in tids {
                policies.insert(tid, 0);
                priorities.insert(tid, 0);
                affinities.insert(tid, little());
            }
            Self {
                online: BTreeSet::from([0, 1, 2, 3, 6, 7]),
                tids: tids.to_vec(),
                policies,
                priorities,
                affinities,
                thread_queries: 0,
            }
        }
    }

    impl Platform for FakePlatform {
        fn online(&mut self, core: usize) -> bool {
            self.online.contains(&core)
        }
        fn threads(&mut self, _: Option<i32>) -> io::Result<Vec<i32>> {
            self.thread_queries += 1;
            Ok(self.tids.clone())
        }
        fn policy(&mut self, tid: i32) -> io::Result<i32> {
            Ok(*self.policies.get(&tid).unwrap_or(&0))
        }
        fn set_other(&mut self, tid: i32) -> io::Result<()> {
            self.policies.insert(tid, 0);
            Ok(())
        }
        fn priority(&mut self, tid: i32) -> io::Result<i32> {
            Ok(*self.priorities.get(&tid).unwrap_or(&0))
        }
        fn set_priority(&mut self, tid: i32, value: i32) -> io::Result<()> {
            self.priorities.insert(tid, value);
            Ok(())
        }
        fn affinity(&mut self, tid: i32) -> io::Result<BTreeSet<usize>> {
            Ok(self.affinities.get(&tid).cloned().unwrap_or_else(little))
        }
        fn set_affinity(&mut self, tid: i32, cores: &BTreeSet<usize>) -> io::Result<()> {
            self.affinities.insert(tid, cores.clone());
            Ok(())
        }
    }

    #[test]
    fn for_ui_enables_little_core_spill_on_c4_and_keeps_core7_c3_only() {
        let c4 = Scheduler::for_ui(true, "mici");
        assert!(c4.include_little);
        assert!(c4.extra_onroad_cores.is_empty());

        for device in ["tici", "tizi"] {
            let c3 = Scheduler::for_ui(true, device);
            assert!(c3.include_little);
            assert_eq!(c3.extra_onroad_cores, vec![7]);
        }

        let pc = Scheduler::for_ui(false, "tici");
        assert!(!pc.include_little);
        assert!(pc.extra_onroad_cores.is_empty());
    }

    #[test]
    fn c4_onroad_places_threads_on_little_and_core6_and_relaxes_interval_when_steady() {
        let mut sched = Scheduler::for_ui(true, "mici");
        sched.enabled = true;
        let mut platform = FakePlatform::new(&[100, 101]);

        // Transition onroad: adjusts affinity to {0,1,2,3,6} and nice=19, active 0.5s cadence.
        sched
            .update(
                Request {
                    onroad: true,
                    force: false,
                    child_pid: None,
                    now: 10.0,
                },
                &mut platform,
            )
            .unwrap();
        assert_eq!(
            platform.affinities[&100],
            BTreeSet::from([0, 1, 2, 3, 6])
        );
        assert_eq!(platform.priorities[&100], 19);
        assert_eq!(sched.next_check, 10.5);

        // Before 10.5s: skipped.
        sched
            .update(
                Request {
                    onroad: true,
                    force: false,
                    child_pid: None,
                    now: 10.4,
                },
                &mut platform,
            )
            .unwrap();
        assert_eq!(platform.thread_queries, 1);

        // At 10.5s: steady (same onroad, no adjustments, same big_cores & tids) -> relaxes to 2.0s.
        sched
            .update(
                Request {
                    onroad: true,
                    force: false,
                    child_pid: None,
                    now: 10.5,
                },
                &mut platform,
            )
            .unwrap();
        assert_eq!(platform.thread_queries, 2);
        assert_eq!(sched.next_check, 12.5);

        // New worker thread breaks steady state back to 0.5s.
        platform.tids.push(102);
        platform.policies.insert(102, 0);
        platform.priorities.insert(102, 19);
        platform
            .affinities
            .insert(102, BTreeSet::from([0, 1, 2, 3, 6]));
        sched
            .update(
                Request {
                    onroad: true,
                    force: false,
                    child_pid: None,
                    now: 12.5,
                },
                &mut platform,
            )
            .unwrap();
        assert_eq!(sched.next_check, 13.0);

        // Forced check never relaxes even when already settled.
        sched
            .update(
                Request {
                    onroad: true,
                    force: true,
                    child_pid: None,
                    now: 13.0,
                },
                &mut platform,
            )
            .unwrap();
        assert_eq!(sched.next_check, 13.5);
    }
}
