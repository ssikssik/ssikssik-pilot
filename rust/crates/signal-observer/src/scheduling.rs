//! Apply source scheduling to all currently existing observer threads.
use rustix::{
    process::{setpriority_process, Pid},
    thread::{sched_getaffinity, sched_setaffinity, CpuSet},
};
use std::{
    fs, io,
    time::{Duration, Instant},
};
fn select_little_cores(current: &CpuSet) -> io::Result<CpuSet> {
    // Keep the nice-19 signal observer off core 3 (pandad CAN/SPI) when cores 0..2 are permitted.
    let mut allowed = CpuSet::new();
    for core in 0..3 {
        if current.is_set(core) {
            allowed.set(core);
        }
    }
    if (0..3).any(|core| allowed.is_set(core)) {
        return Ok(allowed);
    }
    if current.is_set(3) {
        allowed.set(3);
        return Ok(allowed);
    }
    Err(io::Error::other(
        "no permitted little CPU for signal observer",
    ))
}

/// Big core shared with card. Card is SCHED_FIFO, so it always preempts this
/// nice-19 observer; the camera core 6 and the model core 7 stay untouched.
const BIG_CORE: usize = 5;
const CHECK_INTERVAL: Duration = Duration::from_secs(1);

/// Where the observer runs. The big core is powered off while the device
/// sleeps, and the kernel drops the mask of a thread whose only core goes away,
/// so the placement is checked again while the worker runs.
#[derive(Debug)]
pub struct Placement {
    little: CpuSet,
    big: bool,
    checked: Instant,
}
impl Placement {
    pub fn new() -> io::Result<Self> {
        let mut placement = Self {
            // Read once: after the move the thread mask no longer has these.
            little: select_little_cores(&sched_getaffinity(None)?)?,
            big: false,
            checked: Instant::now(),
        };
        placement.apply()?;
        Ok(placement)
    }
    /// Place every existing thread again, including ones a library just made.
    pub fn apply(&mut self) -> io::Result<()> {
        self.checked = Instant::now();
        // The core can go offline between the check and the call.
        self.big = core_online(BIG_CORE) && place_threads(&big_core()).is_ok();
        if !self.big {
            place_threads(&self.little)?;
        }
        Ok(())
    }
    /// At most once a second; true when the observer moved to other cores. A
    /// refused move never stops the observer; it is tried again next time.
    pub fn update(&mut self) -> bool {
        self.try_update().unwrap_or_else(|error| {
            eprintln!("signal observer placement: {error}");
            false
        })
    }
    fn try_update(&mut self) -> io::Result<bool> {
        if self.checked.elapsed() < CHECK_INTERVAL {
            return Ok(false);
        }
        self.checked = Instant::now();
        let wanted = if self.big { big_core() } else { self.little };
        if core_online(BIG_CORE) == self.big && threads_on(&wanted)? {
            return Ok(false);
        }
        let before = self.big;
        self.apply()?;
        Ok(self.big != before)
    }
    /// The little cores also run the UI, localization and logging, so only
    /// there the observer still rests as long as it worked.
    pub fn cpu_limited(&self) -> bool {
        !self.big
    }
    pub fn core(&self) -> Option<usize> {
        self.big.then_some(BIG_CORE)
    }
}

fn big_core() -> CpuSet {
    let mut set = CpuSet::new();
    set.set(BIG_CORE);
    set
}

fn core_online(core: usize) -> bool {
    fs::read_to_string(format!("/sys/devices/system/cpu/cpu{core}/online"))
        .is_ok_and(|value| value.trim() == "1")
}

/// Affinity belongs to each thread, so a library thread can drift on its own.
fn threads_on(cores: &CpuSet) -> io::Result<bool> {
    for pid in threads()? {
        match sched_getaffinity(Some(pid)) {
            Ok(current) if current == *cores => {}
            Ok(_) => return Ok(false),
            Err(error) if error == rustix::io::Errno::SRCH => {}
            Err(error) => return Err(error.into()),
        }
    }
    Ok(true)
}

fn threads() -> io::Result<Vec<Pid>> {
    fs::read_dir("/proc/self/task")?
        .map(|task| {
            let tid = task?
                .file_name()
                .to_string_lossy()
                .parse::<i32>()
                .map_err(io::Error::other)?;
            Pid::from_raw(tid).ok_or_else(|| io::Error::other("invalid task ID"))
        })
        .collect()
}

fn place_threads(cores: &CpuSet) -> io::Result<()> {
    for pid in threads()? {
        let apply = || -> io::Result<()> {
            // Lower the priority before moving onto card's core.
            openpilot_platform::scheduler::other(pid.as_raw_nonzero().get())?;
            setpriority_process(Some(pid), 19)?;
            sched_setaffinity(Some(pid), cores)?;
            Ok(())
        };
        if let Err(error) = apply() {
            if error.raw_os_error() != Some(libc::ESRCH) {
                return Err(error);
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set_of(cores: &[usize]) -> CpuSet {
        let mut set = CpuSet::new();
        for &core in cores {
            set.set(core);
        }
        set
    }

    #[test]
    fn select_little_cores_prefers_zero_to_two_and_falls_back_to_three() {
        let all = select_little_cores(&set_of(&[0, 1, 2, 3, 4, 5, 6, 7])).unwrap();
        assert!(all.is_set(0) && all.is_set(1) && all.is_set(2));
        assert!(!all.is_set(3) && !all.is_set(4));

        let partial = select_little_cores(&set_of(&[1, 3, 5])).unwrap();
        assert!(!partial.is_set(0) && partial.is_set(1) && !partial.is_set(2));
        assert!(!partial.is_set(3) && !partial.is_set(5));

        let fallback = select_little_cores(&set_of(&[3, 4, 5])).unwrap();
        assert!(!fallback.is_set(0) && !fallback.is_set(1) && !fallback.is_set(2));
        assert!(fallback.is_set(3) && !fallback.is_set(4));

        assert!(select_little_cores(&set_of(&[4, 5, 6, 7])).is_err());
        assert!(select_little_cores(&CpuSet::new()).is_err());
    }
}
