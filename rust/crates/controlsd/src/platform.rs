use crate::Error;
use std::path::Path;
fn configure_with(
    tici: bool,
    fifo: impl FnOnce() -> Result<(), Error>,
    affinity: impl FnOnce() -> Result<(), Error>,
) -> Result<(), Error> {
    if tici {
        fifo()?;
        affinity()?;
    }
    Ok(())
}
pub fn configure() -> Result<(), Error> {
    configure_with(
        Path::new("/TICI").is_file(),
        || Ok(openpilot_platform::scheduler::fifo(53)?),
        || {
            let mut cores = rustix::thread::CpuSet::new();
            cores.set(6);
            rustix::thread::sched_setaffinity(None, &cores).map_err(std::io::Error::from)?;
            Ok(())
        },
    )
}
pub fn monotonic() -> f64 {
    let time = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    time.tv_sec as f64 + time.tv_nsec as f64 * 1e-9
}
pub fn boottime_ns() -> u64 {
    let time = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
    time.tv_sec as u64 * 1_000_000_000 + time.tv_nsec as u64
}
#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    #[test]
    fn pc_bypass_tici_order_and_first_error_are_explicit() {
        let calls = RefCell::new(Vec::new());
        configure_with(
            false,
            || {
                calls.borrow_mut().push("fifo");
                Ok(())
            },
            || {
                calls.borrow_mut().push("affinity");
                Ok(())
            },
        )
        .unwrap();
        assert!(calls.borrow().is_empty());
        configure_with(
            true,
            || {
                calls.borrow_mut().push("fifo");
                Ok(())
            },
            || {
                calls.borrow_mut().push("affinity");
                Ok(())
            },
        )
        .unwrap();
        assert_eq!(*calls.borrow(), ["fifo", "affinity"]);
        calls.borrow_mut().clear();
        assert!(configure_with(
            true,
            || Err(Error::Contract("scheduler rejected")),
            || {
                calls.borrow_mut().push("affinity");
                Ok(())
            }
        )
        .is_err());
        assert!(calls.borrow().is_empty());
    }
}
