//! `sched_setscheduler`/`sched_getscheduler`, which rustix and nix do not wrap.
//! Task ID 0 is the calling thread. Errors keep the kernel's errno.
use std::io;

#[expect(unsafe_code, reason = "scheduler syscall taking a parameter pointer")]
fn set(tid: i32, policy: i32, priority: i32) -> io::Result<()> {
    // SAFETY: GNU and musl sched_param hold only integers and reserved integer
    // storage, so all-zero is a valid value for every field.
    let mut parameter: libc::sched_param = unsafe { std::mem::zeroed() };
    parameter.sched_priority = priority;
    // SAFETY: the initialized parameter is only read during this call.
    if unsafe { libc::sched_setscheduler(tid, policy, &parameter) } < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// Give the calling thread `SCHED_FIFO` at `priority`.
pub fn fifo(priority: i32) -> io::Result<()> {
    fifo_for(0, priority)
}

/// Give a particular thread (0 for the caller) `SCHED_FIFO` at `priority`.
pub fn fifo_for(tid: i32, priority: i32) -> io::Result<()> {
    set(tid, libc::SCHED_FIFO, priority)
}

/// Return `tid` to `SCHED_OTHER`.
pub fn other(tid: i32) -> io::Result<()> {
    set(tid, libc::SCHED_OTHER, 0)
}

/// The scheduling policy of `tid`.
#[expect(unsafe_code, reason = "scalar scheduler syscall")]
pub fn policy(tid: i32) -> io::Result<i32> {
    // SAFETY: scalar arguments only; no memory is passed to the kernel.
    let policy = unsafe { libc::sched_getscheduler(tid) };
    if policy < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(policy)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// (policy, realtime priority) of this thread, as the kernel reports them.
    fn kernel_view() -> (i32, i32) {
        let stat = std::fs::read_to_string("/proc/thread-self/stat").unwrap();
        // Fields after the parenthesised name start at field 3.
        let fields: Vec<&str> = stat
            .rsplit_once(')')
            .unwrap()
            .1
            .split_whitespace()
            .collect();
        (
            fields[41 - 3].parse().unwrap(),
            fields[40 - 3].parse().unwrap(),
        )
    }

    #[test]
    fn the_kernel_receives_the_requested_policy_and_priority() {
        std::thread::spawn(|| {
            other(0).unwrap();
            assert_eq!(policy(0).unwrap(), libc::SCHED_OTHER);
            assert_eq!(kernel_view(), (libc::SCHED_OTHER, 0));
            match fifo(5) {
                Ok(()) => {
                    assert_eq!(policy(0).unwrap(), libc::SCHED_FIFO);
                    assert_eq!(kernel_view(), (libc::SCHED_FIFO, 5));
                    other(0).unwrap();
                }
                // Realtime scheduling needs a privilege that test hosts may lack.
                Err(error) => assert_eq!(error.raw_os_error(), Some(libc::EPERM)),
            }
            assert_eq!(fifo(1000).unwrap_err().raw_os_error(), Some(libc::EINVAL));
        })
        .join()
        .unwrap();
        assert_eq!(
            policy(i32::MAX).unwrap_err().raw_os_error(),
            Some(libc::ESRCH)
        );
        assert_eq!(
            other(i32::MAX).unwrap_err().raw_os_error(),
            Some(libc::ESRCH)
        );
        assert_eq!(
            fifo_for(i32::MAX, 5).unwrap_err().raw_os_error(),
            Some(libc::ESRCH)
        );
    }
}
