//! Use the live model's scheduling only after the deferred worker has loaded.
use crate::Error;
use rustix::process::Pid;
use std::{io, path::Path};

const MODEL_CPU: usize = 7;
const MODEL_FIFO: i32 = 54;

fn inference(tid: Option<Pid>) -> io::Result<()> {
    let mut cores = rustix::thread::CpuSet::new();
    cores.set(MODEL_CPU);
    rustix::thread::sched_setaffinity(tid, &cores)?;
    openpilot_platform::scheduler::fifo_for(Pid::as_raw(tid), MODEL_FIFO)
}

pub fn configure() -> io::Result<()> {
    if Path::new("/TICI").is_file() {
        inference(None)?;
    }
    Ok(())
}

pub(crate) fn probe(
    worker: Option<Pid>,
    run: impl FnOnce() -> Result<(), Error>,
) -> Result<(), Error> {
    with_schedule(
        worker,
        inference,
        crate::recovery_task::background_scheduling,
        run,
    )
}

fn with_schedule(
    worker: Option<Pid>,
    promote: impl Fn(Option<Pid>) -> io::Result<()>,
    background: impl FnOnce() -> io::Result<()>,
    run: impl FnOnce() -> Result<(), Error>,
) -> Result<(), Error> {
    let Some(worker) = worker else {
        return run();
    };
    // The same child serves live frames after reset. Only the probe caller
    // goes back to monitoring the candidate in the background.
    let schedule = |tid, role| {
        promote(tid).map_err(|e| io::Error::new(e.kind(), format!("eGPU {role} scheduling: {e}")))
    };
    schedule(Some(worker), "worker")?;
    let result = (|| {
        schedule(None, "probe")?;
        eprintln!("eGPU worker and probe scheduled cpu={MODEL_CPU} fifo={MODEL_FIFO}");
        run()
    })();
    background()?;
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::{Cell, RefCell};

    #[test]
    fn worker_keeps_live_schedule_and_only_the_probe_caller_yields() {
        assert_eq!((MODEL_CPU, MODEL_FIFO), (7, 54));
        let child = Pid::from_raw(123).unwrap();
        for cancel in [false, true] {
            let events = RefCell::new(Vec::new());
            let result = with_schedule(
                Some(child),
                |tid| {
                    if let Some(tid) = tid {
                        assert_eq!(tid, child);
                        events.borrow_mut().push("worker");
                    } else {
                        events.borrow_mut().push("caller");
                    }
                    Ok(())
                },
                || {
                    events.borrow_mut().push("background");
                    Ok(())
                },
                || {
                    events.borrow_mut().push("probe");
                    if cancel {
                        return Err(openpilot_usbgpu::Error::Cancelled.into());
                    }
                    Ok(())
                },
            );
            assert_eq!(result.is_err(), cancel);
            assert_eq!(
                events.into_inner(),
                ["worker", "caller", "probe", "background"]
            );
        }
    }

    #[test]
    fn scheduling_failure_prevents_probe_and_handover() {
        for fail_worker in [true, false] {
            let restored = Cell::new(false);
            let result = with_schedule(
                Pid::from_raw(123),
                |tid| {
                    if tid.is_some() == fail_worker {
                        return Err(io::ErrorKind::PermissionDenied.into());
                    }
                    Ok(())
                },
                || {
                    restored.set(true);
                    Ok(())
                },
                || panic!("must not probe with partial scheduling"),
            );
            assert!(
                matches!(result, Err(Error::Io(e)) if e.kind() == io::ErrorKind::PermissionDenied)
            );
            assert_eq!(restored.get(), !fail_worker);
        }
    }

    #[test]
    fn other_workers_keep_their_existing_schedule() {
        with_schedule(None, |_| unreachable!(), || unreachable!(), || Ok(())).unwrap();
    }
}
