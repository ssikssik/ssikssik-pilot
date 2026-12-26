//! Cold boot only. Once modeld starts publishing, monitor + Recovery own all joins.
use super::{clear_activity, fail, refresh_status, Configuration};
use crate::{recovery::Recovery, recovery_prepare::Preparation, usb_model::UsbModel, Error};
use openpilot_params::Params;
use openpilot_usbgpu::{
    model,
    model_delivery::failure::{gpu_pcie_link_down, pcie_not_ready},
};
use std::{
    sync::atomic::Ordering,
    thread,
    time::{Duration, Instant},
};

const POLL: Duration = Duration::from_millis(100);
const DISCOVERY: Duration = Duration::from_secs(5);
const LOAD: Duration = Duration::from_secs(120);
const LINK_RETRY_DELAYS: [Duration; 4] = [
    Duration::from_secs(2),
    Duration::from_secs(3),
    Duration::from_secs(5),
    Duration::from_secs(5),
];

fn retry_delay(detail: &str, completed_retries: usize) -> Option<Duration> {
    if gpu_pcie_link_down(detail) {
        LINK_RETRY_DELAYS.get(completed_retries).copied()
    } else if completed_retries == 0 && pcie_not_ready(detail) {
        Some(LINK_RETRY_DELAYS[0])
    } else {
        None
    }
}

#[derive(Default)]
pub struct Initial {
    pub model: Option<UsbModel>,
    pub recovery: Option<Recovery>,
}

pub fn initial(
    config: &Configuration,
    params: &Params,
    camera: [u32; 2],
) -> Result<Initial, Error> {
    clear_activity(params)?;
    if camera == [1344, 760]
        && std::env::var_os("CARROT_BIG_MODEL_DEFERRED").is_some_and(|v| v == "1")
    {
        // monitor() discovers only an installed, selected, non-rejected model.
        // Recovery keeps publishing internal predictions until the native
        // worker has passed its probe, reset and live handover checks.
        eprintln!("eGPU startup: starting internal model before USB discovery");
        return Ok(Initial::default());
    }
    // Match modeld.py: the cold worker inherits modeld's CPU and FIFO
    // policy. Only concurrent discovery and recovery yield to live inference.
    let result = thread::scope(|scope| {
        thread::Builder::new()
            .name("egpu-boot".into())
            .spawn_scoped(scope, || load(config, params, camera))?
            .join()
            .map_err(|_| Error::Contract("eGPU loader panicked"))?
    });
    match result {
        Ok(initial) => Ok(initial),
        Err(error) => {
            eprintln!("eGPU startup unavailable, using internal model: {error}");
            if config.cancelled.load(Ordering::Acquire) {
                clear_activity(params)?;
            } else {
                fail(params)?;
            }
            Ok(Initial::default())
        }
    }
}

fn load(config: &Configuration, params: &Params, camera: [u32; 2]) -> Result<Initial, Error> {
    let path = model::compiled_path(&config.paths);
    refresh_status(params, "UsbGpuCompiled", path.is_some())?;
    let blocked = params.get_bool("UsbGpuStartupFailed")?;
    let seen = params.get_bool("UsbGpuHardwareSeen")?;
    let cancelled = || config.cancelled.load(Ordering::Acquire);
    let mut present = config.present()?;
    let start = Instant::now();
    while should_wait(present, path.is_some(), seen, blocked, start.elapsed()) && !cancelled() {
        thread::sleep(POLL);
        present = config.present()?;
    }
    refresh_status(params, "UsbGpuPresent", present)?;
    if present {
        refresh_status(params, "UsbGpuHardwareSeen", true)?;
    }
    let Some(path) = path.filter(|_| present && !blocked && !cancelled()) else {
        return Ok(Initial::default());
    };
    params.put_bool("UsbGpuLoading", true)?;
    let deadline = Instant::now() + LOAD;
    let prep = Preparation::capture(&path, &config.worker, &config.paths.assets, camera)?;
    let mut recovery = Recovery::new(prep.clone())?;
    // The saved budget belongs to background retries, never to cold boot.
    // Do not reset it here: runtime failures still respect exhausted budgets.
    eprintln!("eGPU startup: loading before internal standby");
    let mut completed_retries = 0;
    let result = loop {
        let result = prep.launch_initial(config.cancelled.clone(), deadline);
        let Some((detail, delay)) = result.as_ref().err().and_then(|error| {
            let detail = error.to_string();
            retry_delay(&detail, completed_retries).map(|delay| (detail, delay))
        }) else {
            break result;
        };
        let retry_at = Instant::now() + delay;
        if cancelled() || retry_at >= deadline {
            break result;
        }
        eprintln!(
            "eGPU startup: PCIe not ready; retrying in {}s after attempt {}: {detail}",
            delay.as_secs(),
            completed_retries + 1
        );
        while !cancelled() && Instant::now() < retry_at {
            thread::sleep(POLL.min(retry_at.saturating_duration_since(Instant::now())));
        }
        if cancelled() || Instant::now() >= deadline {
            break result;
        }
        completed_retries += 1;
    };
    if cancelled() {
        clear_activity(params)?;
        return Ok(Initial::default());
    }
    let model = match result {
        Ok(model) => {
            // Active selects the backend. Loading stays true until publication.
            params.put_bool("UsbGpuActive", true)?;
            Some(model)
        }
        Err(error) => {
            fail(params)?;
            recovery.initial_load_failed(crate::clock::monotonic(), &error.to_string())?;
            None
        }
    };
    Ok(Initial {
        model,
        recovery: Some(recovery),
    })
}

fn should_wait(
    present: bool,
    compiled: bool,
    seen: bool,
    blocked: bool,
    elapsed: Duration,
) -> bool {
    !present && compiled && seen && !blocked && elapsed < DISCOVERY
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn retries_link_training_but_keeps_other_startup_errors_bounded() {
        let link = "PCIe link not up (LTSSM=0x48), custom firmware not ready";
        for (index, seconds) in [2, 3, 5, 5].into_iter().enumerate() {
            assert_eq!(retry_delay(link, index), Some(Duration::from_secs(seconds)));
        }
        assert_eq!(retry_delay(link, 4), None);
        let bulk = "bulk OUT 0x02 failed after 10 attempts (0/4096 bytes): Input/Output Error";
        assert_eq!(retry_delay(bulk, 0), Some(Duration::from_secs(2)));
        assert_eq!(retry_delay(bulk, 1), None);
        assert_eq!(retry_delay(&format!("{link}\nchecksum mismatch"), 0), None);
    }

    #[test]
    fn wait_only_for_known_missing_device_with_ready_model() {
        for bits in 0..16 {
            let wait = |elapsed| {
                should_wait(
                    bits & 1 != 0,
                    bits & 2 != 0,
                    bits & 4 != 0,
                    bits & 8 != 0,
                    elapsed,
                )
            };
            assert_eq!(wait(Duration::ZERO), bits == 6);
            assert_eq!(wait(DISCOVERY - POLL), bits == 6);
            assert!(!wait(DISCOVERY));
        }
    }
}
