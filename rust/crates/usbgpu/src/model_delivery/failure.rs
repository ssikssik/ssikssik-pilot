//! Preserve transient artifacts and reject persistent model failures.
mod retry;
mod terminal;
pub use retry::retry_rejection;
pub use terminal::{
    gpu_bootloader_timeout, gpu_mapping_timeout, gpu_pcie_link_down, gpu_reset_timeout,
    gpu_restart_failure, gpu_transport_failure, gpu_unreachable, gpu_upload_check_failure,
    gpu_usb_link_failure, gpu_worker_busy, VERIFIED_USB_RUNTIMES,
};

use crate::Error;
use serde::Deserialize;
use std::{fs, io::Write, path::Path};

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Detail,
    Timeout,
    BrokenPipe,
}

#[must_use]
pub fn pcie_not_ready(detail: &str) -> bool {
    if terminal::bulk_out_io_failure(detail) {
        return true;
    }
    let lower = detail
        .trim_end()
        .rsplit('\n')
        .next()
        .unwrap_or("")
        .to_lowercase();
    if matches!(
        lower.as_str(),
        "f0 out failed: -1" | "runtimeerror: f0 out failed: -1"
    ) {
        return true;
    }
    [
        "pcie link not up",
        "pcie power off failed",
        "pcie power on failed",
        "usb bridge reset failed",
        "read(0xb450",
        "libusb_open: no such device",
        "amd:0 does not exist",
    ]
    .iter()
    .any(|marker| lower.contains(marker))
}

#[must_use]
pub(super) fn missing_python_worker(detail: &str, phase: &str) -> bool {
    matches!(phase, "load" | "boot_validation")
        && detail.trim() == crate::client::PYTHON_WORKER_UNAVAILABLE
}

#[must_use]
pub fn transient(detail: &str, kind: Kind) -> bool {
    matches!(kind, Kind::Timeout | Kind::BrokenPipe)
        || pcie_not_ready(detail)
        || detail.contains("precompiled eGPU worker timed out")
        || detail.contains("precompiled eGPU worker exited")
}

/// The GPU or its USB link failed, so the model file is not at fault.
#[must_use]
pub fn device_failure(detail: &str, phase: &str) -> bool {
    gpu_bootloader_timeout(detail, phase)
        || gpu_mapping_timeout(detail, phase)
        || gpu_reset_timeout(detail, phase)
        || gpu_worker_busy(detail)
        || gpu_upload_check_failure(detail)
        || gpu_transport_failure(detail)
        || gpu_unreachable(detail)
}

fn remove(path: &Path) -> Result<(), Error> {
    match fs::remove_file(path) {
        Ok(()) => Ok(()),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(error) => Err(error.into()),
    }
}

pub fn record(
    path: &Path,
    detail: &str,
    kind: Kind,
    phase: &str,
    wall_time: f64,
) -> Result<bool, Error> {
    record_with_worker(path, detail, kind, phase, wall_time, None)
}

pub fn record_error(
    path: &Path,
    error: &Error,
    phase: &str,
    wall_time: f64,
) -> Result<bool, Error> {
    let kind = match error.worker_cause() {
        Error::Io(value) if value.kind() == std::io::ErrorKind::TimedOut => Kind::Timeout,
        Error::Io(value) if value.kind() == std::io::ErrorKind::BrokenPipe => Kind::BrokenPipe,
        _ => Kind::Detail,
    };
    record_with_worker(
        path,
        &crate::worker::diagnostic(error),
        kind,
        phase,
        wall_time,
        error.worker_snapshot(),
    )
}

pub fn record_with_worker(
    path: &Path,
    detail: &str,
    kind: Kind,
    phase: &str,
    wall_time: f64,
    worker: Option<&serde_json::Value>,
) -> Result<bool, Error> {
    if crate::local_artifact::is_local(path) {
        return crate::local_artifact::validation::record(path, detail, kind, phase, wall_time);
    }
    let root = path
        .parent()
        .ok_or(Error::Contract("installed model has no directory"))?;
    remove(&root.join("boot_validation.json"))?;
    let value =
        super::packaged::identity(path).map_err(|error| Error::Protocol(error.to_string()))?;
    let digest = value["pickle"]["sha256"]
        .as_str()
        .ok_or(Error::Contract("installed model hash missing"))?;
    let runtime_sha = value["runtime"]["sha256"]
        .as_str()
        .or_else(|| value["runtime_archive_sha256"].as_str())
        .unwrap_or("");
    let rejected = !(missing_python_worker(detail, phase)
        || transient(detail, kind)
        || device_failure(detail, phase)
        || gpu_usb_link_failure(detail, runtime_sha));
    let classification = if !rejected {
        "transient_device"
    } else if gpu_restart_failure(detail, runtime_sha) {
        "device_restart_required"
    } else {
        "artifact_blocked"
    };
    let start = detail
        .char_indices()
        .rev()
        .nth(16383)
        .map_or(0, |(index, _)| index);
    let mut failure = serde_json::json!({"time":wall_time,"phase":phase,"rejected":rejected,
        "classification":classification,"pickle_sha256":digest,"boot_id":boot_identity(),
        "error":&detail[start..]});
    if let Some(worker) = worker {
        failure["worker"] = worker.clone();
    }
    // The server exports at most 32 KiB. Retain valid JSON even for multibyte errors.
    while serde_json::to_vec(&failure)?.len() > 32768 {
        let text = failure["error"].as_str().unwrap_or("");
        if text.is_empty() {
            failure.as_object_mut().unwrap().remove("worker");
            break;
        }
        let mut start = text.len().div_ceil(4);
        while !text.is_char_boundary(start) {
            start += 1;
        }
        failure["error"] = serde_json::Value::String(text[start..].to_owned());
    }
    let mut staging = tempfile::Builder::new()
        .prefix(".failure-")
        .tempfile_in(root)?;
    serde_json::to_writer(&mut staging, &failure)?;
    staging.flush()?;
    staging
        .persist(root.join("last_failure.json"))
        .map_err(|error| error.error)?;
    if rejected {
        fs::write(root.join("rejected"), digest)?;
    }
    Ok(rejected)
}

/// A missing boot identity cannot authorize cross-boot rejection migration.
#[must_use]
pub fn boot_identity() -> String {
    fs::read_to_string("/proc/sys/kernel/random/boot_id")
        .map(|value| value.trim().to_owned())
        .unwrap_or_default()
}

/// Preserve only this boot validation attempt's worker snapshot across the runner process.
pub fn worker_since(path: &Path, earliest: f64) -> Option<serde_json::Value> {
    use std::io::Read;
    let root = path.parent()?;
    let file = fs::File::open(root.join("last_failure.json")).ok()?;
    let mut bytes = Vec::new();
    file.take(32769).read_to_end(&mut bytes).ok()?;
    if bytes.len() > 32768 {
        return None;
    }
    let value: serde_json::Value = serde_json::from_slice(&bytes).ok()?;
    let identity = super::packaged::identity(path).ok()?;
    let boot = boot_identity();
    if boot.is_empty()
        || value["boot_id"].as_str() != Some(&boot)
        || value["pickle_sha256"] != identity["pickle"]["sha256"]
        || value["time"].as_f64()? < earliest
    {
        return None;
    }
    value
        .get("worker")
        .filter(|value| value.is_object())
        .cloned()
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn only_complete_zero_progress_bulk_io_errors_retry_immediately() {
        for text in [
            "RuntimeError: bulk OUT 0x02 failed: Input/Output Error",
            "bulk OUT 0x02 failed after 10 attempts (0/4096 bytes): Input/Output Error",
            "F0 OUT failed: -1",
        ] {
            assert!(pcie_not_ready(text));
            assert!(!pcie_not_ready(&format!("{text}\nchecksum mismatch")));
        }
        for text in [
            "bulk OUT 0x02 failed after 1 attempts (4/4096 bytes): Input/Output Error",
            "bulk OUT 0x02 failed after 1 attempts (0/4096 bytes): Operation timed out",
            "F0 OUT failed: -10",
        ] {
            assert!(!pcie_not_ready(text));
        }
    }

    #[test]
    fn native_worker_errors_invalidate_validation_without_blocking_the_model() {
        for error in [
            Error::UsbApi {
                operation: "libusb_open",
                code: -3,
                message: "Access denied (insufficient permissions)".into(),
            },
            Error::UsbApi {
                operation: "F3 PCIe power failed",
                code: -7,
                message: "Operation timed out".into(),
            },
            Error::UsbApi {
                operation: "F2 setup failed",
                code: -1,
                message: "Input/Output Error".into(),
            },
            Error::Protocol("F0 IN failed: -7".into()),
            Error::Timeout {
                operation: "flush_tlb timeout".into(),
                milliseconds: 10000,
                last: Some(0),
                expected: 1,
            },
            Error::UsbApi {
                operation: "bulk IN failed",
                code: -7,
                message: "Operation timed out".into(),
            },
            Error::Protocol(
                "bulk OUT 0x02 failed after 10 attempts (0/4096 bytes): Input/Output Error".into(),
            ),
            // The hub was unplugged during a frame (EV6, 2026-12-23).
            Error::Protocol(
                "bulk OUT 0x02 failed after 1 attempts (186368/262144 bytes): Input/Output Error"
                    .into(),
            ),
            Error::Protocol(format!(
                "Device hang detected\n{}",
                crate::gpu::CHECK_FAILED
            )),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let model = dir.path().join("model.pkl");
            fs::write(
                dir.path().join("installed.json"),
                json!({"pickle":{"sha256":"a".repeat(64)}}).to_string(),
            )
            .unwrap();
            let mut wire = Vec::new();
            crate::worker::report_error(&error, &mut wire).unwrap();
            let detail: String =
                serde_json::from_slice(wire.strip_prefix(b"ERROR ").unwrap()).unwrap();
            for phase in ["load", "boot_validation", "inference"] {
                if phase == "inference" && matches!(error, Error::Timeout { .. }) {
                    continue;
                }
                let receipt = dir.path().join("boot_validation.json");
                fs::write(&receipt, b"old").unwrap();
                assert!(
                    !record_error(&model, &Error::Protocol(detail.clone()), phase, 1.).unwrap(),
                    "{detail}"
                );
                assert!(!receipt.exists());
                assert!(!dir.path().join("rejected").exists());
            }
        }
    }

    #[test]
    fn gpu_reset_timeouts_never_block_the_model_at_startup() {
        let timeout = |operation: &str| Error::Timeout {
            operation: operation.into(),
            milliseconds: 10000,
            last: None,
            expected: 1,
        };
        let cause = "\n\nThe above exception was the direct cause of the following exception:\n\n\
            Traceback (most recent call last):\n\
            RuntimeError: no target for AMD: set its arch in DEV, or open it";
        for detail in [
            timeout("HQD dequeue timeout").to_string(),
            timeout("SMU msg 0x2 timeout").to_string(),
            timeout("GPU did not return from mode-1 reset").to_string(),
            "TimeoutError: SMU msg 0x2 timeout. Timed out after 10000 ms, condition not met: 0 != 1"
                .into(),
            "TimeoutError: HQD dequeue timeout. Timed out after 10000 ms, condition not met: 1 != 0"
                .into(),
            "TimeoutError: am usb:0000:00:00.0: gpu did not return from mode1 reset, reboot required. Timed out after 2000 ms, condition not met: 65535 != 4098"
                .into(),
            format!(
                "TimeoutError: SMU msg 0x2 timeout. Timed out after 10000 ms, condition not met: 0 != 1{cause}"
            ),
        ] {
            for phase in ["load", "boot_validation"] {
                assert!(gpu_reset_timeout(&detail, phase), "{detail}");
                assert!(!gpu_reset_timeout(
                    &format!("{detail}\nchecksum mismatch"),
                    phase
                ));
            }
            assert!(!gpu_reset_timeout(&detail, "inference"));
        }
        for rejected in [
            timeout("RLC autoload timeout").to_string(),
            "TimeoutError: SMU msg 0xZZ timeout. Timed out after 10000 ms, condition not met: 0 != 1"
                .into(),
            "TimeoutError: am : gpu did not return from mode1 reset, reboot required. Timed out after 2000 ms, condition not met: 65535 != 4098"
                .into(),
            "TimeoutError: SMU msg 0x2 timeout. Timed out after 10000 ms, condition not met: 0 != 1 extra"
                .into(),
        ] {
            assert!(!gpu_reset_timeout(&rejected, "load"), "{rejected}");
        }
    }

    #[test]
    fn missing_worker_invalidates_receipt_without_quarantining_model() {
        let dir = tempfile::tempdir().unwrap();
        let model = dir.path().join("model.pkl");
        let receipt = dir.path().join("boot_validation.json");
        fs::write(
            dir.path().join("installed.json"),
            json!({"pickle":{"sha256":"a".repeat(64)}}).to_string(),
        )
        .unwrap();
        for phase in ["load", "boot_validation"] {
            fs::write(&receipt, b"stale").unwrap();
            assert!(!record(
                &model,
                crate::client::PYTHON_WORKER_UNAVAILABLE,
                Kind::Detail,
                phase,
                1.
            )
            .unwrap());
            assert!(!receipt.exists());
            assert!(!dir.path().join("rejected").exists());
        }
        assert!(record(
            &model,
            "precompiled PKL checksum mismatch",
            Kind::Detail,
            "boot_validation",
            2.
        )
        .unwrap());
        assert!(dir.path().join("rejected").exists());
    }

    #[test]
    fn mapping_timeout_is_transient_on_startup_and_restart_failure_rejects_current_boot() {
        let digest = "a".repeat(64);
        let dir = tempfile::tempdir().unwrap();
        let model = dir.path().join("model.pkl");
        let runtime = VERIFIED_USB_RUNTIMES[4];
        fs::write(
            dir.path().join("installed.json"),
            json!({"pickle": {"sha256": &digest}, "runtime": {"sha256": runtime}}).to_string(),
        )
        .unwrap();

        let tlb_err =
            "TimeoutError: flush_tlb timeout. Timed out after 10000 ms, condition not met: 0 != 1";
        for phase in ["load", "boot_validation"] {
            assert!(!record(&model, tlb_err, Kind::Detail, phase, 1.0).unwrap());
            assert!(!dir.path().join("rejected").exists());
            let saved: serde_json::Value =
                serde_json::from_slice(&fs::read(dir.path().join("last_failure.json")).unwrap())
                    .unwrap();
            assert_eq!(saved["rejected"], false);
            assert_eq!(saved["classification"], "transient_device");
        }
        // In inference phase, flush_tlb timeout is not treated as startup transient.
        assert!(record(&model, tlb_err, Kind::Detail, "inference", 2.0).unwrap());
        assert!(dir.path().join("rejected").exists());

        // USB -1/+1 link errors are transient across all 5 verified runtimes.
        for sha in VERIFIED_USB_RUNTIMES {
            let sub = tempfile::tempdir().unwrap();
            let p = sub.path().join("model.pkl");
            fs::write(
                sub.path().join("installed.json"),
                json!({"pickle": {"sha256": &digest}, "runtime": {"sha256": sha}}).to_string(),
            )
            .unwrap();
            assert!(!record(
                &p,
                "RuntimeError: AMD:0 failed with -1",
                Kind::Detail,
                "load",
                3.0
            )
            .unwrap());
            assert!(!sub.path().join("rejected").exists());
            // -7 / Device hang stays rejected for the current boot, classified as device_restart_required.
            assert!(record(
                &p,
                "RuntimeError: AMD failed with -7\nRuntimeError: Device hang detected",
                Kind::Detail,
                "boot_validation",
                4.0,
            )
            .unwrap());
            assert!(sub.path().join("rejected").exists());
            let saved: serde_json::Value =
                serde_json::from_slice(&fs::read(sub.path().join("last_failure.json")).unwrap())
                    .unwrap();
            assert_eq!(saved["rejected"], true);
            assert_eq!(saved["classification"], "device_restart_required");
        }
    }
}
