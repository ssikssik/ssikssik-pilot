//! A previous boot's recoverable failure permits revalidation, never a receipt.
use super::{
    gpu_bootloader_timeout, gpu_mapping_timeout, gpu_pcie_link_down, gpu_reset_timeout,
    gpu_restart_failure, gpu_transport_failure, gpu_unreachable, gpu_usb_link_failure,
};
use serde_json::Value;
use std::{fs, path::Path};

#[must_use]
pub fn retry_rejection(root: &Path, digest: &str, current_boot: &str) -> bool {
    let Some(failure) = fs::read(root.join("last_failure.json"))
        .ok()
        .and_then(|v| serde_json::from_slice::<Value>(&v).ok())
    else {
        return false;
    };
    let phase = failure["phase"].as_str().unwrap_or("");
    let boot = failure["boot_id"].as_str().unwrap_or("");
    let Some(detail) = failure["error"].as_str() else {
        return false;
    };
    if failure["rejected"] != true
        || failure["pickle_sha256"] != digest
        || !matches!(phase, "load" | "boot_validation" | "inference")
        || boot.is_empty()
        || current_boot.is_empty()
        || boot == current_boot
    {
        return false;
    }
    // An unreachable GPU (TLP Unsupported Request) was recorded as a model
    // defect before b88eed0c7; lift those quarantines on the next boot too.
    if super::missing_python_worker(detail, phase)
        || gpu_transport_failure(detail)
        || gpu_bootloader_timeout(detail, phase)
        || gpu_mapping_timeout(detail, phase)
        || gpu_reset_timeout(detail, phase)
        || gpu_unreachable(detail)
    {
        return true;
    }
    let manifest = fs::read(root.join("installed.json"))
        .or_else(|error| {
            if error.kind() == std::io::ErrorKind::NotFound {
                fs::read(root.join("native-provider.json"))
            } else {
                Err(error)
            }
        })
        .ok()
        .and_then(|v| serde_json::from_slice::<Value>(&v).ok());
    if manifest.as_ref().is_some_and(|v| {
        let runtime = v["runtime"]["sha256"]
            .as_str()
            .or_else(|| v["runtime_archive_sha256"].as_str())
            .unwrap_or("");
        v["pickle"]["sha256"] == digest
            && (gpu_usb_link_failure(detail, runtime)
                || gpu_restart_failure(detail, runtime)
                || gpu_pcie_link_down(detail))
    }) {
        return true;
    }
    if phase != "inference" {
        return false;
    }
    let terminal = detail.trim_end().rsplit('\n').next().unwrap_or("");
    if matches!(
        terminal,
        "ValueError: invalid precompiled model output"
            | "ValueError: non-finite model output"
            | "non-finite model output"
    ) {
        return true;
    }
    let Some((name, message)) = terminal.split_once(": ") else {
        return false;
    };
    let mut parts = name.split('.').peekable();
    while let Some(part) = parts.next() {
        if parts.peek().is_none() {
            return !message.is_empty()
                && matches!(part, "NonFiniteModelOutput" | "RepeatedInvalidModelOutput");
        }
        let mut chars = part.chars();
        if !chars
            .next()
            .is_some_and(|v| v.is_ascii_alphabetic() || v == '_')
            || !chars.all(|v| v.is_alphanumeric() || v == '_')
        {
            return false;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::retry_rejection;
    use crate::model_delivery::failure::VERIFIED_USB_RUNTIMES;
    use serde_json::json;
    use std::fs;

    fn write_failure(root: &std::path::Path, digest: &str, phase: &str, boot: &str, error: &str) {
        fs::write(
            root.join("last_failure.json"),
            json!({
                "rejected": true,
                "pickle_sha256": digest,
                "phase": phase,
                "boot_id": boot,
                "error": error,
            })
            .to_string(),
        )
        .unwrap();
    }

    #[test]
    fn native_failures_revalidate_only_for_matching_model_on_next_boot() {
        let dir = tempfile::tempdir().unwrap();
        let digest = "a".repeat(64);
        for (detail, startup_only) in [
            (
                "libusb_open: Access denied (insufficient permissions)",
                false,
            ),
            ("F3 PCIe power failed: Operation timed out", false),
            ("F2 setup failed: Input/Output Error", false),
            ("F2 read arm failed: Pipe error", false),
            ("F0 IN failed: -7", false),
            ("F0 OUT failed: -4", false),
            (
                "flush_tlb timeout: timed out after 10000 ms (Some(0) != 1)",
                true,
            ),
            (
                "HQD dequeue timeout: timed out after 10000 ms (Some(1) != 0)",
                true,
            ),
            (
                "bulk OUT 0x02 failed after 10 attempts (0/4096 bytes): Input/Output Error",
                false,
            ),
            (
                "bulk OUT 0x02 failed after 1 attempts (186368/262144 bytes): Input/Output Error",
                false,
            ),
            ("bulk IN failed: Operation timed out", false),
        ] {
            for phase in ["load", "boot_validation", "inference"] {
                let error = format!("worker startup\n{detail}\n");
                write_failure(dir.path(), &digest, phase, "old", &error);
                assert_eq!(
                    retry_rejection(dir.path(), &digest, "new"),
                    !startup_only || phase != "inference",
                    "{detail}"
                );
                assert!(!retry_rejection(dir.path(), &digest, "old"));
                assert!(!retry_rejection(dir.path(), &"b".repeat(64), "new"));
                write_failure(
                    dir.path(),
                    &digest,
                    phase,
                    "old",
                    &format!("{error}checksum mismatch"),
                );
                assert!(!retry_rejection(dir.path(), &digest, "new"));
            }
        }
    }

    #[test]
    fn missing_python_worker_retries_only_matching_startup_failure_on_new_boot() {
        let dir = tempfile::tempdir().unwrap();
        let digest = "a".repeat(64);
        let error = "precompiled Python eGPU worker unavailable\n";
        for phase in ["boot_validation", "load", "inference"] {
            write_failure(dir.path(), &digest, phase, "old", error);
            assert_eq!(
                retry_rejection(dir.path(), &digest, "new"),
                phase != "inference"
            );
            assert!(!retry_rejection(dir.path(), &digest, "old"));
            assert!(!retry_rejection(dir.path(), &"b".repeat(64), "new"));
        }
        write_failure(
            dir.path(),
            &digest,
            "load",
            "old",
            &format!("{error}checksum mismatch"),
        );
        assert!(!retry_rejection(dir.path(), &digest, "new"));
    }

    #[test]
    fn mapping_timeout_lifts_quarantine_on_next_boot_in_startup_phases() {
        let dir = tempfile::tempdir().unwrap();
        let digest = "a".repeat(64);
        let error =
            "TimeoutError: flush_tlb timeout. Timed out after 10000 ms, condition not met: 0 != 1";
        for phase in ["load", "boot_validation"] {
            write_failure(dir.path(), &digest, phase, "boot-1", error);
            assert!(retry_rejection(dir.path(), &digest, "boot-2"));
            assert!(!retry_rejection(dir.path(), &digest, "boot-1"));
            assert!(!retry_rejection(dir.path(), &digest, ""));
        }
        write_failure(dir.path(), &digest, "inference", "boot-1", error);
        assert!(!retry_rejection(dir.path(), &digest, "boot-2"));
    }

    #[test]
    fn restart_failure_lifts_quarantine_on_next_boot_for_all_verified_runtimes() {
        let digest = "a".repeat(64);
        for runtime in VERIFIED_USB_RUNTIMES {
            for phase in ["load", "boot_validation", "inference"] {
                for error in [
                    "RuntimeError: AMD failed with -7",
                    "RuntimeError: AMD:0 failed with -7",
                    "RuntimeError: AMD failed with -7\nDuring handling of the above exception:\nRuntimeError: Device hang detected",
                ] {
                    let dir = tempfile::tempdir().unwrap();
                    fs::write(
                        dir.path().join("installed.json"),
                        json!({"pickle": {"sha256": &digest}, "runtime": {"sha256": runtime}})
                            .to_string(),
                    )
                    .unwrap();
                    write_failure(dir.path(), &digest, phase, "boot-1", error);
                    assert!(
                        retry_rejection(dir.path(), &digest, "boot-2"),
                        "runtime={runtime} phase={phase} error={error}"
                    );
                    assert!(!retry_rejection(dir.path(), &digest, "boot-1"));
                }
            }
        }
        // Unknown runtime stays blocked even on a new boot.
        let dir = tempfile::tempdir().unwrap();
        fs::write(
            dir.path().join("installed.json"),
            json!({"pickle": {"sha256": &digest}, "runtime": {"sha256": "0".repeat(64)}})
                .to_string(),
        )
        .unwrap();
        write_failure(
            dir.path(),
            &digest,
            "load",
            "boot-1",
            "RuntimeError: Device hang detected",
        );
        assert!(!retry_rejection(dir.path(), &digest, "boot-2"));
    }

    #[test]
    fn pcie_link_down_lifts_quarantine_on_next_boot_with_matching_manifest() {
        let dir = tempfile::tempdir().unwrap();
        let digest = "a".repeat(64);
        let error = "RuntimeError: PCIe link not up (LTSSM=0x00)";
        write_failure(dir.path(), &digest, "load", "boot-1", error);
        // Without installed.json / native-provider.json, manifest-gated retry stays closed.
        assert!(!retry_rejection(dir.path(), &digest, "boot-2"));
        fs::write(
            dir.path().join("installed.json"),
            json!({"pickle": {"sha256": "b".repeat(64)}, "runtime": {"sha256": "0".repeat(64)}})
                .to_string(),
        )
        .unwrap();
        assert!(!retry_rejection(dir.path(), &digest, "boot-2"));
        fs::write(
            dir.path().join("installed.json"),
            json!({"pickle": {"sha256": &digest}, "runtime": {"sha256": "0".repeat(64)}})
                .to_string(),
        )
        .unwrap();
        assert!(retry_rejection(dir.path(), &digest, "boot-2"));
        assert!(!retry_rejection(dir.path(), &digest, "boot-1"));
        write_failure(
            dir.path(),
            &digest,
            "boot_validation",
            "boot-1",
            "PCIe link not up (LTSSM=0x1F)",
        );
        assert!(retry_rejection(dir.path(), &digest, "boot-2"));
        write_failure(
            dir.path(),
            &digest,
            "load",
            "boot-1",
            "ValueError: checkpoint mismatch",
        );
        assert!(!retry_rejection(dir.path(), &digest, "boot-2"));
    }
}
