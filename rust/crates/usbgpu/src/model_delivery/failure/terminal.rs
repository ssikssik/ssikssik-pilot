//! Source terminal exception grammar. Mentions earlier in a traceback never qualify.
// Verified isolated Tinygrad USB runtimes (`egpu_usb_wait.VERIFIED_USB_RUNTIMES`):
// source-verified latched USB error codes (-1/+1 link, -7 timeout/hang).
// Unknown runtimes remain numerical failures.
pub const VERIFIED_USB_RUNTIMES: [&str; 5] = [
    "90970e01f2ba70d553294c0f9d5c6fe1678827f750705cab679a7b19b7bcb0b2",
    "c7c58622652231359ecea1a4253b63e157d002242bf596ede1b853f941f937ac",
    "cb9bf2cfa14746485f75b1dd89d8b7ab65011c10c8fc6c4aea4d41b45a47dc51",
    "96c6ecc92fe5085096cddb4a0683e10d5ed5c8693184af301cd5f21753acf2dd",
    "f0660608e381557aa51103b8cc4c3058826caac87da707f9c830a2bd6e3cd5bf",
];

fn terminal(detail: &str) -> &str {
    detail.trim_end().rsplit('\n').next().unwrap_or("")
}
fn runtime_terminal(detail: &str) -> &str {
    terminal(detail)
        .strip_prefix("RuntimeError: ")
        .unwrap_or(terminal(detail))
}
fn decimal(value: &str) -> bool {
    !value.is_empty() && value.bytes().all(|v| v.is_ascii_digit())
}

fn timeout_condition(detail: &str, phase: &str, prefix: &str) -> bool {
    if !matches!(phase, "load" | "boot_validation") {
        return false;
    }
    let Some(tail) = terminal(detail).strip_prefix(prefix) else {
        return false;
    };
    let Some((ms, condition)) = tail.split_once(" ms, condition not met: ") else {
        return false;
    };
    let Some((actual, expected)) = condition.split_once(" != ") else {
        return false;
    };
    decimal(ms) && decimal(actual) && decimal(expected)
}

#[must_use]
pub fn gpu_bootloader_timeout(detail: &str, phase: &str) -> bool {
    timeout_condition(
        detail,
        phase,
        "TimeoutError: BL not ready. Timed out after ",
    )
}

#[must_use]
pub fn gpu_mapping_timeout(detail: &str, phase: &str) -> bool {
    // Native flush_tlb waits 10 seconds for the masked VMID 0 acknowledgement.
    if matches!(phase, "load" | "boot_validation")
        && terminal(detail) == "flush_tlb timeout: timed out after 10000 ms (Some(0) != 1)"
    {
        return true;
    }
    timeout_condition(
        detail,
        phase,
        "TimeoutError: flush_tlb timeout. Timed out after ",
    )
}

fn smu_message_timeout(operation: &str) -> bool {
    operation
        .strip_prefix("SMU msg 0x")
        .and_then(|tail| tail.strip_suffix(" timeout"))
        .is_some_and(|hex| !hex.is_empty() && hex.bytes().all(|v| v.is_ascii_hexdigit()))
}

/// The GPU did not finish its reset or stopped answering its power controller
/// while starting. The next attempt resets it again; the model is not at fault.
#[must_use]
pub fn gpu_reset_timeout(detail: &str, phase: &str) -> bool {
    if !matches!(phase, "load" | "boot_validation") {
        return false;
    }
    let detail = device_open_failure(detail);
    let line = terminal(detail);
    // tinygrad's Python worker words the same timeouts differently.
    if let Some((operation, _)) = line
        .strip_prefix("TimeoutError: ")
        .and_then(|line| line.split_once(". Timed out after "))
    {
        return (smu_message_timeout(operation)
            || operation == "HQD dequeue timeout"
            || operation
                .strip_prefix("am ")
                .and_then(|tail| {
                    tail.strip_suffix(": gpu did not return from mode1 reset, reboot required")
                })
                .is_some_and(|device| !device.is_empty()))
            && timeout_condition(
                detail,
                phase,
                &format!("TimeoutError: {operation}. Timed out after "),
            );
    }
    let Some((operation, tail)) = line.split_once(": timed out after ") else {
        return false;
    };
    // Builds before 2026-12-25 stopped at the HQD timeout instead of resetting.
    let known = matches!(
        operation,
        "HQD dequeue timeout" | "GPU did not return from mode-1 reset"
    ) || smu_message_timeout(operation);
    known
        && tail
            .split_once(" ms (")
            .is_some_and(|(ms, condition)| decimal(ms) && condition.ends_with(')'))
}

/// The GPU stopped answering PCIe requests through the USB bridge: tinygrad
/// reports Unsupported Request as "target might not be reachable". On the
/// IONIQ 9 (comma four) VRAM and MMIO reads both failed right after 640 MiB
/// of weights were written, i.e. the device dropped off, not a model defect.
/// Retried later instead of quarantining the model.
#[must_use]
pub fn gpu_unreachable(detail: &str) -> bool {
    let line = runtime_terminal(detail);
    line.starts_with("TLP completion status: Unsupported Request")
        || line.starts_with("TLP completion status: Completer Abort")
        || line.starts_with("TLP error after retries")
}

/// The startup check of the faster image upload failed. The next worker of
/// this boot skips it, so this is not evidence against the model.
#[must_use]
pub fn gpu_upload_check_failure(detail: &str) -> bool {
    runtime_terminal(detail) == crate::gpu::CHECK_FAILED
}

#[must_use]
pub fn gpu_worker_busy(detail: &str) -> bool {
    runtime_terminal(detail) == "previous eGPU worker is still exiting"
}

// Parse usb3::bulk_out diagnostics into transferred and requested bytes.
fn native_bulk_out(operation: &str) -> Option<(usize, usize)> {
    let (attempts, bytes) = operation
        .strip_prefix("bulk out 0x02 failed after ")?
        .strip_suffix(" bytes)")?
        .split_once(" attempts (")?;
    let (sent, requested) = bytes.split_once('/')?;
    if !decimal(attempts)
        || !matches!(attempts.parse::<u8>(), Ok(1..=10))
        || !decimal(sent)
        || !decimal(requested)
    {
        return None;
    }
    let (sent, requested) = (sent.parse().ok()?, requested.parse().ok()?);
    (sent < requested).then_some((sent, requested))
}

// Main retries a bulk OUT I/O failure once during cold start. The native
// bridge also reports the byte count, so never replay a partial transfer.
pub(super) fn bulk_out_io_failure(detail: &str) -> bool {
    let lower = runtime_terminal(detail).to_ascii_lowercase();
    lower
        .strip_suffix(": input/output error")
        .is_some_and(|op| {
            op == "bulk out 0x02 failed" || native_bulk_out(op).is_some_and(|(sent, _)| sent == 0)
        })
}

#[must_use]
pub fn gpu_transport_failure(detail: &str) -> bool {
    let lower = terminal(device_open_failure(detail)).to_ascii_lowercase();
    let line = lower.strip_prefix("runtimeerror: ").unwrap_or(&lower);
    let Some((operation, error)) = line.split_once(": ") else {
        return false;
    };
    // F0 reports raw libusb status. Positive counts are short transfers.
    if matches!(operation, "f0 in failed" | "f0 out failed") {
        return matches!(error, "-1" | "-4" | "-6" | "-7" | "-9" | "-10");
    }
    let operation_matches = matches!(
        operation,
        "libusb_control_transfer"
            | "libusb_bulk_transfer"
            | "libusb_interrupt_transfer"
            | "libusb_open"
            | "libusb_claim_interface"
            | "bulk in failed"
            | "f3 pcie power failed"
            | "f2 setup failed"
            | "f2 read arm failed" // An unplugged cable can stop a transfer midway. That worker is never
                                   // resumed: a retry reloads the model and its state from the beginning.
    ) || native_bulk_out(operation).is_some()
        || operation
            .strip_prefix("bulk out 0x")
            .or_else(|| operation.strip_prefix("bulk in 0x"))
            .and_then(|tail| tail.strip_suffix(" failed"))
            .is_some_and(|address| {
                !address.is_empty() && address.bytes().all(|v| v.is_ascii_hexdigit())
            });
    operation_matches
        && matches!(
            error,
            "no such device (it may have been disconnected)"
                | "access denied (insufficient permissions)"
                | "input/output error"
                | "operation timed out"
                | "pipe error"
                | "resource busy"
                | "system call interrupted"
                | "system call interrupted (perhaps due to signal)"
        )
}

#[must_use]
pub fn gpu_usb_link_failure(detail: &str, runtime_sha256: &str) -> bool {
    if !VERIFIED_USB_RUNTIMES.contains(&runtime_sha256) {
        return false;
    }
    let Some((device, code)) = runtime_terminal(detail).split_once(" failed with ") else {
        return false;
    };
    matches!(code, "-1" | "1")
        && (device == "AMD" || device.strip_prefix("AMD:").is_some_and(decimal))
}

#[must_use]
pub fn gpu_restart_failure(detail: &str, runtime_sha256: &str) -> bool {
    if !VERIFIED_USB_RUNTIMES.contains(&runtime_sha256) {
        return false;
    }
    let line = runtime_terminal(detail);
    if line == "Device hang detected" {
        return true;
    }
    let Some((device, code)) = line.split_once(" failed with ") else {
        return false;
    };
    code == "-7" && (device == "AMD" || device.strip_prefix("AMD:").is_some_and(decimal))
}

/// Newer Python runtimes re-raise every device-open failure as "no target for
/// AMD". Drop only that final wrapper; any other terminal error stays terminal.
fn device_open_failure(detail: &str) -> &str {
    let detail = detail.trim_end();
    detail
        .rsplit_once("The above exception was the direct cause of the following exception:")
        .filter(|(_, wrapper)| {
            !wrapper.contains("During handling of the above exception, another exception occurred:")
                && terminal(wrapper)
                    .strip_prefix("RuntimeError: no target for AMD")
                    .and_then(|tail| tail.strip_suffix(": set its arch in DEV, or open it"))
                    .is_some_and(|index| {
                        index.is_empty() || index.strip_prefix(':').is_some_and(decimal)
                    })
        })
        .map_or(detail, |(cause, _)| cause.trim_end())
}

#[must_use]
pub fn gpu_pcie_link_down(detail: &str) -> bool {
    let line = runtime_terminal(device_open_failure(detail));
    line.strip_suffix(", custom firmware not ready")
        .unwrap_or(line)
        .strip_prefix("PCIe link not up (LTSSM=0x")
        .and_then(|tail| tail.strip_suffix(')'))
        .is_some_and(|hex| !hex.is_empty() && hex.bytes().all(|v| v.is_ascii_hexdigit()))
}

#[cfg(test)]
mod tests {
    use super::{
        gpu_mapping_timeout, gpu_pcie_link_down, gpu_restart_failure, gpu_unreachable,
        gpu_usb_link_failure, VERIFIED_USB_RUNTIMES,
    };

    #[test]
    fn an_unreachable_gpu_is_not_a_model_defect() {
        // Worker output from the IONIQ 9 (comma four, Light Speed 2), 2026-11-20.
        let detail = "eGPU worker startup: bind_model\neGPU worker startup: prepare_runtime\n\
            usbgpu AMD finalization failed: TLP completion status: Unsupported Request: 0x10004b80\n\
            TLP completion status: Unsupported Request: 0x80298000c\n";
        assert!(gpu_unreachable(detail));
        assert!(gpu_unreachable(
            "TLP error after retries: ret_status=1, address=0x10000000"
        ));
        // Only the terminal line counts; a numerical failure stays a model failure.
        assert!(!gpu_unreachable(
            "TLP completion status: Unsupported Request: 0x1\nnon-finite model output"
        ));
    }

    #[test]
    fn a_wrapped_device_open_failure_is_still_a_link_failure() {
        let link = "RuntimeError: PCIe link not up (LTSSM=0x48), custom firmware not ready";
        let cause = "\n\nThe above exception was the direct cause of the following exception:\n\n\
            Traceback (most recent call last):\n";
        let target = "RuntimeError: no target for AMD: set its arch in DEV, or open it";
        let other = "\n\nDuring handling of the above exception, another exception occurred:\n\n";
        assert!(gpu_pcie_link_down(&format!("{link}{cause}{target}\n")));
        assert!(gpu_pcie_link_down(&format!(
            "{link}{cause}{}",
            target.replace("AMD", "AMD:0")
        )));
        for detail in [
            format!("ValueError: checksum mismatch{cause}{target}"),
            format!("{link}{cause}ValueError: checksum mismatch"),
            format!("{link}{cause}ValueError: bad{other}{target}"),
            target.to_owned(),
        ] {
            assert!(!gpu_pcie_link_down(&detail), "{detail}");
        }
    }

    #[test]
    fn all_five_verified_runtimes_classify_link_and_restart_failures() {
        assert_eq!(VERIFIED_USB_RUNTIMES.len(), 5);
        for runtime in VERIFIED_USB_RUNTIMES {
            for link_err in [
                "AMD failed with -1",
                "RuntimeError: AMD failed with -1",
                "RuntimeError: AMD:0 failed with 1",
                "traceback\nRuntimeError: AMD:2 failed with -1\n",
            ] {
                assert!(
                    gpu_usb_link_failure(link_err, runtime),
                    "{runtime}: {link_err}"
                );
            }
            for restart_err in [
                "AMD failed with -7",
                "RuntimeError: AMD failed with -7",
                "RuntimeError: AMD:0 failed with -7",
                "Device hang detected",
                "RuntimeError: AMD failed with -7\nDuring handling of the above exception:\nRuntimeError: Device hang detected\n",
            ] {
                assert!(gpu_restart_failure(restart_err, runtime), "{runtime}: {restart_err}");
            }
            for rejected in [
                "ValueError: Device hang detected",
                "RuntimeError: AMD failed with -70",
                "RuntimeError: AMD: failed with -7",
                "RuntimeError: Device hang detected\nValueError: checksum mismatch",
                "ValueError: quoted RuntimeError: AMD failed with -7",
                "ValueError: invalid precompiled model output",
            ] {
                assert!(
                    !gpu_restart_failure(rejected, runtime),
                    "{runtime}: {rejected}"
                );
            }
        }
        let unknown = "0".repeat(64);
        assert!(!gpu_usb_link_failure(
            "RuntimeError: AMD failed with -1",
            &unknown
        ));
        assert!(!gpu_restart_failure(
            "RuntimeError: AMD failed with -7",
            &unknown
        ));
        assert!(!gpu_restart_failure(
            "RuntimeError: Device hang detected",
            &unknown
        ));
    }

    #[test]
    fn mapping_timeout_matches_terminal_flush_tlb_in_startup_phases_only() {
        let error =
            "Traceback (most recent call last):\nTimeoutError: flush_tlb timeout. Timed out after 10000 ms, condition not met: 0 != 1\n";
        assert!(gpu_mapping_timeout(error, "load"));
        assert!(gpu_mapping_timeout(error, "boot_validation"));
        assert!(!gpu_mapping_timeout(error, "inference"));
        assert!(!gpu_mapping_timeout(
            "TimeoutError: flush_tlb timeout. Timed out after 10000 ms, condition not met: 0 != 1\nValueError: bad",
            "load",
        ));
        assert!(!gpu_mapping_timeout(
            "RuntimeError: flush_tlb timeout. Timed out after 10000 ms, condition not met: 0 != 1",
            "load",
        ));
        assert!(!gpu_mapping_timeout(
            "TimeoutError: flush_tlb timeout. Timed out after 10s ms, condition not met: 0 != 1",
            "load",
        ));
        assert!(!gpu_mapping_timeout(
            "TimeoutError: flush_tlb timeout. Timed out after 10000 ms, condition not met: 0 != 1 extra",
            "load",
        ));
    }

    #[test]
    fn pcie_link_down_matches_only_terminal_ltssm_hex_error() {
        for matched in [
            "PCIe link not up (LTSSM=0x00)",
            "PCIe link not up (LTSSM=0x48), custom firmware not ready",
            "RuntimeError: PCIe link not up (LTSSM=0x1a2B)",
            "traceback\nRuntimeError: PCIe link not up (LTSSM=0x0)\n",
        ] {
            assert!(gpu_pcie_link_down(matched), "{matched}");
        }
        for rejected in [
            "RuntimeError: PCIe link not up (LTSSM=0x)",
            "RuntimeError: PCIe link not up (LTSSM=0x1g)",
            "ValueError: PCIe link not up (LTSSM=0x00)",
            "RuntimeError: PCIe link not up (LTSSM=0x00) extra",
            "RuntimeError: PCIe link not up (LTSSM=0x00)\nValueError: checksum mismatch",
        ] {
            assert!(!gpu_pcie_link_down(rejected), "{rejected}");
        }
    }
}
