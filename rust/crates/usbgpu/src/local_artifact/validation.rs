use super::source::{fingerprint, suffix};
use crate::{
    model_delivery::failure::{device_failure, transient, Kind},
    Error,
};
use std::{fs, io::Write, path::Path};

pub fn identity(model: &Path) -> Result<serde_json::Value, Error> {
    let (bytes, digest) = fingerprint(model)?;
    Ok(serde_json::json!({"kind":"run-policy","pickle_bytes":bytes,"pickle_sha256":digest}))
}
pub fn cached(model: &Path, key: &str) -> bool {
    fs::read(suffix(model, ".native_boot_validation.json"))
        .ok()
        .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
        .is_some_and(|value| value == serde_json::json!({"key":key}))
}
pub fn save(model: &Path, key: &str) -> Result<(), Error> {
    write(
        model,
        ".native_boot_validation.json",
        &serde_json::json!({"key":key}),
    )
}
fn write(model: &Path, extension: &str, value: &serde_json::Value) -> Result<(), Error> {
    let root = model
        .parent()
        .ok_or(Error::Contract("local model directory missing"))?;
    let mut stage = tempfile::NamedTempFile::new_in(root)?;
    serde_json::to_writer(&mut stage, value)?;
    stage.flush()?;
    stage.as_file().sync_all()?;
    stage
        .persist(suffix(model, extension))
        .map_err(|error| error.error)?;
    Ok(())
}
pub fn record(
    model: &Path,
    detail: &str,
    kind: Kind,
    phase: &str,
    time: f64,
) -> Result<bool, Error> {
    match fs::remove_file(suffix(model, ".native_boot_validation.json")) {
        Ok(()) => {}
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
        Err(error) => return Err(error.into()),
    }
    let (_, digest) = fingerprint(model)?;
    let rejected = !(transient(detail, kind) || device_failure(detail, phase));
    let start = detail
        .char_indices()
        .rev()
        .nth(16383)
        .map_or(0, |(index, _)| index);
    write(
        model,
        ".native_last_failure.json",
        &serde_json::json!({"time":time,"phase":phase,"rejected":rejected,
        "pickle_sha256":digest,"error":&detail[start..]}),
    )?;
    if rejected {
        fs::write(suffix(model, ".native_rejected"), digest)?;
    }
    Ok(rejected)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn local_model_is_not_rejected_on_startup_gpu_device_failures() {
        let dir = tempfile::tempdir().unwrap();
        let model = dir.path().join("big_driving_test_tinygrad.pkl");
        fs::write(&model, b"local-model-bytes").unwrap();
        let rejected_file = suffix(&model, ".native_rejected");
        for detail in [
            "libusb_open: Access denied (insufficient permissions)",
            "SMU msg 0x2 timeout: timed out after 10000 ms (None != 1)",
            "HQD dequeue timeout: timed out after 10000 ms (Some(1) != 0)",
            "GPU did not return from mode-1 reset: timed out after 2000 ms (None != 4098)",
            "TimeoutError: SMU msg 0x2 timeout. Timed out after 10000 ms, condition not met: 0 != 1",
            "TimeoutError: am usb:0000:00:00.0: gpu did not return from mode1 reset, reboot required. Timed out after 2000 ms, condition not met: 65535 != 4098",
        ] {
            for phase in ["load", "boot_validation"] {
                assert!(
                    !record(&model, detail, Kind::Detail, phase, 1.0).unwrap(),
                    "{phase}: {detail}"
                );
                assert!(!rejected_file.exists(), "{phase}: {detail}");
            }
        }
        assert!(record(
            &model,
            "SMU msg 0x2 timeout: timed out after 10000 ms (None != 1)",
            Kind::Detail,
            "inference",
            2.0
        )
        .unwrap());
        assert!(rejected_file.exists());
    }
}
