//! Freeze the model before either backend starts. Native C4 workers can prepare after boot.
use super::{pause, spinner::BootSpinner, Paths};
use crate::{watchdog::Server, Error};
use std::{
    env,
    fs::{File, OpenOptions, TryLockError},
    io::Read,
    path::PathBuf,
    process::Command,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

fn command(paths: &Paths, mode: &str) -> Command {
    let mut command = Command::new(paths.binary("openpilot-usbgpu-model"));
    command.arg(mode);
    if mode != "--present" {
        command.arg("--root").arg(&paths.repository);
    }
    command
        .arg("--devices")
        .arg(paths.system.join("sys/bus/usb/devices"))
        .env_remove("CARROT_BIG_MODEL_STARTUP_FAILED")
        .current_dir(&paths.repository);
    command
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Startup {
    Foreground,
    Background,
    Failed,
}

impl Startup {
    pub(super) fn check_readiness(self, paths: &Paths, stopped: &AtomicBool) -> Result<(), Error> {
        if self == Self::Background {
            return Ok(());
        }
        let mut model = command(paths, "--boot");
        if self == Self::Failed {
            model.env("CARROT_BIG_MODEL_STARTUP_FAILED", "1");
        }
        model.arg("--identity-root").arg(&paths.system);
        if !Server(model.spawn()?).finish_boot(stopped)?.success()
            && !stopped.load(Ordering::Relaxed)
        {
            return Err(Error::Configuration("native model readiness failed".into()));
        }
        Ok(())
    }

    pub(super) fn configure_manager(self, command: &mut Command) {
        command
            .env_remove("CARROT_BIG_MODEL_STARTUP_FAILED")
            .env_remove("CARROT_BIG_MODEL_DEFERRED");
        match self {
            Self::Failed => {
                command.env("CARROT_BIG_MODEL_STARTUP_FAILED", "1");
            }
            Self::Background => {
                command.env("CARROT_BIG_MODEL_DEFERRED", "1");
            }
            Self::Foreground => {}
        }
    }
}

/// Cancellation never starts the manager.
pub(super) fn prepare(
    paths: &Paths,
    stopped: &AtomicBool,
    spinner: &mut BootSpinner,
) -> Result<Startup, Error> {
    // carrot launch: accept the pending external model once per real boot,
    // before delivery, modeld or jetlinkd read the selection.
    let frozen = Server(command(paths, "--freeze-boot").spawn()?)
        .finish_boot(stopped)?
        .success();
    if !frozen {
        eprintln!("Big model selection could not be frozen for this boot.");
    }
    if !super::egpu::discover(paths, stopped, || {
        Ok(Server(command(paths, "--present").spawn()?)
            .finish_boot(stopped)?
            .success())
    })? || stopped.load(Ordering::Relaxed)
    {
        return Ok(Startup::Foreground);
    }
    // model_update already owns the resumable download and lock. Do not
    // wait for either it or a second GPU initialization on the boot path.
    if frozen
        && Server(
            command(paths, "--background-supported")
                .arg("--identity-root")
                .arg(&paths.system)
                .spawn()?,
        )
        .finish_boot(stopped)?
        .success()
    {
        eprintln!("eGPU startup: internal model first, delivery and validation in background");
        return Ok(Startup::Background);
    }
    let lock = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(false)
        .open(paths.temporary.join("big_model_update.lock"))?;
    loop {
        if stopped.load(Ordering::Relaxed) {
            return Ok(Startup::Foreground);
        }
        match lock.try_lock() {
            Ok(()) => break,
            Err(TryLockError::WouldBlock) => pause(Duration::from_millis(50), stopped),
            Err(TryLockError::Error(error)) => return Err(error.into()),
        }
    }
    spinner.update("USB eGPU model\nchecking model catalog");
    let mut child = Server(
        command(paths, "--prepare-for-startup")
            .arg("--retry-network")
            .spawn()?,
    );
    let started = Instant::now();
    let mut refreshed = started;
    while !stopped.load(Ordering::Relaxed) {
        if let Some(status) = child.0.try_wait()? {
            if !status.success() {
                eprintln!(
                    "Selected eGPU model preparation failed; using the internal model this boot."
                );
            }
            return Ok(if status.success() {
                Startup::Foreground
            } else {
                Startup::Failed
            });
        }
        if refreshed.elapsed() >= Duration::from_millis(250) {
            if let Some(text) = progress(paths) {
                spinner.update(&text);
            }
            refreshed = Instant::now();
        }
        std::thread::sleep(crate::watchdog::boot_poll_delay(
            started.elapsed(),
            Duration::from_millis(25),
        ));
    }
    child.finish(stopped)?;
    Ok(Startup::Foreground)
}

fn progress(paths: &Paths) -> Option<String> {
    let cache = env::var_os("CARROT_BIG_MODEL_DIR")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .or_else(|| {
            paths
                .system
                .join("TICI")
                .is_file()
                .then(|| paths.data.join("media/0/carrot/models"))
        })
        .or_else(|| home::home_dir().map(|p| p.join(".comma/models")))?;
    let mut bytes = Vec::new();
    File::open(cache.join("status.json"))
        .ok()?
        .take(32769)
        .read_to_end(&mut bytes)
        .ok()?;
    if bytes.len() > 32768 {
        return None;
    }
    status_text(&serde_json::from_slice(&bytes).ok()?)
}

fn status_text(value: &serde_json::Value) -> Option<String> {
    if value.get("schema_version")?.as_u64()? != 1 {
        return None;
    }
    let state = value.get("state")?.as_str()?;
    let detail = if state == "waiting_for_network" {
        format!(
            "Waiting for network ({}); retrying in 30s",
            value
                .get("error_code")
                .and_then(|v| v.as_str())
                .unwrap_or("network")
        )
    } else if state == "downloading"
        && value
            .get("total_bytes")
            .and_then(|v| v.as_u64())
            .is_some_and(|v| v > 0)
    {
        let total = u128::from(value["total_bytes"].as_u64()?);
        let done = u128::from(
            value
                .get("downloaded_bytes")
                .and_then(|v| v.as_u64())
                .unwrap_or(0),
        );
        format!("Downloading {}%", 100 * done / total)
    } else {
        value
            .get("detail")
            .and_then(|v| v.as_str())
            .filter(|v| !v.is_empty())
            .map_or_else(|| state.replace('_', " "), str::to_owned)
    };
    Some(format!("USB eGPU model\n{detail}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn native_boot_skips_blocking_delivery_and_duplicate_gpu_load() {
        use std::{fs, os::unix::fs::PermissionsExt};
        let dir = tempfile::tempdir().unwrap();
        let paths = Paths {
            repository: dir.path().to_owned(),
            temporary: dir.path().to_owned(),
            system: dir.path().to_owned(),
            data: dir.path().to_owned(),
        };
        let helper = paths.binary("openpilot-usbgpu-model");
        fs::create_dir_all(helper.parent().unwrap()).unwrap();
        fs::write(
            &helper,
            r#"#!/bin/sh
echo "$1" >> calls
case "$1" in
  --freeze-boot) test ! -e fail-freeze ;;
  --present) test ! -e absent ;;
  --background-supported) test ! -e unsupported && test ! -e fail-delivery ;;
  --prepare-for-startup) test ! -e fail-delivery ;;
  --boot) test ! -e fail-delivery || test "$CARROT_BIG_MODEL_STARTUP_FAILED" = 1 ;;
  *) exit 2 ;;
esac
"#,
        )
        .unwrap();
        fs::set_permissions(&helper, fs::Permissions::from_mode(0o755)).unwrap();
        let stopped = AtomicBool::new(false);
        let run = || {
            fs::write(dir.path().join("calls"), "").unwrap();
            let startup = prepare(&paths, &stopped, &mut BootSpinner::new(&paths)).unwrap();
            startup.check_readiness(&paths, &stopped).unwrap();
            let calls = fs::read_to_string(dir.path().join("calls")).unwrap();
            (startup, calls)
        };
        // Opening this as a lock file would fail, even without contention.
        let lock = paths.temporary.join("big_model_update.lock");
        fs::create_dir(&lock).unwrap();
        let (startup, calls) = run();
        assert_eq!(startup, Startup::Background);
        assert_eq!(calls, "--freeze-boot\n--present\n--background-supported\n");
        fs::write(dir.path().join("absent"), "").unwrap();
        let (startup, calls) = run();
        assert_eq!(startup, Startup::Foreground);
        assert_eq!(calls, "--freeze-boot\n--present\n--boot\n");
        fs::remove_file(dir.path().join("absent")).unwrap();
        fs::remove_dir(lock).unwrap();
        for (marker, expected) in [
            ("fail-freeze", Startup::Foreground),
            ("unsupported", Startup::Foreground),
            ("fail-delivery", Startup::Failed),
        ] {
            fs::write(dir.path().join(marker), "").unwrap();
            let (startup, calls) = run();
            assert_eq!(startup, expected);
            assert!(calls.ends_with("--prepare-for-startup\n--boot\n"));
            if marker == "fail-freeze" {
                assert!(!calls.contains("--background-supported"));
            }
            fs::remove_file(dir.path().join(marker)).unwrap();
        }
    }

    #[test]
    fn deferred_startup_is_not_a_failed_selection() {
        use std::{collections::HashMap, ffi::OsStr};
        for startup in [Startup::Foreground, Startup::Background, Startup::Failed] {
            let mut cmd = Command::new("manager");
            cmd.env("CARROT_BIG_MODEL_DEFERRED", "stale")
                .env("CARROT_BIG_MODEL_STARTUP_FAILED", "stale");
            startup.configure_manager(&mut cmd);
            let env: HashMap<_, _> = cmd.get_envs().collect();
            for (key, mode) in [
                ("CARROT_BIG_MODEL_DEFERRED", Startup::Background),
                ("CARROT_BIG_MODEL_STARTUP_FAILED", Startup::Failed),
            ] {
                assert_eq!(
                    env[OsStr::new(key)],
                    (startup == mode).then_some(OsStr::new("1"))
                );
            }
        }
    }

    #[test]
    fn source_status_labels_preserve_network_and_integer_progress() {
        use serde_json::json;
        for (value, expected) in [
            (json!({"state":"checking"}), "checking"),
            (
                json!({"state":"waiting_for_network","error_code":"dns"}),
                "Waiting for network (dns); retrying in 30s",
            ),
            (
                json!({"state":"downloading","downloaded_bytes":2,"total_bytes":3}),
                "Downloading 66%",
            ),
            (
                json!({"state":"installing","detail":"verified model"}),
                "verified model",
            ),
            (
                json!({"state":"waiting_for_ignition","detail":""}),
                "waiting for ignition",
            ),
        ] {
            let mut value = value;
            value["schema_version"] = json!(1);
            assert_eq!(
                status_text(&value),
                Some(format!("USB eGPU model\n{expected}"))
            );
        }
        assert_eq!(
            status_text(&json!({"schema_version":2,"state":"ready"})),
            None
        );
    }
}
