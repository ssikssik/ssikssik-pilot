mod capture;
mod clock;
mod clocks;
mod egpu;
mod failure;
mod model;
mod paths;
mod services;
mod spinner;
mod system;
use clocks::BootClocksGuard;
use paths::acquire;
pub use paths::Paths;
use services::{background, model_update, recovery};
use spinner::BootSpinner;

use crate::{handoff, overlay, package::Manifest, watchdog::Server, Error};
use std::{
    env,
    fs::{self, File},
    process::{Command, Stdio},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

fn pause(duration: Duration, stopped: &AtomicBool) {
    let until = Instant::now() + duration;
    while !stopped.load(Ordering::Relaxed) && Instant::now() < until {
        thread::sleep(Duration::from_millis(25));
    }
}

fn wait(stopped: &AtomicBool) {
    while !stopped.load(Ordering::Relaxed) {
        pause(Duration::from_secs(1), stopped);
    }
}

fn error_screen(paths: &Paths, message: &str, stopped: &AtomicBool) {
    if let Err(error) = failure::run(paths, message, stopped) {
        eprintln!("startup recovery unavailable: {error}");
    }
}

fn verify_package(repository: &std::path::Path) -> Result<(), Error> {
    verify_package_with(repository, None).map(|_| ())
}

fn verify_package_with(
    repository: &std::path::Path,
    spinner: Option<&mut BootSpinner>,
) -> Result<(String, Option<i64>), Error> {
    // Compiled on this device by rust/tools/device_build.sh, like the original
    // SCons build: the source commit is the identity and there is no package.
    if let Ok(commit) = fs::read(repository.join("rust/.device-built")) {
        use sha2::Digest;
        return Ok((format!("{:x}", sha2::Sha256::digest(commit)), None));
    }
    let (manifest, digest) = Manifest::read_with_digest(repository)?;
    let spinner = spinner.filter(|s| s.is_enabled());
    // Git HEAD, plus packaged metadata when present. Never execute the spinner
    // on failure.
    manifest.verify_identity(repository)?;
    let verify_all = || {
        manifest.verify_for_boot(
            repository,
            &[
                "rust/bin/openpilot-launch",
                "rust/bin/openpilot-runtime-install",
                "rust/bin/openpilot-manager",
                "rust/bin/openpilot-process-child",
                "rust/bin/openpilot-reboot",
                "rust/bin/openpilot-startup-recovery",
                "rust/bin/openpilot-ssikssik-recovery",
                "rust/bin/openpilot-ssikssik-web-watchdog",
                "rust/bin/openpilot-ssikssik-server",
                "rust/bin/openpilot-agnos",
                "rust/bin/openpilot-agnos-updater",
                "rust/bin/openpilot-text-window",
                "rust/bin/openpilot-usbgpu-model",
            ],
        )
    };
    if let Some(spinner) = spinner {
        // The spinner still has its own trust gate. Start reading the large
        // model files immediately, but join the full check before startup.
        thread::scope(|scope| -> Result<(), Error> {
            let start = Instant::now();
            let worker = thread::Builder::new().spawn_scoped(scope, move || {
                let result = verify_all();
                (result, start.elapsed())
            });
            let parallel = worker.is_ok();
            let trusted = spinner_files_verified(repository, &manifest);
            let precheck = start.elapsed();
            if trusted {
                spinner.update("Verifying runtime...");
            }
            let (result, full) = match worker {
                Ok(worker) => worker.join().map_err(|_| {
                    Error::Configuration("package verification worker panicked".into())
                })?,
                Err(_) => {
                    let serial = Instant::now();
                    (verify_all(), serial.elapsed())
                }
            };
            eprintln!(
                "runtime launcher: spinner_check_ms={} full_check_ms={} parallel={}",
                precheck.as_millis(),
                full.as_millis(),
                parallel
            );
            result
        })?;
    } else {
        verify_all()?;
    }
    let stamp = if repository.join(".git").try_exists()? {
        None
    } else {
        Some(clock::package_stamp(repository, &manifest)?)
    };
    Ok((digest, stamp))
}

/// Packaged code the boot spinner runs or loads (`dlopen`) before the full check.
const SPINNER_ARTIFACTS: [&str; 2] = [
    "rust/bin/openpilot-spinner",
    "rust/bin/lib/libopenpilot-raylib.so",
];

/// The spinner's own files, and every library the loader may pick from
/// `rust/bin/lib` (searched first), must already match the manifest.
fn spinner_files_verified(repository: &std::path::Path, manifest: &Manifest) -> bool {
    let mut paths: Vec<String> = SPINNER_ARTIFACTS.iter().map(|s| (*s).to_owned()).collect();
    let Ok(entries) = fs::read_dir(repository.join("rust/bin/lib")) else {
        return false;
    };
    for entry in entries {
        let Ok(entry) = entry else {
            return false;
        };
        let Ok(file_type) = entry.file_type() else {
            return false;
        };
        if file_type.is_dir() {
            return false;
        }
        let Ok(relative) = entry
            .path()
            .strip_prefix(repository)
            .map(std::path::Path::to_path_buf)
        else {
            return false;
        };
        let Some(relative_str) = relative.to_str() else {
            return false;
        };
        if !paths.iter().any(|existing| existing == relative_str) {
            paths.push(relative_str.to_owned());
        }
    }
    let refs: Vec<&str> = paths.iter().map(String::as_str).collect();
    manifest.verify_artifacts(repository, &refs).is_ok()
}

/// Normal-boot package check. It hashes every packaged file (about 2.4 GB), which
/// takes seconds on comma four, so show progress instead of the bare AGNOS logo.
fn verify_with_progress(
    paths: &Paths,
    spinner: &mut BootSpinner,
) -> Result<(String, Option<i64>), Error> {
    let identity = verify_package_with(&paths.repository, Some(spinner))?;
    spinner.update("Starting openpilot...");
    Ok(identity)
}

fn check_services(paths: &Paths) -> Result<(), Error> {
    let status = Command::new(paths.binary("openpilot-manager"))
        .args(["--check-services", "--root"])
        .arg(&paths.repository)
        .current_dir(&paths.repository)
        .status()?;
    if !status.success() {
        return Err(Error::Configuration(format!(
            "native service check failed: {status}"
        )));
    }
    Ok(())
}

fn ready(
    boot_clocks: BootClocksGuard,
    paths: &Paths,
    lock: &File,
    stopped: &Arc<AtomicBool>,
    signals: &mut signal_hook::iterator::Signals,
) -> Result<(), Error> {
    if stopped.load(Ordering::Relaxed) {
        return Ok(());
    }
    // Dropped on every early return, so an error screen never inherits it.
    let mut spinner = BootSpinner::new(paths);
    let started = Instant::now();
    let (package_digest, stamp) = verify_with_progress(paths, &mut spinner)?;
    let verified = Instant::now();
    clock::prepare(paths, stamp)?;
    if paths
        .repository
        .join("rust/runtime-manifest.json")
        .try_exists()?
        || paths.repository.join("rust/.device-built").try_exists()?
    {
        check_services(paths)?;
    }
    if env::var("CARROT_WEB_EXTERNAL").is_ok_and(|value| value == "1") {
        background(
            paths,
            "openpilot-ssikssik-web-watchdog",
            vec![paths.repository.clone().into_os_string()],
            "carrot_server.log",
        )?;
    }
    // model::prepare reuses the spinner for eGPU delivery progress, with its own
    // restart budget. Close it before the eGPU check and manager take the display.
    spinner.rearm();
    let model_started = Instant::now();
    let startup = model::prepare(paths, stopped, &mut spinner)?;
    let prepared = Instant::now();
    spinner.close();
    let closed = Instant::now();
    if stopped.load(Ordering::Relaxed) {
        return Ok(());
    }
    startup.check_readiness(paths, stopped)?;
    if stopped.load(Ordering::Relaxed) {
        return Ok(());
    }
    eprintln!(
        "runtime launcher: verify_ms={} services_ms={} model_ms={} prepare_ms={} spinner_close_ms={} readiness_ms={}",
        (verified - started).as_millis(),
        (model_started - verified).as_millis(),
        model_started.elapsed().as_millis(),
        (prepared - model_started).as_millis(),
        (closed - prepared).as_millis(),
        closed.elapsed().as_millis()
    );
    let capture = File::create(paths.temporary.join("launch_log"))?;
    let _ = Command::new("tmux")
        .args(["capture-pane", "-pq", "-S-1500"])
        .stdout(Stdio::from(capture))
        .status();
    // Restore saved clock modes and boot fan GPIO before post-boot background tasks and manager/hardwared start.
    drop(boot_clocks);
    model_update(paths)?;
    // Earlier rollback checkouts renamed aside at activation, now that this
    // package check has finished. Cancelled when the manager exits.
    let _backup_removal =
        overlay::defer_pruned_backup_removal(paths.data.join("safe_staging"), Arc::clone(stopped));
    let mut manager = manager_command(paths, &package_digest, startup)?;
    let capture = capture::Capture::start(
        &mut manager,
        &paths.temporary.join("carrot_startup_failure.log"),
    )?;
    let result = handoff::run_locked_with_signals(manager, lock, stopped, signals);
    capture.finish()?;
    let status = result?;
    if !status.success() && !stopped.load(Ordering::Relaxed) {
        return Err(Error::Configuration(format!(
            "native manager failed: {status}"
        )));
    }
    println!("native manager exited: {status}");
    Ok(())
}

fn manager_command(
    paths: &Paths,
    package_digest: &str,
    startup: model::Startup,
) -> Result<Command, Error> {
    let mut manager = if paths.system.join("AGNOS").is_file() {
        let mut command = Command::new("taskset");
        command
            .args(["-c", "0-3"])
            .arg(paths.binary("openpilot-manager"));
        command
    } else {
        Command::new(paths.binary("openpilot-manager"))
    };
    Manifest::bind_descendant(&mut manager, &paths.repository, package_digest)?;
    manager
        .env("CARROT_STARTUP_RECOVERY", "1")
        .arg("--root")
        .arg(&paths.repository)
        .current_dir(&paths.repository);
    startup.configure_manager(&mut manager);
    Ok(manager)
}

fn needs_device_build(repository: &std::path::Path) -> bool {
    if !repository
        .join("rust/tools/ssikssik_device_build.sh")
        .is_file()
    {
        return false;
    }
    if repository.join("rust/.device-build-pending").is_file() {
        return true;
    }
    if let Ok(built) = fs::read_to_string(repository.join("rust/.device-built")) {
        if let Ok(output) = Command::new("git")
            .args(["-C"])
            .arg(repository)
            .args(["rev-parse", "--verify", "HEAD"])
            .output()
        {
            if output.status.success() {
                let head = String::from_utf8_lossy(&output.stdout).trim().to_owned();
                if !head.is_empty() && built.trim() != head {
                    return true;
                }
            }
        }
    }
    false
}

fn run_device_build(paths: &Paths, stopped: &AtomicBool) -> Result<(), Error> {
    let script = paths.repository.join("rust/tools/ssikssik_device_build.sh");
    let mut command = Command::new("bash");
    command
        .arg(&script)
        .arg("--boot")
        .current_dir(&paths.repository);
    let status = Server(command.spawn()?).finish(stopped)?;
    if !status.success() && !stopped.load(Ordering::Relaxed) {
        return Err(Error::Configuration(format!(
            "on-device Rust build failed: {status}"
        )));
    }
    Ok(())
}

fn handoff_launcher(
    paths: &Paths,
    lock: &File,
    stopped: &AtomicBool,
    signals: &mut signal_hook::iterator::Signals,
) -> Result<(), Error> {
    let temporary = tempfile::NamedTempFile::new_in(&paths.temporary)?;
    serde_json::to_writer(temporary.as_file(), &paths)?;
    let mut command = Command::new(paths.binary("openpilot-launch"));
    command
        .arg("--paths")
        .arg(temporary.path())
        .env_remove("AGNOS_VERSION")
        .current_dir(&paths.repository);
    let status = handoff::run_locked_with_signals(command, lock, stopped, signals)?;
    if !status.success() && !stopped.load(Ordering::Relaxed) {
        eprintln!("runtime launcher: handed-off launcher exited with {status}");
        return Err(Error::Configuration(format!(
            "handed-off runtime launcher failed: {status}"
        )));
    }
    Ok(())
}

pub fn main() -> Result<(), Error> {
    let mut paths = Paths::default();
    let mut verification_only = false;
    let mut services_only = false;
    let mut boot_clocks_only = false;
    let mut arguments = env::args_os().skip(1);
    while let Some(argument) = arguments.next() {
        match argument.to_str() {
            Some("--check-services") => services_only = true,
            Some("--verify-package") => verification_only = true,
            Some("--boot-clocks") => boot_clocks_only = true,
            Some("--paths") => {
                let file = arguments
                    .next()
                    .ok_or_else(|| Error::Configuration("missing paths file".into()))?;
                paths = serde_json::from_reader(File::open(file)?)?;
            }
            Some("--root") => {
                paths.repository = arguments
                    .next()
                    .ok_or_else(|| Error::Configuration("missing repository".into()))?
                    .into()
            }
            Some("--help" | "-h") => {
                println!("usage: openpilot-launch [--root REPOSITORY] [--paths PATHS_JSON] [--verify-package | --check-services | --boot-clocks]");
                return Ok(());
            }
            _ => return Err(Error::Configuration("unexpected launcher argument".into())),
        }
    }
    if boot_clocks_only {
        if verification_only || services_only {
            return Err(Error::Configuration(
                "--boot-clocks cannot be combined with verification modes".into(),
            ));
        }
        return clocks::run_cli(&paths);
    }
    paths.repository = paths.repository.canonicalize()?;
    if services_only {
        if verification_only || paths.repository.join("rust/.device-built").try_exists()? {
            return Err(Error::Configuration("expected standalone package".into()));
        }
        verify_package(&paths.repository)?;
        paths.environment()?;
        return check_services(&paths);
    }
    if verification_only {
        return verify_package(&paths.repository);
    }
    paths.environment()?;
    fs::create_dir_all(&paths.temporary)?;
    let stopped = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&stopped))?;
    }
    let mut signals = signal_hook::iterator::Signals::new([
        signal_hook::consts::SIGINT,
        signal_hook::consts::SIGTERM,
    ])?;
    let Some(lock) = acquire(&paths, &stopped)? else {
        if !stopped.load(Ordering::Relaxed) {
            recovery(&paths);
            wait(&stopped);
        }
        return Ok(());
    };
    system::check_platform(&paths)?;
    let staging = paths.data.join("safe_staging");
    let pending_update = overlay::has_pending_update(&paths.repository, &staging);
    let update_clocks = pending_update.then(|| BootClocksGuard::start(&paths));
    let update_spinner =
        pending_update.then(|| BootSpinner::start(&paths, "Applying update..."));
    let spinner_pid = update_spinner.as_ref().and_then(BootSpinner::pid);
    let activation = overlay::activate_with_spinner(&paths.repository, &staging, spinner_pid);
    drop(update_spinner);
    drop(update_clocks);
    let activated = match activation {
        Ok(outcome) => outcome == overlay::Outcome::Activated,
        Err(error) => {
            eprintln!("runtime launcher: update activation failed: {error}");
            recovery(&paths);
            lock.unlock()?;
            error_screen(
                &paths,
                &format!("Update activation failed.\n\n{error}\n\nRecovery: port 6999"),
                &stopped,
            );
            wait(&stopped);
            return Ok(());
        }
    };
    if activated {
        if needs_device_build(&paths.repository) && !stopped.load(Ordering::Relaxed) {
            if let Err(error) = run_device_build(&paths, &stopped) {
                recovery(&paths);
                lock.unlock()?;
                error_screen(
                    &paths,
                    &format!("On-device build failed.\n\n{error}\n\nRecovery: port 6999"),
                    &stopped,
                );
                wait(&stopped);
                return Ok(());
            }
        }
        handoff_launcher(&paths, &lock, &stopped, &mut signals)?;
        return Ok(());
    }
    if needs_device_build(&paths.repository) && !stopped.load(Ordering::Relaxed) {
        if let Err(error) = run_device_build(&paths, &stopped) {
            recovery(&paths);
            lock.unlock()?;
            error_screen(
                &paths,
                &format!("On-device build failed.\n\n{error}\n\nRecovery: port 6999"),
                &stopped,
            );
            wait(&stopped);
            return Ok(());
        }
        handoff_launcher(&paths, &lock, &stopped, &mut signals)?;
        return Ok(());
    }
    // Overlap fan and CPU setup with recovery server discovery on normal boot.
    let boot_clocks = (!stopped.load(Ordering::Relaxed)).then(|| BootClocksGuard::start(&paths));
    recovery(&paths);
    let result = match boot_clocks {
        Some(guard) => ready(guard, &paths, &lock, &stopped, &mut signals),
        None => Ok(()),
    };
    lock.unlock()?;
    if let Err(error) = result {
        error_screen(
            &paths,
            &format!("Native startup failed.\n\n{error}\n\nRecovery: port 6999"),
            &stopped,
        );
    }
    wait(&stopped);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn init_git_repo(dir: &std::path::Path) -> String {
        for args in [
            &["init", "--quiet"][..],
            &["config", "user.name", "Test"][..],
            &["config", "user.email", "test@example.com"][..],
            &["config", "commit.gpgsign", "false"][..],
        ] {
            assert!(Command::new("git").arg("-C").arg(dir).args(args).status().unwrap().success());
        }
        fs::write(dir.join("README.md"), "v1\n").unwrap();
        assert!(Command::new("git").arg("-C").arg(dir).args(["add", "README.md"]).status().unwrap().success());
        assert!(Command::new("git").arg("-C").arg(dir).args(["commit", "--quiet", "-m", "v1"]).status().unwrap().success());
        let out = Command::new("git").arg("-C").arg(dir).args(["rev-parse", "HEAD"]).output().unwrap();
        String::from_utf8_lossy(&out.stdout).trim().to_owned()
    }

    #[test]
    fn package_check_shows_progress_only_until_its_result() {
        use crate::package::Artifact;
        use sha2::Digest;
        use std::os::unix::fs::PermissionsExt;

        let dir = tempfile::tempdir().unwrap();
        // A space checks that the fake spinner quotes its paths.
        let repo = dir.path().join("boot repo");
        fs::create_dir_all(repo.join("rust/bin/lib")).unwrap();
        let spinner_bin = repo.join("rust/bin/openpilot-spinner");
        let log = repo.join("rust/bin/openpilot-spinner.log");
        fs::write(
            &spinner_bin,
            "#!/usr/bin/env bash\nwhile IFS= read -r line; do printf '%s\\n' \"$line\" >> \"$0.log\"; done\n",
        )
        .unwrap();
        fs::set_permissions(&spinner_bin, fs::Permissions::from_mode(0o755)).unwrap();
        fs::write(repo.join("rust/bin/lib/libopenpilot-raylib.so"), "raylib").unwrap();
        let paths = Paths {
            repository: repo.clone(),
            ..Paths::default()
        };
        // Explicitly enabled, independent of SSIKSSIK_NO_BOOT_SPINNER.
        let spinner = || {
            BootSpinner::with_binary(
                paths.binary("openpilot-spinner"),
                repo.clone(),
                true,
                Duration::from_secs(2),
            )
        };
        let shown = |expected: usize| {
            let deadline = Instant::now() + Duration::from_secs(2);
            loop {
                let lines: Vec<String> = fs::read_to_string(&log)
                    .unwrap_or_default()
                    .lines()
                    .map(str::to_owned)
                    .collect();
                if lines.len() >= expected || Instant::now() >= deadline {
                    return lines;
                }
                thread::sleep(Duration::from_millis(10));
            }
        };
        // Dropping it, as an early return does, must reap the child (no zombie).
        let close = |spinner: BootSpinner| {
            let pid = spinner
                .pid()
                .and_then(|pid| i32::try_from(pid).ok())
                .and_then(rustix::process::Pid::from_raw);
            drop(spinner);
            if let Some(pid) = pid {
                assert_eq!(
                    rustix::process::test_kill_process(pid),
                    Err(rustix::io::Errno::SRCH)
                );
            }
        };
        let manifest = |spinner_sha: String| {
            let artifact = |path: &str, sha256: String, executable: bool| Artifact {
                path: path.into(),
                sha256,
                executable,
            };
            let raylib = format!("{:x}", sha2::Sha256::digest(b"raylib"));
            let manifest = Manifest {
                schema: 1,
                source_commit: "a".repeat(40),
                agnos_version: "20.8".into(),
                files: vec![
                    artifact(SPINNER_ARTIFACTS[0], spinner_sha, true),
                    artifact(SPINNER_ARTIFACTS[1], raylib, false),
                ],
            };
            let manifest = serde_json::to_vec(&manifest).unwrap();
            fs::write(repo.join("rust/runtime-manifest.json"), manifest).unwrap();
        };
        // Identity matches; the full check then fails on the missing required binaries.
        fs::write(
            repo.join("build.json"),
            format!(r#"{{"openpilot": {{"git_commit": "{}"}}}}"#, "a".repeat(40)),
        )
        .unwrap();

        // No manifest: nothing proves the spinner, so it stays hidden.
        let mut hidden = spinner();
        assert!(verify_with_progress(&paths, &mut hidden).is_err());
        assert!(hidden.pid().is_none());
        close(hidden);
        assert!(!log.exists());

        // The spinner differs from its manifest entry: still hidden.
        manifest("0".repeat(64));
        let mut hidden = spinner();
        assert!(verify_with_progress(&paths, &mut hidden).is_err());
        assert!(hidden.pid().is_none());
        close(hidden);
        assert!(!log.exists());

        let spinner_sha = sha2::Sha256::digest(fs::read(&spinner_bin).unwrap());
        manifest(format!("{spinner_sha:x}"));
        // A library absent from the manifest could be loaded first: still hidden.
        let stray = repo.join("rust/bin/lib/libgbm.so");
        fs::write(&stray, "stray").unwrap();
        let mut hidden = spinner();
        assert!(verify_with_progress(&paths, &mut hidden).is_err());
        assert!(hidden.pid().is_none());
        close(hidden);
        assert!(!log.exists());
        fs::remove_file(&stray).unwrap();

        // A manifest-listed library in rust/bin/lib with tampered bytes must also keep the spinner hidden.
        let extra_lib = repo.join("rust/bin/lib/libextra.so");
        fs::write(&extra_lib, "original").unwrap();
        let extra_manifest = Manifest {
            schema: 1,
            source_commit: "a".repeat(40),
            agnos_version: "20.8".into(),
            files: vec![
                Artifact {
                    path: SPINNER_ARTIFACTS[0].into(),
                    sha256: format!("{spinner_sha:x}"),
                    executable: true,
                },
                Artifact {
                    path: SPINNER_ARTIFACTS[1].into(),
                    sha256: format!("{:x}", sha2::Sha256::digest(b"raylib")),
                    executable: false,
                },
                Artifact {
                    path: "rust/bin/lib/libextra.so".into(),
                    sha256: format!("{:x}", sha2::Sha256::digest(b"original")),
                    executable: false,
                },
            ],
        };
        fs::write(
            repo.join("rust/runtime-manifest.json"),
            serde_json::to_vec(&extra_manifest).unwrap(),
        )
        .unwrap();
        fs::write(&extra_lib, "tampered").unwrap();
        let mut hidden = spinner();
        assert!(verify_with_progress(&paths, &mut hidden).is_err());
        assert!(hidden.pid().is_none());
        close(hidden);
        assert!(!log.exists());
        fs::remove_file(&extra_lib).unwrap();
        manifest(format!("{spinner_sha:x}"));

        // A matching spinner shows progress, but a failed check never claims startup.
        let mut failed = spinner();
        assert!(verify_with_progress(&paths, &mut failed).is_err());
        assert_eq!(shown(1), ["Verifying runtime..."]);
        close(failed);
        let written = fs::read_to_string(&log).unwrap();
        assert_eq!(
            written.lines().collect::<Vec<_>>(),
            ["Verifying runtime..."]
        );

        // A Git checkout must pass both HEAD and version header validation
        // before showing even a correctly hashed spinner.
        fs::remove_file(&log).unwrap();
        fs::remove_file(repo.join("build.json")).unwrap();
        let head = init_git_repo(&repo);
        let mut hidden = spinner();
        let err = verify_with_progress(&paths, &mut hidden).unwrap_err();
        assert!(err.to_string().contains("differs from Git HEAD"));
        assert!(hidden.pid().is_none());
        close(hidden);
        let mut matched = Manifest::read(&repo).unwrap();
        matched.source_commit = head;
        fs::write(
            repo.join("rust/runtime-manifest.json"),
            serde_json::to_vec(&matched).unwrap(),
        )
        .unwrap();
        // Missing version header still fails the identity check.
        let mut hidden = spinner();
        assert!(verify_with_progress(&paths, &mut hidden).is_err());
        assert!(hidden.pid().is_none());
        close(hidden);
        assert!(!log.exists());
        fs::create_dir_all(repo.join("openpilot/common")).unwrap();
        fs::write(
            repo.join("openpilot/common/version.h"),
            r#"#define VERSION "test""#,
        )
        .unwrap();
        fs::write(repo.join("RELEASES.md"), "test").unwrap();
        let mut failed = spinner();
        let err = verify_with_progress(&paths, &mut failed).unwrap_err();
        assert!(err.to_string().contains("required executable absent"));
        assert_eq!(shown(1), ["Verifying runtime..."]);
        close(failed);

        // A device build has nothing to hash: no back-to-back lines, just "Starting".
        fs::remove_file(&log).unwrap();
        fs::remove_file(repo.join("rust/runtime-manifest.json")).unwrap();
        fs::write(repo.join("rust/.device-built"), "abc\n").unwrap();
        let mut started = spinner();
        let (digest, stamp) = verify_with_progress(&paths, &mut started).unwrap();
        assert_eq!(digest, format!("{:x}", sha2::Sha256::digest(b"abc\n")));
        assert_eq!(stamp, None);
        assert_eq!(shown(1), ["Starting openpilot..."]);
        close(started);
        let written = fs::read_to_string(&log).unwrap();
        assert_eq!(
            written.lines().collect::<Vec<_>>(),
            ["Starting openpilot..."]
        );
    }

    #[test]
    fn needs_device_build_respects_script_pending_marker_and_head_stamp() {
        let dir = tempfile::tempdir().unwrap();
        let repo = dir.path();
        let sha1 = init_git_repo(repo);
        fs::create_dir_all(repo.join("rust/tools")).unwrap();

        // Without ssikssik_device_build.sh, never triggers even if marker exists.
        fs::write(repo.join("rust/.device-build-pending"), format!("{sha1}\n")).unwrap();
        assert!(!needs_device_build(repo));

        // With script + pending marker -> triggers.
        fs::write(repo.join("rust/tools/ssikssik_device_build.sh"), "#!/usr/bin/env bash\n").unwrap();
        assert!(needs_device_build(repo));
        fs::remove_file(repo.join("rust/.device-build-pending")).unwrap();

        // Packaged checkout (no .device-built, no .device-build-pending) -> does not trigger.
        assert!(!needs_device_build(repo));

        // Device-built checkout matching HEAD -> does not trigger.
        fs::write(repo.join("rust/.device-built"), format!("{sha1}\n")).unwrap();
        assert!(!needs_device_build(repo));

        // Advancing HEAD while .device-built still records sha1 -> triggers incremental rebuild.
        fs::write(repo.join("README.md"), "v2\n").unwrap();
        assert!(Command::new("git").arg("-C").arg(repo).args(["commit", "--quiet", "-am", "v2"]).status().unwrap().success());
        assert!(needs_device_build(repo));
    }

    #[test]
    fn manager_command_uses_little_cores_on_agnos_and_enables_startup_recovery() {
        use std::{collections::BTreeMap, ffi::OsStr};

        let dir = tempfile::tempdir().unwrap();
        let repo = dir.path().join("repo");
        let system = dir.path().join("sysroot");
        fs::create_dir_all(&repo).unwrap();
        fs::create_dir_all(&system).unwrap();
        let paths = Paths {
            repository: repo.clone(),
            system: system.clone(),
            ..Paths::default()
        };
        let digest = "a".repeat(64);
        let binary = paths.binary("openpilot-manager");

        // Non-AGNOS: invoke openpilot-manager directly, still enabling CARROT_STARTUP_RECOVERY=1.
        let non_agnos = manager_command(&paths, &digest, model::Startup::Foreground).unwrap();
        assert_eq!(non_agnos.get_program(), binary.as_os_str());
        assert_eq!(
            non_agnos.get_args().collect::<Vec<_>>(),
            vec![OsStr::new("--root"), repo.as_os_str()]
        );
        assert_eq!(non_agnos.get_current_dir(), Some(repo.as_path()));
        let envs: BTreeMap<&OsStr, Option<&OsStr>> = non_agnos.get_envs().collect();
        assert_eq!(
            envs.get(OsStr::new("CARROT_STARTUP_RECOVERY")),
            Some(&Some(OsStr::new("1")))
        );
        assert_eq!(
            envs.get(OsStr::new("CARROT_BIG_MODEL_STARTUP_FAILED")),
            Some(&None)
        );
        assert_eq!(
            envs.get(OsStr::new("CARROT_RUNTIME_MANIFEST_SHA256")),
            Some(&Some(OsStr::new(digest.as_str())))
        );
        assert_eq!(
            envs.get(OsStr::new("CARROT_RUNTIME_ROOT")),
            Some(&Some(repo.as_os_str()))
        );

        // AGNOS: pin manager to little CPUs 0-3 via taskset and keep CARROT_STARTUP_RECOVERY=1.
        fs::write(system.join("AGNOS"), "").unwrap();
        let agnos = manager_command(&paths, &digest, model::Startup::Failed).unwrap();
        assert_eq!(agnos.get_program(), OsStr::new("taskset"));
        assert_eq!(
            agnos.get_args().collect::<Vec<_>>(),
            vec![
                OsStr::new("-c"),
                OsStr::new("0-3"),
                binary.as_os_str(),
                OsStr::new("--root"),
                repo.as_os_str(),
            ]
        );
        assert_eq!(agnos.get_current_dir(), Some(repo.as_path()));
        let envs: BTreeMap<&OsStr, Option<&OsStr>> = agnos.get_envs().collect();
        assert_eq!(
            envs.get(OsStr::new("CARROT_STARTUP_RECOVERY")),
            Some(&Some(OsStr::new("1")))
        );
        assert_eq!(
            envs.get(OsStr::new("CARROT_BIG_MODEL_STARTUP_FAILED")),
            Some(&Some(OsStr::new("1")))
        );
    }
}
