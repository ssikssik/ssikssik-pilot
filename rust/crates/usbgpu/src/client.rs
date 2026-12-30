use crate::{
    worker::{Info, Input, Metadata},
    Error,
};
mod frame;
mod protocol;
use protocol::receive;
use rustix::process::{kill_process, Pid, Signal};
use std::{
    io::Write,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{atomic::AtomicBool, Arc},
    thread,
    time::{Duration, Instant},
};

pub struct Frame<'a> {
    pub main: &'a [u8],
    pub extra: &'a [u8],
    pub transforms: [[f32; 9]; 2],
    pub inputs: &'a [f32],
}
enum ProgressFile {
    Temp(tempfile::NamedTempFile),
    Sidecar(PathBuf),
}
impl ProgressFile {
    fn path(&self) -> &Path {
        match self {
            Self::Temp(file) => file.path(),
            Self::Sidecar(path) => path,
        }
    }
}
impl Drop for ProgressFile {
    fn drop(&mut self) {
        if let Self::Sidecar(path) = self {
            let _ = std::fs::remove_file(path);
        }
    }
}

fn python_progress_path(shared: &Path) -> PathBuf {
    let mut path = shared.as_os_str().to_os_string();
    path.push(".progress");
    PathBuf::from(path)
}

pub struct Client {
    child: Option<Child>,
    shared: tempfile::NamedTempFile,
    progress: Option<ProgressFile>,
    pub info: Info,
    // Transforms, controls and optional navigation up to the first camera plane.
    input_prefix: Vec<u8>,
    output: Vec<u8>,
    values: Vec<f32>,
    first: bool,
    last_good: Option<Instant>,
    held: bool,
    /// C3X N16: boottime end-of-frame time of the next live camera frame.
    live_frame: Option<f64>,
    late: bool,
    last_late: Option<Instant>,
    failed: bool,
    cancelled: Arc<AtomicBool>,
    /// carrot's own precompiled_worker.py (pinned tinygrad USB+AMD runtime)
    /// instead of the Rust native worker: only 'r' commands, '0' means the
    /// worker held the previous output for this cycle, and 'z' returns 'Z\n'.
    python: bool,
}

// Keep a retiring worker visible until wait() releases the old USB owner.
static RETIRING: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

pub(crate) const FIRST_RUN_TIMEOUT: Duration = Duration::from_secs(20);

fn native_worker_forced() -> bool {
    std::env::var_os("USBGPU_NATIVE_WORKER").is_some_and(|value| value == "1")
}

/// Explicit opt-in switch to run the cached Python tinygrad worker even when a
/// native Rust runtime package is staged for the model.
pub(crate) fn python_worker_override() -> bool {
    std::env::var_os("USBGPU_PYTHON_WORKER").is_some_and(|value| value == "1")
}

pub const PYTHON_WORKER_UNAVAILABLE: &str = "precompiled Python eGPU worker unavailable";

// current_exe() resolves the installer's rust/bin symlink. Only unwrap the
// installer layout, never search the model cache, cwd or unrelated ancestors.
fn worker_repository(worker: &Path) -> Option<&Path> {
    let package = worker.parent()?.parent()?.parent()?;
    if package
        .file_name()
        .is_some_and(|name| name.as_encoded_bytes().starts_with(b"gen-"))
        && package.parent()?.ends_with("rust/.runtime-packages")
        && worker.parent()?.ends_with("rust/bin")
    {
        return package.ancestors().nth(3);
    }
    Some(package)
}

fn python_worker_script(worker: &Path, model: &Path) -> Option<(PathBuf, PathBuf)> {
    python_worker_script_with_override(worker, model, python_worker_override())
}

fn python_worker_script_with_override(
    worker: &Path,
    model: &Path,
    allow_native_override: bool,
) -> Option<(PathBuf, PathBuf)> {
    let directory = model.parent()?;
    let installed: serde_json::Value =
        serde_json::from_slice(&std::fs::read(directory.join("installed.json")).ok()?).ok()?;
    // Old caches can still contain tinygrad even after the native upgrade;
    // keep native Rust selection unless USBGPU_PYTHON_WORKER=1 is explicit.
    if !allow_native_override
        && installed["pickle"]["sha256"]
            .as_str()
            .is_some_and(crate::model_delivery::assets::native_model)
    {
        return None;
    }
    let runtime = installed["runtime_directory"].as_str()?;
    if !directory.join(runtime).is_dir() {
        return None;
    }
    let repository = worker_repository(worker)?.to_path_buf();
    let script = repository.join("openpilot/selfdrive/modeld/precompiled_worker.py");
    script.is_file().then_some((script, repository))
}

#[must_use]
pub fn python_worker_available(worker: &Path, model: &Path) -> bool {
    python_worker_script(worker, model).is_some()
}

pub(crate) fn resolved_worker_path(
    worker: &Path,
    model: &Path,
    force_python: bool,
) -> Result<(PathBuf, &'static str), Error> {
    if force_python {
        let (script, _) = python_worker_script(worker, model)
            .ok_or(Error::Contract(PYTHON_WORKER_UNAVAILABLE))?;
        return Ok((script, "python-precompiled"));
    }
    Ok((worker.to_path_buf(), "native-usbgpu"))
}

#[cfg(test)]
fn python_worker(worker: &Path, model: &Path) -> Option<(PathBuf, PathBuf)> {
    if native_worker_forced() {
        return None;
    }
    python_worker_script(worker, model)
}

fn build_python_command(script: PathBuf, repository: PathBuf) -> Command {
    // Loaded in the background while driving (carrot loads it before
    // modeld runs): on the 3.5 GiB comma four the kernel must kill this
    // worker first, never a driving process, if memory runs out.
    // The launcher may run without a shell-activated AGNOS virtualenv.
    let venv = "/usr/local/venv/bin/python";
    let python = if Path::new("/AGNOS").exists() && Path::new(venv).is_file() {
        venv
    } else {
        "python3"
    };
    let mut command = Command::new("sh");
    command.args([
        "-c",
        "echo 1000 > /proc/self/oom_score_adj 2>/dev/null; exec \"$0\" \"$@\"",
        python,
    ]);
    let mut path = std::ffi::OsString::from(repository.join("pydeps"));
    path.push(":");
    path.push(&repository);
    if let Some(existing) = std::env::var_os("PYTHONPATH").filter(|v| !v.is_empty()) {
        path.push(":");
        path.push(existing);
    }
    command
        .arg(script)
        .env("PYTHONPATH", path)
        .current_dir(&repository);
    command
}

fn worker_command_with_fallback(
    worker: &Path,
    model: &Path,
    force_python: bool,
    native_forced: bool,
) -> Result<(Command, bool), Error> {
    if force_python {
        let (script, repository) = python_worker_script(worker, model)
            .ok_or(Error::Contract(PYTHON_WORKER_UNAVAILABLE))?;
        return Ok((build_python_command(script, repository), true));
    }
    if !native_forced {
        if let Some((script, repository)) = python_worker_script(worker, model) {
            return Ok((build_python_command(script, repository), true));
        }
    }
    Ok((Command::new(worker), false))
}

pub const LOAD_TIMEOUT: Duration = Duration::from_secs(110);
// Recurrent buffers are cleared once, while the internal model is still live.
// Keep this budget separate from load, probe and live-frame deadlines.
const RESET_TIMEOUT: Duration = Duration::from_secs(5);

pub struct Launch<'a> {
    pub worker: &'a Path,
    pub model: &'a Path,
    pub camera: [u32; 2],
    pub timeout: Duration,
    pub cancelled: Arc<AtomicBool>,
}

fn validate(info: &Info, camera: [u32; 2]) -> Result<(), Error> {
    let mut inputs = info
        .layout
        .iter()
        .filter(|(name, _)| {
            matches!(
                name.as_str(),
                "desire" | "traffic_convention" | "action_t" | "navigation" | "nav_map"
            )
        })
        .collect::<Vec<_>>();
    inputs.sort_by_key(|(_, view)| view.offset);
    let metadata = Metadata {
        model_sha256: String::new(),
        checkpoint: info.checkpoint.clone(),
        output_count: info.output_count,
        output_slices: info.output_slices.clone(),
        inputs: inputs
            .into_iter()
            .map(|(name, view)| Input {
                name: name.clone(),
                shape: view.shape.clone(),
            })
            .collect(),
    };
    let [width, height] = camera;
    let plane_bytes = usize::try_from(
        width.next_multiple_of(128)
            * (height.next_multiple_of(32) + (height / 2).next_multiple_of(16)),
    )
    .map_err(|_| Error::Contract("worker camera size overflow"))?;
    let expected = if info.frame_size == plane_bytes {
        Info::new(metadata, camera)?
    } else {
        Info::local(metadata, camera)?
    };
    if &expected != info {
        return Err(Error::Contract("worker ready layout mismatch"));
    }
    Ok(())
}

impl Client {
    pub fn load(worker: &Path, model: &Path, camera: [u32; 2]) -> Result<Self, Error> {
        Self::launch(Launch {
            worker,
            model,
            camera,
            timeout: LOAD_TIMEOUT,
            cancelled: Arc::new(AtomicBool::new(false)),
        })
    }
    pub fn launch(launch: Launch<'_>) -> Result<Self, Error> {
        let (command, python) = worker_command_with_fallback(
            launch.worker,
            launch.model,
            false,
            native_worker_forced(),
        )?;
        Self::from_command(command, launch, python, false)
    }
    pub fn launch_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        let (mut command, python) = worker_command_with_fallback(
            launch.worker,
            launch.model,
            binding.is_python_fallback(),
            true,
        )?;
        if !binding.is_python_fallback() {
            command
                .env("USBGPU_ASSETS_ROOT", binding.root())
                .env("USBGPU_ASSETS_MANIFEST_SHA256", binding.manifest_sha256());
        }
        Self::from_command(command, launch, python, false)
    }
    /// Background recovery must never allocate or probe the internal QCOM GPU.
    pub fn launch_recovery_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        let (mut command, python) = worker_command_with_fallback(
            launch.worker,
            launch.model,
            binding.is_python_fallback(),
            true,
        )?;
        if !binding.is_python_fallback() {
            command
                .env("USBGPU_ASSETS_ROOT", binding.root())
                .env("USBGPU_ASSETS_MANIFEST_SHA256", binding.manifest_sha256());
        }
        command.env("USBGPU_AMD_ONLY", "1");
        // carrot's worker takes '--recovery' after the positional arguments:
        // AMD-only warp and the 'z' reset used after the probe.
        Self::from_command(command, launch, python, python)
    }
    pub fn reset(&mut self) -> Result<(), Error> {
        if self.failed {
            return Err(Error::Contract("model worker stopped after failure"));
        }
        let result = (|| {
            self.child
                .as_mut()
                .ok_or(Error::Contract("worker already stopped"))?
                .stdin
                .as_mut()
                .ok_or(Error::Contract("missing worker input"))?
                .write_all(b"z")?;
            let stdout = self
                .child
                .as_mut()
                .ok_or(Error::Contract("worker already stopped"))?
                .stdout
                .as_mut()
                .ok_or(Error::Contract("missing worker output"))?;
            let expected: &[u8] = if self.python { b"Z\n" } else { b"1\n" };
            if receive(stdout, RESET_TIMEOUT, &self.cancelled)? != expected {
                return Err(Error::Contract("invalid worker reset response"));
            }
            self.last_good = None;
            self.held = false;
            self.late = false;
            self.live_frame = None;
            self.input_prefix.fill(0);
            self.output.fill(0);
            self.values.fill(0.0);
            Ok(())
        })();
        let result = result.map_err(|error| self.capture_failure(error));
        if let Err(error) = &result {
            if let Some(progress) = error.worker_snapshot() {
                eprintln!(
                    "eGPU probe reset failed stage={} age_ms={}",
                    progress["stage"], progress["stage_age_ms"]
                );
            }
            self.abort();
        }
        result
    }
    pub fn load_command(command: Command, model: &Path, camera: [u32; 2]) -> Result<Self, Error> {
        Self::from_command(
            command,
            Launch {
                worker: Path::new(""),
                model,
                camera,
                timeout: LOAD_TIMEOUT,
                cancelled: Arc::new(AtomicBool::new(false)),
            },
            false,
            false,
        )
    }
    fn from_command(
        mut command: Command,
        launch: Launch<'_>,
        python: bool,
        recovery: bool,
    ) -> Result<Self, Error> {
        let Launch {
            model,
            camera,
            timeout,
            cancelled,
            ..
        } = launch;
        if RETIRING.load(std::sync::atomic::Ordering::Acquire) != 0 {
            return Err(Error::Contract("previous eGPU worker is still exiting"));
        }
        let shared = tempfile::NamedTempFile::new()?;
        let progress = if python {
            command.env_remove("USBGPU_PROGRESS_PATH");
            Some(ProgressFile::Sidecar(python_progress_path(shared.path())))
        } else {
            let file = tempfile::NamedTempFile::new().ok();
            if let Some(file) = &file {
                command.env("USBGPU_PROGRESS_PATH", file.path());
            } else {
                command.env_remove("USBGPU_PROGRESS_PATH");
            }
            file.map(ProgressFile::Temp)
        };
        command
            .arg(model)
            .arg(shared.path())
            .args(camera.map(|dimension| dimension.to_string()));
        if recovery {
            command.arg("--recovery");
        }
        let child = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()?;
        let placeholder = Info {
            size: 0,
            input_bytes: 0,
            output_count: 0,
            layout: Default::default(),
            input_shapes: Default::default(),
            output_slices: Default::default(),
            checkpoint: String::new(),
            frame_size: 0,
        };
        let mut client = Self {
            child: Some(child),
            shared,
            progress,
            info: placeholder,
            input_prefix: Vec::new(),
            output: Vec::new(),
            values: Vec::new(),
            first: true,
            last_good: None,
            held: false,
            live_frame: None,
            late: false,
            last_late: None,
            // A failed or timed-out handshake also needs fast cleanup.
            failed: true,
            cancelled,
            python,
        };
        if python {
            eprintln!("eGPU worker: carrot precompiled_worker.py (pinned tinygrad runtime)");
        }
        let stdout = client
            .child
            .as_mut()
            .ok_or(Error::Contract("worker already stopped"))?
            .stdout
            .as_mut()
            .ok_or(Error::Contract("missing worker output"))?;
        let response = receive(stdout, timeout.min(LOAD_TIMEOUT), &client.cancelled)
            .map_err(|error| client.capture_failure(error))?;
        let info: Info = serde_json::from_slice(&response)?;
        validate(&info, camera)?;
        if client.shared.as_file().metadata()?.len() != info.size as u64 {
            return Err(Error::Contract("worker shared file length mismatch"));
        }
        client.input_prefix = vec![0; info.layout["img"].offset];
        client.output = vec![0; info.output_count * 4];
        client.values = vec![0.0; info.output_count];
        client.info = info;
        client.failed = false;
        Ok(client)
    }
    pub fn run(&mut self, frame: Frame<'_>) -> Result<&[f32], Error> {
        self.run_with_prepare(frame, false)?
            .ok_or(Error::Contract("model worker omitted inference output"))
    }
    pub fn run_with_prepare(
        &mut self,
        frame: Frame<'_>,
        prepare_only: bool,
    ) -> Result<Option<&[f32]>, Error> {
        if self.failed {
            return Err(Error::Contract("model worker stopped after failure"));
        }
        match self.run_inner(frame, prepare_only) {
            Ok(true) => Ok(Some(&self.values)),
            Ok(false) => Ok(None),
            Err(error) => {
                let error = self.capture_failure(error);
                self.abort();
                Err(error)
            }
        }
    }
    /// The worker restored its history, so the frame's desire must be replayed.
    /// A late output has already advanced that history and is not replayed.
    pub fn held_output(&self) -> bool {
        self.held && !self.late
    }
    /// Discard the next output if it finishes too late for this camera frame.
    pub fn set_live_frame(&mut self, end_of_frame: f64) {
        self.live_frame = Some(end_of_frame);
    }
    pub fn alive(&mut self) -> bool {
        self.child
            .as_mut()
            .is_some_and(|child| matches!(child.try_wait(), Ok(None)))
    }
    /// Native inference runs on the child's main thread. Only use this ID while
    /// the client owns the unreaped worker, before any further wait or stop.
    pub fn native_worker_pid(&mut self) -> Result<Option<Pid>, Error> {
        if self.python {
            return Ok(None);
        }
        let child = self
            .child
            .as_mut()
            .ok_or(Error::Contract("worker already stopped"))?;
        if child.try_wait()?.is_some() {
            return Err(Error::Contract("eGPU worker exited before probe"));
        }
        Ok(Some(Pid::from_child(child)))
    }
    pub fn raw_output(&self) -> &[u8] {
        &self.output
    }
    fn capture_failure(&self, error: Error) -> Error {
        if matches!(error, Error::Cancelled) {
            return error;
        }
        Error::Worker {
            source: Box::new(error),
            progress: crate::worker_progress::snapshot(
                self.progress
                    .as_ref()
                    .map_or(Path::new(""), |file| file.path()),
                self.child.as_ref().map_or(0, Child::id),
                Path::new("/proc"),
            ),
        }
    }
    pub fn abort(&mut self) {
        self.failed = true;
        self.stop();
    }
    fn stop(&mut self) {
        let Some(mut child) = self.child.take() else {
            return;
        };
        if matches!(child.try_wait(), Ok(Some(_))) {
            return;
        }
        let wait = if self.failed {
            // A failed inference must not hold up the internal model while
            // the driver tears down a dead USB context.
            let _ = child.kill();
            Duration::from_millis(100)
        } else {
            if self.python {
                if let Some(pid) = i32::try_from(child.id()).ok().and_then(Pid::from_raw) {
                    let _ = kill_process(pid, Signal::TERM);
                }
            } else {
                // EOF lets worker::serve return and Asic::drop finish the GPU
                // before the next worker opens it. SIGTERM skips Rust destructors.
                drop(child.stdin.take());
            }
            Duration::from_secs(2)
        };
        let started = Instant::now();
        while started.elapsed() < wait {
            if matches!(child.try_wait(), Ok(Some(_))) {
                return;
            }
            thread::sleep(Duration::from_millis(5));
        }
        let _ = child.kill();
        RETIRING.fetch_add(1, std::sync::atomic::Ordering::AcqRel);
        if let Err(error) = thread::Builder::new()
            .name("egpu-reap".into())
            .spawn(move || {
                let _ = child.wait();
                RETIRING.fetch_sub(1, std::sync::atomic::Ordering::Release);
            })
        {
            eprintln!("eGPU worker reaper unavailable: {error}");
        }
    }
}
impl Drop for Client {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod worker_choice_tests {
    use super::python_worker;
    use std::fs;

    #[test]
    fn carrot_precompiled_installs_use_carrots_worker() {
        let root = tempfile::tempdir().unwrap();
        let repository = root.path().join("openpilot");
        let worker = repository.join("rust/bin/openpilot-usbgpu-worker");
        let script = repository.join("openpilot/selfdrive/modeld/precompiled_worker.py");
        fs::create_dir_all(worker.parent().unwrap()).unwrap();
        fs::create_dir_all(script.parent().unwrap()).unwrap();
        fs::write(&script, "").unwrap();
        let installed = root.path().join("models/precompiled/abc");
        fs::create_dir_all(installed.join("runtime-0123456789abcdef")).unwrap();
        fs::write(
            installed.join("installed.json"),
            r#"{"runtime_directory":"runtime-0123456789abcdef"}"#,
        )
        .unwrap();
        let model = installed.join("model.pkl");
        let (chosen, repo) = python_worker(&worker, &model).expect("carrot worker");
        assert_eq!(chosen, script);
        assert_eq!(repo, repository);
        // Without the extracted runtime (or for a native/local artifact) the
        // Rust worker stays in use.
        fs::remove_dir(installed.join("runtime-0123456789abcdef")).unwrap();
        assert!(python_worker(&worker, &model).is_none());
    }

    #[test]
    fn validated_binding_selects_worker_independent_of_serialization() {
        use super::worker_command_with_fallback;
        let root = tempfile::tempdir().unwrap();
        let repository = root.path().join("openpilot");
        let worker = repository.join("rust/bin/openpilot-usbgpu-worker");
        let script = repository.join("openpilot/selfdrive/modeld/precompiled_worker.py");
        fs::create_dir_all(worker.parent().unwrap()).unwrap();
        fs::create_dir_all(script.parent().unwrap()).unwrap();
        fs::write(&script, "").unwrap();

        let oob = root.path().join("models/precompiled/oob");
        fs::create_dir_all(oob.join("runtime-0123456789abcdef")).unwrap();
        fs::write(
            oob.join("installed.json"),
            r#"{"format":"comma-generic-onnx","serialization":"oob-v1","runtime_directory":"runtime-0123456789abcdef"}"#,
        )
        .unwrap();
        let oob_model = oob.join("model.pkl");

        // Standard oob-v1 with valid native companions keeps native Rust worker when USBGPU_NATIVE_WORKER=1.
        let (_, is_python) =
            worker_command_with_fallback(&worker, &oob_model, false, true).unwrap();
        assert!(!is_python);
        // When native companions are missing (force_python = true), falls back to Python even with USBGPU_NATIVE_WORKER=1.
        let (_, is_python) = worker_command_with_fallback(&worker, &oob_model, true, true).unwrap();
        assert!(is_python);

        // Persistent buffers can use native HCQ even when a Python script exists.
        let springbock = root.path().join("models/precompiled/springbock");
        fs::create_dir_all(springbock.join("runtime-0123456789abcdef")).unwrap();
        fs::write(
            springbock.join("installed.json"),
            serde_json::json!({"format":"comma-generic-onnx","serialization":"persistent-buffer-v1",
            "pickle":{"sha256":crate::model_delivery::assets::SPRINGBOCK_SHA256},
            "runtime_directory":"runtime-0123456789abcdef"}).to_string(),
        )
        .unwrap();
        let springbock_model = springbock.join("model.pkl");
        let (_, is_python) =
            worker_command_with_fallback(&worker, &springbock_model, false, true).unwrap();
        assert!(!is_python);
        assert_eq!(
            super::resolved_worker_path(&worker, &springbock_model, false).unwrap(),
            (worker.clone(), "native-usbgpu")
        );

        let (_, python) =
            worker_command_with_fallback(&worker, &springbock_model, false, false).unwrap();
        assert!(!python);
        assert!(
            super::python_worker_script_with_override(&worker, &springbock_model, false).is_none()
        );
        let (chosen, repo) =
            super::python_worker_script_with_override(&worker, &springbock_model, true)
                .expect("explicit override selects cached Python worker");
        assert_eq!(chosen, script);
        assert_eq!(repo, repository);
        // A legacy Python binding still requires its worker.
        fs::remove_file(&script).unwrap();
        assert!(
            super::python_worker_script_with_override(&worker, &springbock_model, true).is_none()
        );
        assert!(worker_command_with_fallback(&worker, &oob_model, true, true).is_err());
    }

    #[test]
    fn python_progress_path_appends_dot_progress_verbatim() {
        use super::python_progress_path;
        use std::path::Path;
        assert_eq!(
            python_progress_path(Path::new("/tmp/carrot-model-abc")),
            Path::new("/tmp/carrot-model-abc.progress")
        );
        assert_eq!(
            python_progress_path(Path::new("/tmp/shared.bin")),
            Path::new("/tmp/shared.bin.progress")
        );
    }

    #[test]
    fn reset_matches_python_z_ack_and_native_1_ack_and_reads_sidecar_progress() {
        use super::{Client, Launch};
        use crate::worker::{Info, Input, Metadata};
        use std::{
            collections::BTreeMap,
            path::Path,
            process::Command,
            sync::{atomic::AtomicBool, Arc},
            time::Duration,
        };

        let camera = [1344, 760];
        let info = Info::new(
            Metadata {
                model_sha256: String::new(),
                checkpoint: "test-ckpt".into(),
                inputs: vec![
                    Input {
                        name: "desire".into(),
                        shape: vec![8],
                    },
                    Input {
                        name: "traffic_convention".into(),
                        shape: vec![1, 2],
                    },
                    Input {
                        name: "action_t".into(),
                        shape: vec![1, 2],
                    },
                ],
                output_count: 4,
                output_slices: BTreeMap::from([("outputs".into(), [Some(0), Some(4), None])]),
            },
            camera,
        )
        .unwrap();
        let info_json = serde_json::to_string(&info).unwrap();

        let spawn_mock = |python: bool, reset_reply: &str, write_progress: bool| {
            let script = r#"
import mmap, os, struct, sys, threading, time
from pathlib import Path
shared = Path(sys.argv[2])
if os.environ.get('MOCK_PROGRESS') == '1':
    p = Path(str(shared) + '.progress')
    with p.open('w+b') as f:
        f.truncate(48)
        m = mmap.mmap(f.fileno(), 48)
        struct.pack_into('<QQQddQ', m, 0, 2, 2, 7, time.clock_gettime(time.CLOCK_MONOTONIC), time.thread_time(), threading.get_native_id())
        m.close()
with shared.open('r+b') as f:
    f.truncate(int(os.environ['MOCK_SIZE']))
sys.stdout.buffer.write(os.environ['MOCK_INFO'].encode() + b'\n')
sys.stdout.buffer.flush()
while True:
    cmd = sys.stdin.buffer.read(1)
    if not cmd or cmd == b'q':
        break
    if cmd == b'z':
        if os.environ.get('MOCK_REPLY') == 'delayed':
            time.sleep(1.1)
            os.environ['MOCK_REPLY'] = '1\n'
        sys.stdout.buffer.write(os.environ['MOCK_REPLY'].encode())
        sys.stdout.buffer.flush()
"#;
            let mut cmd = Command::new("python3");
            cmd.arg("-c")
                .arg(script)
                .env("MOCK_PROGRESS", if write_progress { "1" } else { "0" })
                .env("MOCK_SIZE", info.size.to_string())
                .env("MOCK_INFO", &info_json)
                .env("MOCK_REPLY", reset_reply);
            Client::from_command(
                cmd,
                Launch {
                    worker: Path::new(""),
                    model: Path::new("model.pkl"),
                    camera,
                    timeout: Duration::from_secs(5),
                    cancelled: Arc::new(AtomicBool::new(false)),
                },
                python,
                python,
            )
        };

        // Python worker: 'Z\n' succeeds, '1\n' fails with sidecar progress captured and cleaned up.
        let mut py_ok = spawn_mock(true, "Z\n", true).unwrap();
        assert_eq!(py_ok.native_worker_pid().unwrap(), None);
        let sidecar = py_ok.progress.as_ref().unwrap().path().to_path_buf();
        assert!(sidecar.to_string_lossy().ends_with(".progress"));
        assert!(sidecar.exists());
        py_ok.reset().unwrap();
        drop(py_ok);
        assert!(
            !sidecar.exists(),
            "sidecar .progress must be cleaned up on drop"
        );

        let mut py_bad = spawn_mock(true, "1\n", true).unwrap();
        let err = py_bad.reset().unwrap_err();
        let snap = err.worker_snapshot().expect("worker progress snapshot");
        assert_eq!(snap["stage"], "load_model");
        assert_eq!(snap["frame"], 7);

        // Native worker: '1\n' succeeds, 'Z\n' fails.
        let mut native_ok = spawn_mock(false, "1\n", false).unwrap();
        let pid = native_ok.native_worker_pid().unwrap().unwrap();
        assert_eq!(
            pid.as_raw_pid() as u32,
            native_ok.child.as_ref().unwrap().id()
        );
        native_ok.reset().unwrap();
        assert_eq!(native_ok.native_worker_pid().unwrap(), Some(pid));
        native_ok.abort();
        assert!(native_ok.native_worker_pid().is_err());

        // A reset that outlasts the former one-second deadline is still
        // accepted only after a full acknowledgement from the same worker.
        let mut slow = spawn_mock(false, "delayed", false).unwrap();
        slow.reset().unwrap();
        slow.abort();

        let mut native_bad = spawn_mock(false, "Z\n", false).unwrap();
        assert!(native_bad.reset().is_err());
    }
}

#[cfg(test)]
mod installed_tests;

#[cfg(test)]
#[path = "client/live_tests.rs"]
mod live_tests;
