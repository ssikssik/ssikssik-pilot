//! Shared artifact validation for cold boot and background recovery.
mod probe;
use crate::{
    usb_model::{Controls, UsbModel},
    Error,
};
use openpilot_usbgpu::{client::Launch, model_delivery::failure, worker_artifact};
use probe::{Probe, Step};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

#[derive(Clone)]
pub struct Preparation {
    pub model: PathBuf,
    pub worker: PathBuf,
    pub assets: PathBuf,
    pub camera: [u32; 2],
    pub identity_file: PathBuf,
    pub identity: serde_json::Value,
    pub asset_manifest_sha256: String,
}
impl Preparation {
    pub fn capture(
        model: &Path,
        worker: &Path,
        assets: &Path,
        camera: [u32; 2],
    ) -> Result<Self, Error> {
        let parent = model
            .parent()
            .ok_or(Error::Contract("recovery artifact has no parent"))?;
        let identity_file = if openpilot_usbgpu::local_artifact::is_local(model) {
            assets
                .join("local")
                .join(
                    model
                        .file_name()
                        .ok_or(Error::Contract("local model filename missing"))?,
                )
                .join("current.json")
        } else if parent.join("installed.json").exists() {
            parent.join("installed.json")
        } else {
            parent.join("native-provider.json")
        };
        let identity = serde_json::from_slice(&fs::read(&identity_file)?)
            .map_err(openpilot_usbgpu::Error::from)?;
        let binding = worker_artifact::bind(model, assets).map_err(|error| {
            openpilot_usbgpu::Error::Protocol(format!("native model assets: {error}"))
        })?;
        if binding.is_python_fallback()
            && !openpilot_usbgpu::client::python_worker_available(worker, model)
        {
            return Err(openpilot_usbgpu::Error::Protocol(
                openpilot_usbgpu::client::PYTHON_WORKER_UNAVAILABLE.into(),
            )
            .into());
        }
        Ok(Self {
            model: model.to_owned(),
            worker: worker.to_owned(),
            assets: assets.to_owned(),
            camera,
            identity_file,
            identity,
            asset_manifest_sha256: binding.manifest_sha256().into(),
        })
    }
    /// `startup`: the drive's first eGPU load. carrot loads it at modeld start
    /// with no memory floor; the floor below is carrot's rule for background
    /// recovery only (egpu_recovery.py). Applying it at startup refused Light
    /// Speed 2 on the IONIQ 9 (comma four) on every drive.
    pub fn prepare(self, cancelled: Arc<AtomicBool>, startup: bool) -> Result<UsbModel, String> {
        self.prepare_inner(cancelled, startup)
            .map_err(|error| error.to_string())
    }
    fn validated_binding(&self, startup: bool) -> Result<worker_artifact::Binding, Error> {
        let identity: serde_json::Value = serde_json::from_slice(&fs::read(&self.identity_file)?)
            .map_err(openpilot_usbgpu::Error::from)?;
        if identity != self.identity
            || self
                .model
                .parent()
                .is_none_or(|parent| parent.join("rejected").exists())
        {
            return Err(Error::Contract(
                "eGPU recovery artifact changed or rejected",
            ));
        }
        let binding = worker_artifact::bind(&self.model, &self.assets).map_err(|error| {
            openpilot_usbgpu::Error::Protocol(format!("native model assets: {error}"))
        })?;
        if binding.manifest_sha256() != self.asset_manifest_sha256 {
            return Err(Error::Contract("eGPU recovery asset manifest changed"));
        }
        if binding.is_python_fallback()
            && !openpilot_usbgpu::client::python_worker_available(&self.worker, &self.model)
        {
            return Err(openpilot_usbgpu::Error::Protocol(
                openpilot_usbgpu::client::PYTHON_WORKER_UNAVAILABLE.into(),
            )
            .into());
        }
        if !startup {
            let streamed = !binding.is_python_fallback()
                || python_loader_streams(self.identity["runtime"]["sha256"].as_str());
            let available = mem_available(&fs::read_to_string("/proc/meminfo")?)
                .ok_or(Error::Contract("recovery MemAvailable missing"))?;
            if available < memory_floor(self.model.metadata()?.len(), streamed) {
                return Err(Error::Contract(LOW_MEMORY));
            }
        }
        Ok(binding)
    }

    // Only before the first live frame. Late discovery still goes through
    // prepare_inner, even if this is the first device seen this drive.
    pub(crate) fn launch_initial(
        &self,
        cancelled: Arc<AtomicBool>,
        deadline: Instant,
    ) -> Result<UsbModel, Error> {
        let binding = self.validated_binding(true)?;
        if cancelled.load(Ordering::Acquire) {
            return Err(openpilot_usbgpu::Error::Cancelled.into());
        }
        let timeout = deadline
            .checked_duration_since(Instant::now())
            .ok_or(Error::Contract("eGPU initial load timed out"))?;
        UsbModel::launch_with_assets(
            Launch {
                worker: &self.worker,
                model: &self.model,
                camera: self.camera,
                timeout,
                cancelled,
            },
            &binding,
        )
    }

    fn prepare_inner(self, cancelled: Arc<AtomicBool>, startup: bool) -> Result<UsbModel, Error> {
        let binding = self.validated_binding(startup)?;
        let mut model = UsbModel::launch_recovery_with_assets(
            Launch {
                worker: &self.worker,
                model: &self.model,
                camera: self.camera,
                timeout: openpilot_usbgpu::client::LOAD_TIMEOUT,
                cancelled: Arc::clone(&cancelled),
            },
            &binding,
        )?;
        let frames = vec![0; model.client.info.frame_size];
        if cancelled.load(Ordering::Acquire) {
            return Err(openpilot_usbgpu::Error::Cancelled.into());
        }
        let worker = if crate::usb_selection::deferred(self.camera) && Path::new("/TICI").is_file()
        {
            model.client.native_worker_pid()?
        } else {
            None
        };
        crate::scheduling::probe(worker, || Self::run_probe(&mut model, &frames, &cancelled))?;
        model.reset_after_probe()?;
        Ok(model)
    }

    fn run_probe(model: &mut UsbModel, frames: &[u8], cancelled: &AtomicBool) -> Result<(), Error> {
        let identity = [1., 0., 0., 0., 1., 0., 0., 0., 1.];
        let mut probe = Probe::default();
        loop {
            if cancelled.load(Ordering::Acquire) {
                return Err(openpilot_usbgpu::Error::Cancelled.into());
            }
            model.update(Controls {
                desire: 0,
                is_rhd: false,
                lateral_time: 0.2,
                longitudinal_time: 0.2,
                speed: 0.0,
            });
            let started = Instant::now();
            model.infer(frames, frames, [identity, identity])?;
            let elapsed = started.elapsed();
            let step = probe.observe(elapsed);
            eprintln!(
                "eGPU probe frame={} inference_ms={:.2} state={step:?}",
                probe.frames,
                elapsed.as_secs_f64() * 1000.
            );
            if step == Step::Failed {
                return Err(Error::Contract("eGPU recovery probe exceeded 50ms"));
            }
            let delay = Instant::now();
            while delay.elapsed() < Duration::from_millis(50) {
                if cancelled.load(Ordering::Acquire) {
                    return Err(openpilot_usbgpu::Error::Cancelled.into());
                }
                thread::sleep(Duration::from_millis(5));
            }
            if step == Step::Ready {
                return Ok(());
            }
        }
    }
}
/// Retried after the next backoff, like carrot's `RecoveryMemoryLow`.
pub const LOW_MEMORY: &str = "insufficient memory for background eGPU recovery";
/// carrot's `CINQUE_V3_RUNTIME_SHA`; its loader reads buffers of at most 32 MiB.
const CINQUE_V3_RUNTIME: &str = "a25b81e90d5259c27bc49b3a93ab499c1909a33e133cba974cf023cd94727eeb";
fn python_loader_streams(runtime: Option<&str>) -> bool {
    runtime.is_some_and(|sha| {
        sha == CINQUE_V3_RUNTIME || failure::VERIFIED_USB_RUNTIMES.contains(&sha)
    })
}
/// `streamed`: weights reach the eGPU in bounded pieces and never sit in RAM
/// whole. Every native loader does this (at most 4 MiB at a time). 2 GiB refused
/// every recovery on a comma four, which has about 1.7 GiB available.
#[must_use]
pub fn memory_floor(model_bytes: u64, streamed: bool) -> u64 {
    if streamed {
        return 1280 << 20;
    }
    (2u64 << 30).max(model_bytes.saturating_mul(2).saturating_add(512 << 20))
}
#[must_use]
pub fn mem_available(value: &str) -> Option<u64> {
    let mut matches = value
        .lines()
        .filter_map(|line| line.strip_prefix("MemAvailable:"));
    let mut fields = matches.next()?.split_whitespace();
    let count = fields.next()?.parse::<u64>().ok()?;
    if fields.next() != Some("kB") || fields.next().is_some() || matches.next().is_some() {
        return None;
    }
    count.checked_mul(1024)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn streamed_loaders_fit_a_comma_four() {
        let spt = 1711 << 20;
        assert_eq!(memory_floor(spt, true), 1280 << 20);
        assert_eq!(memory_floor(spt, false), (2 * 1711 + 512) << 20);
        assert_eq!(memory_floor(64, false), 2 << 30);
        for sha in failure::VERIFIED_USB_RUNTIMES {
            assert!(python_loader_streams(Some(sha)));
        }
        assert!(python_loader_streams(Some(CINQUE_V3_RUNTIME)));
        assert!(!python_loader_streams(Some("unknown")));
        assert!(!python_loader_streams(None));
        let error = Error::Contract(LOW_MEMORY).to_string();
        assert!(crate::recovery::retryable_preparation(&error, ""));
        assert!(!crate::recovery::retryable(&error, ""));
    }

    #[test]
    fn legacy_generic_captures_for_python_fallback_without_native_hcq_companions() {
        let dir = tempfile::tempdir().unwrap();
        let repo = dir.path().join("openpilot");
        let worker = repo.join("rust/.runtime-packages/gen-test/rust/bin/openpilot-usbgpu-worker");
        let script = repo.join("openpilot/selfdrive/modeld/precompiled_worker.py");
        fs::create_dir_all(worker.parent().unwrap()).unwrap();
        fs::create_dir_all(script.parent().unwrap()).unwrap();
        fs::write(&script, "").unwrap();

        let assets = dir.path().join("usbgpu-assets");
        fs::create_dir_all(&assets).unwrap();

        let sha = &"d".repeat(64);
        let runtime_sha = "a".repeat(64);
        let runtime_dir = format!("runtime-{}", &runtime_sha[..16]);
        let model_dir = dir.path().join("models/precompiled").join(sha);
        fs::create_dir_all(model_dir.join(&runtime_dir)).unwrap();
        let model = model_dir.join("model.pkl");
        fs::write(&model, vec![0u8; 64]).unwrap();
        fs::write(
            model_dir.join("installed.json"),
            json!({
                "protocol": 1,
                "format": "comma-generic-onnx",
                "serialization": "persistent-buffer-v1",
                "model_sha256": sha,
                "model_checkpoint": "83fa09bf",
                "gpu_arch": "gfx1200",
                "frame_skip": 4,
                "camera_resolutions": [[1928, 1208], [1344, 760]],
                "pickle": {"url": "https://nas.example/models/model.pkl", "size": 64, "sha256": sha},
                "runtime": {"url": "https://nas.example/models/runtime.tar.gz", "size": 128, "sha256": runtime_sha},
                "runtime_directory": runtime_dir,
                "catalog_url": "https://nas.example/models/precompiled.json",
            })
            .to_string(),
        )
        .unwrap();

        let captured = Preparation::capture(&model, &worker, &assets, [1344, 760]).unwrap();
        assert!(captured
            .asset_manifest_sha256
            .starts_with("python-precompiled:"));

        // A cold boot must stop at the ready handshake. This worker rejects
        // --recovery and any synthetic inference or reset before the live frame.
        let info = openpilot_usbgpu::worker::Info::new(
            serde_json::from_value(json!({
                "model_sha256": sha, "checkpoint": "test",
                "inputs": [
                    {"name":"desire", "shape":[8]},
                    {"name":"traffic_convention", "shape":[1,2]},
                    {"name":"action_t", "shape":[1,2]}
                ],
                "output_count": 4, "output_slices": {"outputs":[0,4,null]}
            }))
            .unwrap(),
            [1344, 760],
        )
        .unwrap();
        fs::write(
            &script,
            format!(
                r#"import sys
assert len(sys.argv) == 5
with open(sys.argv[2], 'r+b') as f:
    f.truncate({})
print(r'{}', flush=True)
assert sys.stdin.buffer.read(1) == b'r'
print('1', flush=True)
sys.stdin.buffer.read(2)
"#,
                info.size,
                serde_json::to_string(&info).unwrap()
            ),
        )
        .unwrap();
        let launch = |cancel| {
            captured.launch_initial(
                Arc::new(AtomicBool::new(cancel)),
                Instant::now() + Duration::from_secs(5),
            )
        };
        assert!(launch(true).is_err());
        let mut live = launch(false).unwrap();
        let frame = vec![0; info.frame_size];
        let output = live
            .client
            .run(openpilot_usbgpu::client::Frame {
                main: &frame,
                extra: &frame,
                transforms: [[0.; 9]; 2],
                inputs: &[0.; 12],
            })
            .unwrap();
        assert_eq!(output, &[0.; 4]);
        // The mock reads the second request but never returns another frame.
        let timeout = live
            .client
            .run(openpilot_usbgpu::client::Frame {
                main: &frame,
                extra: &frame,
                transforms: [[0.; 9]; 2],
                inputs: &[0.; 12],
            })
            .unwrap_err();
        assert!(timeout.to_string().contains("timed out"));
        drop(live);
        fs::write(model_dir.join("rejected"), "1").unwrap();
        assert!(launch(false).is_err());
        fs::remove_file(model_dir.join("rejected")).unwrap();

        // Without precompiled_worker.py, fallback capture fails closed.
        fs::remove_file(&script).unwrap();
        assert!(Preparation::capture(&model, &worker, &assets, [1344, 760]).is_err());
    }
}
