use crate::Error;
use openpilot_modeld::{inputs::PolicyInputs, parse::RawOutputs, prediction::DrivingPrediction};
use openpilot_usbgpu::client::{Client, Frame, Launch};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

#[derive(Clone, Copy, Default)]
pub struct Controls {
    pub desire: i32,
    pub is_rhd: bool,
    pub lateral_time: f64,
    pub longitudinal_time: f64,
    /// v_ego for North Dakota and the internal DTR6 context.
    pub speed: f64,
}
impl Controls {
    pub fn apply(self, inputs: &mut PolicyInputs) {
        inputs.update(
            self.desire,
            self.is_rhd,
            self.lateral_time,
            self.longitudinal_time,
        );
        inputs.set_speed(self.speed);
    }
}

/// N16 Nav on the C3X camera, as carrot's `n16_runtime.enabled`.
const N16_SHA256: &str = "52205044e136efb64a6a841c9b016cf35b1db81186dd0f941b62eee5ebdcde24";
fn drops_late_output(model: &Path, camera: [u32; 2]) -> bool {
    camera == [1928, 1208]
        && model
            .parent()
            .and_then(|root| std::fs::read(root.join("installed.json")).ok())
            .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
            .is_some_and(|value| value["pickle"]["sha256"] == N16_SHA256)
}

/// A missed camera frame only implicates this worker when the preceding
/// call also overran the camera period. Never count the startup frame ID.
#[derive(Default)]
struct LiveCadence {
    previous: Duration,
    consecutive: u8,
}

impl LiveCadence {
    fn missed_deadlines(&mut self, gap: bool) -> bool {
        self.consecutive = if gap && self.previous > Duration::from_millis(50) {
            self.consecutive.saturating_add(1)
        } else {
            0
        };
        self.consecutive >= 3
    }
}

pub struct UsbModel {
    pub client: Client,
    pub controls: Controls,
    previous_controls: Controls,
    last_map_render: Option<u64>,
    map_valid: bool,
    inputs: PolicyInputs,
    artifact: Option<PathBuf>,
    drops_late_output: bool,
    cadence: Option<LiveCadence>,
    slices: BTreeMap<String, [usize; 2]>,
}
impl UsbModel {
    pub fn load(worker: &Path, model: &Path, camera: [u32; 2]) -> Result<Self, Error> {
        let client = Client::load(worker, model, camera)?;
        Ok(Self::from_client(client)?.with_artifact(model.to_owned(), camera))
    }
    pub fn launch(launch: Launch<'_>) -> Result<Self, Error> {
        let artifact = launch.model.to_owned();
        let camera = launch.camera;
        Ok(Self::from_client(Client::launch(launch)?)?.with_artifact(artifact, camera))
    }
    pub fn launch_with_assets(
        launch: Launch<'_>,
        binding: &openpilot_usbgpu::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        let artifact = launch.model.to_owned();
        let camera = launch.camera;
        let client = Client::launch_with_assets(launch, binding)?;
        Ok(Self::from_client(client)?.with_artifact(artifact, camera))
    }
    pub fn launch_recovery_with_assets(
        launch: Launch<'_>,
        binding: &openpilot_usbgpu::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        let artifact = launch.model.to_owned();
        let camera = launch.camera;
        let client = Client::launch_recovery_with_assets(launch, binding)?;
        Ok(Self::from_client(client)?.with_artifact(artifact, camera))
    }
    fn with_artifact(mut self, artifact: PathBuf, camera: [u32; 2]) -> Self {
        self.drops_late_output = drops_late_output(&artifact, camera);
        self.cadence = (camera == [1344, 760]).then(LiveCadence::default);
        self.artifact = Some(artifact);
        self
    }
    /// Live camera frames only; probes and warmup never set this.
    pub fn set_live_frame(&mut self, end_of_frame: f64) {
        if self.drops_late_output {
            self.client.set_live_frame(end_of_frame);
        }
    }
    pub fn reset_after_probe(&mut self) -> Result<(), Error> {
        self.client.reset()?;
        self.map_valid = false;
        if let Some(cadence) = &mut self.cadence {
            *cadence = LiveCadence::default();
        }
        self.inputs = PolicyInputs::new(
            self.slices
                .get("hidden_state")
                .map_or(1, |section| section[1] - section[0]),
        )?;
        self.controls = Controls::default();
        self.previous_controls = Controls::default();
        Ok(())
    }
    pub fn from_client(client: Client) -> Result<Self, Error> {
        let mut slices = BTreeMap::new();
        for (name, section) in &client.info.output_slices {
            let [Some(start), Some(stop), None | Some(1)] = section else {
                return Err(Error::Contract("unsupported USB model output slice"));
            };
            let stop = if name == "action" && stop - start == 4 {
                start + 2
            } else {
                *stop
            };
            slices.insert(name.clone(), [*start, stop]);
        }
        Ok(Self {
            client,
            controls: Controls::default(),
            previous_controls: Controls::default(),
            last_map_render: None,
            map_valid: false,
            artifact: None,
            drops_late_output: false,
            cadence: None,
            inputs: PolicyInputs::new(
                slices
                    .get("hidden_state")
                    .map_or(1, |section| section[1] - section[0]),
            )?,
            slices,
        })
    }
    pub fn update(&mut self, controls: Controls) {
        self.previous_controls = self.controls;
        self.controls = controls;
        controls.apply(&mut self.inputs);
    }

    pub fn map_valid(&self) -> bool {
        self.map_valid && !self.client.held_output()
    }
    pub fn set_navigation(&mut self, navigation: &[f32; 47]) -> Result<(), Error> {
        let map = openpilot_mapsd::output::changed_image(
            &mut self.last_map_render,
            openpilot_jetlink::now_ns(),
        );
        self.client.set_navigation(navigation, map.as_deref())?;
        // No new pixels means the previous frame's image is still cached,
        // including a blank sent to clear an expired route.
        if let Some(image) = map {
            self.map_valid = openpilot_jetlink::route_map::nonblank(&image);
        }
        Ok(())
    }
    pub fn infer(
        &mut self,
        main: &[u8],
        extra: &[u8],
        transforms: [[f32; 9]; 2],
    ) -> Result<DrivingPrediction, Error> {
        self.infer_with_prepare([main, extra], transforms, false)?
            .ok_or(Error::Contract("USB model omitted inference output"))
    }
    pub fn infer_with_prepare(
        &mut self,
        images: [&[u8]; 2],
        transforms: [[f32; 9]; 2],
        prepare_only: bool,
    ) -> Result<Option<DrivingPrediction>, Error> {
        let [main, extra] = images;
        let bytes = self.client.info.frame_size;
        let main = main
            .get(..bytes)
            .ok_or(Error::Contract("USB main NV12 planes are truncated"))?;
        let extra = extra
            .get(..bytes)
            .ok_or(Error::Contract("USB extra NV12 planes are truncated"))?;
        if let Some(cadence) = &mut self.cadence {
            if cadence.missed_deadlines(prepare_only) {
                // Let the daemon resume on a fresh camera pair. A slow link
                // does not establish that the model artifact is defective.
                eprintln!(
                    "eGPU consecutive camera gaps={} checkpoint={} last_worker_ms={:.2}",
                    cadence.consecutive,
                    self.client.info.checkpoint,
                    cadence.previous.as_secs_f64() * 1000.
                );
                return Err(Error::Contract(
                    "eGPU exceeded 50ms with three consecutive camera gaps",
                ));
            }
        }
        let started = Instant::now();
        let values = self.client.run_with_prepare(
            Frame {
                main,
                extra,
                transforms,
                inputs: self.inputs.packed(),
            },
            prepare_only,
        );
        if let Some(cadence) = &mut self.cadence {
            cadence.previous = started.elapsed();
        }
        let values = match values {
            Ok(values) => values,
            Err(error) => {
                if let Some(path) = self
                    .artifact
                    .as_ref()
                    .filter(|_| !matches!(error, openpilot_usbgpu::Error::Cancelled))
                {
                    use openpilot_usbgpu::model_delivery::{failure, smoke};
                    if let Err(record_error) = smoke::wall_time()
                        .and_then(|time| failure::record_error(path, &error, "inference", time))
                    {
                        eprintln!("could not persist eGPU failure: {record_error}");
                    }
                }
                return Err(error.into());
            }
        };
        let Some(values) = values else {
            if self.client.held_output() {
                // Replay a dropped desire edge on the next frame, matching the
                // restored GPU queues. Ordinary catch-up frames still advance.
                self.controls = self.previous_controls;
                self.controls.apply(&mut self.inputs);
            }
            return Ok(None);
        };
        Ok(Some(DrivingPrediction::parse(&RawOutputs::new(
            values,
            &self.slices,
        )?)?))
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn sustained_overruns_with_frame_gaps_leave_usb() {
        use super::{Duration, LiveCadence};
        use openpilot_modeld::inputs::DropTracker;
        let mut cadence = LiveCadence::default();
        let mut camera = DropTracker::default();
        // The first delta is startup, then three successive one-frame gaps.
        for (id, ms) in [(206, 76), (208, 78), (210, 79)] {
            assert!(!cadence.missed_deadlines(camera.observe(id).prepare_only));
            cadence.previous = Duration::from_millis(ms);
        }
        assert!(cadence.missed_deadlines(camera.observe(212).prepare_only));
    }

    #[test]
    fn camera_gaps_alone_or_isolated_overruns_keep_usb() {
        use super::{Duration, LiveCadence};
        let mut cadence = LiveCadence::default();
        for _ in 0..10 {
            for (ms, gap) in [(42, true), (50, true), (79, true), (76, true), (81, false)] {
                cadence.previous = Duration::from_millis(ms);
                assert!(!cadence.missed_deadlines(gap));
            }
        }
    }

    #[test]
    fn only_n16_on_the_c3x_camera_drops_late_outputs() {
        use super::{drops_late_output, N16_SHA256};
        let root = tempfile::tempdir().unwrap();
        let model = root.path().join("model.pkl");
        assert!(!drops_late_output(&model, [1928, 1208]));
        for (digest, expected) in [(N16_SHA256, true), ("165e00a3", false)] {
            let value = serde_json::json!({"pickle":{"sha256":digest}});
            std::fs::write(root.path().join("installed.json"), value.to_string()).unwrap();
            assert_eq!(drops_late_output(&model, [1928, 1208]), expected);
            assert!(!drops_late_output(&model, [1344, 760]));
        }
    }
}
