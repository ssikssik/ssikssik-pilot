use crate::{
    hcq_gpu::{HcqBus, HcqGpu},
    hcq_model::Model,
    worker::{Info, Runtime},
    Error,
};

enum PreWarp {
    Cpu,
    #[cfg(feature = "native-skip-miri")]
    Qcom(Box<crate::qcom_warp::LocalWarp>),
}

impl PreWarp {
    fn prepare(&mut self, frames: &[u8], transforms: &[u8]) -> Result<Vec<u8>, Error> {
        match self {
            Self::Cpu => crate::cpu_warp::prepare(frames, transforms),
            #[cfg(feature = "native-skip-miri")]
            Self::Qcom(local) => local.prepare(frames, transforms),
        }
    }
}

pub struct NativeRuntime<B: HcqBus> {
    pub model: Model<HcqGpu<B>>,
    checkpoint: Option<crate::hcq_model::Checkpoint>,
    last_map: Vec<u8>,
    startup_frames: u8,
    timing: crate::worker_timing::Timing,
    local: Option<PreWarp>,
}
impl<B: HcqBus> NativeRuntime<B> {
    pub fn new(model: Model<HcqGpu<B>>) -> Self {
        Self {
            model,
            checkpoint: None,
            last_map: Vec::new(),
            startup_frames: 0,
            timing: Default::default(),
            local: None,
        }
    }
    pub fn load_warp(&mut self, descriptor: &[u8]) -> Result<(), Error> {
        self.model
            .prepare_input("new_img", |gpu, output| gpu.load_warp(descriptor, output))?;
        self.checkpoint = Some(self.model.create_checkpoint()?);
        Ok(())
    }
    #[cfg(feature = "native-skip-miri")]
    pub fn enable_local(
        &mut self,
        local: crate::qcom_warp::LocalWarp,
        camera: [u32; 2],
    ) -> Result<(), Error> {
        self.validate_warp(PreWarp::Qcom(Box::new(local)), camera)
    }
    pub fn enable_c4_cpu(&mut self) -> Result<(), Error> {
        self.validate_warp(PreWarp::Cpu, [1344, 760])
    }
    fn validate_warp(&mut self, mut local: PreWarp, camera: [u32; 2]) -> Result<(), Error> {
        use crate::{
            hcq_model::Device,
            warp_validation::{sampling_boundary_only, IMAGE_BYTES},
        };
        let [width, height] = camera.map(|v| v as usize);
        let frame_size = width.next_multiple_of(128)
            * (height.next_multiple_of(32) + (height / 2).next_multiple_of(16));
        let mut random = 0x12345678u32;
        let frames = (0..2 * frame_size)
            .map(|_| {
                random ^= random << 13;
                random ^= random >> 17;
                random ^= random << 5;
                random as u8
            })
            .collect::<Vec<_>>();
        let result = (|| {
            for (name, matrix) in [
                ("identity", [1., 0., 0., 0., 1., 0., 0., 0., 1.]),
                (
                    "projective",
                    [2.3, 0.01, 20.2, -0.02, 2.1, 40.3, 0.0001, -0.0002, 1.],
                ),
                ("border", [1., 0., -200., 0., 1., -100., 0., 0., 1.]),
            ] {
                let transforms = matrix
                    .into_iter()
                    .chain(matrix)
                    .flat_map(f32::to_le_bytes)
                    .collect::<Vec<_>>();
                let mut expected = vec![0; IMAGE_BYTES];
                self.model.prepare_input("new_img", |gpu, output| {
                    gpu.warp(&frames, &transforms)?;
                    gpu.read(output, &mut expected)
                })?;
                let actual = local.prepare(&frames, &transforms)?;
                if actual != expected {
                    let repeat = local.prepare(&frames, &transforms)?;
                    let stable = actual == repeat;
                    let explained = stable
                        && sampling_boundary_only(
                            &actual,
                            &expected,
                            &frames,
                            camera,
                            &transforms,
                        )?;
                    let count = actual.iter().zip(&expected).filter(|(a, b)| a != b).count();
                    let samples = actual
                        .iter()
                        .zip(&expected)
                        .enumerate()
                        .filter(|(_, (a, b))| a != b)
                        .take(8)
                        .map(|(index, (a, b))| format!("{index}:{a}/{b}"))
                        .collect::<Vec<_>>();
                    eprintln!(
                        "eGPU pre-upload probe={name} mismatches={count} repeat_stable={stable} boundary_only={explained} samples={samples:?}"
                    );
                    if !explained {
                        return Err(Error::Contract(
                            "pre-upload warp differs from artifact AMD warp",
                        ));
                    }
                }
                if matches!(local, PreWarp::Cpu) {
                    // Verify both SRAM chunks land in the exact model binding.
                    self.model.prepare_input("new_img", |gpu, output| {
                        gpu.upload_image(output, &actual)?;
                        gpu.read(output, &mut expected)
                    })?;
                    if expected != actual {
                        return Err(Error::Contract("C4 image upload readback mismatch"));
                    }
                }
            }
            Ok(())
        })();
        self.model.write_input("new_img", &vec![0; IMAGE_BYTES])?;
        result?;
        self.local = Some(local);
        Ok(())
    }
}
impl<B: HcqBus> Runtime for NativeRuntime<B> {
    fn checkpoint(&mut self, restore: bool) -> Result<(), Error> {
        let state = self
            .checkpoint
            .as_ref()
            .ok_or(Error::Contract("HCQ checkpoint missing"))?;
        self.model.checkpoint(state, restore)
    }
    fn reset(&mut self) -> Result<(), Error> {
        self.startup_frames = u8::MAX;
        self.model.reset_recurrent()
    }

    fn run(&mut self, packed: &[u8], info: &Info, output: &mut [u8]) -> Result<(), Error> {
        let started = std::time::Instant::now();
        let start = info
            .layout
            .get("img")
            .ok_or(Error::Contract("worker image view missing"))?
            .offset;
        let frames = packed
            .get(start..start + 2 * info.frame_size)
            .ok_or(Error::Contract("worker image range missing"))?;
        let transforms = packed
            .get(..72)
            .ok_or(Error::Contract("worker transforms missing"))?;
        crate::worker_progress::mark("input_upload");
        let mut local_us = 0;
        if let Some(local) = &mut self.local {
            crate::worker_progress::mark("local_prepare");
            let images = local.prepare(frames, transforms)?;
            local_us = started.elapsed().as_micros();
            crate::worker_progress::mark("input_upload");
            if matches!(local, PreWarp::Cpu) {
                self.model
                    .prepare_input("new_img", |gpu, output| gpu.upload_image(output, &images))?;
            } else {
                self.model.write_input("new_img", &images)?;
            }
        } else {
            crate::worker_progress::mark("input_upload");
            self.model
                .prepare_input("new_img", |gpu, _| gpu.warp(frames, transforms))?;
        }
        let prepared = started.elapsed();
        crate::worker_progress::mark("input_upload");
        for name in ["desire", "traffic_convention", "action_t"] {
            self.model.write_input(name, info.input(packed, name)?)?;
        }
        if info.layout.contains_key("navigation") {
            self.model
                .write_input("navigation", info.input(packed, "navigation")?)?;
            let map = info.input(packed, "nav_map")?;
            if self.last_map != map {
                self.model.write_input("nav_map", map)?;
                self.last_map.clear();
                self.last_map.extend_from_slice(map);
            }
        }
        crate::worker_progress::mark("model_call");
        let inputs = started.elapsed();
        self.model.run()?;
        let executed = started.elapsed();
        crate::worker_progress::mark("output_read");
        if self.model.output_size("outputs")? != output.len() {
            return Err(Error::Contract("worker model output length mismatch"));
        }
        self.model.read_output("outputs", output)?;
        let stages = [
            prepared,
            inputs - prepared,
            executed - inputs,
            started.elapsed() - executed,
        ];
        // Trace every startup frame. Reset ends the synthetic probe before handover.
        if self.startup_frames < 14 {
            self.startup_frames += 1;
            eprintln!(
                "eGPU worker frame={} image_us={} inputs_us={} model_us={} output_us={} local_prepare_us={local_us}",
                self.startup_frames,
                stages[0].as_micros(),
                stages[1].as_micros(),
                stages[2].as_micros(),
                stages[3].as_micros()
            );
        } else if let Some(summary) = self.timing.record(stages) {
            eprintln!("{summary}");
        }
        Ok(())
    }
}
