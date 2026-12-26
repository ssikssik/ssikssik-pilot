use super::*;
use crate::{
    gpu::{Batch, Gpu, Launch, Options, Program},
    gpu_memory::{Buffer, BufferOptions},
    runtime_bus::RuntimeBus,
    warp::Warp,
    worker::Runtime,
    worker_progress::mark,
};

pub struct Prepared {
    pub info: Info,
    header: Header,
    file: File,
    base: u64,
    reference_nan_prefix: usize,
    libraries: BTreeMap<Span, Vec<u8>>,
    warp: Option<Vec<u8>>,
}

fn read(file: &mut File, base: u64, [a, b]: Span) -> Result<Vec<u8>, Error> {
    let len = b
        .checked_sub(a)
        .filter(|n| *n > 0 && *n <= 32 << 20)
        .ok_or(BAD)?;
    let mut bytes = vec![0; len as usize];
    file.seek(SeekFrom::Start(base + a))?;
    file.read_exact(&mut bytes)?;
    Ok(bytes)
}
impl Header {
    fn legacy(&self) -> bool {
        !self.returns.tensors.is_empty()
    }
    pub(super) fn info(&self, pin: &Pin, camera: [u32; 2]) -> Result<Info, Error> {
        let [a, b] = self.check.outputs.first().ok_or(BAD)?.data;
        let count = match b - a {
            10320 => 2580,
            73808 => 18452,
            _ => return Err(BAD),
        };
        let mut start = 0;
        // Identical across the pinned exports except for the hidden feature width.
        let output_slices = [
            ("lane_lines", 528),
            ("lane_lines_prob", 536),
            ("road_edges", 800),
            ("meta", 855),
            ("desire_pred", 887),
            ("pose", 899),
            ("wide_from_device_euler", 905),
            ("road_transform", 917),
            ("plan", 1907),
            ("lead", 2051),
            ("lead_prob", 2054),
            ("desire_state", 2062),
            ("action", 2066),
            ("hidden_state", count - 2),
            ("pad", count),
        ]
        .into_iter()
        .map(|(name, end)| {
            let slice = [Some(start), Some(end), None];
            start = end;
            (name.to_owned(), slice)
        })
        .collect();
        let inputs = ["desire", "traffic_convention", "action_t"]
            .into_iter()
            .map(|name| Input {
                name: name.into(),
                shape: if name == "desire" {
                    vec![8]
                } else {
                    vec![1, 2]
                },
            })
            .collect();
        let info = Info::new(
            Metadata {
                model_sha256: pin.sha256.clone(),
                checkpoint: pin.manifest().model_id,
                inputs,
                output_count: count,
                output_slices,
            },
            camera,
        )?;
        if self.legacy()
            && self.inputs.last().ok_or(BAD)?.bytes()? as usize
                != 120 + 4 * (count - 2068) + 2 * info.frame_size
        {
            return Err(BAD);
        }
        Ok(info)
    }
    pub(super) fn names(&self) -> Result<Vec<String>, Error> {
        let mut outputs = [
            "outputs",
            "next_state_img_q",
            "next_state_desire_q",
            "next_state_feat_q",
        ]
        .into_iter();
        self.inputs
            .iter()
            .enumerate()
            .map(|(i, s)| {
                if s.slot != i {
                    return Err(BAD);
                }
                match &s.name {
                    Some(n) => Ok(n.clone()),
                    None => outputs.next().map(str::to_owned).ok_or(BAD),
                }
            })
            .collect()
    }
}
impl Pin {
    pub fn prepare(
        &self,
        path: &Path,
        root: &Path,
        camera: [u32; 2],
        expected: Option<&str>,
    ) -> Result<Prepared, Error> {
        let binding = self
            .binding(root)
            .map_err(|e| Error::Protocol(e.to_string()))?;
        if expected.is_some_and(|x| x != binding) {
            return Err(BAD);
        }
        let mut file = File::open(path)?;
        if file.metadata()?.len() != self.size {
            return Err(BAD);
        }
        let mut sha = Sha256::new();
        std::io::copy(&mut file, &mut sha)?;
        if format!("{:x}", sha.finalize()) != self.sha256 {
            return Err(Error::Contract("SPT model checksum mismatch"));
        }
        file.rewind()?;
        let (plan, base) = header(&mut file, self)?;
        let (j, part) = plan
            .parts
            .into_iter()
            .enumerate()
            .find(|(_, p)| p.key == "run" || p.key == serde_json::json!(camera))
            .ok_or(BAD)?;
        let h = part.header;
        let info = h.info(self, camera)?;
        let libraries = h.verify_kernels(&self.kernels[j], |span| read(&mut file, base, span))?;
        let warp = if h.legacy() {
            None
        } else {
            Some(std::fs::read(root.join(format!(
                "warp-gfx1200-{}x{}.json",
                camera[0], camera[1]
            )))?)
        };
        Ok(Prepared {
            info,
            header: h,
            file,
            base,
            reference_nan_prefix: self.reference_nan_prefix,
            libraries,
            warp,
        })
    }
}

type Slots = BTreeMap<String, Buffer>;
struct Bindings<'a> {
    slots: &'a Slots,
    names: &'a [String],
    buffers: &'a [Buffer],
}
impl Bindings<'_> {
    fn resolve(&self, arg: &Arg) -> Result<Buffer, Error> {
        match *arg {
            Arg::Slot { input } => self
                .slots
                .get(self.names.get(input).ok_or(BAD)?)
                .copied()
                .ok_or(BAD),
            Arg::View {
                buffer,
                offset,
                nbytes,
            } => self.buffers.get(buffer).ok_or(BAD)?.view(offset, nbytes),
        }
    }
    fn compile<B: RuntimeBus>(
        &self,
        gpu: &mut Gpu<B>,
        programs: &BTreeMap<Span, Program>,
        h: &Header,
    ) -> Result<Batch, Error> {
        let mut launches = Vec::new();
        for (index, c) in h.calls.iter().enumerate() {
            match c {
                Call::Program {
                    target,
                    lib,
                    args,
                    global_size,
                    local_size,
                } => {
                    if target.arch != "gfx1200"
                        || target.device != "AMD"
                        || target.interface != "USB"
                    {
                        return Err(BAD);
                    }
                    launches.push(Launch {
                        program: programs.get(lib).ok_or(BAD)?,
                        buffers: args
                            .iter()
                            .map(|a| self.resolve(a))
                            .collect::<Result<_, _>>()?,
                        global: *global_size,
                        local: *local_size,
                    });
                }
                // The leading NPY copy is folded into the host upload.
                Call::Copy { args }
                    if index == 0
                        && h.legacy()
                        && matches!(
                            args.as_slice(),
                            [
                                Arg::View {
                                    buffer: 0,
                                    offset: 0,
                                    ..
                                },
                                Arg::Slot { input: 4 }
                            ]
                        ) => {}
                _ => return Err(BAD),
            }
        }
        gpu.batch(&launches)
    }
}
pub struct Runner<B: RuntimeBus> {
    gpu: Gpu<B>,
    batches: Vec<Batch>,
    phase: usize,
    slots: Slots,
    warp: Option<Warp>,
    previous: Vec<u8>,
    packed: Vec<u8>,
    startup_frames: u8,
    timing: crate::worker_timing::Timing,
}
fn alloc<B: RuntimeBus>(gpu: &mut Gpu<B>, size: u64) -> Result<Buffer, Error> {
    gpu.allocate(size, BufferOptions::default())?.view(0, size)
}
fn camera_options(has_warp: bool) -> Options {
    if has_warp {
        Options::camera_uploads()
    } else {
        // Legacy plans have a single packed input and no separate warp.
        Options::default()
    }
}

impl Prepared {
    pub fn gpu_options(&self) -> Options {
        camera_options(self.warp.is_some())
    }

    pub fn load<B: RuntimeBus>(mut self, mut gpu: Gpu<B>) -> Result<Runner<B>, Error> {
        if gpu.properties.target != [12, 0, 0] {
            return Err(BAD);
        }
        let h = &self.header;
        let mut buffers = Vec::new();
        for b in &h.buffers {
            let buf = alloc(&mut gpu, b.nbytes)?;
            if let Some([mut pos, end]) = b.init {
                if end - pos != b.nbytes {
                    return Err(BAD);
                }
                while pos < end {
                    let next = end.min(pos + (4 << 20));
                    let bytes = read(&mut self.file, self.base, [pos, next])?;
                    gpu.upload_buffered(buf.view(b.nbytes - (end - pos), next - pos)?, &bytes)?;
                    mark("upload_weights");
                    pos = next;
                }
            }
            buffers.push(buf);
        }
        let mut programs = BTreeMap::new();
        for (span, code) in self.libraries {
            programs.insert(span, gpu.load_program(&code)?);
        }
        let names = h.names()?;
        let mut slots = Slots::new();
        for (name, s) in names.iter().zip(&h.inputs) {
            let buf = if name == "packed_npy_inputs" {
                buffers[0].view(0, s.bytes()?)?
            } else {
                alloc(&mut gpu, s.bytes()?)?
            };
            slots.insert(name.clone(), buf);
        }
        let warp = if let Some(desc) = self.warp {
            Some(Warp::load(&desc, &mut gpu, slots["new_img"])?)
        } else {
            let output = Bindings {
                slots: &slots,
                names: &names,
                buffers: &buffers,
            }
            .resolve(h.returns.tensors.first().ok_or(BAD)?)?;
            slots.insert("outputs".into(), output);
            None
        };
        let mut batches = Vec::new();
        let mut phase_slots = slots.clone();
        for phase in 0..if h.legacy() { 1 } else { 2 } {
            if phase == 1 {
                for state in ["state_img_q", "state_desire_q", "state_feat_q"] {
                    let next = format!("next_{state}");
                    phase_slots.insert(state.into(), slots[&next]);
                    phase_slots.insert(next, slots[state]);
                }
            }
            batches.push(
                Bindings {
                    slots: &phase_slots,
                    names: &names,
                    buffers: &buffers,
                }
                .compile(&mut gpu, &programs, h)?,
            );
        }
        let mut r = Runner {
            gpu,
            batches,
            phase: 0,
            slots,
            warp,
            previous: vec![0; (self.info.output_count - 2068) * 4],
            packed: Vec::new(),
            startup_frames: 0,
            timing: Default::default(),
        };
        r.validate(
            &h.check,
            &mut self.file,
            self.base,
            self.reference_nan_prefix,
        )?;
        r.reset()?;
        Ok(r)
    }
}

// The first BMRLNAP export contains NaNs in exactly these reference
// lanes for both randomized test vectors. Never allow them in live output.
pub(super) fn compare(actual: &[u8], expected: &[u8], image: bool, nan_prefix: usize) -> bool {
    if actual.len() != expected.len() || nan_prefix > actual.len() / 4 {
        return false;
    }
    if image {
        return actual == expected;
    }
    actual.len().is_multiple_of(4)
        && actual
            .chunks_exact(4)
            .zip(expected.chunks_exact(4))
            .enumerate()
            .all(|(i, (a, b))| {
                let x = f32::from_le_bytes(a.try_into().unwrap());
                let y = f32::from_le_bytes(b.try_into().unwrap());
                if i < nan_prefix {
                    return x.is_nan() && y.is_nan();
                }
                x.is_finite() && y.is_finite() && (x - y).abs() <= 1e-3 + 1e-3 * y.abs()
            })
}
impl<B: RuntimeBus> Runner<B> {
    fn validate(
        &mut self,
        check: &Check,
        file: &mut File,
        base: u64,
        reference_nan_prefix: usize,
    ) -> Result<(), Error> {
        for (path, t, _) in &check.inputs {
            let target = *self.slots.get(path.last().ok_or(BAD)?).ok_or(BAD)?;
            let data = read(file, base, t.data)?;
            if target.size() != data.len() as u64 {
                return Err(BAD);
            }
            self.gpu.upload(target, &data)?;
        }
        self.gpu.submit_batch(&self.batches[0])?;
        let names = [
            "outputs",
            "next_state_img_q",
            "next_state_desire_q",
            "next_state_feat_q",
        ];
        if check.outputs.len() != if self.warp.is_some() { 4 } else { 1 } {
            return Err(BAD);
        }
        for (name, t) in names.iter().zip(&check.outputs) {
            let buf = self.slots[*name];
            let expected = read(file, base, t.data)?;
            let actual = self.gpu.download(buf, buf.size() as usize)?;
            if !compare(
                &actual,
                &expected,
                *name == "next_state_img_q",
                if *name == "outputs" {
                    reference_nan_prefix
                } else {
                    0
                },
            ) {
                return Err(Error::Protocol(format!(
                    "SPTGPLN1 reference mismatch: {name}"
                )));
            }
        }
        Ok(())
    }
}
impl<B: RuntimeBus> Runtime for Runner<B> {
    fn reset(&mut self) -> Result<(), Error> {
        self.phase = 0;
        self.startup_frames = 0;
        self.timing = Default::default();
        self.previous.fill(0);
        for buf in self.slots.values() {
            self.gpu.upload(*buf, &vec![0; buf.size() as usize])?;
        }
        self.gpu.synchronize()
    }
    fn run(&mut self, packed: &[u8], info: &Info, output: &mut [u8]) -> Result<(), Error> {
        let frames = packed
            .get(info.layout["img"].offset..info.input_bytes)
            .ok_or(BAD)?;
        let tfm = packed.get(..72).ok_or(BAD)?;
        let controls = ["desire", "traffic_convention", "action_t"];
        let started = std::time::Instant::now();
        let image;
        let upload;
        mark("input_upload");
        if let Some(warp) = &self.warp {
            upload = warp.run_timed(&mut self.gpu, frames, tfm)?;
            image = started.elapsed();
            mark("input_upload");
            for name in controls {
                self.gpu
                    .upload(self.slots[name], info.input(packed, name)?)?;
            }
        // Keep optional fidx and behavior_cond at the host default of zero.
        } else {
            self.packed.clear();
            self.packed.extend_from_slice(tfm);
            for name in controls {
                self.packed.extend_from_slice(info.input(packed, name)?);
            }
            self.packed.extend_from_slice(&self.previous);
            self.packed.extend_from_slice(frames);
            let dest = self.slots["packed_npy_inputs"];
            if self.packed.len() != dest.size() as usize {
                return Err(BAD);
            }
            self.gpu.upload(dest, &self.packed)?;
            image = started.elapsed();
            upload = image;
        }
        let inputs = started.elapsed();
        mark("model_call");
        self.gpu.submit_batch(&self.batches[self.phase])?;
        let submitted = started.elapsed();
        mark("output_read");
        let source = self.slots["outputs"];
        if output.len() != source.size() as usize {
            return Err(BAD);
        }
        output.copy_from_slice(&self.gpu.download(source, output.len())?);
        if output
            .chunks_exact(4)
            .any(|v| !f32::from_le_bytes(v.try_into().unwrap()).is_finite())
        {
            return Err(Error::Contract("nonfinite SPT output"));
        }
        if self.warp.is_none() {
            self.previous
                .copy_from_slice(&output[2066 * 4..output.len() - 8]);
        }
        self.phase = (self.phase + 1) % self.batches.len();
        // submit_batch is asynchronous. The read includes the GPU wait.
        let stages = [
            image,
            inputs - image,
            submitted - inputs,
            started.elapsed() - submitted,
        ];
        // A slow candidate can be refused by the probe before a full window.
        if self.startup_frames < 5 {
            self.startup_frames += 1;
            eprintln!(
                "eGPU worker backend=spt checkpoint={} frame={} upload_us={} warp_us={} inputs_us={} submit_us={} output_us={}",
                info.checkpoint, self.startup_frames, upload.as_micros(),
                (image - upload).as_micros(), stages[1].as_micros(), stages[2].as_micros(), stages[3].as_micros()
            );
        } else if let Some(summary) = self.timing.record(stages) {
            eprintln!("{summary} backend=spt checkpoint={}", info.checkpoint);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_separate_warp_plans_request_staged_camera_uploads() {
        let warp = camera_options(true);
        assert!(warp.double_buffer_weights && warp.bulk_compute && !warp.disable_copy);
        let packed = camera_options(false);
        assert!(!packed.double_buffer_weights && !packed.bulk_compute);
    }

    #[test]
    fn reference_rejects_nonfinite_or_wrong_values() {
        let nan = f32::NAN.to_le_bytes();
        let zero = 0f32.to_le_bytes();
        assert!(compare(&nan, &nan, false, 1));
        assert!(!compare(&nan, &nan, false, 0));
        assert!(!compare(&zero, &nan, false, 1));
        assert!(!compare(&zero, &1f32.to_le_bytes(), false, 0));
        assert!(!compare(&zero, &f32::INFINITY.to_le_bytes(), false, 0));
        assert!(!compare(&[0], &[1], true, 0));
        assert!(compare(&zero, &0.0001f32.to_le_bytes(), false, 0));
    }
}
