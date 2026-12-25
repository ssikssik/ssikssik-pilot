use crate::camera::Image;
use crate::navigation::{KFrame, NavigationInput, K_PACKED};
use crate::usb_model::{Controls, UsbModel};
use crate::Error;
use openpilot_model_runtime::{
    catalog::{Bundle, Kind},
    qcom::QcomModel,
    CpuModel,
};
use openpilot_modeld::{inputs::PolicyInputs, parse::RawOutputs, prediction::DrivingPrediction};
use openpilot_msgq::{PixelMapping, VisionMetadata};
use std::collections::BTreeMap;

/// Each binding is resolved once. DTR6 keeps the five raw plans in the
/// unmodified output and only moves the parser's view to the winning one.
pub struct Decoder {
    slices: BTreeMap<String, [usize; 2]>,
    multi_plan: Option<usize>,
    count: usize,
}

impl Decoder {
    pub fn new(metadata: &openpilot_model_runtime::catalog::Metadata) -> Result<Self, Error> {
        let mut slices = metadata.output_slices.clone();
        let [start, end] = *slices.get("plan").ok_or(Error::Contract("missing plan"))?;
        let count = metadata
            .output_shapes
            .values()
            .next()
            .and_then(|shape| shape.iter().try_fold(1usize, |a, b| a.checked_mul(*b)))
            .ok_or(Error::Contract("invalid prediction size"))?;
        let dtr6 = metadata.input_shapes.contains_key("lateral_control_params");
        if end > count || end.checked_sub(start) != Some(if dtr6 { 4955 } else { 990 }) {
            return Err(Error::Contract("invalid plan width"));
        }
        if dtr6 {
            // This fork computes curvature from the winning plan. The extra
            // desired_curvature head is only used by the 2024 wrapper.
            slices.remove("desired_curvature");
        }
        Ok(Self {
            slices,
            count,
            multi_plan: dtr6.then_some(start),
        })
    }

    pub fn decode(&mut self, values: &[f32]) -> Result<DrivingPrediction, Error> {
        if values.len() != self.count || !values.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract(
                "invalid model output size or non-finite prediction",
            ));
        }
        if let Some(start) = self.multi_plan {
            let winner = openpilot_jetlink::plan_hypothesis::winner(std::array::from_fn(|i| {
                values[start + i * 991 + 990]
            }));
            let offset = start + winner * 991;
            *self.slices.get_mut("plan").expect("validated plan") = [offset, offset + 990];
        }
        Ok(DrivingPrediction::parse(&RawOutputs::new(
            values,
            &self.slices,
        )?)?)
    }

    pub fn internal_controls(&self, controls: Controls, live_delay: f64) -> Controls {
        if self.multi_plan.is_some() {
            Controls {
                lateral_time: controls.speed.max(0.0),
                longitudinal_time: live_delay + 0.1,
                ..controls
            }
        } else {
            controls
        }
    }
}

enum Backend {
    Cpu(CpuModel),
    // Fields drop in declaration order. Release GPU imports before mappings.
    Qcom(QcomModel, Vec<PixelMapping>),
}

impl Backend {
    /// Bind a camera frame in place on the QCOM GPU; copy it elsewhere.
    fn frame(&mut self, name: &str, image: &Image) -> Result<(), Error> {
        if let Self::Qcom(model, mappings) = self {
            // Cache by live virtual address. A retained mapping cannot be remapped
            // at that address. Limit retention to one road + wide generation.
            if !mappings.iter().any(|m| m.data_address() == image.address()) {
                if mappings.len() >= 2 * PixelMapping::MAX_PER_STREAM {
                    return self.write(name, image.bytes());
                }
                mappings.push(image.mapping().clone());
            }
            // SAFETY: retain before binding, including on partial import failure.
            // The model drops first and the length comes from the same mapping.
            if unsafe { model.bind_input(name, image.address(), image.len()) }.is_ok() {
                return Ok(());
            }
        }
        self.write(name, image.bytes())
    }

    fn write(&mut self, name: &str, bytes: &[u8]) -> Result<(), Error> {
        match self {
            Self::Cpu(model) => model.write_input(name, bytes)?,
            Self::Qcom(model, _) => model.write_input(name, bytes)?,
        }
        Ok(())
    }

    fn execute(&mut self, name: &str) -> Result<(), Error> {
        match self {
            Self::Cpu(model) => model.run_entry(name)?,
            Self::Qcom(model, _) => model.run_entry(name)?,
        }
        Ok(())
    }

    fn read(&self, name: &str, bytes: &mut [u8]) -> Result<(), Error> {
        match self {
            Self::Cpu(model) => model.read_output(name, bytes)?,
            Self::Qcom(model, _) => {
                let source = model.read_output(name)?;
                if source.len() != bytes.len() {
                    return Err(Error::Contract("model output size changed"));
                }
                bytes.copy_from_slice(source);
            }
        }
        Ok(())
    }
}

pub struct DrivingRuntime<'a> {
    bundle: Option<&'a Bundle>,
    spring: Option<SpringFrames>,
    decoder: Decoder,
    backend: Backend,
    pub inputs: PolicyInputs,
    input_bytes: Vec<u8>,
    output_bytes: Vec<u8>,
    output_values: Vec<f32>,
    hidden: [usize; 2],
    /// Image, desire and feature history kept inside the graph (Cheddar):
    /// every call runs the policy, and features are not fed back from here.
    recurrent: bool,
    usb: Option<UsbModel>,
    internal_dirty: bool,
}

/// The internal model a bundle runs, for logs and the web status.
pub fn model_name(bundle: &Bundle) -> &'static str {
    crate::internal_model::identify(bundle).name
}

fn is_recurrent(bundle: &Bundle) -> bool {
    bundle
        .descriptor
        .inputs
        .iter()
        .any(|input| input.name == "state_img_q")
}

const FRAME: usize = 1408 * (768 + 384);

struct SpringFrames {
    pixels: Vec<u8>,
    odd: bool,
}
impl SpringFrames {
    fn new() -> Self {
        Self {
            pixels: vec![0; FRAME * 2],
            odd: false,
        }
    }
    fn bind(
        &mut self,
        backend: &mut Backend,
        main: &Image,
        extra: &Image,
        transforms: [[f32; 9]; 2],
    ) -> Result<(), Error> {
        let mut matrices = [0u8; 72];
        for (dst, value) in matrices
            .chunks_exact_mut(4)
            .zip(transforms.into_iter().flatten())
        {
            if !value.is_finite() {
                return Err(Error::Contract("invalid Scarab transform"));
            }
            dst.copy_from_slice(&value.to_le_bytes());
        }
        for (dst, image) in self.pixels.chunks_exact_mut(FRAME).zip([main, extra]) {
            dst.copy_from_slice(
                image
                    .bytes()
                    .get(..FRAME)
                    .ok_or(Error::Contract("short C4 frame"))?,
            );
        }
        backend.write("transforms", &matrices)?;
        backend.write("frames", &self.pixels)
    }
}

impl<'a> DrivingRuntime<'a> {
    pub fn scarab(base: &std::path::Path) -> Result<Self, Error> {
        let graph = crate::ssikssik::load_scarab(base)?;
        let meta = crate::ssikssik::metadata("scarab")?;
        let hidden = meta.output_slices["hidden_state"];
        let inputs = PolicyInputs::new(hidden[1] - hidden[0])?;
        // SAFETY: only the authenticated graph from load_scarab is allowed.
        let gpu = unsafe { QcomModel::from_bundle(graph, 8)? };
        let mut runtime = Self {
            bundle: None,
            spring: Some(SpringFrames::new()),
            backend: Backend::Qcom(gpu, Vec::new()),
            decoder: Decoder::new(meta)?,
            inputs,
            hidden,
            input_bytes: vec![0; 48],
            output_bytes: vec![0; 10320],
            output_values: vec![0.; 2580],
            recurrent: true,
            usb: None,
            internal_dirty: false,
        };
        runtime.reset_internal()?;
        runtime.backend.write("transforms", &[0; 72])?;
        runtime
            .backend
            .write("frames", &runtime.spring.as_ref().unwrap().pixels)?;
        runtime
            .backend
            .write("packed_npy_inputs", &runtime.input_bytes)?;
        for entry in ["even", "odd", "even"] {
            runtime.backend.execute(entry)?;
            runtime.backend.read("model", &mut runtime.output_bytes)?;
            if runtime
                .output_bytes
                .chunks_exact(4)
                .any(|b| !f32::from_le_bytes(b.try_into().unwrap()).is_finite())
            {
                return Err(Error::Contract("invalid Scarab warmup"));
            }
        }
        runtime.reset_internal()?;
        Ok(runtime)
    }
    /// # Safety
    /// The bundle must contain trusted immutable native kernels satisfying the CPU/QCOM load contracts.
    pub unsafe fn load(bundle: &'a Bundle, priority: u8) -> Result<Self, Error> {
        if bundle.descriptor.kind != Kind::Driving {
            return Err(Error::Contract("driving daemon requires a driving bundle"));
        }
        let hidden = *bundle
            .descriptor
            .metadata
            .output_slices
            .get("hidden_state")
            .ok_or(Error::Contract("missing hidden state"))?;
        let count = hidden[1]
            .checked_sub(hidden[0])
            .ok_or(Error::Contract("invalid hidden state"))?;
        let inputs = PolicyInputs::new(count)?;
        // CD210 takes desire, traffic, action times and the fed-back features
        // (524 values); Cheddar only the first twelve, North Dakota those and
        // v_ego (13, PolicyInputs::recurrent).
        let packed = bundle
            .descriptor
            .inputs
            .iter()
            .find(|input| input.name == "packed_npy_inputs")
            .ok_or(Error::Contract("missing packed policy inputs"))?
            .bytes()?;
        if crate::internal_model::identify(bundle).id == "k-model" {
            // The extra inputs are an image and an Odin command, not features.
            crate::ssikssik::validate("k-model", bundle)?;
            if packed != K_PACKED * 4 {
                return Err(Error::Contract("invalid K-model navigation inputs"));
            }
        } else if packed % 4 != 0
            || packed < 12 * 4
            || packed > inputs.packed().len() * 4
            || (is_recurrent(bundle) && packed > 13 * 4)
        {
            return Err(Error::Contract("invalid packed policy inputs"));
        }
        let output = bundle
            .descriptor
            .outputs
            .iter()
            .find(|output| output.name == "model")
            .ok_or(Error::Contract("missing model output"))?
            .bytes()?;
        if output % 4 != 0 || hidden[1] > output / 4 {
            return Err(Error::Contract("invalid float32 model output"));
        }
        let decoder = Decoder::new(&bundle.descriptor.metadata)?;
        let backend = match bundle.backend.as_str() {
            // SAFETY: the caller guarantees trusted immutable executable kernels.
            "cpu-clang" | "cpu-llvm" => Backend::Cpu(unsafe { CpuModel::load(&bundle.directory) }?),
            // SAFETY: the caller guarantees the QCOM kernel memory contract.
            "qcom-cl" => Backend::Qcom(
                unsafe { QcomModel::load(&bundle.directory, priority) }?,
                Vec::new(),
            ),
            _ => return Err(Error::Contract("unsupported driving backend")),
        };
        Ok(Self {
            bundle: Some(bundle),
            spring: None,
            decoder,
            backend,
            inputs,
            input_bytes: vec![0; packed],
            output_bytes: vec![0; output],
            output_values: vec![0.0; output / 4],
            hidden,
            recurrent: is_recurrent(bundle),
            usb: None,
            internal_dirty: false,
        })
    }

    /// The running model's id, as InternalDrivingModelStatus reports it.
    pub fn model_id(&self) -> &'static str {
        self.bundle.map_or("scarab", |bundle| {
            crate::internal_model::identify(bundle).id
        })
    }

    pub fn reset_internal(&mut self) -> Result<(), Error> {
        match &mut self.backend {
            Backend::Cpu(model) => model.reset_mutable()?,
            Backend::Qcom(model, _) => model.reset_mutable()?,
        }
        if let Some(spring) = &mut self.spring {
            spring.odd = false;
        }
        self.inputs = PolicyInputs::new(self.hidden[1] - self.hidden[0])?;
        self.input_bytes.fill(0);
        self.output_bytes.fill(0);
        self.output_values.fill(0.);
        self.internal_dirty = false;
        Ok(())
    }

    pub fn reset_internal_after_usb(&mut self) -> Result<(), Error> {
        if self.internal_dirty {
            self.reset_internal()?;
        }
        Ok(())
    }

    /// Exercise actual warp, policy and readback, then discard synthetic history.
    pub fn warm_internal(&mut self, image: &Image) -> Result<(), Error> {
        if self.uses_usb() {
            return Err(Error::Contract("warm standby before selecting eGPU"));
        }
        let identity = [1., 0., 0., 0., 1., 0., 0., 0., 1.];
        self.inputs.update(0, false, 0., 0.);
        let result = (|| {
            for _ in 0..3 {
                if self.infer(image, image, [identity; 2], false)?.is_none() {
                    return Err(Error::Contract("internal standby warmup omitted output"));
                }
            }
            Ok(())
        })();
        self.reset_internal()?;
        result
    }

    pub fn validate_frame(&self, metadata: &VisionMetadata) -> Result<(), Error> {
        let Some(bundle) = self.bundle else {
            if (
                metadata.width,
                metadata.height,
                metadata.stride,
                metadata.uv_offset,
            ) != (1344, 760, 1408, 1408 * 768)
                || metadata.len < FRAME
            {
                return Err(Error::Contract("expected comma 4 Scarab camera"));
            }
            return Ok(());
        };
        let descriptor = &bundle.descriptor;
        if [metadata.width, metadata.height] != descriptor.camera.map(|v| v as usize)
            || metadata.stride != descriptor.nv12.stride
            || metadata.uv_offset != descriptor.nv12.stride * descriptor.nv12.y_height
            || metadata.len != descriptor.nv12.bytes
        {
            return Err(Error::Contract(
                "camera layout does not match driving artifact",
            ));
        }
        Ok(())
    }

    pub fn infer(
        &mut self,
        main: &Image,
        extra: &Image,
        transforms: [[f32; 9]; 2],
        prepare_only: bool,
    ) -> Result<Option<DrivingPrediction>, Error> {
        if let Some(usb) = &mut self.usb {
            return usb.infer_with_prepare([main.bytes(), extra.bytes()], transforms, prepare_only);
        }
        if let Some(spring) = &mut self.spring {
            spring.bind(&mut self.backend, main, extra, transforms)?;
        } else {
            self.backend.frame("frame", main)?;
            self.backend.frame("big_frame", extra)?;
            for (name, matrix) in ["tfm", "big_tfm"].into_iter().zip(transforms) {
                let mut bytes = [0; 36];
                for (target, value) in bytes.chunks_exact_mut(4).zip(matrix) {
                    target.copy_from_slice(&value.to_ne_bytes());
                }
                self.backend.write(name, &bytes)?;
            }
        }
        let recurrent = self.inputs.recurrent();
        let packed = if self.input_bytes.len() == K_PACKED * 4 {
            // Do not overwrite map pixel 0 with the optional v_ego input.
            &recurrent[..12]
        } else if self.recurrent {
            &recurrent[..]
        } else {
            self.inputs.packed()
        };
        for (target, value) in self.input_bytes.chunks_exact_mut(4).zip(packed) {
            target.copy_from_slice(&value.to_ne_bytes());
        }
        self.backend.write("packed_npy_inputs", &self.input_bytes)?;
        self.internal_dirty = true;
        if let Some(spring) = &mut self.spring {
            self.backend
                .execute(if spring.odd { "odd" } else { "even" })?;
            spring.odd = !spring.odd;
        } else {
            self.backend.execute("prepare")?;
            // Cheddar advances its whole history inside the graph, so a catch-up
            // call is a complete current-frame policy (carrot's CheddarModelState).
            if prepare_only && !self.recurrent {
                return Ok(None);
            }
            self.backend.execute("policy")?;
        }
        self.backend.read("model", &mut self.output_bytes)?;
        for (value, bytes) in self
            .output_values
            .iter_mut()
            .zip(self.output_bytes.chunks_exact(4))
        {
            *value = f32::from_ne_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        }
        let prediction = self.decoder.decode(&self.output_values)?;
        if !self.recurrent {
            self.inputs
                .set_features(&self.output_values[self.hidden[0]..self.hidden[1]])?;
        }
        Ok(Some(prediction))
    }

    pub fn warp_for_jetlink(
        &mut self,
        main: &Image,
        extra: &Image,
        transforms: [[f32; 9]; 2],
        bytes: &mut [u8],
    ) -> Result<(), Error> {
        if bytes.len() != openpilot_jetlink::contract::WARPED_BYTES {
            return Err(Error::Contract("Jetlink warped buffer size"));
        }
        if let Some(spring) = &mut self.spring {
            spring.bind(&mut self.backend, main, extra, transforms)?;
            self.backend.execute("warp")?;
            self.backend.read("warped", bytes)?;
            return Ok(());
        }
        let bundle = self
            .bundle
            .ok_or(Error::Contract("missing internal graph"))?;
        if bundle.backend != "qcom-cl" || !transforms.as_flattened().iter().all(|v| v.is_finite()) {
            return Err(Error::Contract(
                "Jetlink requires the verified QCOM warp geometry",
            ));
        }
        let warped = bundle
            .descriptor
            .outputs
            .iter()
            .find(|output| output.name == "warped")
            .ok_or(Error::Contract("missing compiled warp output"))?;
        if warped.bytes()? != openpilot_jetlink::contract::WARPED_BYTES {
            return Err(Error::Contract("Jetlink warped shape"));
        }
        self.backend.frame("frame", main)?;
        self.backend.frame("big_frame", extra)?;
        for (name, matrix) in ["tfm", "big_tfm"].into_iter().zip(transforms) {
            let mut bytes = [0; 36];
            for (target, value) in bytes.chunks_exact_mut(4).zip(matrix) {
                target.copy_from_slice(&value.to_ne_bytes());
            }
            self.backend.write(name, &bytes)?;
        }
        self.internal_dirty = true;
        self.backend.execute("prepare")?;
        self.backend.read("warped", bytes)?;
        Ok(())
    }

    pub fn raw_predictions(&self) -> &[u8] {
        self.usb
            .as_ref()
            .map_or(&self.output_bytes, |usb| usb.client.raw_output())
    }
    pub fn update_camera_inputs(
        &mut self,
        mut controls: Controls,
        live_delay: f64,
        navigation: Option<&NavigationInput>,
    ) {
        if let Some(usb) = &mut self.usb {
            usb.update(controls);
            return;
        }
        if self.input_bytes.len() == K_PACKED * 4 {
            let frame = navigation.and_then(NavigationInput::k_frame);
            controls.desire = KFrame::pack(frame.as_ref(), &mut self.input_bytes, controls.desire);
        }
        self.decoder
            .internal_controls(controls, live_delay)
            .apply(&mut self.inputs);
    }
    pub fn enable_usb(&mut self, model: UsbModel) {
        self.usb = Some(model);
    }
    pub fn set_usb_live_frame(&mut self, end_of_frame: f64) {
        if let Some(usb) = &mut self.usb {
            usb.set_live_frame(end_of_frame);
        }
    }
    pub fn uses_usb(&self) -> bool {
        self.usb.is_some()
    }
    pub fn usb_navigation_model(&mut self) -> Option<&mut UsbModel> {
        self.usb
            .as_mut()
            .filter(|model| model.client.info.layout.contains_key("navigation"))
    }
    pub fn disable_usb(&mut self) {
        if let Some(mut usb) = self.usb.take() {
            usb.client.abort();
            usb.controls.apply(&mut self.inputs);
        }
    }
}
