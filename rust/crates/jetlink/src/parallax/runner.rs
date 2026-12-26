//! Port of `openpilot/selfdrive/modeld/parallax/runner.py` and `jetlink/parallax_wire.py:HostPolicy`.
use super::{
    context::Context,
    head::{Head, HeadInputs, Plan},
    FULL_OUTPUTS, MOTION_FLOATS, PREFIX_FLOATS, REPLY_FLOATS, STOCK_OUTPUTS,
};
use crate::Error;
use openpilot_modeld::{parse::sigmoid, polyfit::path_coefficients};

pub const MIN_SPEED: f64 = 1.0;
const K2_LOW: f64 = 3.0;
const K2_HIGH: f64 = 5.0;
const PLAN_REFERENCE: f64 = 1.75;
pub const MIN_ACCEL: f64 = -3.5;
pub const MAX_ACCEL: f64 = 2.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Forecast {
    /// Acceleration, yaw rate (deg/s), twice curvature (deg/m), lateral position, speed change, heading change (deg).
    pub prediction: [f32; 6],
    pub acceleration: f64,
    pub curvature: f64,
    pub should_stop: bool,
    pub source_frame: u64,
    pub source_timestamp_ns: u64,
    pub scene: [f32; super::SCENE_SIZE],
    pub blinker: [[f32; 2]; 6],
    pub reverse: [f32; 6],
    pub distance_plan: super::head::DistancePlan,
    /// Rear-axle prediction, kept local.
    pub plan: Plan,
}

impl Forecast {
    /// Recover forward distance from midpoint headings, then move to Big's reference point.
    #[must_use]
    pub fn ui_distance_plan(&self) -> [[f32; 5]; 10] {
        let (mut last_distance, mut last_heading, mut x) = (0., 0., 0.);
        self.distance_plan.map(|[distance, y, angle, time]| {
            let heading = f64::from(angle).to_radians();
            x += (f64::from(distance) - last_distance) * ((heading + last_heading) * 0.5).cos();
            last_heading = heading;
            last_distance = f64::from(distance);
            [
                distance,
                (x + PLAN_REFERENCE * (heading.cos() - 1.)) as f32,
                (f64::from(y) + PLAN_REFERENCE * heading.sin()) as f32,
                angle,
                time,
            ]
        })
    }

    #[must_use]
    pub fn ui_plan(&self) -> Plan {
        self.plan.map(|mut row| {
            let heading = f64::from(row[5]).to_radians();
            row[1] = (f64::from(row[1]) + PLAN_REFERENCE * (heading.cos() - 1.0)) as f32;
            row[2] = (f64::from(row[2]) + PLAN_REFERENCE * heading.sin()) as f32;
            row
        })
    }
}

pub struct Taps {
    pub visual: Box<[[f32; 512]; 32]>,
    pub early: Box<[[f32; 24]; 128]>,
    pub off_summary: [f32; 512],
}

/// Mirror `vision/taps.py:unpack`.
pub fn unpack(row: &[f32]) -> Result<Taps, String> {
    if row.len() != FULL_OUTPUTS {
        return Err("Expected one float32 row from the augmented Big network".to_owned());
    }
    if !row.iter().all(|v| v.is_finite()) {
        return Err("Nonfinite camera model output".to_owned());
    }
    let mut visual = Box::new([[0.0_f32; 512]; 32]);
    let vis_slice = &row[2066..18450];
    for r in 0..32 {
        visual[r].copy_from_slice(&vis_slice[r * 512..(r + 1) * 512]);
    }
    let mut early = Box::new([[0.0_f32; 24]; 128]);
    let early_slice = &row[STOCK_OUTPUTS..STOCK_OUTPUTS + 3072];
    for c in 0..128 {
        early[c].copy_from_slice(&early_slice[c * 24..(c + 1) * 24]);
    }
    let mut off_summary = [0.0_f32; 512];
    off_summary.copy_from_slice(&row[STOCK_OUTPUTS + 3072..FULL_OUTPUTS]);
    Ok(Taps {
        visual,
        early,
        off_summary,
    })
}

/// Mirror `runner.py:decode_plan` (`fill_model_msg` + `drivingModelData` float32 rounding).
pub fn decode_plan(row: &[f32]) -> Result<([f64; 4], [[f64; 5]; 2]), String> {
    if row.len() < 1907 {
        return Err("Row too short for plan decoding".to_owned());
    }
    let lane_left_y = f64::from(row[66]);
    let lane_right_y = f64::from(row[132]);
    let lane_left_prob = f64::from(sigmoid(row[528 + 3]));
    let lane_right_prob = f64::from(sigmoid(row[528 + 5]));
    let lanes = [lane_left_y, lane_right_y, lane_left_prob, lane_right_prob];

    let plan_slice = &row[917..917 + 495];
    let plan: [[f32; 15]; 33] =
        std::array::from_fn(|i| std::array::from_fn(|j| plan_slice[i * 15 + j]));
    let coeffs = path_coefficients(&plan);
    let path = [
        std::array::from_fn(|k| f64::from(coeffs[0][k] as f32)),
        std::array::from_fn(|k| f64::from(coeffs[1][k] as f32)),
    ];
    Ok((lanes, path))
}

pub struct ParallaxRunner {
    pub context: Context,
    pub heads: Head,
    audio: Vec<f32>,
}

impl ParallaxRunner {
    pub fn new(max_bridge: u64) -> Result<Self, String> {
        Ok(Self {
            context: Context::new(max_bridge)?,
            heads: Head::new()?,
            audio: Vec::new(),
        })
    }

    pub fn reset(&mut self) {
        self.audio.clear();
        self.context.reset();
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        frame_id: u64,
        timestamp_ns: u64,
        speed: f64,
        curvature: f64,
        left: bool,
        right: bool,
        lanes: Option<[f64; 4]>,
        path: Option<[[f64; 5]; 2]>,
        visual: Box<[[f32; 512]; 32]>,
        early: &[[f32; 24]; 128],
        off_summary: [f32; 512],
        prefix: bool,
        history_only: bool,
    ) -> Result<Option<Forecast>, String> {
        let result = (|| {
            if !speed.is_finite() || !curvature.is_finite() {
                return Err("Invalid measured speed or curvature".to_owned());
            }
            let Some(inputs) = self.context.step_with_output(
                frame_id,
                timestamp_ns,
                speed,
                curvature,
                left,
                right,
                lanes,
                path,
                visual,
                early,
                off_summary,
                prefix,
                !history_only,
            )?
            else {
                return Ok(None);
            };
            if history_only {
                return Ok(None);
            }
            // The history counts reverse as negative metres. The head reads it as standing.
            let speed = speed.max(0.);
            let (prediction, plan, extras) = self.heads.predict_sensors(
                &HeadInputs {
                    x: &inputs.x,
                    valid: &inputs.valid,
                    sig: &inputs.sig,
                    summary: &inputs.summary,
                    grid: &inputs.grid,
                    older: &inputs.older,
                    available: &inputs.available,
                    cells: &inputs.cells,
                    history: &inputs.history,
                },
                speed as f32,
                &inputs.edges,
                &self.audio,
                Some(&inputs),
            )?;
            if !prediction.iter().all(|v| v.is_finite()) {
                return Err("Invalid prediction".to_owned());
            }
            let acceleration = f64::from(prediction[0]).clamp(MIN_ACCEL, MAX_ACCEL);
            // At walking speed column 2 directly predicts twice the desired curvature.
            let blend = ((K2_HIGH - speed) / (K2_HIGH - K2_LOW)).clamp(0.0, 1.0);
            let from_yaw = f64::from(prediction[1].to_radians()) / speed.max(MIN_SPEED);
            let from_curvature = f64::from((prediction[2] / 2.0).to_radians());
            let desired_curvature = blend * from_curvature + (1.0 - blend) * from_yaw;
            let should_stop = speed < 0.3 && acceleration < 0.1;
            let source_frame = self
                .context
                .source_frame
                .ok_or_else(|| "missing source frame".to_owned())?;
            let source_timestamp_ns = self
                .context
                .source_timestamp_ns
                .ok_or_else(|| "missing source timestamp".to_owned())?;
            Ok(Some(Forecast {
                prediction,
                acceleration,
                curvature: desired_curvature,
                should_stop,
                source_frame,
                source_timestamp_ns,
                scene: extras.scene,
                blinker: extras.blinker,
                reverse: extras.reverse,
                distance_plan: extras.distance_plan,
                plan,
            }))
        })();
        if result.is_err() {
            self.reset();
        }
        result
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step_output(
        &mut self,
        frame_id: u64,
        timestamp_ns: u64,
        speed: f64,
        curvature: f64,
        left: bool,
        right: bool,
        output: &[f32],
        prefix: bool,
        history_only: bool,
    ) -> Result<Option<Forecast>, String> {
        let unpacked = (|| {
            let taps = unpack(output)?;
            let (lanes, path) = if prefix {
                (None, None)
            } else {
                let (l, p) = decode_plan(output)?;
                (Some(l), Some(p))
            };
            Ok::<_, String>((taps, lanes, path))
        })();
        let (taps, lanes, path) = match unpacked {
            Ok(values) => values,
            Err(err) => {
                self.reset();
                return Err(err);
            }
        };
        self.step(
            frame_id,
            timestamp_ns,
            speed,
            curvature,
            left,
            right,
            lanes,
            path,
            taps.visual,
            &taps.early,
            taps.off_summary,
            prefix,
            history_only,
        )
    }
}

fn frame_id(sample: &[f32]) -> u64 {
    ((sample[4] as u64) << 16) | (sample[5] as u64)
}

/// Pure-Rust port of `jetlink/parallax_wire.py:HostPolicy` for V3 Swift Jetson sessions.
pub struct HostPolicy {
    pub runner: ParallaxRunner,
    next_log_ns: u64,
}

impl HostPolicy {
    pub fn new() -> Result<Self, Error> {
        #[cfg_attr(test, allow(unused_mut))]
        let mut runner =
            ParallaxRunner::new(1).map_err(|_| Error::Contract("Parallax weights/stats"))?;
        // Tests feed frames faster than a camera, so there the side net answers in this thread.
        #[cfg(not(test))]
        {
            runner.context.side_work = super::sidenet::Work::thread()?;
        }
        Ok(Self {
            runner,
            next_log_ns: 0,
        })
    }

    pub fn reset(&mut self) {
        self.runner.reset();
    }

    /// Do the part of `reply` that does not need the Jetson's answer, so it
    /// runs while the Jetson works (`runner.py:prepare_side`). `reply` gives
    /// the same result without this call, only later.
    pub fn prepare(&mut self, sample: &[f32]) {
        if sample.len() == MOTION_FLOATS && sample[10] == 1. {
            self.runner.context.prepare_strips(frame_id(sample));
        }
    }

    pub fn reply(&mut self, row: &[f32], sample: &[f32], traffic: &[f32]) -> [f32; REPLY_FLOATS] {
        self.reply_wide(row, sample, traffic, &[])
    }

    pub(crate) fn reply_wide(
        &mut self,
        row: &[f32],
        sample: &[f32],
        traffic: &[f32],
        wide: &[f32],
    ) -> [f32; REPLY_FLOATS] {
        let mut result = [0.0_f32; REPLY_FLOATS];
        if row.len() >= PREFIX_FLOATS {
            result[..PREFIX_FLOATS].copy_from_slice(&row[..PREFIX_FLOATS]);
        }
        // A timestamped mode-zero sample is passive history. An empty sample resets it.
        if sample.len() == MOTION_FLOATS
            && sample[0] == 0.0
            && sample[6..].iter().all(|&x| x == 0.0)
        {
            if self.runner.context.last_frame_id.is_some() {
                self.reset();
            }
            return result;
        }
        let step_result = (|| -> Result<Option<(f32, Forecast)>, String> {
            if sample.len() != MOTION_FLOATS || !sample.iter().all(|v| v.is_finite()) {
                return Err("Invalid Parallax motion sample".to_owned());
            }
            let mode = sample[0];
            let speed = sample[1];
            let curvature = sample[2];
            let signals = sample[3];
            let valid_limb = |x: f32| x.fract() == 0.0 && (0.0..=65535.0).contains(&x);
            if (mode != 0.0 && mode != 1.0 && mode != 2.0)
                || signals.fract() != 0.0
                || !(0.0..=15.0).contains(&signals)
                || !sample[4..10].iter().copied().all(valid_limb)
            {
                return Err("Invalid Parallax motion sample".to_owned());
            }
            if traffic != [1.0, 0.0] && traffic != [0.0, 1.0] {
                return Err("Invalid traffic convention".to_owned());
            }
            self.runner.context.rhd = traffic[1] != 0.0;
            let frame_id = frame_id(sample);
            let eof = ((sample[6] as u64) << 48)
                | ((sample[7] as u64) << 32)
                | ((sample[8] as u64) << 16)
                | (sample[9] as u64);
            let pixels = &sample[11..6411];
            let mel = &sample[6411..8459];
            let mask = &sample[8459..];
            if !matches!(sample[10], 0.0 | 1.0)
                || (!wide.is_empty() && wide.len() != super::WIDE_WORDS)
                || pixels
                    .iter()
                    .chain(wide)
                    .any(|&x| !valid_limb(x) || (sample[10] == 0. && x != 0.))
                || mask.iter().zip(mel.chunks_exact(128)).any(|(&ok, row)| {
                    !matches!(ok, 0. | 1.) || (ok == 0. && row.iter().any(|&x| x != 0.))
                })
            {
                return Err("Invalid Parallax sensor packet".into());
            }
            if self.runner.context.discontinuous(frame_id, eof)? {
                self.runner.reset();
            }
            if sample[10] == 1. {
                self.runner.context.add_strips(frame_id, pixels, wide)?;
            }
            self.runner.audio.clear();
            if mode != 0.0 && mask.contains(&1.) {
                self.runner.audio.extend_from_slice(&sample[6411..]);
            }
            let bl = signals as u32;
            self.runner.context.blindspot = [(bl & 4) != 0, (bl & 8) != 0];
            let pred = self.runner.step_output(
                frame_id,
                eof,
                f64::from(speed),
                f64::from(curvature),
                (bl & 1) != 0,
                (bl & 2) != 0,
                row,
                false,
                mode == 0.0,
            )?;
            Ok(pred.filter(|_| mode != 0.0).map(|p| (mode, p)))
        })();

        match step_result {
            Ok(Some((mode, pred))) => {
                result[PREFIX_FLOATS] = mode;
                result[PREFIX_FLOATS + 1] = pred.acceleration as f32;
                result[PREFIX_FLOATS + 2] = if mode == 2.0 {
                    pred.curvature as f32
                } else {
                    0.0
                };
                result[super::ACTION_END..super::SCENE_END].copy_from_slice(&pred.scene);
                result[PREFIX_FLOATS + 3] = if pred.should_stop { 1.0 } else { 0.0 };
            }
            Ok(None) => {}
            Err(err) => {
                self.reset();
                result[PREFIX_FLOATS..].fill(0.0);
                let now = crate::now_ns();
                if now >= self.next_log_ns {
                    eprintln!("Discarding Parallax frame: {err}");
                    self.next_log_ns = now.saturating_add(10_000_000_000);
                }
            }
        }
        result
    }
}
