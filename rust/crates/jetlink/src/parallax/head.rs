//! Port of `openpilot/selfdrive/modeld/parallax/heads/v4.py` (V4.2.25).
use super::{
    npz::{NpyArray, NpyData},
    panel::{add_scaled, Panels},
};
use std::collections::HashMap;

const GEOMETRY_BYTES: &[u8] =
    include_bytes!("../../../../../openpilot/selfdrive/modeld/parallax/heads/parallax_v2.npz");
const GEOMETRY_SHA: &str = "45b9986ce9d3df0a8e7a30869aa7e43d773edf1fc9d20ad4bc8162df7f0adbf2";
pub const WEIGHTS_SHA256: &str = "4e49f4939dae55b89e26fe1405ece6fd6cab50d66d7602eb0c2592d4e1f7a5ce";
pub const WEIGHTS_BYTES: &[u8] =
    include_bytes!("../../../../../openpilot/selfdrive/modeld/parallax/heads/parallax_v4.npz");
pub const EXPECTED_SCALE: [f32; 6] = [1.0, 5.0, 1.0, 2.0, 2.0, 10.0];

const MOTION_DIM: usize = 96;
const SIGNAL_COLUMNS: usize = 5 + 80 + 80;
const FEATURES: usize = MOTION_DIM + 16;
const BRANCH_DIM: usize = 128;
const QUERY_DIM: usize = 64;
pub type Plan = [[f32; 6]; 10];
pub type DistancePlan = [[f32; 4]; 10];
pub(super) struct Extras {
    pub scene: [f32; super::SCENE_SIZE],
    pub distance_plan: DistancePlan,
    pub blinker: [[f32; 2]; 6],
    pub reverse: [f32; 6],
}

/// Metres at `horizons` along `heading` (degrees, 0 at 0 s), with straight lines between the points of
/// both. The same sum as in training: 8 steps between two points.
fn distance_driven(
    horizons: &[f32; 10],
    speed: f64,
    speeds: [f32; 10],
    heading: [f32; 10],
) -> [f64; 10] {
    let (mut time, mut before, mut angle, mut distance) = (0., speed, 0., 0.);
    std::array::from_fn(|i| {
        let (end, after, turn) = (
            f64::from(horizons[i]),
            f64::from(speeds[i]),
            f64::from(heading[i]).to_radians(),
        );
        let mean = (0..8)
            .map(|step| {
                let u = (f64::from(step) + 0.5) / 8.;
                (before * (1. - u) + after * u) * (angle * (1. - u) + turn * u).cos()
            })
            .sum::<f64>()
            / 8.;
        distance += mean * (end - time);
        (time, before, angle) = (end, after, turn);
        distance
    })
}

fn sigmoid(x: f32) -> f32 {
    1. / (1. + (-x).exp())
}

struct AuxHead {
    norm: LayerNorm,
    hidden: Linear,
    output: Linear,
}

impl AuxHead {
    fn load(
        map: &HashMap<String, NpyArray>,
        name: &str,
        hidden: usize,
        output: usize,
    ) -> Result<Self, String> {
        Ok(Self {
            norm: take_norm(map, &format!("{name}_head.0"), FEATURES)?,
            hidden: take_linear(map, &format!("{name}_head.1"), hidden, FEATURES, true)?,
            output: take_linear(map, &format!("{name}_head.3"), output, hidden, true)?,
        })
    }

    fn forward(&self, features: &[f32; FEATURES]) -> Vec<f32> {
        let mut norm = [0.; FEATURES];
        self.norm.apply_vec(features, &mut norm);
        let mut hidden = vec![0.; self.hidden.out_dim];
        self.hidden.apply_vec(&norm, &mut hidden);
        hidden.iter_mut().for_each(|v| *v = silu(*v));
        let mut out = vec![0.; self.output.out_dim];
        self.output.apply_vec(&hidden, &mut out);
        out
    }
}

pub(super) const COUNT: usize = 16;
pub(super) const STRIDE: u64 = 8;
const POSITIONS: usize = 32 * (1 + COUNT);

pub(super) struct PastFrame {
    /// 32 outputs over the 128 token components.
    tokens: Panels,
    /// `[32, 32]`, one row per token.
    spatial: Vec<f32>,
}

/// Cache the two linear maps from the training store's half-precision PCA tokens.
/// Each frame is projected once, regardless of how often it is recalled.
struct PastTable {
    mean: [f32; 512],
    proj: Panels,
    /// 128 token queries followed by the constant offset.
    query: Panels,
    qs: Vec<f32>,
    cs: [f32; 32],
}

impl PastTable {
    fn load(map: &HashMap<String, NpyArray>, spatial: &Linear) -> Result<Self, String> {
        let mean = take_fixed::<512>(map, "ctx.past_mean")?;
        let proj = take_f32(map, "ctx.past_proj", &[512, 128])?;
        let grid_mean = take_fixed::<512>(map, "ctx.grid_mean")?;
        let grid_std = take_fixed::<512>(map, "ctx.grid_std")?;
        if grid_std.iter().any(|&s| s <= 0.)
            || take_fixed::<1>(map, "ctx.past_count")? != [COUNT as f32]
            || take_fixed::<1>(map, "ctx.past_stride")? != [(STRIDE / 4) as f32]
        {
            return Err("Unexpected Parallax memory layout".to_owned());
        }
        let c: [f32; 512] = std::array::from_fn(|i| (mean[i] - grid_mean[i]) / grid_std[i]);
        let mut cs = [0.; 32];
        spatial.apply_vec(&c, &mut cs);
        let mut q = vec![0.; 128 * 512];
        let mut qs = vec![0.; 128 * 32];
        for (k, (row, qs)) in q
            .chunks_exact_mut(512)
            .zip(qs.chunks_exact_mut(32))
            .enumerate()
        {
            for i in 0..512 {
                row[i] = proj[i * 128 + k] / grid_std[i];
            }
            spatial.apply_vec(row, qs);
        }
        q.extend_from_slice(&c);
        Ok(Self {
            mean,
            proj: Panels::from_columns(128, 512, &proj),
            query: Panels::from_rows(129, 512, &q),
            qs,
            cs,
        })
    }

    fn frame(&self, grid: &[[f32; 512]; 32]) -> Result<PastFrame, String> {
        use super::f16::{f16_to_f32, f32_to_f16};
        let mut tokens = vec![0.; 32 * 128];
        let mut spatial = Vec::with_capacity(32 * 32);
        for (row, token) in grid.iter().zip(tokens.chunks_exact_mut(128)) {
            let x: [f32; 512] = std::array::from_fn(|i| row[i] - self.mean[i]);
            self.proj.apply(&x, token);
            for t in token.iter_mut() {
                *t = f16_to_f32(f32_to_f16(*t));
                if !t.is_finite() {
                    return Err("Invalid Parallax visual memory".to_owned());
                }
            }
            spatial.extend_from_slice(&add_scaled(self.cs, token, &self.qs));
        }
        Ok(PastFrame {
            tokens: Panels::from_rows(32, 128, &tokens),
            spatial,
        })
    }
}

pub(super) fn past_frame(grid: &[[f32; 512]; 32]) -> Result<PastFrame, String> {
    weights()?.past.frame(grid)
}

pub struct Linear {
    pub out_dim: usize,
    pub in_dim: usize,
    weight: Panels,
    pub bias: Option<Vec<f32>>,
}

impl Linear {
    pub(super) fn apply_vec(&self, input: &[f32], out: &mut [f32]) {
        debug_assert_eq!(input.len(), self.in_dim);
        debug_assert_eq!(out.len(), self.out_dim);
        self.weight.apply(input, out);
        if let Some(bias) = &self.bias {
            for (dst, &b) in out.iter_mut().zip(bias) {
                *dst += b;
            }
        }
    }

    fn apply_rows(&self, rows: usize, input: &[f32], out: &mut [f32]) {
        debug_assert_eq!(input.len(), rows * self.in_dim);
        debug_assert_eq!(out.len(), rows * self.out_dim);
        for r in 0..rows {
            self.apply_vec(
                &input[r * self.in_dim..(r + 1) * self.in_dim],
                &mut out[r * self.out_dim..(r + 1) * self.out_dim],
            );
        }
    }
}

pub struct LayerNorm {
    pub dim: usize,
    pub weight: Vec<f32>,
    pub bias: Vec<f32>,
}

impl LayerNorm {
    pub(super) fn apply_vec(&self, input: &[f32], out: &mut [f32]) {
        debug_assert_eq!(input.len(), self.dim);
        debug_assert_eq!(out.len(), self.dim);
        let n = self.dim as f32;
        let mean = input.iter().copied().sum::<f32>() / n;
        let mut sq = 0.0_f32;
        for (dst, &x) in out.iter_mut().zip(input) {
            let d = x - mean;
            *dst = d;
            sq += d * d;
        }
        let denom = (sq / n + 1.0e-5_f32).sqrt();
        for ((dst, &w), &b) in out.iter_mut().zip(&self.weight).zip(&self.bias) {
            *dst = (*dst / denom) * w + b;
        }
    }
}

pub struct RecentWeights {
    pub position: Vec<f32>, // [4, dim]
    pub embed: Linear,
    pub norm: LayerNorm,
    pub qkv: Linear,
    pub mix: Linear,
    pub dim: usize,
    pub heads: usize,
}

pub struct OccWeights {
    pub mean: [f32; 4],
    pub std: [f32; 4],
    pub center: [f32; 512],
    pub scale: [f32; 512],
    pub(super) w1: Panels, // 512 -> 24
    pub b1: [f32; 24],
    pub position: Vec<f32>, // [32, 24]
    pub(super) w2: Panels,  // 24 -> 11
    pub b2: [f32; 11],
    pub bias: Vec<f32>, // [32, 9]
    pub bins: [f32; 9],
}

pub struct Weights {
    pub scale: [f32; 6],
    pub motion: RecentWeights,
    pub signal: RecentWeights,
    pub summary_1: Linear,
    pub request_0: LayerNorm,
    pub request_1: Linear,
    pub content: Linear,
    pub position: Linear,
    pub spatial_1: Linear,
    pub gridout: Linear,
    pub memoryk: Linear,
    pub memoryv: Linear,
    pub memoryout: Linear,
    pub intent_0: Linear,
    pub intent_2: Linear,
    pub branch_0_0: Linear,
    pub branch_0_2: Linear,
    pub branch_1_0: Linear,
    pub branch_1_2: Linear,
    pub read_0: Linear,
    pub read_1: Linear,
    pub query_0: LayerNorm,
    pub query_1: Linear,
    pub path: Linear,
    pub look: Linear,
    pub mix_1: Linear,
    pub plan_norm: LayerNorm,
    pub plan_hidden: Linear,
    pub plan_out: Linear,
    /// The acceleration and steering requests are read from the plan, 0.25 s ahead.
    request_path: Linear,
    pub plan_horizons: [f32; 10],
    pub plan_mean: [f32; 80],
    pub plan_std: [f32; 80],
    past: PastTable,
    lane: AuxHead,
    lead: AuxHead,
    blink: AuxHead,
    reverse: AuxHead,
    read_score: Vec<f32>, // [4, 36]
    read_bias: [f32; 4],
    read_where: Vec<f32>,
    read_norm: LayerNorm,
    read_out: Linear,
    lane_mean: [f32; 60],
    lane_std: [f32; 60],
    pub occ: OccWeights,
}

pub(super) fn take_f32(
    map: &HashMap<String, NpyArray>,
    name: &str,
    expected_shape: &[usize],
) -> Result<Vec<f32>, String> {
    let arr = map
        .get(name)
        .ok_or_else(|| format!("missing Parallax tensor {name}"))?;
    if arr.shape != expected_shape {
        return Err(format!(
            "unexpected shape for {name}: expected {expected_shape:?}, got {:?}",
            arr.shape
        ));
    }
    match &arr.data {
        NpyData::F32(v) => Ok(v.clone()),
        _ => Err(format!("expected float32 tensor for {name}")),
    }
}

fn take_fixed<const N: usize>(
    map: &HashMap<String, NpyArray>,
    name: &str,
) -> Result<[f32; N], String> {
    let v = take_f32(map, name, &[N])?;
    v.try_into()
        .map_err(|_| format!("invalid length for {name}"))
}

pub(super) fn take_linear(
    map: &HashMap<String, NpyArray>,
    name: &str,
    out_dim: usize,
    in_dim: usize,
    has_bias: bool,
) -> Result<Linear, String> {
    let weight = take_f32(map, &format!("{name}.weight"), &[1, out_dim, in_dim])?;
    let bias = if has_bias {
        Some(take_f32(map, &format!("{name}.bias"), &[1, out_dim])?)
    } else {
        None
    };
    Ok(Linear {
        out_dim,
        in_dim,
        weight: Panels::from_rows(out_dim, in_dim, &weight),
        bias,
    })
}

pub(super) fn take_norm(
    map: &HashMap<String, NpyArray>,
    name: &str,
    dim: usize,
) -> Result<LayerNorm, String> {
    Ok(LayerNorm {
        dim,
        weight: take_f32(map, &format!("{name}.weight"), &[1, dim])?,
        bias: take_f32(map, &format!("{name}.bias"), &[1, dim])?,
    })
}

fn take_recent(
    map: &HashMap<String, NpyArray>,
    prefix: &str,
    in_dim: usize,
    dim: usize,
    heads: usize,
) -> Result<RecentWeights, String> {
    Ok(RecentWeights {
        position: take_f32(map, &format!("{prefix}.position"), &[1, 1, 4, dim])?,
        embed: take_linear(map, &format!("{prefix}.embed"), dim, in_dim, true)?,
        norm: take_norm(map, &format!("{prefix}.norm"), dim)?,
        qkv: take_linear(map, &format!("{prefix}.qkv"), 3 * dim, dim, true)?,
        mix: take_linear(map, &format!("{prefix}.mix"), dim, dim, true)?,
        dim,
        heads,
    })
}

pub(super) fn load_weights_from_map(map: &HashMap<String, NpyArray>) -> Result<Weights, String> {
    let geometry = super::npz::load_npz(GEOMETRY_BYTES, GEOMETRY_SHA)?;
    let scale = take_fixed::<6>(map, "scale")?;
    if scale != EXPECTED_SCALE {
        return Err("Unexpected Parallax model identity".to_owned());
    }
    for (name, arr) in map {
        match &arr.data {
            NpyData::F32(v) if v.iter().all(|x| x.is_finite()) => {}
            _ => return Err(format!("Invalid Parallax parameter {name}")),
        }
    }

    // This pinned head uses the training mean for every motion column.
    if take_f32(map, "ctx.motion_mask", &[1, 4, 40])?
        .iter()
        .any(|&v| v != 0.)
    {
        return Err("Unexpected Parallax motion mask".to_owned());
    }
    // The plan of these weights holds the real speeds.
    take_f32(map, "plan_own_speed", &[1])?;
    let spatial_1 = take_linear(map, "spatial.1", 32, 512, false)?;
    Ok(Weights {
        scale,
        motion: take_recent(map, "motion", 40, MOTION_DIM, 3)?,
        signal: take_recent(map, "signal", SIGNAL_COLUMNS, 16, 2)?,
        summary_1: take_linear(map, "summary.1", MOTION_DIM, 64, false)?,
        request_0: take_norm(map, "request.0", FEATURES)?,
        request_1: take_linear(map, "request.1", 32, FEATURES, true)?,
        content: take_linear(map, "content", 4096, 32, false)?,
        position: take_linear(map, "position", POSITIONS * 8, 32, true)?,
        past: PastTable::load(map, &spatial_1)?,
        spatial_1,
        lane: AuxHead::load(map, "lane", 256, 64)?,
        lead: AuxHead::load(map, "lead", 256, 75)?,
        blink: AuxHead::load(map, "blink", 128, 12)?,
        reverse: AuxHead::load(map, "reverse", 64, 6)?,
        read_score: take_f32(map, "read_score.weight", &[1, 4, 36])?,
        read_bias: take_f32(map, "read_score.bias", &[1, 4])?
            .try_into()
            .map_err(|_| "invalid length for read_score.bias".to_owned())?,
        read_where: take_f32(map, "read_where", &[1, 4, 8, 343])?,
        read_norm: take_norm(map, "read_out.0", 324)?,
        read_out: take_linear(map, "read_out.2", MOTION_DIM, 324, false)?,
        lane_mean: take_fixed(map, "lane_mean")?,
        lane_std: take_fixed(map, "lane_std")?,
        gridout: take_linear(map, "gridout", MOTION_DIM, 256, false)?,
        memoryk: take_linear(map, "memoryk", 32, 72, true)?,
        memoryv: take_linear(map, "memoryv", 24, 72, true)?,
        memoryout: take_linear(map, "memoryout", MOTION_DIM, 24, false)?,
        intent_0: take_linear(map, "intent.0", 64, FEATURES, true)?,
        intent_2: take_linear(map, "intent.2", 16, 64, true)?,
        branch_0_0: take_linear(map, "branch.0.0", BRANCH_DIM, FEATURES, true)?,
        branch_0_2: take_linear(map, "branch.0.2", MOTION_DIM, BRANCH_DIM, true)?,
        branch_1_0: take_linear(map, "branch.1.0", BRANCH_DIM, FEATURES, true)?,
        branch_1_2: take_linear(map, "branch.1.2", MOTION_DIM, BRANCH_DIM, true)?,
        read_0: take_linear(map, "read.0", 3, MOTION_DIM, true)?,
        read_1: take_linear(map, "read.1", 3, MOTION_DIM, true)?,
        query_0: take_norm(map, "query.0", FEATURES)?,
        query_1: take_linear(map, "query.1", QUERY_DIM, FEATURES, true)?,
        path: take_linear(map, "path", QUERY_DIM, 6, false)?,
        look: take_linear(map, "look", 144, QUERY_DIM, true)?,
        mix_1: take_linear(map, "mix.1", MOTION_DIM, 144, false)?,
        plan_norm: take_norm(map, "plan_head.0", FEATURES)?,
        plan_hidden: take_linear(map, "plan_head.1", 256, FEATURES, true)?,
        plan_out: take_linear(map, "plan_head.3", 80, 256, true)?,
        request_path: take_linear(map, "request_path", 2, 80, true)?,
        plan_horizons: take_fixed::<10>(map, "plan_horizons")?,
        plan_mean: take_fixed::<80>(map, "plan_mean")?,
        plan_std: take_fixed::<80>(map, "plan_std")?,
        occ: OccWeights {
            mean: take_fixed::<4>(&geometry, "occ.mean")?,
            std: take_fixed::<4>(&geometry, "occ.std")?,
            center: take_fixed::<512>(&geometry, "occ.center")?,
            scale: take_fixed::<512>(&geometry, "occ.scale")?,
            w1: Panels::from_columns(24, 512, &take_f32(&geometry, "occ.w1", &[512, 24])?),
            b1: take_fixed::<24>(&geometry, "occ.b1")?,
            position: take_f32(&geometry, "occ.position", &[32, 24])?,
            w2: Panels::from_columns(11, 24, &take_f32(&geometry, "occ.w2", &[24, 11])?),
            b2: take_fixed::<11>(&geometry, "occ.b2")?,
            bias: take_f32(&geometry, "occ.bias", &[32, 9])?,
            bins: take_fixed::<9>(&geometry, "occ.bins")?,
        },
    })
}

pub(crate) fn load_weights_from(bytes: &[u8]) -> Result<Weights, String> {
    let map = super::npz::load_npz(bytes, WEIGHTS_SHA256)?;
    load_weights_from_map(&map)
}

pub(crate) fn weights() -> Result<&'static Weights, String> {
    super::assets().map(|assets| &assets.weights)
}

#[inline]
pub(super) fn silu(x: f32) -> f32 {
    x / (1.0 + (-x).exp())
}

pub(super) fn softmax_in_place(values: &mut [f32]) {
    let mut max = f32::NEG_INFINITY;
    for &v in values.iter() {
        if v > max {
            max = v;
        }
    }
    let mut sum = 0.0_f32;
    for v in values.iter_mut() {
        let e = (*v - max).exp();
        *v = e;
        sum += e;
    }
    for v in values.iter_mut() {
        *v /= sum;
    }
}

pub struct HeadInputs<'a> {
    pub x: &'a [[f32; 40]; 4],
    pub valid: &'a [bool; 4],
    pub sig: &'a [[f32; 5]; 4],
    pub summary: &'a [f32; 64],
    pub grid: &'a [[f32; 512]; 32],
    pub older: &'a [[f32; 72]; 6],
    pub available: &'a [bool; 6],
    pub cells: &'a [[[f32; 36]; 128]; 8],
    pub history: &'a [bool; 8],
}

pub struct Head {
    w: &'static Weights,
}

impl Head {
    pub fn new() -> Result<Self, String> {
        Ok(Self { w: weights()? })
    }

    fn recent(w: &RecentWeights, input: &[f32], valid: &[bool; 4]) -> Vec<f32> {
        let dim = w.dim;
        let heads = w.heads;
        let head_dim = dim / heads;
        let scale = (head_dim as f32).sqrt();

        let mut z = vec![0.0_f32; 4 * dim];
        w.embed.apply_rows(4, input, &mut z);
        for (dst, &pos) in z.iter_mut().zip(&w.position) {
            *dst += pos;
        }

        let mut normed = vec![0.0_f32; 4 * dim];
        for t in 0..4 {
            w.norm.apply_vec(
                &z[t * dim..(t + 1) * dim],
                &mut normed[t * dim..(t + 1) * dim],
            );
        }

        let mut qkv = vec![0.0_f32; 4 * 3 * dim];
        w.qkv.apply_rows(4, &normed, &mut qkv);

        let mut prior = vec![0.0_f32; dim];
        for h in 0..heads {
            let q_off = h * head_dim;
            let q = &qkv[q_off..q_off + head_dim];
            let mut score = [0.0_f32; 4];
            for t in 0..4 {
                if !valid[t] {
                    score[t] = f32::NEG_INFINITY;
                    continue;
                }
                let k_off = t * 3 * dim + dim + h * head_dim;
                let k = &qkv[k_off..k_off + head_dim];
                let mut dot = 0.0_f32;
                for (&qv, &kv) in q.iter().zip(k) {
                    dot += qv * kv;
                }
                score[t] = dot / scale;
            }
            softmax_in_place(&mut score);
            let dst = &mut prior[h * head_dim..(h + 1) * head_dim];
            for t in 0..4 {
                let a = score[t];
                if a == 0.0 {
                    continue;
                }
                let v_off = t * 3 * dim + 2 * dim + h * head_dim;
                let v = &qkv[v_off..v_off + head_dim];
                for (d, &vv) in dst.iter_mut().zip(v) {
                    *d += a * vv;
                }
            }
        }

        let mut mixed = vec![0.0_f32; dim];
        w.mix.apply_vec(&prior, &mut mixed);
        for i in 0..dim {
            mixed[i] += z[i];
        }
        mixed
    }

    fn decode(
        &self,
        motion: &[f32; MOTION_DIM],
        signal: &[f32; 16],
    ) -> ([f32; FEATURES], [f32; 6]) {
        let mut pair = [0.0_f32; FEATURES];
        pair[..MOTION_DIM].copy_from_slice(motion);
        pair[MOTION_DIM..].copy_from_slice(signal);

        let mut intent_h = [0.0_f32; 64];
        self.w.intent_0.apply_vec(&pair, &mut intent_h);
        for v in &mut intent_h {
            *v = silu(*v);
        }
        let mut intent = [0.0_f32; 16];
        self.w.intent_2.apply_vec(&intent_h, &mut intent);
        for i in 0..16 {
            intent[i] += signal[i];
        }

        let mut features = [0.0_f32; FEATURES];
        features[..MOTION_DIM].copy_from_slice(motion);
        features[MOTION_DIM..].copy_from_slice(&intent);

        let mut out = [0.0_f32; 6];
        for (i, (b0, b2, read)) in [
            (&self.w.branch_0_0, &self.w.branch_0_2, &self.w.read_0),
            (&self.w.branch_1_0, &self.w.branch_1_2, &self.w.read_1),
        ]
        .into_iter()
        .enumerate()
        {
            let mut h = [0.0_f32; BRANCH_DIM];
            b0.apply_vec(&features, &mut h);
            for v in &mut h {
                *v = silu(*v);
            }
            let mut branch = [0.0_f32; MOTION_DIM];
            b2.apply_vec(&h, &mut branch);
            for k in 0..MOTION_DIM {
                branch[k] += motion[k];
            }
            read.apply_vec(&branch, &mut out[i * 3..(i + 1) * 3]);
        }
        (features, out)
    }

    pub fn predict(&self, inputs: &HeadInputs<'_>) -> Result<[f32; 6], String> {
        self.predict_with_plan(inputs, 0.0)
            .map(|(forecast, _)| forecast)
    }

    pub fn predict_with_plan(
        &self,
        inputs: &HeadInputs<'_>,
        speed: f32,
    ) -> Result<([f32; 6], Plan), String> {
        self.predict_sensors(
            inputs,
            speed,
            &std::array::from_fn(|_| Vec::new()),
            &[],
            None,
        )
        .map(|(prediction, plan, _)| (prediction, plan))
    }

    pub(super) fn predict_sensors(
        &self,
        inputs: &HeadInputs<'_>,
        speed: f32,
        edges: &[Vec<[f32; 36]>; 8],
        audio: &[f32],
        context: Option<&super::context::ContextOutput>,
    ) -> Result<([f32; 6], Plan, Extras), String> {
        if !inputs.valid[0] || !inputs.history[0] {
            return Err("Current motion and visual slots are required".to_owned());
        }
        let all_finite = inputs.x.iter().flatten().all(|v| v.is_finite())
            && inputs.sig.iter().flatten().all(|v| v.is_finite())
            && inputs.summary.iter().all(|v| v.is_finite())
            && inputs.grid.iter().flatten().all(|v| v.is_finite())
            && inputs.older.iter().flatten().all(|v| v.is_finite())
            && inputs
                .cells
                .iter()
                .flatten()
                .flatten()
                .all(|v| v.is_finite());
        if !all_finite {
            return Err("Nonfinite Parallax head input".to_owned());
        }

        // ctx.motion_mask is validated once at load. Validity still gates attention.
        let x_flat = [0.0_f32; 4 * 40];
        let motion_recent = Self::recent(&self.w.motion, &x_flat, inputs.valid);
        let mut summary_proj = [0.0_f32; MOTION_DIM];
        self.w
            .summary_1
            .apply_vec(inputs.summary, &mut summary_proj);
        let mut motion = [0.0_f32; MOTION_DIM];
        for i in 0..MOTION_DIM {
            motion[i] = motion_recent[i] + 0.18 * summary_proj[i];
        }

        let mut sig_flat = [0.0_f32; 4 * SIGNAL_COLUMNS];
        let [lamps, blindspots] = context.map_or_else(
            || [super::context::Lamps::default().columns(); 2],
            |ctx| ctx.signals,
        );
        for (dst, row) in sig_flat.chunks_exact_mut(SIGNAL_COLUMNS).zip(inputs.sig) {
            dst[..5].copy_from_slice(row);
            dst[5..85].copy_from_slice(&lamps);
            dst[85..].copy_from_slice(&blindspots);
        }
        let signal_vec = Self::recent(&self.w.signal, &sig_flat, inputs.valid);
        let mut signal = [0.0_f32; 16];
        signal.copy_from_slice(&signal_vec);

        let mut ms = [0.0_f32; FEATURES];
        ms[..MOTION_DIM].copy_from_slice(&motion);
        ms[MOTION_DIM..].copy_from_slice(&signal);
        let mut request = [0.0_f32; FEATURES];
        self.w.request_0.apply_vec(&ms, &mut request);
        let mut ask = [0.0_f32; 32];
        self.w.request_1.apply_vec(&request, &mut ask);
        for v in &mut ask {
            *v = silu(*v);
        }

        let mut content = [0.0_f32; 4096];
        self.w.content.apply_vec(&ask, &mut content);
        let mut pos_scores = [0.0_f32; 8 * POSITIONS];
        let mut recalled = [0.; 256];
        self.w.position.apply_vec(&ask, &mut pos_scores);

        let inv_sqrt_512 = 1.0_f32 / (512.0_f32).sqrt();
        let mut attended_grid = [0.0_f32; 8 * 512];
        let grid = Panels::from_rows(32, 512, inputs.grid.as_flattened());
        for head in 0..8 {
            let c_row = &content[head * 512..(head + 1) * 512];
            let p_row = &pos_scores[head * POSITIONS..(head + 1) * POSITIONS];
            let mut scores = [f32::NEG_INFINITY; POSITIONS];
            let mut dots = [0.0_f32; 32];
            grid.apply(c_row, &mut dots);
            for g in 0..32 {
                scores[g] = dots[g] * inv_sqrt_512 + p_row[g];
            }
            if let Some(ctx) = context {
                let mut query = [0.0_f32; 129];
                self.w.past.query.apply(c_row, &mut query);
                let offset = query[128];
                for (slot, frame) in ctx.past.iter().enumerate() {
                    let Some(frame) = frame else { continue };
                    frame.tokens.apply(&query[..128], &mut dots);
                    for (g, &dot) in dots.iter().enumerate() {
                        let i = (1 + slot) * 32 + g;
                        scores[i] = (dot + offset) * inv_sqrt_512 + p_row[i];
                    }
                }
            }
            softmax_in_place(&mut scores);
            if let Some(ctx) = context {
                let mut out = [0.0_f32; 32];
                for (slot, frame) in ctx.past.iter().enumerate() {
                    let Some(frame) = frame else { continue };
                    let first = (1 + slot) * 32;
                    out = add_scaled(out, &scores[first..first + 32], &frame.spatial);
                }
                recalled[head * 32..(head + 1) * 32].copy_from_slice(&out);
            }
            let dst = &mut attended_grid[head * 512..(head + 1) * 512];
            for g in 0..32 {
                let a = scores[g];
                for (d, &gv) in dst.iter_mut().zip(&inputs.grid[g]) {
                    *d += a * gv;
                }
            }
        }
        let mut spatial_out = [0.0_f32; 256];
        self.w
            .spatial_1
            .apply_rows(8, &attended_grid, &mut spatial_out);
        for (v, r) in spatial_out.iter_mut().zip(recalled) {
            *v += r;
        }
        let mut image = [0.0_f32; MOTION_DIM];
        self.w.gridout.apply_vec(&spatial_out, &mut image);

        // Remote memory with extra null key at index 6 (zero logit and zero value).
        let mut older_flat = [0.0_f32; 6 * 72];
        for (i, row) in inputs.older.iter().enumerate() {
            older_flat[i * 72..(i + 1) * 72].copy_from_slice(row);
        }
        let mut mem_k = [0.0_f32; 6 * 32];
        self.w.memoryk.apply_rows(6, &older_flat, &mut mem_k);
        let mut mem_scores = [0.0_f32; 7];
        for i in 0..6 {
            if !inputs.available[i] {
                mem_scores[i] = f32::NEG_INFINITY;
                continue;
            }
            let k_row = &mem_k[i * 32..(i + 1) * 32];
            let mut dot = 0.0_f32;
            for (&av, &kv) in ask.iter().zip(k_row) {
                dot += av * kv;
            }
            mem_scores[i] = dot / 32.0_f32.sqrt();
        }
        softmax_in_place(&mut mem_scores);
        let mut mem_v = [0.0_f32; 6 * 24];
        self.w.memoryv.apply_rows(6, &older_flat, &mut mem_v);
        let mut mem_weighted = [0.0_f32; 24];
        for i in 0..6 {
            let a = mem_scores[i];
            if a == 0.0 {
                continue;
            }
            let v_row = &mem_v[i * 24..(i + 1) * 24];
            for (d, &vv) in mem_weighted.iter_mut().zip(v_row) {
                *d += a * vv;
            }
        }
        let mut remote = [0.0_f32; MOTION_DIM];
        self.w.memoryout.apply_vec(&mem_weighted, &mut remote);

        let mut root = [0.0_f32; MOTION_DIM];
        for i in 0..MOTION_DIM {
            root[i] = motion[i] + 0.12 * image[i] + 0.10 * remote[i];
        }

        if !audio.is_empty() {
            let sound = super::audio::read(&ask, audio)?;
            for (value, sample) in root.iter_mut().zip(sound) {
                *value += 0.10 * sample;
            }
        }

        if let Some(term) = context.and_then(|ctx| ctx.side_root) {
            for (value, term) in root.iter_mut().zip(term) {
                *value += term;
            }
        }

        // Omit masked cells entirely. The softmax denominator then contains
        // precisely the available Big and side-view cells.
        // Keep original slot indices for read_where even when history has gaps.
        // Upstream order: all forward slots, the newest wide picture, then older strips.
        // Cabin inputs are absent. Their two max-pooling groups stay zero.
        let mut spatial = Vec::with_capacity(8 * 128 + 95 + 7 * 50);
        let mut places = Vec::with_capacity(spatial.capacity());
        let mut read = [0f32; 324];
        read[144..].fill(f32::NEG_INFINITY);
        for side in [false, true] {
            for (slot, extra) in edges.iter().enumerate() {
                if !inputs.history[slot] {
                    continue;
                }
                if !extra.is_empty() && extra.len() != if slot == 0 { 95 } else { 50 } {
                    return Err("invalid Parallax side cell count".into());
                }
                let rows: &[[f32; 36]] = if side { extra } else { &inputs.cells[slot] };
                for (pos, cell) in rows.iter().enumerate() {
                    spatial.push(*cell);
                    places.push(slot * 343 + if side { 128 } else { 0 } + pos);
                    if slot < 2 {
                        let groups = if !side {
                            0..=0
                        } else if slot == 0 {
                            // The centre column contributes to both halves.
                            match pos % 19 {
                                0..=8 => 1..=1,
                                9 => 1..=2,
                                _ => 2..=2,
                            }
                        } else if pos < 25 {
                            1..=1
                        } else {
                            2..=2
                        };
                        for group in groups {
                            for (dst, x) in read[144 + group * 36..].iter_mut().zip(cell) {
                                *dst = dst.max(*x);
                            }
                        }
                    }
                }
            }
        }
        for x in &mut read[144..] {
            if *x == f32::NEG_INFINITY {
                *x = 0.;
            }
        }
        let cells = Panels::from_rows(spatial.len(), 36, spatial.as_flattened());
        let mut scores = vec![0.0_f32; spatial.len()];
        for (h, row) in self.w.read_score.chunks_exact(36).enumerate() {
            cells.apply(row, &mut scores);
            for (score, place) in scores.iter_mut().zip(&places) {
                *score =
                    (*score + self.w.read_bias[h] + self.w.read_where[h * 8 * 343 + place]) * 4.;
            }
            softmax_in_place(&mut scores);
            read[h * 36..(h + 1) * 36].copy_from_slice(&add_scaled(
                [0.0_f32; 36],
                &scores,
                spatial.as_flattened(),
            ));
        }
        let mut unit = [0.; 324];
        self.w.read_norm.apply_vec(&read, &mut unit);
        let mut content = [0.; MOTION_DIM];
        self.w.read_out.apply_vec(&unit, &mut content);
        for (value, term) in root.iter_mut().zip(content) {
            *value += term;
        }
        let (mut features, mut out) = self.decode(&root, &signal);
        for _ in 0..2 {
            let mut q_norm = [0.0_f32; FEATURES];
            self.w.query_0.apply_vec(&features, &mut q_norm);
            let mut q1 = [0.0_f32; QUERY_DIM];
            self.w.query_1.apply_vec(&q_norm, &mut q1);
            let mut p_out = [0.0_f32; QUERY_DIM];
            self.w.path.apply_vec(&out, &mut p_out);
            let mut query = [0.0_f32; QUERY_DIM];
            for i in 0..QUERY_DIM {
                query[i] = silu(q1[i]) + p_out[i];
            }
            let mut rays = [0.0_f32; 144];
            self.w.look.apply_vec(&query, &mut rays);

            let mut view = [0.0_f32; 144];
            for r in 0..4 {
                let ray = &rays[r * 36..(r + 1) * 36];
                cells.apply(ray, &mut scores);
                for score in &mut scores {
                    *score /= 6.;
                }
                softmax_in_place(&mut scores);
                view[r * 36..(r + 1) * 36].copy_from_slice(&add_scaled(
                    [0.0_f32; 36],
                    &scores,
                    spatial.as_flattened(),
                ));
            }
            let mut mix = [0.0_f32; MOTION_DIM];
            self.w.mix_1.apply_vec(&view, &mut mix);
            let mut next_motion = [0.0_f32; MOTION_DIM];
            for i in 0..MOTION_DIM {
                next_motion[i] = root[i] + 0.15 * mix[i];
            }
            (features, out) = self.decode(&next_motion, &signal);
        }

        // The plan reads the final latent state, independently of the control targets.
        let mut normalized = [0.0; FEATURES];
        self.w.plan_norm.apply_vec(&features, &mut normalized);
        let mut hidden = [0.0; 256];
        self.w.plan_hidden.apply_vec(&normalized, &mut hidden);
        let mut path = [0.0; 80];
        self.w.plan_out.apply_vec(&hidden.map(silu), &mut path);
        self.w.request_path.apply_vec(&path, &mut out[..2]);
        if !out.iter().all(|v| v.is_finite()) {
            return Err("Nonfinite Parallax forecast".to_owned());
        }
        let mut scaled = [0.0_f32; 6];
        for i in 0..6 {
            scaled[i] = out[i] * self.w.scale[i];
        }
        let mut plan = [[0.0; 6]; 10];
        for (i, row) in plan.iter_mut().enumerate() {
            row[0] = self.w.plan_horizons[i];
            for (j, dst) in row[1..].iter_mut().enumerate() {
                let k = i * 5 + j;
                *dst = path[k] * self.w.plan_std[k] + self.w.plan_mean[k];
            }
        }
        // The plan's own speed at 0 s gives way to the measured one. The distance follows from the speeds.
        let correction = speed - plan[0][1];
        for row in &mut plan {
            row[3] += correction;
        }
        let distance = distance_driven(
            &self.w.plan_horizons,
            f64::from(speed),
            plan.map(|row| row[3]),
            plan.map(|row| row[5]),
        );
        for (row, distance) in plan.iter_mut().zip(distance) {
            row[1] = distance as f32;
        }
        if !plan.iter().flatten().all(|v| v.is_finite()) {
            return Err("Nonfinite Parallax plan".to_owned());
        }
        let distance_plan = std::array::from_fn(|i| {
            let k = 50 + i * 3;
            let decode = |j: usize| path[j] * self.w.plan_std[j] + self.w.plan_mean[j];
            [
                [5., 10., 20., 30., 45., 60., 80., 100., 150., 200.][i],
                decode(k),
                decode(k + 1),
                decode(k + 2).max(0.).exp_m1(),
            ]
        });
        let blink = self.w.blink.forward(&features);
        let rev = self.w.reverse.forward(&features);
        let blinker = std::array::from_fn(|i| [sigmoid(blink[i * 2]), sigmoid(blink[i * 2 + 1])]);
        let reverse = std::array::from_fn(|i| sigmoid(rev[i]));
        // UI only. Keep the order and units of parallax_wire.SCENE_FIELDS.
        let lane = self.w.lane.forward(&features);
        let lead = self.w.lead.forward(&features);
        let mut scene = [0.; super::SCENE_SIZE];
        scene[..5].copy_from_slice(&[0., 6.75, 18.75, 36.75, 60.75]);
        for i in 0..60 {
            let y = lane[i] * self.w.lane_std[i] + self.w.lane_mean[i];
            scene[if i < 40 { 5 + i } else { 9 + i }] = if (20..40).contains(&i) || i >= 50 {
                y.exp()
            } else {
                y
            };
        }
        for i in 0..4 {
            scene[45 + i] = sigmoid(lane[60 + i]);
        }
        for i in 0..3 {
            scene[69 + i] = sigmoid(lead[25 * i]);
            for j in 0..24 {
                scene[72 + i * 24 + j] = lead[i * 25 + 1 + j] * [50., 5., 10., 3.][j % 4]
                    + if j % 4 == 2 { speed } else { 0. };
            }
        }
        if !scene
            .iter()
            .chain(distance_plan.iter().flatten())
            .chain(blinker.iter().flatten())
            .chain(&reverse)
            .all(|v| v.is_finite())
        {
            return Err("Nonfinite Parallax auxiliary prediction".to_owned());
        }
        Ok((
            scaled,
            plan,
            Extras {
                scene,
                distance_plan,
                blinker,
                reverse,
            },
        ))
    }
}
