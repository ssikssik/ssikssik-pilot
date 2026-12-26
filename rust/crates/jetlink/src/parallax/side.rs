//! V4.2.25 side-strip encoder and geometry, matching heads/edge.py and heads/v4.py.
use super::head::take_f32;
use super::npz::NpyArray;
use super::panel::add_scaled;
use std::collections::HashMap;

pub(super) struct Layer {
    weights: Vec<f32>,
    bias: Vec<f32>,
}

pub(super) fn read(
    archive: &HashMap<String, NpyArray>,
    key: &str,
    shape: &[usize],
) -> Result<Vec<f32>, String> {
    let data = take_f32(archive, key, shape)?;
    if data.iter().all(|v| v.is_finite()) {
        Ok(data)
    } else {
        Err(format!("invalid Parallax side tensor: {key}"))
    }
}

impl Layer {
    pub(super) fn load(
        archive: &HashMap<String, NpyArray>,
        key: &str,
        [cin, cout, k]: [usize; 3],
    ) -> Result<Self, String> {
        let source = read(archive, &format!("{key}.weight"), &[1, cout, cin, k, k])?;
        // Reorder PyTorch OIHW to HWIO for contiguous output-channel accumulation.
        let mut weights = Vec::with_capacity(source.len());
        for pixel in 0..k * k {
            for c in 0..cin {
                for out in 0..cout {
                    weights.push(source[(out * cin + c) * k * k + pixel]);
                }
            }
        }
        Ok(Self {
            weights,
            bias: read(archive, &format!("{key}.bias"), &[1, cout])?,
        })
    }
}

pub(super) struct Encoder {
    layers: Vec<Layer>,
    position: Vec<f32>,
    projection: Vec<f32>,
    bias: Vec<f32>,
    slots: Vec<f32>,
}

#[derive(Default)]
pub(super) struct Scratch {
    input: Vec<f32>,
    a: Vec<f32>,
    b: Vec<f32>,
    c: Vec<f32>,
}

impl Encoder {
    pub(super) fn load_from_map(archive: &HashMap<String, NpyArray>) -> Result<Self, String> {
        let read = |key: &str, shape: &[usize]| read(archive, key, shape);
        // These weights read (brightness - 64) / 64.
        read("side_new.raw", &[1, 1])?;
        let mut layers = vec![];
        for (index, cin, cout, k) in [
            (0, 2, 16, 5),
            (2, 16, 32, 3),
            (4, 32, 32, 3),
            (6, 32, 32, 3),
        ] {
            layers.push(Layer::load(
                archive,
                &format!("side_enc.body.{index}"),
                [cin, cout, k],
            )?);
        }
        Ok(Self {
            layers,
            position: read("side_enc.position", &[1, 1, 50, 32])?,
            projection: read("side_cell.weight", &[1, 28, 32])?,
            bias: read("side_cell.bias", &[1, 28])?,
            slots: read("side_slot", &[1, 1, 8, 1, 28])?,
        })
    }
}

pub(super) fn encoder() -> Result<&'static Encoder, String> {
    super::assets().map(|assets| &assets.side)
}

/// Shape is [pictures, height, width]. Input channels are contiguous.
pub(super) fn conv_into<const IN: usize, const OUT: usize, const K: usize, const STRIDE: usize>(
    input: &[f32],
    [pictures, height, width]: [usize; 3],
    layer: &Layer,
    activate: bool,
    result: &mut Vec<f32>,
) {
    let need = pictures * (height / STRIDE) * (width / STRIDE) * OUT;
    result.clear();
    result.reserve(need);
    for side in 0..pictures {
        for y in 0..height / STRIDE {
            for x in 0..width / STRIDE {
                let mut acc = [0.0f32; OUT];
                for ky in 0..K {
                    let iy = (STRIDE * y + ky).wrapping_sub(K / 2);
                    if iy >= height {
                        continue;
                    }
                    // The taps inside the image are contiguous in both input and weights.
                    let first = (K / 2).saturating_sub(STRIDE * x);
                    let end = K.min(width + K / 2 - STRIDE * x);
                    let start = ((side * height + iy) * width + STRIDE * x + first - K / 2) * IN;
                    acc = add_scaled(
                        acc,
                        &input[start..start + (end - first) * IN],
                        &layer.weights[(ky * K + first) * IN * OUT..],
                    );
                }
                for (v, b) in acc.iter_mut().zip(&layer.bias) {
                    *v += b;
                }
                result.extend_from_slice(&acc);
            }
        }
    }
    if activate {
        silu(result);
    }
}

pub(super) fn silu(values: &mut [f32]) {
    for v in values {
        *v /= 1. + exp(-*v);
    }
}

/// Fill `[2 sides, 80, 80, times]` from `[times, 2 sides, 80, 80]`. The left side is mirrored.
pub(super) fn scale_into(pictures: &[&[u8]], input: &mut Vec<f32>) {
    let times = pictures.len();
    input.clear();
    input.resize(12800 * times, 0.0);
    for (t, frame) in pictures.iter().enumerate() {
        for (side, pixels) in frame.chunks_exact(6400).enumerate() {
            for (row, line) in pixels.chunks_exact(80).enumerate() {
                let start = times * (side * 6400 + row * 80);
                let target = input[start..start + 80 * times].chunks_exact_mut(times);
                if side == 0 {
                    for (dst, &v) in target.rev().zip(line) {
                        dst[t] = (f32::from(v) - 64.) / 64.;
                    }
                } else {
                    for (dst, &v) in target.zip(line) {
                        dst[t] = (f32::from(v) - 64.) / 64.;
                    }
                }
            }
        }
    }
}

/// `e^x` without branches or calls, so whole feature maps are activated with SIMD.
/// Within 2 ulp of the exact value for finite `x` in -87..=88. Beyond that the input is clamped.
#[inline]
fn exp(x: f32) -> f32 {
    const ROUND: f32 = 12_582_912.; // 1.5 * 2^23 leaves the nearest integer in the low bits.
    let x = x.clamp(-87., 88.);
    let shifted = x * std::f32::consts::LOG2_E + ROUND;
    let n = shifted - ROUND;
    let r = x - n * 0.693_359_4 + n * 2.121_944_4e-4;
    let p = 1. / 5040.;
    let p = p * r + 1. / 720.;
    let p = p * r + 1. / 120.;
    let p = p * r + 1. / 24.;
    let p = p * r + 1. / 6.;
    let p = p * r + 0.5;
    let p = p * r + 1.;
    let p = p * r + 1.;
    let exponent = shifted.to_bits().wrapping_sub(ROUND.to_bits());
    p * f32::from_bits(exponent.wrapping_add(127) << 23)
}

pub(super) fn encode_into(
    now: &[u8],
    previous: &[u8],
    scratch: &mut Scratch,
) -> Result<Vec<f32>, String> {
    if now.len() != 12800 || previous.len() != 12800 {
        return Err("invalid side strip size".into());
    }
    let model = encoder()?;
    scale_into(&[now, previous], &mut scratch.input);
    conv_into::<2, 16, 5, 2>(
        &scratch.input,
        [2, 80, 80],
        &model.layers[0],
        true,
        &mut scratch.a,
    );
    conv_into::<16, 32, 3, 2>(
        &scratch.a,
        [2, 40, 40],
        &model.layers[1],
        true,
        &mut scratch.b,
    );
    conv_into::<32, 32, 3, 2>(
        &scratch.b,
        [2, 20, 20],
        &model.layers[2],
        true,
        &mut scratch.c,
    );
    let mut tokens = Vec::new();
    conv_into::<32, 32, 3, 2>(
        &scratch.c,
        [2, 10, 10],
        &model.layers[3],
        false,
        &mut tokens,
    );
    for (v, b) in tokens.iter_mut().zip(&model.position) {
        *v += b;
    }
    Ok(tokens)
}

#[cfg(test)]
pub fn encode(now: &[u8], previous: &[u8]) -> Result<Vec<f32>, String> {
    encode_into(now, previous, &mut Scratch::default())
}

pub fn cells(tokens: &[f32], slot: usize, delta: [f64; 4]) -> Result<Vec<[f32; 36]>, String> {
    if tokens.len() != 1600
        || slot >= 8
        || !tokens.iter().all(|v| v.is_finite())
        || !delta.iter().all(|v| v.is_finite())
    {
        return Err("invalid side cells".into());
    }
    let model = encoder()?;
    let mut result = geometry(delta, false);
    for (row, token) in result.iter_mut().zip(tokens.chunks_exact(32)) {
        for (j, w) in model.projection.chunks_exact(32).enumerate() {
            row[j] = w.iter().zip(token).map(|(x, y)| x * y).sum::<f32>()
                + model.bias[j]
                + model.slots[slot * 28 + j];
        }
    }
    checked(result)
}

/// The newest slot reads the 28 learned columns of its own net (`sidenet`).
pub(super) fn newest_cells(learned: &[f32], delta: [f64; 4]) -> Result<Vec<[f32; 36]>, String> {
    if learned.len() != 95 * 28 || !delta.iter().all(|v| v.is_finite()) {
        return Err("invalid side cells".into());
    }
    let mut result = geometry(delta, true);
    for (row, learned) in result.iter_mut().zip(learned.chunks_exact(28)) {
        row[..28].copy_from_slice(learned);
    }
    checked(result)
}

fn checked(cells: Vec<[f32; 36]>) -> Result<Vec<[f32; 36]>, String> {
    if cells.iter().flatten().all(|v| v.is_finite()) {
        Ok(cells)
    } else {
        Err("non-finite side cells".into())
    }
}

fn geometry([dx, dy, yaw, age]: [f64; 4], wide: bool) -> Vec<[f32; 36]> {
    let mut result = vec![[0f32; 36]; if wide { 95 } else { 50 }];
    for (i, row) in result.iter_mut().enumerate() {
        let angle = (31. + 6. * (i % 5) as f64).to_radians();
        let bearing = yaw
            + if wide {
                let fl = 40. / 15f64.to_radians().tan();
                f64::from(((i % 19) as f64 * 16. / fl - 144. / fl) as f32)
            } else if i < 25 {
                -angle
            } else {
                angle
            };
        row[28..].copy_from_slice(
            &[
                dx / 40.,
                dy / 15.,
                (if wide { i / 19 } else { i / 5 % 5 }) as f64 / 2. - 1.,
                bearing.sin() * 3.5,
                bearing.cos(),
                age.max(0.).ln_1p() / 3.,
                yaw.sin(),
                yaw.cos() - 1.,
            ]
            .map(|v| v as f32),
        );
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn activation_matches_the_exact_curve() {
        for i in -870_000..=880_000 {
            let x = i as f32 * 1e-4;
            let exact = f64::from(x).exp();
            let relative = (f64::from(exp(x)) - exact).abs() / exact;
            assert!(relative < 2.5e-7, "exp({x}) relative error {relative}");
        }
        for x in [-1e30_f32, -100., 100., 1e30] {
            let y = x / (1. + exp(-x));
            assert!((y - x.max(0.)).abs() <= x.abs() * 1e-30, "{x} -> {y}");
        }
    }

    #[test]
    fn side_tokens_and_cells_match_numpy_v4225() {
        let frames: Vec<u8> = (0..25600)
            .map(|i| ((i * 13 + i / 23 + 17 * (i / 6400)) % 256) as u8)
            .collect();
        let (now, previous) = frames.split_at(12800);
        let tokens = encode(now, previous).unwrap();
        let delta = [3., -2., 0.3, 1.25];
        let rows = cells(&tokens, 3, delta).unwrap();
        // Encoder.tokens and V4Head.side_cells, both sides and all four corners.
        for (i, t, c) in [
            (
                0,
                [1.81220376, -1.1219734, 1.83001256],
                [
                    -0.684202135,
                    -0.884212077,
                    -8.14626503,
                    -1.0,
                    -0.835535407,
                    0.971087337,
                ],
            ),
            (
                24,
                [4.22921658, -2.37876487, -1.0791105],
                [
                    -0.550060689,
                    -4.28974199,
                    -16.4375324,
                    1.0,
                    -2.14571834,
                    0.790034473,
                ],
            ),
            (
                25,
                [2.2583642, -2.93545628, -1.62867403],
                [
                    -0.82399255,
                    -0.278792441,
                    -5.56326246,
                    -1.0,
                    2.60870719,
                    0.666679025,
                ],
            ),
            (
                49,
                [7.2901206, 3.13856626, 3.9806211],
                [
                    -1.12548792,
                    -3.31533432,
                    -17.284586,
                    1.0,
                    3.33224249,
                    0.305882514,
                ],
            ),
        ] {
            for (j, v) in [0, 16, 31].into_iter().zip(t) {
                assert!((tokens[i * 32 + j] - v).abs() < 2e-4);
            }
            for (j, v) in [0, 15, 27, 30, 31, 32].into_iter().zip(c) {
                assert!((rows[i][j] - v).abs() < 2e-4);
            }
        }
        assert!(encode(now, &[]).is_err());
        assert!(cells(&tokens, 8, delta).is_err());
        assert!(cells(&tokens, 0, [f64::NAN; 4]).is_err());
    }
}
