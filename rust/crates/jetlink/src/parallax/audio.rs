//! Parallax V4.2.25 masked acoustic attention (parallax/audio.py::read).
use super::head::{silu, softmax_in_place, take_f32, take_linear, Linear};
use super::npz::NpyArray;
use std::collections::HashMap;

pub(super) struct Audio {
    mean: Vec<f32>,
    sd: Vec<f32>,
    embed: Linear,
    conv: Vec<f32>,
    bias: Vec<f32>,
    position: Vec<f32>,
    key: Linear,
    value: Linear,
    out: Linear,
}

impl Audio {
    pub(super) fn load_from_map(map: &HashMap<String, NpyArray>) -> Result<Self, String> {
        Ok(Self {
            mean: take_f32(map, "audio.mu", &[1, 128])?,
            sd: take_f32(map, "audio.sd", &[1, 128])?,
            embed: take_linear(map, "audio.embed", 32, 128, true)?,
            conv: take_f32(map, "audio.conv.weight", &[1, 32, 32, 3])?,
            bias: take_f32(map, "audio.conv.bias", &[1, 32])?,
            position: take_f32(map, "audio.position", &[1, 1, 16, 32])?,
            key: take_linear(map, "audio.key", 32, 32, true)?,
            value: take_linear(map, "audio.value", 24, 32, true)?,
            out: take_linear(map, "audio.out", 96, 24, false)?,
        })
    }
}

pub(super) fn model() -> Result<&'static Audio, String> {
    super::assets().map(|assets| &assets.audio)
}

/// 16 log-mel steps followed by 16 binary validity flags. The caller applies gain 0.10.
pub fn read(ask: &[f32; 32], audio: &[f32]) -> Result<[f32; 96], String> {
    if audio.len() != 2064 || !audio.iter().chain(ask).all(|v| v.is_finite()) {
        return Err("invalid Parallax audio input".into());
    }
    let (mel, mask) = audio.split_at(2048);
    if !mask.iter().all(|&m| m == 0. || m == 1.) {
        return Err("invalid Parallax audio mask".into());
    }
    if !mask.contains(&1.) {
        return Ok([0.; 96]);
    }
    let model = model()?;
    // Zero masked samples before convolution to avoid leaking them into adjacent valid steps.
    let mut padded = [[0f32; 32]; 18];
    for step in 0..16 {
        let x: [f32; 128] = std::array::from_fn(|i| {
            (mel[step * 128 + i] * mask[step] - model.mean[i]) / model.sd[i]
        });
        let mut row = [0f32; 32];
        model.embed.apply_vec(&x, &mut row);
        padded[step + 1] = row.map(silu);
    }
    // The final, zero-scored null key has no value vector.
    let mut scores = [0f32; 17];
    let mut values = [[0f32; 24]; 16];
    for step in 0..16 {
        if mask[step] == 0. {
            scores[step] = f32::NEG_INFINITY;
            continue;
        }
        let mut z = padded[step + 1];
        for (out, v) in z.iter_mut().enumerate() {
            let mut sum = 0f32;
            for tap in 0..3 {
                let mut dot = 0f32;
                for channel in 0..32 {
                    dot += padded[step + tap][channel] * model.conv[(out * 32 + channel) * 3 + tap];
                }
                sum += dot;
            }
            *v += silu(sum + model.bias[out]);
            *v += model.position[step * 32 + out];
        }
        let mut key = [0f32; 32];
        model.key.apply_vec(&z, &mut key);
        model.value.apply_vec(&z, &mut values[step]);
        scores[step] = ask.iter().zip(key).map(|(a, b)| a * b).sum::<f32>() / 32f32.sqrt();
    }
    softmax_in_place(&mut scores);
    let mut weighted = [0f32; 24];
    for (value, score) in values.iter().zip(scores) {
        for (x, v) in weighted.iter_mut().zip(value) {
            *x += score * v;
        }
    }
    let mut result = [0f32; 96];
    model.out.apply_vec(&weighted, &mut result);
    if !result.iter().all(|v| v.is_finite()) {
        return Err("non-finite Parallax audio result".into());
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn audio_matches_numpy_v4225_with_mask_and_null_key() {
        let ask = std::array::from_fn(|i| (i as f32 - 16.) / 8.);
        let mut input = [0f32; 2064];
        for (i, v) in input[..2048].iter_mut().enumerate() {
            *v = (i % 29) as f32 / 4. - 9.;
        }
        assert_eq!(read(&ask, &input).unwrap(), [0.; 96]);
        for (masked, expected) in [
            (
                false,
                [
                    -0.104744673,
                    -0.483460605,
                    0.0437572002,
                    0.0664109513,
                    -0.499684542,
                    0.979740381,
                    0.175985992,
                    1.07866883,
                    -1.30394411,
                    -0.0179189313,
                    0.389738202,
                ],
            ),
            (
                true,
                [
                    -0.142449304,
                    -0.519359052,
                    0.0710597336,
                    0.0605767183,
                    -0.55817163,
                    1.1210587,
                    0.208938256,
                    1.21850002,
                    -1.4780302,
                    -0.0288685095,
                    0.446439803,
                ],
            ),
        ] {
            for i in 0..16 {
                input[2048 + i] = if masked && i % 3 == 0 { 0. } else { 1. };
            }
            let actual = read(&ask, &input).unwrap();
            for (v, reference) in actual.iter().step_by(9).zip(expected) {
                assert!((v - reference).abs() < 2e-4);
            }
        }
        input[2048] = 0.5;
        assert!(read(&ask, &input).is_err());
        assert!(read(&ask, &input[..2048]).is_err());
        input[0] = f32::NAN;
        input[2048] = 1.;
        assert!(read(&ask, &input).is_err());
    }
}
