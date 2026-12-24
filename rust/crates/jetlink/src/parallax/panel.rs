//! Matrix-vector products laid out for SIMD.
//!
//! Every output is still summed over its inputs one by one, in the original order, so the
//! results are bit-identical to a plain row-by-row loop. Only independent outputs run side by side.

const LANES: usize = 16;

pub(super) struct Panels {
    out_dim: usize,
    in_dim: usize,
    /// Blocks of `LANES` outputs, each stored as `[in_dim][LANES]` and zero-padded.
    data: Vec<f32>,
}

impl Panels {
    fn new(out_dim: usize, in_dim: usize, at: impl Fn(usize, usize) -> f32) -> Self {
        let mut data = vec![0.0_f32; out_dim.div_ceil(LANES) * LANES * in_dim];
        for (block, panel) in data.chunks_exact_mut(LANES * in_dim).enumerate() {
            let first = block * LANES;
            for (i, lanes) in panel.chunks_exact_mut(LANES).enumerate() {
                for (o, dst) in (first..out_dim).zip(lanes) {
                    *dst = at(o, i);
                }
            }
        }
        Self {
            out_dim,
            in_dim,
            data,
        }
    }

    /// `weight` is `[out_dim, in_dim]`.
    pub(super) fn from_rows(out_dim: usize, in_dim: usize, weight: &[f32]) -> Self {
        assert_eq!(weight.len(), out_dim * in_dim);
        Self::new(out_dim, in_dim, |o, i| weight[o * in_dim + i])
    }

    /// `weight` is `[in_dim, out_dim]`.
    pub(super) fn from_columns(out_dim: usize, in_dim: usize, weight: &[f32]) -> Self {
        assert_eq!(weight.len(), out_dim * in_dim);
        Self::new(out_dim, in_dim, |o, i| weight[i * out_dim + o])
    }

    /// `out[o] += input[0] * w[o][0]`, then `input[1] * w[o][1]`, and so on.
    pub(super) fn accumulate(&self, input: &[f32], out: &mut [f32]) {
        assert_eq!(input.len(), self.in_dim);
        assert_eq!(out.len(), self.out_dim);
        for (panel, dst) in self
            .data
            .chunks_exact(LANES * self.in_dim)
            .zip(out.chunks_mut(LANES))
        {
            let mut acc = [0.0_f32; LANES];
            acc[..dst.len()].copy_from_slice(dst);
            let acc = add_scaled(acc, input, panel);
            dst.copy_from_slice(&acc[..dst.len()]);
        }
    }

    pub(super) fn apply(&self, input: &[f32], out: &mut [f32]) {
        out.fill(0.0);
        self.accumulate(input, out);
    }
}

/// `acc + sum(scale[i] * rows[i])`, added in row order with the total kept in registers.
#[inline]
pub(super) fn add_scaled<const N: usize>(
    mut acc: [f32; N],
    scale: &[f32],
    rows: &[f32],
) -> [f32; N] {
    for (&x, row) in scale.iter().zip(rows.chunks_exact(N)) {
        let row: &[f32; N] = row.try_into().expect("exact chunk");
        for (a, &w) in acc.iter_mut().zip(row) {
            *a += x * w;
        }
    }
    acc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panels_are_bit_identical_to_the_row_by_row_sum() {
        let value = |i: usize| ((i * 7919 + 13) % 2003) as f32 / 317.0 - 3.1;
        for (out_dim, in_dim) in [(1, 1), (3, 96), (16, 5), (17, 36), (80, 256), (129, 512)] {
            let rows: Vec<f32> = (0..out_dim * in_dim).map(value).collect();
            let columns: Vec<f32> = (0..out_dim * in_dim)
                .map(|k| rows[k % out_dim * in_dim + k / out_dim])
                .collect();
            let input: Vec<f32> = (0..in_dim).map(|i| value(i * 31 + 5)).collect();
            let start: Vec<f32> = (0..out_dim).map(|i| value(i + 77)).collect();
            let reference: Vec<u32> = (0..out_dim)
                .map(|o| {
                    let mut acc = start[o];
                    for i in 0..in_dim {
                        acc += input[i] * rows[o * in_dim + i];
                    }
                    acc.to_bits()
                })
                .collect();
            for panels in [
                Panels::from_rows(out_dim, in_dim, &rows),
                Panels::from_columns(out_dim, in_dim, &columns),
            ] {
                let mut out = start.clone();
                panels.accumulate(&input, &mut out);
                let bits: Vec<u32> = out.iter().map(|v| v.to_bits()).collect();
                assert_eq!(bits, reference, "{out_dim}x{in_dim}");
            }
        }
    }
}
