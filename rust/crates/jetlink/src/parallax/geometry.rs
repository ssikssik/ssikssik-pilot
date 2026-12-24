//! Port of `openpilot/selfdrive/modeld/parallax/heads/geometry.py`.
use super::{
    f16::{f16_to_f32, f32_to_f16, round_f16},
    head::weights,
};
use std::sync::OnceLock;

struct GridTables {
    x: [f32; 128],
    y: [f32; 128],
    /// Four bilinear taps per output cell: `(source_index_in_32, weight)`.
    samples: [[(usize, f32); 4]; 128],
}

fn tables() -> &'static GridTables {
    static TABLES: OnceLock<GridTables> = OnceLock::new();
    TABLES.get_or_init(|| {
        let mut x = [0.0_f32; 128];
        let mut y = [0.0_f32; 128];
        let mut samples = [[(0_usize, 0.0_f32); 4]; 128];
        for row in 0..8 {
            for col in 0..16 {
                let idx = row * 16 + col;
                x[idx] = ((col as f32) * 32.0 + 15.5 - 256.0) / 910.0;
                y[idx] = ((row as f32) * 32.0 + 15.5 - 47.6) / 910.0;

                let sx = ((col as f32) * 0.5 - 0.25).clamp(0.0, 7.0);
                let sy = ((row as f32) * 0.5 - 0.25).clamp(0.0, 3.0);
                let left = sx as usize;
                let top = sy as usize;
                let right = (left + 1).min(7);
                let bottom = (top + 1).min(3);
                let dx = sx - left as f32;
                let dy = sy - top as f32;
                samples[idx] = [
                    (8 * top + left, (1.0 - dy) * (1.0 - dx)),
                    (8 * top + right, (1.0 - dy) * dx),
                    (8 * bottom + left, dy * (1.0 - dx)),
                    (8 * bottom + right, dy * dx),
                ];
            }
        }
        GridTables { x, y, samples }
    })
}

/// Map raw Big `[32, 512]` to inverse depth, two backward pixel displacements, and near mass.
pub fn from_grid(raw_grid: &[[f32; 512]; 32]) -> Result<[[f32; 4]; 32], String> {
    if !raw_grid.iter().flatten().all(|v| v.is_finite()) {
        return Err("Expected finite camera evidence with shape (32, 512)".to_owned());
    }
    let occ = &weights()?.occ;
    let mut result = [[0.0_f32; 4]; 32];
    for r in 0..32 {
        let mut z = [0.0_f32; 512];
        for c in 0..512 {
            z[c] = ((raw_grid[r][c] - occ.center[c]) / occ.scale[c]).clamp(-5.0, 5.0);
        }
        let mut y: [f32; 24] = std::array::from_fn(|h| occ.b1[h] + occ.position[r * 24 + h]);
        occ.w1.accumulate(&z, &mut y);
        for acc in &mut y {
            let sig = 1.0 / (1.0 + (-acc.clamp(-80.0, 80.0)).exp());
            *acc *= sig;
        }
        let mut raw = occ.b2;
        occ.w2.accumulate(&y, &mut raw);
        let mut scores = [0.0_f32; 9];
        let mut max_s = f32::NEG_INFINITY;
        for k in 0..9 {
            let s = raw[k] + occ.bias[r * 9 + k];
            scores[k] = s;
            if s > max_s {
                max_s = s;
            }
        }
        let mut sum_p = 0.0_f32;
        for s in &mut scores {
            *s = (*s - max_s).exp();
            sum_p += *s;
        }
        let mut inv_depth = 0.0_f32;
        let mut near_mass = 0.0_f32;
        for k in 0..9 {
            let p = scores[k] / sum_p;
            inv_depth += p * occ.bins[k];
            if f64::from(occ.bins[k]) >= 1.0 / 15.0 {
                near_mass += p;
            }
        }
        result[r] = [
            inv_depth,
            2.0 * raw[9].tanh(),
            2.0 * raw[10].tanh(),
            near_mass,
        ];
    }
    Ok(result)
}

#[derive(Clone)]
pub struct PreparedSlot {
    pub static_cols: Box<[[u16; 28]; 128]>,
    pub z: [f32; 128],
}

/// Frame-only cell data: `[128, 28]` (already binary16 rounded) and depth `z`.
pub fn prepare_slot(
    early: &[[f32; 24]; 128],
    occ: &[[f32; 4]; 32],
) -> Result<PreparedSlot, String> {
    if !early.iter().flatten().all(|v| v.is_finite())
        || !occ.iter().flatten().all(|v| v.is_finite())
    {
        return Err("Expected finite camera evidence for slot".to_owned());
    }
    let occ_w = &weights()?.occ;
    let tbl = tables();
    let mut static_cols = Box::new([[0_u16; 28]; 128]);
    let mut z = [0.0_f32; 128];
    let inv_min = 1.0_f32 / 120.0_f32;
    let inv_max = 1.0_f32 / 3.5_f32;
    for c in 0..128 {
        let mut mass = [0.0_f32; 4];
        for &(src, coeff) in &tbl.samples[c] {
            for k in 0..4 {
                mass[k] += occ[src][k] * coeff;
            }
        }
        z[c] = 1.0 / mass[0].clamp(inv_min, inv_max);
        for k in 0..24 {
            static_cols[c][k] = f32_to_f16(early[c][k]);
        }
        for k in 0..4 {
            let norm = ((mass[k] - occ_w.mean[k]) / occ_w.std[k].max(1.0e-6)).clamp(-6.0, 6.0);
            static_cols[c][24 + k] = f32_to_f16(norm);
        }
    }
    Ok(PreparedSlot { static_cols, z })
}

/// Assemble `[8, 128, 36]` from `prepare_slot` results with final binary16 round trip.
pub fn cells_from_slots(
    slots: [&PreparedSlot; 8],
    delta: &[[f32; 4]; 8],
) -> Result<Box<[[[f32; 36]; 128]; 8]>, String> {
    if !delta.iter().flatten().all(|v| v.is_finite()) {
        return Err("Expected finite visual history delta".to_owned());
    }
    if delta.iter().any(|d| d[3] < 0.0) {
        return Err("Negative visual history age".to_owned());
    }
    let tbl = tables();
    let mut result = Box::new([[[0.0_f32; 36]; 128]; 8]);
    for s in 0..8 {
        let [dx, dy, yaw, age] = delta[s];
        let (sin_y, cos_y) = yaw.sin_cos();
        let log_age = age.ln_1p() / 3.0;
        let slot = slots[s];
        for c in 0..128 {
            let dst = &mut result[s][c];
            for k in 0..28 {
                dst[k] = f16_to_f32(slot.static_cols[c][k]);
            }
            let zv = slot.z[c];
            let right = tbl.x[c] * zv;
            let moving = [
                (zv * cos_y - right * sin_y + dx) / 40.0,
                (zv * sin_y + right * cos_y + dy) / 15.0,
                tbl.y[c] * zv / 6.0,
                tbl.x[c] * 3.5,
                (tbl.y[c] - 0.09) * 7.0,
                log_age,
                sin_y,
                cos_y - 1.0,
            ];
            for k in 0..8 {
                dst[28 + k] = round_f16(moving[k]);
            }
        }
    }
    Ok(result)
}

/// Full `make_cells` matching `geometry.py:make_cells`.
pub fn make_cells(
    early: &[[[f32; 24]; 128]; 8],
    occ: &[[[f32; 4]; 32]; 8],
    delta: &[[f32; 4]; 8],
) -> Result<Box<[[[f32; 36]; 128]; 8]>, String> {
    let mut prepared = Vec::with_capacity(8);
    for s in 0..8 {
        prepared.push(prepare_slot(&early[s], &occ[s])?);
    }
    let refs: [&PreparedSlot; 8] = [
        &prepared[0],
        &prepared[1],
        &prepared[2],
        &prepared[3],
        &prepared[4],
        &prepared[5],
        &prepared[6],
        &prepared[7],
    ];
    cells_from_slots(refs, delta)
}
