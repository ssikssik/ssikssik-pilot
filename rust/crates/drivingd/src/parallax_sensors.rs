//! Side strips, bit for bit those of parallax/vision/side.py and of training: each
//! luma value goes to full range, the image is halved with a rounded 2x2 mean, then
//! sampled at 1/32 pixel with integer weights and black padding outside the sensor.
const SIZE: usize = 80;
const WIDE: usize = 304;
const PIXELS: usize = SIZE * SIZE * 2;
type Corners = [(usize, u32); 4];
/// Coordinate steps per half-size pixel.
const PARTS: f64 = 32.;

#[derive(Default)]
pub struct SideStrips {
    key: Option<([f64; 3], usize, usize, usize, bool)>,
    grid: Vec<Corners>,
}

impl SideStrips {
    fn calibrate(
        &mut self,
        rpy: [f64; 3],
        w: usize,
        h: usize,
        stride: usize,
        wide: bool,
    ) -> Option<()> {
        if self.key == Some((rpy, w, h, stride, wide)) {
            return Some(());
        }
        let focal = match (w, h) {
            (1928, 1208) => 567.,
            (1344, 760) => 425.25,
            _ => return None,
        };
        if !rpy.iter().all(|v| v.is_finite()) {
            return None;
        }
        let [(sr, cr), (sp, cp), (sy, cy)] = rpy.map(f64::sin_cos);
        let fl = 40. / 15f64.to_radians().tan();
        self.grid.clear();
        for side in [-43f64, 43.].into_iter().chain(wide.then_some(0.)) {
            let (sn, cs) = side.to_radians().sin_cos();
            for row in 0..SIZE {
                let z = (row as f64 - 48.) / fl;
                for col in 0..if side == 0. { WIDE } else { SIZE } {
                    let u = (col as f64 - 40.) / fl;
                    let (x, y) = if side == 0. {
                        let angle = (col as f64 - WIDE as f64 / 2.) / fl;
                        (angle.cos(), angle.sin())
                    } else {
                        (cs - sn * u, sn + cs * u)
                    };
                    let (y, z) = (cr * y - sr * z, sr * y + cr * z);
                    let (x, z) = (cp * x + sp * z, -sp * x + cp * z);
                    let (x, y) = (cy * x - sy * y, sy * x + cy * y);
                    if !x.is_finite() || x <= 0. {
                        return None;
                    }
                    // The cylindrical map is sampled as float32, like training's cv2.remap.
                    let part = |v: f64| {
                        let v = if side == 0. { f64::from(v as f32) } else { v };
                        (v * PARTS).round_ties_even()
                    };
                    let px = part((w as f64 * 0.5 + focal * y / x) * 0.5);
                    let py = part((h as f64 * 0.5 + focal * z / x) * 0.5);
                    let (fx, fy) = (px.rem_euclid(PARTS), py.rem_euclid(PARTS));
                    let (px, py) = ((px / PARTS).floor(), (py / PARTS).floor());
                    let corners = [
                        (0., 0., (PARTS - fx) * (PARTS - fy)),
                        (1., 0., fx * (PARTS - fy)),
                        (0., 1., (PARTS - fx) * fy),
                        (1., 1., fx * fy),
                    ];
                    self.grid.push(corners.map(|(dx, dy, weight)| {
                        let (ix, iy) = (px + dx, py + dy);
                        if (0.0..(w / 2) as f64).contains(&ix)
                            && (0.0..(h / 2) as f64).contains(&iy)
                        {
                            (2 * (iy as usize * stride + ix as usize), weight as u32)
                        } else {
                            (0, 0)
                        }
                    }));
                }
            }
        }
        self.key = Some((rpy, w, h, stride, wide));
        Some(())
    }

    pub fn fill(
        &mut self,
        sample: &mut [f32],
        wide: &mut [f32],
        luma: &[u8],
        shape: [usize; 3],
        rpy: [f64; 3],
    ) -> Option<()> {
        let [w, h, stride] = shape;
        if stride < w || luma.len() < h.checked_mul(stride)? || sample.len() < 11 + PIXELS / 2 {
            return None;
        }
        if !wide.is_empty() && wide.len() != SIZE * WIDE / 2 {
            return None;
        }
        if self
            .calibrate(rpy, w, h, stride, !wide.is_empty())
            .is_none()
        {
            self.key = None;
            return None;
        }
        static FULL_RANGE: std::sync::OnceLock<[u8; 256]> = std::sync::OnceLock::new();
        let levels = FULL_RANGE.get_or_init(|| {
            std::array::from_fn(|i| ((i as f64 - 16.) * 255. / 219.).round_ties_even() as u8)
        });
        let level = |i: usize| u32::from(levels[usize::from(luma[i])]);
        let pixel = |corners: &Corners| {
            let mut value = 512;
            for &(i, weight) in corners {
                let sum = level(i) + level(i + 1) + level(i + stride) + level(i + stride + 1);
                value += ((sum + 2) >> 2) * weight;
            }
            (value >> 10) as u8
        };
        for (dest, pair) in sample[11..11 + PIXELS / 2]
            .iter_mut()
            .chain(wide)
            .zip(self.grid.chunks_exact(2))
        {
            *dest = f32::from(u16::from_le_bytes([pixel(&pair[0]), pixel(&pair[1])]));
        }
        sample[10] = 1.;
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn python_side_fixture_padded_stride_and_wire_order() {
        let mut strips = SideStrips::default();
        let mut sample = vec![0.; 8475];
        for (w, h, total, weighted, wide_sum, wide_weighted) in [
            (1928, 1208, 1630340, 10413417615u64, 3061451, 37175952555u64),
            (1344, 760, 1575947, 9904860466, 3034506, 36860631773u64),
        ] {
            let stride = w + 16;
            let bytes: Vec<u8> = (0..stride * h).map(|i| (i % 251) as u8).collect();
            let rpy = [0.012f32, -0.023, 0.031].map(f64::from);
            strips
                .fill(&mut sample, &mut [], &bytes, [w, h, stride], rpy)
                .unwrap();
            let legacy = sample.clone();
            let mut wide = vec![0.; SIZE * WIDE / 2];
            strips
                .fill(&mut sample, &mut wide, &bytes, [w, h, stride], rpy)
                .unwrap();
            assert_eq!(sample, legacy);
            let values: Vec<u64> = wide
                .iter()
                .flat_map(|&v| (v as u16).to_le_bytes())
                .map(u64::from)
                .collect();
            assert_eq!(values.iter().sum::<u64>(), wide_sum);
            assert_eq!(
                values
                    .iter()
                    .enumerate()
                    .map(|(i, p)| i as u64 * p)
                    .sum::<u64>(),
                wide_weighted
            );
            let pixels: Vec<u64> = sample[11..6411]
                .iter()
                .flat_map(|&v| (v as u16).to_le_bytes())
                .map(u64::from)
                .collect();
            assert_eq!(pixels.iter().sum::<u64>(), total);
            assert_eq!(
                pixels
                    .iter()
                    .enumerate()
                    .map(|(i, p)| i as u64 * p)
                    .sum::<u64>(),
                weighted
            );
            assert_eq!(sample[10], 1.);
            assert_eq!(sample[6411], 0.);
            assert!(strips
                .fill(&mut sample, &mut [], &bytes[..10], [w, h, stride], rpy)
                .is_none());
        }
    }
}
