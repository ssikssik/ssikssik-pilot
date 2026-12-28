//! Project a sparse ground grid onto the *original* calibrated wide NV12 frame.
//! Matches openpilot/selfdrive/modeld/turn_guide.py. There is no change to the
//! model's crop, no colour conversion of the whole image and no extra capture.
const WIDTH: usize = 231;
const FLANK: usize = 11; // 55 cm
pub type Rows = [Vec<(u8, f64)>; 8];

pub struct Image<'a> {
    pub width: usize,
    pub height: usize,
    pub stride: usize,
    pub uv_offset: usize,
    pub pixels: &'a [u8],
    pub warp: [f64; 9],
    pub camera_height: f64,
}

#[derive(Clone, Copy)]
struct Pixel {
    y: u8,
    u: i16,
    v: i16,
}

fn colour(row: &[Option<Pixel>; WIDTH], i: usize, blue: bool) -> u8 {
    let (Some(p), Some(left), Some(right)) = (row[i], row[i - FLANK], row[i + FLANK]) else {
        return 0;
    };
    if !(28..224).contains(&p.y) {
        return 0;
    }
    if blue {
        let flank = (left.u - left.v).max(right.u - right.v);
        return u8::from(p.u >= 4 && p.v <= -5 && p.u - p.v - flank >= 9);
    }
    let (mid, l, r) = (p.u + p.v, left.u + left.v, right.u + right.v);
    if mid <= -8 && p.u <= -2 && p.v <= 1 && l.min(r) - mid >= 5 {
        1
    } else if mid >= 10 && p.u >= 1 && p.v >= 5 && mid - l.max(r) >= 6 {
        2
    } else {
        0
    }
}

impl Image<'_> {
    pub fn scan(&self) -> Option<Rows> {
        self.scan_paint(false)
    }

    pub fn scan_blue(&self) -> Option<Rows> {
        self.scan_paint(true)
    }

    fn scan_paint(&self, blue: bool) -> Option<Rows> {
        let widths = if blue { 5..=14 } else { 3..=16 };
        let (w, h, stride, uv) = (self.width, self.height, self.stride, self.uv_offset);
        if !(1.0..=1.9).contains(&self.camera_height)
            || w == 0
            || h == 0
            || w > stride
            || (w | h | stride | uv) & 1 != 0
            || uv < stride.checked_mul(h)?
            || uv.checked_add(stride.checked_mul(h / 2)?)? > self.pixels.len()
            || self.warp.iter().any(|v| !v.is_finite())
        {
            return None;
        }
        let mut rows: Rows = Default::default();
        for (k, out) in rows.iter_mut().enumerate() {
            let x = (k + 3) as f64;
            let mut row = [None; WIDTH];
            for (i, sample) in row.iter_mut().enumerate() {
                let y = (i as f64 - 150.) * 0.05;
                let project = |j: usize| {
                    self.warp[j] * (256. * x + 455. * y)
                        + self.warp[j + 1] * (151.8 * x + 455. * self.camera_height)
                        + self.warp[j + 2] * x
                };
                let depth = project(6);
                if !depth.is_finite() || depth <= 0. {
                    return None;
                }
                let (col, r) = (project(0) / depth, project(3) / depth);
                if !(0.0..w as f64).contains(&col) || !(0.0..h as f64).contains(&r) {
                    continue;
                }
                let (col, r) = (col as usize, r as usize);
                // Stride, even dimensions and both plane extents were checked above.
                let offset = uv + (r / 2) * stride + (col & !1);
                *sample = Some(Pixel {
                    y: self.pixels[r * stride + col],
                    u: i16::from(self.pixels[offset]) - 128,
                    v: i16::from(self.pixels[offset + 1]) - 128,
                });
            }
            let (mut start, mut current) = (FLANK, 0);
            for i in FLANK..=WIDTH - FLANK {
                let code = if i == WIDTH - FLANK {
                    0
                } else {
                    colour(&row, i, blue)
                };
                if code != current {
                    if current != 0 && widths.contains(&(i - start)) {
                        out.push((current, ((start + i) as f64 - 301.) * 0.025));
                    }
                    (start, current) = (i, code);
                }
            }
        }
        Some(rows)
    }
}
