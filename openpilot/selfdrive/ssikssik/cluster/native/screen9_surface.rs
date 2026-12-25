//! Screen 9 asphalt. Read each edge once and emit directly to the current rlgl batch.
use core::{ptr, slice};

type Vertex = extern "C" fn(f32, f32, f32);
type Color = extern "C" fn(u8, u8, u8, u8);
type Ink = [u8; 3];
const DEPTHS: [f64; 17] = [
    -16., 0., 4., 6., 9., 12., 15., 19., 23., 28., 34., 41., 49., 58., 69., 82., 94.,
];
type Samples = [f64; DEPTHS.len()];

#[repr(C)]
pub struct Edge {
    data: *const u8,
    bytes: usize,
    // Offset in a packed pair of Vector3s, or -1 for a sequence of f64 (x, y).
    offset: i32,
    shift: f64,
}

impl Edge {
    /// Empty and non-monotonic edges are ordinary missing observations.
    /// Reject malformed buffers before issuing any graphics commands.
    unsafe fn samples(&self) -> Result<Option<Samples>, ()> {
        let stride = match self.offset {
            -1 => 16,
            0 | 12 => 24,
            _ => return Err(()),
        };
        if self.bytes == 0 {
            return Ok(None);
        }
        if self.data.is_null() || self.bytes > 512 * stride || self.bytes % stride != 0 {
            return Err(());
        }
        // The Python bytes object remains alive for this call. Its payload may be unaligned.
        let raw = unsafe { slice::from_raw_parts(self.data, self.bytes) };
        let mut last_y = f64::NEG_INFINITY;
        let mut points = raw.chunks_exact(stride).filter_map(|pair| {
            let [x, y] = if self.offset == -1 {
                unsafe { ptr::read_unaligned(pair.as_ptr().cast::<[f64; 2]>()) }
            } else {
                let p = unsafe { pair.as_ptr().add(self.offset as usize) };
                unsafe { ptr::read_unaligned(p.cast::<[f32; 2]>()) }.map(f64::from)
            };
            let x = x + self.shift;
            if x.is_finite() && y.is_finite() && y > last_y {
                last_y = y;
                Some((x, y))
            } else {
                None
            }
        });
        let (Some(mut a), Some(mut b)) = (points.next(), points.next()) else {
            return Ok(None);
        };
        Ok(Some(DEPTHS.map(|y| {
            while b.1 < y {
                let Some(next) = points.next() else { break };
                a = b;
                b = next;
            }
            let t = ((y - a.1) / (b.1 - a.1)).clamp(0., 1.);
            a.0 + (b.0 - a.0) * t
        })))
    }
}

// In a one-sided view, extend the known bend rather than filling the entire background.
fn boundaries(left: Option<Samples>, right: Option<Samples>, width: f64) -> (Samples, Samples) {
    match (left, right) {
        (Some(l), Some(r)) => (l, r),
        (None, None) => ([-width * 0.5; DEPTHS.len()], [width * 0.5; DEPTHS.len()]),
        (None, Some(r)) => {
            let span = width.max(r[2] + width * 0.5);
            (r.map(|x| x - span), r)
        }
        (Some(l), None) => {
            let span = width.max(width * 0.5 - l[2]);
            (l, l.map(|x| x + span))
        }
    }
}

fn row(lo: f64, hi: f64, y: f64, bg: Ink, road: Ink) -> [(f32, Ink); 6] {
    let fade = ((76. - y) / 52.).clamp(0., 1.);
    let mix = |t: f64| {
        [0, 1, 2].map(|i| {
            let a = bg[i] as f64;
            let v = a + (road[i] as f64 - a) * t;
            // Python round() uses ties-to-even, including on no_std targets.
            let base = v as u8;
            let rem = v - base as f64;
            base + u8::from(rem > 0.5 || (rem == 0.5 && base & 1 != 0))
        })
    };
    let shoulder = mix(0.72 * fade);
    let asphalt = mix(fade);
    [
        ((lo - 0.06) as f32, bg),
        ((lo + 0.21) as f32, shoulder),
        ((lo + 0.85) as f32, asphalt),
        ((hi - 0.85) as f32, asphalt),
        ((hi - 0.21) as f32, shoulder),
        ((hi + 0.06) as f32, bg),
    ]
}

/// # Safety
/// Provide count readable edge descriptors and their byte buffers, six RGB bytes
/// (background then road), and callbacks valid until the RL_TRIANGLES batch ends.
/// No input or callback is retained. A nonzero result means nothing was drawn.
#[no_mangle]
pub unsafe extern "C" fn cluster9_surface_v1(
    data: *const Edge,
    count: usize,
    lane_width: f64,
    shift: f64,
    z: f64,
    palette: *const [Ink; 2],
    vertex: Option<Vertex>,
    color: Option<Color>,
) -> i32 {
    let (Some(vertex), Some(color)) = (vertex, color) else {
        return -1;
    };
    if count > 2
        || (count > 0 && (data.is_null() || !data.is_aligned()))
        || palette.is_null()
        || !shift.is_finite()
        || !(z as f32).is_finite()
    {
        return -1;
    }
    let mut sides = [None; 2];
    for (i, side) in sides.iter_mut().take(count).enumerate() {
        let Ok(samples) = (unsafe { (*data.add(i)).samples() }) else {
            return -1;
        };
        *side = samples;
    }
    if count == 1 && sides[0].is_some_and(|s| s[2] >= 0.) {
        sides.swap(0, 1);
    }
    let width = 3. * lane_width.min(4.6).max(2.4);
    let (left, right) = boundaries(sides[0], sides[1], width);
    let [bg, road] = unsafe { *palette };
    let mut last = (-width * 0.5, width * 0.5);
    let mut near = None;
    for (idx, y) in DEPTHS.into_iter().enumerate() {
        if right[idx] - left[idx] >= 1.8 {
            last = (left[idx], right[idx]);
        }
        let far = row(last.0 + shift, last.1 + shift, y, bg, road);
        if let Some((prev_y, prev)) = near.replace((y, far)) {
            for i in 0..5 {
                for ((x, [r, g, b]), depth) in [
                    (prev[i], prev_y),
                    (prev[i + 1], prev_y),
                    (far[i + 1], y),
                    (prev[i], prev_y),
                    (far[i + 1], y),
                    (far[i], y),
                ] {
                    color(r, g, b, 255);
                    vertex(x, depth as f32, z as f32);
                }
            }
        }
    }
    0
}
