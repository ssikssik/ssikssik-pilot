//! Model lanes and road edges for the 3D cluster. No allocator or graphics context.
#![no_std]

use core::slice;

mod surround;

#[cfg(not(test))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    extern "C" {
        fn abort() -> !;
    }
    unsafe { abort() }
}

type Point = [f64; 2];
type Pair = [[f32; 3]; 2];
const EPS: f64 = 0.0001;

#[inline]
fn length(x: f64, y: f64) -> f64 {
    let squared = x * x + y * y;
    #[cfg(target_arch = "aarch64")]
    unsafe {
        use core::arch::aarch64::{vdup_n_f64, vget_lane_f64, vsqrt_f64};
        vget_lane_f64::<0>(vsqrt_f64(vdup_n_f64(squared)))
    }
    #[cfg(target_arch = "x86_64")]
    unsafe {
        use core::arch::x86_64::{_mm_cvtsd_f64, _mm_set_sd, _mm_sqrt_sd};
        let value = _mm_set_sd(squared);
        _mm_cvtsd_f64(_mm_sqrt_sd(value, value))
    }
}

// Match the reference's positive floating-point remainder without linking libm.
// Each subtraction is exact because the two operands are within a factor of two.
fn remainder(mut distance: f64, period: f64) -> f64 {
    let mut step = period;
    while step * 2. <= distance {
        step *= 2.;
    }
    while step >= period {
        if distance >= step {
            distance -= step;
        }
        step *= 0.5;
    }
    distance
}

struct Strips<'a> {
    layers: &'a [[f64; 2]], // half-width and height, in metres
    out: &'a mut [Pair],
    capacity: usize,
    count: usize,
    prev: Option<Point>,
    last: Option<Point>,
}

impl Strips<'_> {
    fn emit(&mut self, p: Point, next: Point) -> Result<(), ()> {
        let first = self.prev.is_none();
        let prev = self.prev.unwrap_or(p);
        let join = first && self.count != 0;
        let index = self.count + if join { 2 } else { 0 };
        if index >= self.capacity {
            return Err(());
        }
        let dx = next[0] - prev[0];
        let dy = next[1] - prev[1];
        let norm = length(dx, dy);
        let (rx, ry) = if norm <= EPS {
            (1., -0.)
        } else {
            let inv = 1. / norm;
            (dy * inv, -dx * inv)
        };
        for (layer, &[half, z]) in self.layers.iter().enumerate() {
            let i = layer * self.capacity + index;
            let left = [(p[0] - rx * half) as f32, (p[1] - ry * half) as f32, z as f32];
            let right = [(p[0] + rx * half) as f32, (p[1] + ry * half) as f32, z as f32];
            if join {
                // Degenerate triangles bridge two dashes without painting their gap.
                self.out[i - 2] = [self.out[i - 3][1]; 2];
                self.out[i - 1] = [left; 2];
            }
            self.out[i] = [left, right];
        }
        self.count = index + 1;
        Ok(())
    }

    fn push(&mut self, p: Point, unique: bool) -> Result<(), ()> {
        if let Some(last) = self.last {
            if unique && p == last {
                return Ok(());
            }
            self.emit(last, p)?;
            self.prev = Some(last);
        }
        self.last = Some(p);
        Ok(())
    }

    fn finish(&mut self) -> Result<(), ()> {
        if let (Some(_), Some(last)) = (self.prev, self.last) {
            self.emit(last, last)?;
            self.prev = None;
            self.last = None;
        }
        Ok(())
    }

    fn build(&mut self, mut points: impl Iterator<Item = Point>, dash: f64, gap: f64, rear: f64) -> Result<(), ()> {
        if dash == 0. {
            for p in points {
                self.push(p, false)?;
            }
            return self.finish();
        }
        let mut a = points.next().ok_or(())?;
        let period = dash + gap;
        let back = remainder((rear - a[1]).max(0.), period);
        let phase = if back == 0. { 0. } else { period - back };
        let mut start = 0.;
        for b in points {
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let span = length(dx, dy);
            if span <= 0.001 {
                a = b;
                continue;
            }
            let end = start + span;
            let mut cursor = start;
            let mut at = a;
            while cursor < end - EPS {
                let mut offset = remainder(cursor + phase, period);
                if offset < EPS || (offset - period).abs() < EPS {
                    offset = 0.;
                } else if (offset - dash).abs() < EPS {
                    offset = dash;
                }
                let painting = offset < dash;
                let boundary = cursor + ((if painting { dash } else { period }) - offset);
                let next = if boundary <= cursor + EPS { end } else { end.min(boundary) };
                let t = (next - start) / span;
                let p = [a[0] + dx * t, a[1] + dy * t];
                if painting {
                    self.push(at, true)?;
                    self.push(p, true)?;
                }
                if !painting || boundary <= next + EPS {
                    self.finish()?;
                }
                cursor = next;
                at = p;
            }
            start = end;
            a = b;
        }
        self.finish()
    }
}

/// Return the number of vertex pairs per layer. A negative result requests
/// the Python fallback and the caller must discard the whole output.
///
/// # Safety
/// Inputs are aligned, disjoint arrays of [lateral, forward] and [half-width,
/// height] doubles. Output is writable for capacity * layers pairs of Vector3.
/// Pointers are valid for this call only. The function retains no caller data.
#[no_mangle]
pub unsafe extern "C" fn cluster_road_v1(
    model: *const Point, count: usize,
    specs: *const [f64; 2], layers: usize,
    output: *mut Pair, capacity: usize,
    start: f64, end: f64, scale: f64, ego: f64, rear: f64, dash: f64, gap: f64,
    extend: u32,
) -> i32 {
    if model.is_null() || specs.is_null() || output.is_null()
        || !(2..=256).contains(&count) || !(1..=8).contains(&layers) || !(2..=512).contains(&capacity)
        || ![start, end, scale, ego, rear, dash, gap].iter().all(|n| n.abs() <= 10000.)
        || start >= end || scale <= 0. || !(dash == 0. || (dash >= 0.1 && gap >= 0.1)) {
        return -1;
    }
    let input = unsafe { slice::from_raw_parts(model, count) };
    let styles = unsafe { slice::from_raw_parts(specs, layers) };
    if !input.iter().chain(styles).all(|p| p[0].abs() <= 10000. && p[1].abs() <= 10000.) {
        return -1;
    }
    let mut visible = input.iter().filter_map(|&[x, forward]| {
        let y = ego + forward * scale;
        (start <= y && y <= end).then_some([x, y])
    });
    let (Some(first), Some(second)) = (visible.next(), visible.next()) else {
        return -1;
    };
    let mut prefix = [first; 4];
    prefix[3] = second;
    let mut begin = 2;
    if extend != 0 && start < first[1] - 0.10 {
        let transition = first[1] - 1_f64.min((first[1] - start) * 0.25);
        if transition > start + 0.10 {
            begin -= 1;
            prefix[begin] = [first[0], transition];
        }
        begin -= 1;
        prefix[begin] = [first[0], start];
    }
    let mut strips = Strips {
        layers: styles, capacity, count: 0, prev: None, last: None,
        out: unsafe { slice::from_raw_parts_mut(output, capacity * layers) },
    };
    let points = prefix[begin..].iter().copied().chain(visible);
    match strips.build(points, dash, gap, rear) {
        Ok(()) => strips.count as i32,
        Err(()) => -2,
    }
}

/// Build the tapered surround path from the visible centerline. The caller
/// already clipped it at the lead vehicle and the display horizon.
///
/// # Safety
/// The aligned input and output arrays must be disjoint, with room for
/// count points and capacity pairs respectively. Neither pointer is retained.
#[no_mangle]
pub unsafe extern "C" fn cluster_path_v1(
    center: *const Point, count: usize, output: *mut Pair, capacity: usize,
    width: f64, taper: f64, height: f64,
) -> i32 {
    if center.is_null() || output.is_null() || !(2..=256).contains(&count) || count > capacity
        || !(0. < width && width <= 100.) || !(0.0..=1.0).contains(&taper) || !height.is_finite() {
        return -1;
    }
    let points = unsafe { slice::from_raw_parts(center, count) };
    let start = points[0][1];
    let span = points[count - 1][1] - start;
    if span <= EPS || height.abs() > 10000.
        || !points.iter().all(|p| p[0].abs() <= 10000. && p[1].abs() <= 10000.) {
        return -1;
    }
    let out = unsafe { slice::from_raw_parts_mut(output, count) };
    let half = width * 0.5;
    for (i, &[x, y]) in points.iter().enumerate() {
        let a = points[i.saturating_sub(1)];
        let b = points[(i + 1).min(count - 1)];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let norm = length(dx, dy);
        let (rx, ry) = if norm <= EPS { (1., -0.) } else { (dy / norm, -dx / norm) };
        let scale = 1. - taper * (y - start) / span;
        let edge = |signed_half: f64| {
            let px = x + rx * signed_half;
            let py = y + ry * signed_half;
            [(x + (px - x) * scale) as f32, (y + (py - y) * scale) as f32, height as f32]
        };
        out[i] = [edge(-half), edge(half)];
    }
    count as i32
}
