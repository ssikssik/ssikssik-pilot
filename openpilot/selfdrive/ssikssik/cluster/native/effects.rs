//! Screen 8 triangle batches. All inputs and the active raylib context belong to the caller.
#![no_std]

use core::slice;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    extern "C" {
        fn abort() -> !;
    }
    unsafe { abort() }
}

type Vertex = extern "C" fn(f32, f32, f32);
type Color = extern "C" fn(u8, u8, u8, u8);
type Rgba = [u8; 4];

#[repr(C)]
pub struct Quad {
    points: [[f64; 3]; 4],
    near: Rgba,
    far: Rgba,
}

#[repr(C)]
pub struct Band {
    radius: f64,
    color: Rgba,
}

struct Batch {
    vertex: Vertex,
    color: Color,
}

impl Batch {
    #[inline]
    fn paint(&self, [r, g, b, a]: Rgba) {
        (self.color)(r, g, b, a);
    }

    #[inline]
    fn point(&self, [x, y, z]: [f32; 3]) {
        (self.vertex)(x, y, z);
    }
}

/// Emit two triangles per quad. Keep the original diagonal, winding, and blend order.
/// # Safety
/// The caller must supply count readable quads, a ten-double transform and valid
/// callbacks inside an RL_TRIANGLES batch. No buffers or callbacks are retained.
#[no_mangle]
pub unsafe extern "C" fn cluster_quads_v1(
    data: *const Quad, count: usize, transform: *const [f64; 10],
    vertex: Option<Vertex>, color: Option<Color>,
) -> i32 {
    let (Some(vertex), Some(color)) = (vertex, color) else { return -1 };
    if data.is_null() || transform.is_null() || !(1..=256).contains(&count) {
        return -1;
    }
    let quads = unsafe { slice::from_raw_parts(data, count) };
    let pose = unsafe { &*transform };
    if !pose.iter().all(|x| x.is_finite())
        || !quads.iter().all(|q| q.points.iter().flatten().all(|x| x.is_finite())) {
        return -1;
    }
    let &[cx, cy, rx, ry, fx, fy, width, length, z0, height] = pose;
    let draw = Batch { vertex, color };
    for q in quads {
        let [a, b, c, d] = q.points.map(|[x, y, z]| {
            let lateral = x * width;
            let forward = y * length;
            [(cx + rx * lateral + fx * forward) as f32,
             (cy + ry * lateral + fy * forward) as f32, (z0 + z * height) as f32]
        });
        draw.paint(q.near);
        draw.point(a);
        draw.point(b);
        if q.near != q.far { draw.paint(q.far); }
        draw.point(c);
        if q.near != q.far { draw.paint(q.near); }
        draw.point(a);
        if q.near != q.far { draw.paint(q.far); }
        draw.point(c);
        draw.point(d);
    }
    0
}

const MAX_RIM: usize = 65;

/// Fill concentric rings from the center outwards, reusing the inner edge.
/// # Safety
/// Provide aligned, readable arrays for the closed rim, bands and eleven-double
/// transform. Callbacks must be valid throughout the enclosing RL_TRIANGLES batch.
#[no_mangle]
pub unsafe extern "C" fn cluster_radial_v1(
    rim: *const [f64; 2], count: usize, bands: *const Band, layers: usize,
    transform: *const [f64; 11], vertex: Option<Vertex>, color: Option<Color>,
) -> i32 {
    let (Some(vertex), Some(color)) = (vertex, color) else { return -1 };
    if rim.is_null() || bands.is_null() || transform.is_null()
        || !(4..=MAX_RIM).contains(&count) || !(2..=8).contains(&layers) {
        return -1;
    }
    let rim = unsafe { slice::from_raw_parts(rim, count) };
    let bands = unsafe { slice::from_raw_parts(bands, layers) };
    let pose = unsafe { &*transform };
    if !pose.iter().all(|x| x.is_finite()) || !rim.iter().flatten().all(|x| x.is_finite())
        || bands[0].radius != 0. || !bands.iter().all(|b| b.radius.is_finite()) {
        return -1;
    }

    let &[cx, cy, rx, ry, fx, fy, z, ox, oy, sx, sy] = pose;
    let world = |x, y| [(cx + rx * x + fx * y) as f32, (cy + ry * x + fy * y) as f32, z as f32];
    let mut inner = [world(ox, oy); MAX_RIM];
    let draw = Batch { vertex, color };
    for layer in 1..layers {
        let prev = &bands[layer - 1];
        let band = &bands[layer];
        let outer = |[x, y]: [f64; 2]| world(ox + x * band.radius * sx, oy + y * band.radius * sy);
        let mut a = outer(rim[0]);
        for i in 1..count {
            let b = outer(rim[i]);
            draw.paint(prev.color);
            draw.point(inner[i - 1]);
            draw.paint(band.color);
            draw.point(a);
            draw.point(b);
            if layer > 1 {
                draw.paint(prev.color);
                draw.point(inner[i - 1]);
                draw.paint(band.color);
                draw.point(b);
                draw.paint(prev.color);
                draw.point(inner[i]);
            }
            inner[i - 1] = a;
            a = b;
        }
        inner[count - 1] = a;
    }
    0
}
