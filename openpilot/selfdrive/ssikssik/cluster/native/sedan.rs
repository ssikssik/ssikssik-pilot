//! Surround sedan geometry. The caller owns all memory and the raylib context.
#![no_std]

use core::slice;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    extern "C" {
        fn abort() -> !;
    }
    unsafe { abort() }
}

#[repr(C)]
pub struct Face {
    indices: [u32; 4],
    color: [u8; 4],
}

type Point = [f64; 3];
type Vertex = extern "C" fn(f32, f32, f32);
type Color = extern "C" fn(u8, u8, u8, u8);

/// Transform each shared point once and emit the original ordered quads.
///
/// # Safety
/// The caller provides distinct, aligned buffers of the specified lengths and
/// valid rlVertex3f and rlColor4ub pointers within an open RL_QUADS batch.
/// Nothing is retained. A failure emits no graphics commands.
#[no_mangle]
pub unsafe extern "C" fn cluster_sedan_v1(
    vertices: *const Point,
    count: usize,
    faces: *const Face,
    face_count: usize,
    output: *mut Point,
    cx: f64,
    cy: f64,
    rx: f64,
    ry: f64,
    fx: f64,
    fy: f64,
    vertex: Vertex,
    color: Color,
) -> i32 {
    if vertices.is_null() || faces.is_null() || output.is_null()
        || count > 20_000 || face_count > 20_000
    {
        return -1;
    }
    let local = unsafe { slice::from_raw_parts(vertices, count) };
    let world = unsafe { slice::from_raw_parts_mut(output, count) };
    let panels = unsafe { slice::from_raw_parts(faces, face_count) };
    if panels.iter().any(|f| f.indices.iter().any(|&i| i as usize >= count)) {
        return -2;
    }
    for (&[x, y, z], point) in local.iter().zip(world.iter_mut()) {
        // Match the Python evaluation order before rounding at the graphics API.
        *point = [cx + rx * x + fx * y, cy + ry * x + fy * y, z];
    }
    for face in panels {
        let [r, g, b, a] = face.color;
        color(r, g, b, a);
        for i in face.indices {
            // All indices were checked before the first callback.
            let &[x, y, z] = unsafe { world.get_unchecked(i as usize) };
            vertex(x as f32, y as f32, z as f32);
        }
    }
    0
}
