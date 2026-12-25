//! Screen 9 drawing only. No renderer, vehicle, or pointer survives a call.
use core::{f64::consts::TAU, slice};

unsafe extern "C" {
    fn sin(x: f64) -> f64;
    fn cos(x: f64) -> f64;
    fn exp(x: f64) -> f64;
    fn expm1(x: f64) -> f64;
    fn pow(x: f64, y: f64) -> f64;
}

#[no_mangle]
pub extern "C" fn cluster9_warning_v1(
    valid: bool,
    left: bool,
    right: bool,
    lamp_left: bool,
    lamp_right: bool,
    blind_left: bool,
    blind_right: bool,
) -> i32 {
    match (valid, left || lamp_left, right || lamp_right) {
        (true, true, false) if blind_left => -1,
        (true, false, true) if blind_right => 1,
        _ => 0,
    }
}

#[no_mangle]
pub extern "C" fn cluster9_pulse_v1(now: f64) -> f64 {
    0.72 + 0.28 * unsafe { sin(now * TAU / 1.3) }
}

/// Return 0 for a hidden cue, 1/2/3 for coast/accel/decel. Lamp -1 means unknown.
/// # Safety
/// out must point to 12 writable doubles.
#[no_mangle]
pub unsafe extern "C" fn cluster9_command_v1(
    active: bool,
    accel: f64,
    lamp: i32,
    dark: bool,
    right: f64,
    out: *mut [f64; 12],
) -> i32 {
    if !active || !accel.is_finite() || !right.is_finite() || out.is_null() {
        return 0;
    }
    let (label, day, night) = if accel.abs() <= 0.05 {
        (1, [67., 80., 94.], [189., 204., 221.])
    } else if accel > 0. {
        (2, [0., 115., 80.], [78., 235., 182.])
    } else {
        match lamp {
            0 => (3, [150., 80., 0.], [255., 187., 82.]),
            1 => (3, [180., 30., 31.], [255., 111., 102.]),
            _ => (3, [60., 80., 110.], [182., 206., 238.]),
        }
    };
    let [r, g, b] = if dark { night } else { day };
    let [tr, tg, tb] = if dark {
        [70., 85., 104.]
    } else {
        [177., 187., 198.]
    };
    let fraction = if label == 1 {
        0.
    } else {
        (accel / 2.).clamp(-1., 1.)
    };
    let mid = right - 101.;
    let width = if label == 1 {
        0.
    } else {
        11. + 90. * fraction.abs()
    };
    let start = if fraction < 0. { mid - width } else { mid };
    unsafe {
        *out = [
            fraction,
            r,
            g,
            b,
            tr,
            tg,
            tb,
            right - 218.,
            mid,
            108.,
            start,
            width,
        ]
    };
    label
}

fn smooth(x: f64) -> f64 {
    let v = x.clamp(0., 1.);
    v * v * (3. - 2. * v)
}

/// # Safety
/// The caller owns the three doubles of fade state for this one side.
#[no_mangle]
pub unsafe extern "C" fn cluster9_cue_v1(
    active: bool,
    signaling: bool,
    target: f64,
    dt: f64,
    state: *mut [f64; 3],
) -> f64 {
    if state.is_null() || !target.is_finite() || !(0.0..=1.0).contains(&dt) {
        return 0.;
    }
    let [visibility, urgency, center] = unsafe { &mut *state };
    if *visibility <= 0. || !center.is_finite() {
        *center = target;
    } else if active {
        *center += (target - *center) * unsafe { -expm1(-dt / 0.18) };
    }
    *visibility = (*visibility + if active { dt / 0.47 } else { -dt / 0.70 }).clamp(0., 1.);
    *urgency = (*urgency
        + if active && signaling {
            dt / 0.30
        } else {
            -dt / 0.40
        })
    .clamp(0., 1.);
    smooth(*visibility) * (124. + 92. * smooth(*urgency))
}

type Vertex = extern "C" fn(f32, f32, f32);
type Color = extern "C" fn(u8, u8, u8, u8);
type Point = [f64; 2];

// Python round() uses ties to even. All opacity values are in 0..255.
fn alpha(v: f64) -> u8 {
    let n = v as u8;
    let fraction = v - f64::from(n);
    n.saturating_add(u8::from(fraction > 0.5 || (fraction == 0.5 && n & 1 != 0)))
}

const PROFILE: [(f64, f64); 7] = [
    (-0.04, 0.),
    (0.08, 0.13),
    (0.16, 1.),
    (0.22, 0.48),
    (0.38, 0.22),
    (0.64, 0.09),
    (0.91, 0.),
];

/// Emit a mirrored, feathered strip on the exact lane samples used by the scene.
/// # Safety
/// rows points to 17 readable XY pairs. Both callbacks must be live in a triangle batch.
#[no_mangle]
pub unsafe extern "C" fn cluster9_wash_v1(
    rows: *const [Point; 17],
    direction: i32,
    opacity: f64,
    z: f64,
    warning: bool,
    vertex: Option<Vertex>,
    color: Option<Color>,
) -> i32 {
    let (Some(vertex), Some(color)) = (vertex, color) else {
        return -1;
    };
    if rows.is_null() || !matches!(direction, -1 | 1) || !opacity.is_finite() || !z.is_finite() {
        return -1;
    }
    let rows = unsafe { &*rows };
    if !rows.iter().flatten().all(|v| v.is_finite()) {
        return -1;
    }
    let [r, g, b] = if warning {
        [255, 49, 43]
    } else {
        [231, 152, 66]
    };
    let gain = rows
        .map(|[_, y]| opacity * smooth((y - rows[0][1]) / 0.94) * smooth((rows[16][1] - y) / 1.1));
    let emit = |i: usize, j: usize| {
        let (offset, falloff) = PROFILE[j];
        color(r, g, b, alpha(gain[i] * falloff));
        vertex(
            (rows[i][0] + direction as f64 * offset) as f32,
            rows[i][1] as f32,
            (z + 0.010) as f32,
        );
    };
    for i in 0..16 {
        for j in 0..6 {
            let (l, r) = if direction > 0 {
                (j, j + 1)
            } else {
                (j + 1, j)
            };
            emit(i, l);
            emit(i, r);
            emit(i + 1, r);
            emit(i, l);
            emit(i + 1, r);
            emit(i + 1, l);
        }
    }
    0
}

// Untransformed rings in local metres. Build only once per renderer backend.
type Ring = [Point; 16];
type Templates = [Ring; 21]; // left beam (8), right beam (8), shadow (5)
const BEAM: [(f64, u8); 8] = [
    (0., 127),
    (0.18, 122),
    (0.32, 108),
    (0.47, 83),
    (0.61, 54),
    (0.74, 27),
    (0.86, 9),
    (1., 0),
];
const SHADOW: [(f64, f64); 5] = [(0., 1.), (0.53, 0.96), (0.70, 0.68), (0.84, 0.22), (1., 0.)];

/// # Safety
/// out points to 21 writable rings, each containing 16 XY pairs of doubles.
#[no_mangle]
pub unsafe extern "C" fn cluster9_floor_templates_v1(out: *mut Templates, doubles: usize) -> i32 {
    if out.is_null() || doubles != 21 * 16 * 2 {
        return -1;
    }
    let rings = unsafe { &mut *out };
    let rounded = |v: f64| unsafe { pow(v.abs(), 0.59) }.copysign(v);
    for i in 0..16 {
        let angle = i as f64 * TAU / 16.;
        let (x, y) = unsafe { (cos(angle), sin(angle)) };
        for (j, &(radius, _)) in BEAM.iter().enumerate() {
            let t = radius * y;
            let depth = 1.9 + t * if t >= 0. { 18. } else { 2.3 };
            let width = 0.21 + 4.2 * (1. - unsafe { exp(-depth / 16.) });
            let offset = 0.61 + 0.016 * depth;
            rings[j][i] = [-offset + x * radius * width, depth];
            rings[8 + j][i] = [offset + x * radius * width, depth];
        }
        let (sx, sy) = (rounded(x), rounded(y));
        for (j, &(radius, _)) in SHADOW.iter().enumerate() {
            rings[16 + j][i] = [sx * radius * 0.78, sy * radius * 0.63 - 0.052];
        }
    }
    0
}

struct Batch {
    vertex: Vertex,
    color: Color,
}

type Vehicle = [f64; 10];

impl Batch {
    fn footprint(&self, rings: &[Ring], pose: &Vehicle, rgb: [u8; 3], opacity: &[u8], beam: bool) {
        let &[mut x, mut y, rx, ry, fx, fy, mut w, mut h, _, _] = pose;
        if beam {
            x += fx * (h * 0.5);
            y += fy * (h * 0.5);
            w = 1.;
            h = 1.;
        }
        let [r, g, b] = rgb;
        let world = |[dx, dy]: Point| {
            [
                (x + rx * (dx * w) + fx * (dy * h)) as f32,
                (y + ry * (dx * w) + fy * (dy * h)) as f32,
            ]
        };
        let point = |[x, y]: [f32; 2]| (self.vertex)(x, y, 0.115);
        let mut inner = rings[0].map(world);
        for j in 1..rings.len() {
            let outer = rings[j].map(world);
            for i in 0..16 {
                let prev = (i + 15) % 16;
                (self.color)(r, g, b, opacity[j - 1]);
                point(inner[i]);
                point(inner[prev]);
                (self.color)(r, g, b, opacity[j]);
                point(outer[prev]);
                (self.color)(r, g, b, opacity[j - 1]);
                point(inner[i]);
                (self.color)(r, g, b, opacity[j]);
                point(outer[prev]);
                point(outer[i]);
            }
            inner = outer;
        }
    }
}

/// Draw both beams before all contact shadows. Preserve the reference blend order.
/// # Safety
/// Caller owns the templates, count readable ten-double poses and active RL_TRIANGLES callbacks.
#[no_mangle]
pub unsafe extern "C" fn cluster9_floor_v1(
    templates: *const Templates,
    poses: *const Vehicle,
    count: usize,
    dark: bool,
    vertex: Option<Vertex>,
    color: Option<Color>,
) -> i32 {
    let (Some(vertex), Some(color)) = (vertex, color) else {
        return -1;
    };
    if templates.is_null() || poses.is_null() || !(1..=128).contains(&count) {
        return -1;
    }
    let rings = unsafe { &*templates };
    let poses = unsafe { slice::from_raw_parts(poses, count) };
    if !poses.iter().flatten().all(|v| v.is_finite()) {
        return -1;
    }
    let draw = Batch { vertex, color };
    if dark {
        if let Some(ego) = poses.iter().find(|v| v[8] != 0.) {
            let opacity = BEAM.map(|(_, a)| a);
            for beam in rings[..16].chunks_exact(8) {
                draw.footprint(beam, ego, [184, 221, 255], &opacity, true);
            }
        }
    }
    for v in poses {
        let shade = if dark { 190. } else { 116. };
        let strength = if v[8] == 0. && v[9] < 0.5 {
            shade * 0.5
        } else {
            shade
        };
        let opacity = SHADOW.map(|(_, scale)| alpha(scale * strength));
        draw.footprint(&rings[16..], v, [2, 5, 11], &opacity, false);
    }
    0
}
