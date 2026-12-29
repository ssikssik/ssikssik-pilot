//! Where the view looks from. The car's frame: x ahead, y to the left, z up,
//! in m, from the road under the car's camera.
use std::f64::consts::PI;

pub const WIDTH: usize = 536;
pub const HEIGHT: usize = 240;
pub const EYE: [f64; 3] = [-10., 0., 3.7];
pub const AT: [f64; 3] = [9., 0., 0.3];
/// Just behind our car, as low as its bumper.
const REAR: [f64; 3] = [-3., 0., 0.25];

/// px.
pub fn focal() -> f64 {
    WIDTH as f64 / 2. / (65_f64 / 2.).to_radians().tan()
}

pub fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Radians that the camera at this height, at its usual distance, looks down
/// to a point ahead of it.
fn down(height: f64, point: [f64; 3]) -> f64 {
    (height - point[2]).atan2(point[0] - EYE[0])
}

/// The point that the camera looks at. Higher than usual: nearer to our car, so
/// that its back stays inside the picture.
pub fn aim(height: f64) -> [f64; 3] {
    if height <= EYE[2] {
        return AT;
    }
    let down = down(EYE[2], AT) + down(height, REAR) - down(EYE[2], REAR);
    [EYE[0] + (height - AT[2]) / down.tan(), 0., AT[2]]
}

/// The camera swung around the car by an angle (radians, positive looks more to
/// the left), at a height over the road: its place, the point it looks at.
pub fn swung(angle: f64, height: f64) -> ([f64; 3], [f64; 3]) {
    let (s, c) = angle.sin_cos();
    let turn = |p: [f64; 3]| [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]];
    (turn([EYE[0], EYE[1], height]), turn(aim(height)))
}

/// The way the camera looks, its right, its down (the columns of the source).
pub fn axes(eye: [f64; 3], at: [f64; 3]) -> [[f64; 3]; 3] {
    let unit = |a: [f64; 3]| {
        let n = norm(a);
        a.map(|x| x / n)
    };
    let f = unit([at[0] - eye[0], at[1] - eye[1], at[2] - eye[2]]);
    let r = unit(cross(f, [0., 0., 1.]));
    [f, r, cross(f, r)]
}

/// A point in the car's frame: its pixel, and how far ahead of the camera.
pub fn project(point: [f64; 3], eye: [f64; 3], axes: [[f64; 3]; 3]) -> ([f64; 2], f64) {
    let v = [point[0] - eye[0], point[1] - eye[1], point[2] - eye[2]];
    let v = axes.map(|axis| dot(v, axis));
    let depth = v[0].max(0.05);
    let place = [
        focal() * v[1] / depth + WIDTH as f64 / 2.,
        focal() * v[2] / depth + HEIGHT as f64 / 2.,
    ];
    (place, v[0])
}

/// To -pi .. pi.
pub fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2. * PI) - PI
}
