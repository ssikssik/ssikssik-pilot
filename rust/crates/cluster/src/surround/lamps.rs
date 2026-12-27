//! Rear lamps of the K8 driver's car (`cluster_k8_lamps.py`).
use super::mesh::{ground_glow, Mesh, Pool};
use crate::{
    models::RearLamps,
    scene::{Color, Vec3, VehicleBox},
};
use num_traits::ToPrimitive;

type Point = (f64, f64, f64);
// K8 mesh coordinates of the left lamps. The right side is mirrored.
const BRAKE_TIP: &[Point] = &[
    (-0.403, -0.479, 0.678),
    (-0.420, -0.471, 0.643),
    (-0.435, -0.463, 0.606),
    (-0.449, -0.459, 0.568),
];
const INDICATOR: &[Point] = &[
    (-0.235, -0.497, 0.693),
    (-0.275, -0.496, 0.693),
    (-0.315, -0.495, 0.694),
    (-0.355, -0.491, 0.694),
    (-0.395, -0.487, 0.695),
];
const BRAKE_STRIP: &[Point] = &[
    (-0.071, -0.492, 0.677),
    (-0.257, -0.492, 0.678),
    (-0.405, -0.480, 0.679),
];
/// Rear-facing edge of the mirror housing and the lower bumper trim.
const REPEATERS: [&[Point]; 2] = [
    &[
        (-0.475, 0.130, 0.765),
        (-0.494, 0.126, 0.765),
        (-0.513, 0.123, 0.765),
        (-0.535, 0.124, 0.763),
        (-0.551, 0.126, 0.759),
        (-0.562, 0.132, 0.751),
    ],
    &[
        (-0.247, -0.500, 0.283),
        (-0.287, -0.495, 0.283),
        (-0.329, -0.487, 0.283),
        (-0.368, -0.477, 0.285),
    ],
];
const STEP_SECONDS: f64 = 0.065;
const MAX_STEP: u8 = 4;

/// Lit indicator segments on each side (0 to 4) and the brake lamp.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LampLevels {
    pub left: u8,
    pub right: u8,
    pub brake: bool,
}
impl LampLevels {
    #[must_use]
    pub const fn any(self) -> bool {
        self.left > 0 || self.right > 0 || self.brake
    }
}

#[derive(Default)]
pub struct LampAnimation {
    started: [Option<f64>; 2],
}
impl LampAnimation {
    pub fn update(&mut self, lamps: Option<RearLamps>, now: f64) -> LampLevels {
        let lamps = lamps.unwrap_or_default();
        let mut steps = [0; 2];
        for ((started, step), active) in self
            .started
            .iter_mut()
            .zip(&mut steps)
            .zip([lamps.left, lamps.right])
        {
            if active {
                let elapsed = (now - *started.get_or_insert(now)).max(0.0);
                *step = (elapsed / STEP_SECONDS)
                    .to_u8()
                    .map_or(MAX_STEP, |steps| steps.saturating_add(1).min(MAX_STEP));
            } else {
                *started = None;
            }
        }
        LampLevels {
            left: steps[0],
            right: steps[1],
            brake: lamps.brake,
        }
    }
}

/// Light on the road behind the car.
#[must_use]
pub fn ground_lights(vehicle: &VehicleBox, levels: LampLevels, road_z: f64) -> Mesh {
    let rear = -vehicle.length_m * 0.5;
    let z = road_z + 0.011;
    let mut mesh = Mesh::default();
    if levels.brake {
        mesh.0.extend(
            ground_glow(
                vehicle,
                &Pool {
                    z,
                    center: (0.0, rear + 0.42),
                    radii: (1.38, 0.80),
                    rgb: [255, 51, 64],
                    alpha: 144,
                },
            )
            .0,
        );
    }
    for (side, step) in [(-1.0, levels.left), (1.0, levels.right)] {
        if step > 0 {
            mesh.0.extend(
                ground_glow(
                    vehicle,
                    &Pool {
                        z,
                        center: (side * vehicle.width_m * 0.51, rear + 0.40),
                        radii: (0.81, 0.79),
                        rgb: [255, 157, 30],
                        alpha: 119 + 9 * step,
                    },
                )
                .0,
            );
        }
    }
    mesh
}

struct Stroke {
    width_x: f64,
    width_z: f64,
    color: Color,
    depth: f64,
}
const fn bar(width_z: f64, color: Color, depth: f64) -> Stroke {
    Stroke {
        width_x: 0.0,
        width_z,
        color,
        depth,
    }
}
const fn edge(width_x: f64, color: Color, depth: f64) -> Stroke {
    Stroke {
        width_x,
        width_z: 0.0,
        color,
        depth,
    }
}
const BRAKE_STRIP_STROKES: [Stroke; 3] = [
    bar(0.026, [255, 23, 38, 55], 0.001),
    bar(0.014, [255, 40, 49, 242], 0.0),
    bar(0.0065, [255, 114, 118, 255], -0.001),
];
const BRAKE_TIP_STROKES: [Stroke; 2] = [
    edge(0.027, [255, 26, 39, 100], 0.001),
    edge(0.016, [255, 75, 78, 247], -0.001),
];
const INDICATOR_STROKES: [Stroke; 3] = [
    bar(0.030, [255, 139, 13, 85], 0.001),
    bar(0.016, [255, 162, 22, 255], 0.0),
    bar(0.007, [255, 223, 124, 255], -0.001),
];
const REPEATER_STROKES: [Stroke; 3] = [
    bar(0.020, [255, 144, 28, 93], 0.001),
    bar(0.011, [255, 170, 46, 255], 0.0),
    bar(0.005, [255, 222, 136, 255], -0.001),
];

/// Lit lamp faces. Mirrored strips wind the other way, so draw them without culling.
#[must_use]
pub fn lamp_faces(vehicle: &VehicleBox, levels: LampLevels, repeaters: bool) -> Mesh {
    let mut mesh = Mesh::default();
    let mut paint = |points: &[Point], mirror: f64, strokes: &[Stroke]| {
        let world = |(x, y, z): Point| -> Vec3 {
            super::mesh::vehicle_point(
                vehicle,
                x * vehicle.width_m,
                y * vehicle.length_m,
                0.035 + z * vehicle.height_m,
            )
        };
        for stroke in strokes {
            for pair in points.windows(2) {
                let at = |(x, y, z): Point, sign: f64| {
                    world((
                        x * mirror + sign * stroke.width_x,
                        y + stroke.depth,
                        z + sign * stroke.width_z,
                    ))
                };
                mesh.quad(
                    [
                        at(pair[0], -1.0),
                        at(pair[1], -1.0),
                        at(pair[1], 1.0),
                        at(pair[0], 1.0),
                    ],
                    stroke.color,
                    stroke.color,
                );
            }
        }
    };
    if levels.brake {
        for mirror in [1.0, -1.0] {
            paint(BRAKE_STRIP, mirror, &BRAKE_STRIP_STROKES);
        }
        for mirror in [1.0, -1.0] {
            paint(BRAKE_TIP, mirror, &BRAKE_TIP_STROKES);
        }
    }
    for (mirror, step) in [(1.0, levels.left), (-1.0, levels.right)] {
        if step == 0 {
            continue;
        }
        paint(
            &INDICATOR[..=usize::from(step.min(MAX_STEP))],
            mirror,
            &INDICATOR_STROKES,
        );
        if repeaters {
            for strip in REPEATERS {
                paint(strip, mirror, &REPEATER_STROKES);
            }
        }
    }
    mesh
}
