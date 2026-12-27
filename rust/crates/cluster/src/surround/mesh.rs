//! Vertex-coloured triangles for the surround floor.
use crate::{
    config::ClusterTheme,
    scene::{
        math::{clamp, rgba},
        Color, Vec3, VehicleBox,
    },
};
use num_traits::ToPrimitive;
use std::f64::consts::TAU;

/// Height of the painted ground below the road markings.
pub const GROUND_Z_M: f64 = -0.03;
const GROUND_HALF_WIDTH_M: f64 = 160.0;
const GROUND_ROWS_M: [f64; 8] = [-60.0, 0.0, 20.0, 40.0, 55.0, 70.0, 82.0, 92.0];
const GROUND_FADE: [f64; 8] = [0.0, 0.0, 0.0, 0.18, 0.42, 0.70, 0.90, 1.0];
/// Radius and opacity of each ring of a light pool on the road.
pub const GLOW_FALLOFF: [(f64, f64); 5] = [
    (0.0, 1.0),
    (0.27, 0.77),
    (0.54, 0.39),
    (0.78, 0.13),
    (1.0, 0.0),
];
const SHADOW_FALLOFF: [(f64, f64); 2] = [(0.0, 1.0), (1.0, 0.0)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vertex {
    pub point: Vec3,
    pub color: Color,
}

/// Triangle list; every three vertices form one front-facing triangle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh(pub Vec<Vertex>);

impl Mesh {
    pub fn triangle(&mut self, vertices: [(Vec3, Color); 3]) {
        self.0
            .extend(vertices.map(|(point, color)| Vertex { point, color }));
    }
    /// Two triangles sharing the a-c diagonal; a-b use `near`, c-d use `far`.
    pub fn quad(&mut self, [a, b, c, d]: [Vec3; 4], near: Color, far: Color) {
        self.triangle([(a, near), (b, near), (c, far)]);
        self.triangle([(a, near), (c, far), (d, far)]);
    }
}

/// Python `round()`: ties go to the even value.
#[must_use]
pub fn opacity(value: f64) -> u8 {
    clamp(value, 0.0, 255.0)
        .round_ties_even()
        .to_u8()
        .unwrap_or(0)
}

/// Point in vehicle coordinates (right, forward) placed on the scene floor.
#[must_use]
pub fn vehicle_point(vehicle: &VehicleBox, right: f64, forward: f64, z: f64) -> Vec3 {
    Vec3::new(
        vehicle.center.x + vehicle.right_x * right + vehicle.forward_x * forward,
        vehicle.center.y + vehicle.right_y * right + vehicle.forward_y * forward,
        z,
    )
}

/// Ellipse whose opacity falls off through `falloff`, in vehicle coordinates.
pub struct Pool {
    pub z: f64,
    pub center: (f64, f64),
    pub radii: (f64, f64),
    pub rgb: [u8; 3],
    pub alpha: u8,
}

fn radial(vehicle: &VehicleBox, pool: &Pool, segments: u32, falloff: &[(f64, f64)]) -> Mesh {
    let ring = |radius: f64| -> Vec<Vec3> {
        (0..=segments)
            .map(|index| {
                let (sin, cos) =
                    (f64::from(index % segments) * TAU / f64::from(segments)).sin_cos();
                vehicle_point(
                    vehicle,
                    pool.center.0 + cos * radius * pool.radii.0,
                    pool.center.1 + sin * radius * pool.radii.1,
                    pool.z,
                )
            })
            .collect()
    };
    let ink = |level: f64| rgba(pool.rgb, opacity(f64::from(pool.alpha) * level));
    let mut mesh = Mesh::default();
    for (band, pair) in falloff.windows(2).enumerate() {
        let (inner, outer) = (ring(pair[0].0), ring(pair[1].0));
        let (near, far) = (ink(pair[0].1), ink(pair[1].1));
        for index in 0..inner.len() - 1 {
            mesh.triangle([
                (inner[index], near),
                (outer[index], far),
                (outer[index + 1], far),
            ]);
            if band > 0 {
                mesh.triangle([
                    (inner[index], near),
                    (outer[index + 1], far),
                    (inner[index + 1], near),
                ]);
            }
        }
    }
    mesh
}

#[must_use]
pub fn ground_glow(vehicle: &VehicleBox, pool: &Pool) -> Mesh {
    radial(vehicle, pool, 40, &GLOW_FALLOFF)
}

/// Feathered contact shadow of screen 8.
#[must_use]
pub fn soft_shadow(vehicle: &VehicleBox) -> Mesh {
    let alpha = (18.0 + 34.0 * clamp(vehicle.confidence, 0.0, 1.0)).floor();
    let pool = Pool {
        z: 0.018,
        center: (0.0, 0.0),
        radii: (vehicle.width_m * 0.5 * 1.45, vehicle.length_m * 0.5 * 1.18),
        rgb: [0, 0, 0],
        alpha: opacity((alpha * 2.0).min(110.0)),
    };
    radial(vehicle, &pool, 12, &SHADOW_FALLOFF)
}

/// Road-coloured floor that fades into the background colour at the horizon.
#[must_use]
pub fn ground(theme: &ClusterTheme) -> Mesh {
    let colors = GROUND_FADE.map(|fade| {
        rgba(
            std::array::from_fn(|index| {
                let near = f64::from(theme.road[index]);
                opacity(near + (f64::from(theme.bg[index]) - near) * fade)
            }),
            255,
        )
    });
    let mut mesh = Mesh::default();
    for index in 0..GROUND_ROWS_M.len() - 1 {
        let (near, far) = (GROUND_ROWS_M[index], GROUND_ROWS_M[index + 1]);
        let point = |x: f64, y: f64| Vec3::new(x, y, GROUND_Z_M);
        let width = GROUND_HALF_WIDTH_M;
        mesh.quad(
            [
                point(-width, near),
                point(width, near),
                point(width, far),
                point(-width, far),
            ],
            colors[index],
            colors[index + 1],
        );
    }
    mesh
}
