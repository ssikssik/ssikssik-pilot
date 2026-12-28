//! Screen 9 headlights and contact shadows, drawn before any car.
use super::mesh::{opacity, vehicle_point, Mesh};
use crate::scene::{math::rgba, VehicleBox};
use std::f64::consts::TAU;

const SEGMENTS: usize = 16;
/// Above the route, without writing depth over tires or lamps.
const FLOOR_Z: f64 = 0.115;
const BEAM: [(f64, f64); 8] = [
    (0.0, 127.0),
    (0.18, 122.0),
    (0.32, 108.0),
    (0.47, 83.0),
    (0.61, 54.0),
    (0.74, 27.0),
    (0.86, 9.0),
    (1.0, 0.0),
];
const SHADOW: [(f64, f64); 5] = [
    (0.0, 1.0),
    (0.53, 0.96),
    (0.70, 0.68),
    (0.84, 0.22),
    (1.0, 0.0),
];

type Ring = [(f64, f64); SEGMENTS];

fn circle() -> Ring {
    let mut angle = 0.0;
    std::array::from_fn(|_| {
        let (sin, cos) = (angle * TAU / 16.0).sin_cos();
        angle += 1.0;
        (cos, sin)
    })
}

/// Fill between consecutive rings of points in vehicle coordinates.
fn rings(mesh: &mut Mesh, vehicle: &VehicleBox, rgb: [u8; 3], rings: &[(Ring, u8)]) {
    for pair in rings.windows(2) {
        let world = |ring: &Ring| ring.map(|(x, y)| vehicle_point(vehicle, x, y, FLOOR_Z));
        let (inner, outer) = (world(&pair[0].0), world(&pair[1].0));
        for index in 0..SEGMENTS {
            let previous = (index + SEGMENTS - 1) % SEGMENTS;
            mesh.quad(
                [inner[index], inner[previous], outer[previous], outer[index]],
                rgba(rgb, pair[0].1),
                rgba(rgb, pair[1].1),
            );
        }
    }
}

fn beam(mesh: &mut Mesh, ego: &VehicleBox, side: f64) {
    let bumper = ego.length_m * 0.5;
    let contours = BEAM.map(|(radius, alpha)| {
        let ring = circle().map(|(x, y)| {
            let t = radius * y;
            let depth = 1.9 + t * if t >= 0.0 { 18.0 } else { 2.3 };
            let width = 0.21 + 4.2 * (1.0 - (-depth / 16.0).exp());
            (
                side * (0.61 + 0.016 * depth) + x * radius * width,
                bumper + depth,
            )
        });
        (ring, opacity(alpha))
    });
    rings(mesh, ego, [184, 221, 255], &contours);
}

fn footprint(vehicle: &VehicleBox) -> (f64, f64) {
    vehicle
        .object_kind
        .filter(|_| !vehicle.source.is_empty())
        .and_then(crate::models::ObjectKind::surround_size)
        .map_or((vehicle.width_m, vehicle.length_m), |size| (size.0, size.1))
}

fn shadow(mesh: &mut Mesh, vehicle: &VehicleBox, dark: bool) {
    let shade = if dark { 190.0 } else { 116.0 };
    let strength = if !vehicle.source.is_empty() && vehicle.confidence < 0.5 {
        shade * 0.5
    } else {
        shade
    };
    let (width, length) = footprint(vehicle);
    let rounded = |value: f64| value.abs().powf(0.59).copysign(value);
    let contours = SHADOW.map(|(radius, scale)| {
        let ring = circle().map(|(x, y)| {
            (
                rounded(x) * radius * 0.78 * width,
                (rounded(y) * radius * 0.63 - 0.052) * length,
            )
        });
        (ring, opacity(scale * strength))
    });
    rings(mesh, vehicle, [2, 5, 11], &contours);
}

/// Headlights of the driver's car at night, then the shadows of every vehicle.
#[must_use]
pub fn floor_effects(vehicles: &[VehicleBox], dark: bool) -> Mesh {
    let mut mesh = Mesh::default();
    if dark {
        if let Some(ego) = vehicles.iter().find(|vehicle| vehicle.source.is_empty()) {
            beam(&mut mesh, ego, -1.0);
            beam(&mut mesh, ego, 1.0);
        }
    }
    for vehicle in vehicles {
        shadow(&mut mesh, vehicle, dark);
    }
    mesh
}
