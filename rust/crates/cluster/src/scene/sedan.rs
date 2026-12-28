//! Procedural sedan used for surrounding traffic.
use super::{
    math::{clamp, lighten, rgba},
    Color, Vec3, VehicleBox,
};
use crate::config::{GLASS_DOME_BODY, GLASS_DOME_GLASS};
use std::f64::consts::TAU;

const TRUNK_FRAC: f64 = 0.132;
const CABIN_FRAC: f64 = 0.60;
const BELT_FRAC: f64 = 0.88 / 1.35;
const GLASS_HALF_WIDTH_FRAC: f64 = 0.84;
const ROOF_WIDTH_FRAC: f64 = 0.82;
const ROOF_LENGTH_FRAC: f64 = 0.50;
const HOOD_DROP_FRAC: f64 = 0.08 / 1.35;
const FLOOR_Z: f64 = 0.035;
const WHEEL_SIDES: u8 = 12;

/// Body of the lead car on the motion screen.
pub const LEAD_BLUE: [u8; 3] = [64, 158, 247];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quad {
    pub points: [Vec3; 4],
    pub color: Color,
}
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SedanGeometry {
    pub quads: Vec<Quad>,
    pub edges: Vec<(Vec3, Vec3)>,
}

struct Palette {
    body: Color,
    side: Color,
    rear: Color,
    bumper: Color,
    glass: Color,
    side_glass: Color,
    roof_glass: Color,
    frame: Color,
    outlined: bool,
}

fn palette(vehicle: &VehicleBox) -> Palette {
    let [red, green, blue, alpha] = vehicle.body_color;
    let color = [red, green, blue];
    if !vehicle.cut_in && color == LEAD_BLUE {
        return Palette {
            body: vehicle.body_color,
            side: vehicle.side_color,
            rear: vehicle.rear_color,
            bumper: rgba([32, 65, 100], alpha),
            glass: rgba([39, 68, 98], alpha),
            side_glass: rgba([26, 49, 79], alpha),
            roof_glass: rgba([91, 172, 245], alpha),
            frame: vehicle.body_color,
            outlined: false,
        };
    }
    if !vehicle.cut_in && (vehicle.primary || color == GLASS_DOME_BODY) {
        let lift = if vehicle.primary { 8 } else { 0 };
        let tone = |value: [u8; 3]| rgba(value.map(|part| part + lift), alpha);
        return Palette {
            body: tone([173, 172, 165]),
            side: tone([128, 130, 128]),
            rear: tone([147, 146, 140]),
            bumper: rgba([68, 74, 76], alpha),
            glass: rgba([107, 109, 105], alpha),
            side_glass: rgba([86, 91, 89], alpha),
            roof_glass: rgba([126, 128, 121], alpha),
            frame: tone([160, 160, 153]),
            outlined: false,
        };
    }
    let glass = rgba(GLASS_DOME_GLASS, alpha);
    Palette {
        body: vehicle.body_color,
        side: vehicle.side_color,
        rear: vehicle.rear_color,
        bumper: vehicle.rear_color,
        glass,
        side_glass: glass,
        roof_glass: rgba(lighten(GLASS_DOME_GLASS, 0.12), alpha),
        frame: glass,
        outlined: true,
    }
}

/// Shape measurements shared by the body, wheels and cabin.
struct Frame<'a> {
    vehicle: &'a VehicleBox,
    half_w: f64,
    length: f64,
    height: f64,
    belt_z: f64,
    body_end: f64,
    trunk_end: f64,
    cabin_end: f64,
    wheel_radius: f64,
    wheel_z: f64,
    axles: [f64; 2],
}

impl<'a> Frame<'a> {
    fn new(vehicle: &'a VehicleBox) -> Self {
        let (half_w, half_l) = (vehicle.width_m * 0.5, vehicle.length_m * 0.5);
        let (length, height) = (vehicle.length_m, vehicle.height_m);
        let body_end = 0.885 * half_l;
        let trunk_end = -body_end + TRUNK_FRAC * length;
        let wheel_radius = (0.246 * height).min(0.19 * half_l).min(0.40 * half_w);
        Self {
            vehicle,
            half_w,
            length,
            height,
            belt_z: FLOOR_Z + BELT_FRAC * height,
            body_end,
            trunk_end,
            cabin_end: trunk_end + CABIN_FRAC * length,
            wheel_radius,
            wheel_z: FLOOR_Z + wheel_radius,
            axles: [-0.64 * half_l, 0.64 * half_l],
        }
    }

    fn corner(&self, x: f64, y: f64, z: f64) -> Vec3 {
        let v = self.vehicle;
        Vec3::new(
            v.center.x + v.right_x * x + v.forward_x * y,
            v.center.y + v.right_y * x + v.forward_y * y,
            z,
        )
    }

    /// Ring positions that bevel both bumpers and open each wheel arch.
    fn stations(&self) -> Vec<f64> {
        let bevel = 0.055 * self.length;
        let arch = self.wheel_radius * 1.18;
        let mut stations = vec![self.trunk_end, 0.0, self.cabin_end];
        for sign in [-1.0, 1.0] {
            stations.extend([0.0, 0.28, 0.58, 1.0].map(|f| sign * (self.body_end - bevel * f)));
        }
        for axle in self.axles {
            stations.extend([-1.0, -0.78, -0.47, 0.0, 0.47, 0.78, 1.0].map(|f| axle + arch * f));
        }
        stations.retain(|y| (-self.body_end..=self.body_end).contains(y));
        stations.sort_by(f64::total_cmp);
        stations.dedup();
        stations
    }

    fn section(&self, y: f64) -> [Vec3; 12] {
        let height = self.height;
        let bevel = 0.055 * self.length;
        let arch = self.wheel_radius * 1.18;
        let sill = FLOOR_Z + 0.19 * height;
        let bumper = FLOOR_Z + 0.23 * height;
        let end = clamp((y.abs() - (self.body_end - bevel)) / bevel, 0.0, 1.0);
        let axle = (y - self.axles[0]).abs().min((y - self.axles[1]).abs());
        let fender = 1.0 - 0.045 * clamp(axle / (0.21 * self.length), 0.0, 1.0);
        let width = self.half_w * (fender - end * end * 0.16);
        let hood = clamp(
            (y - self.cabin_end) / (self.body_end - self.cabin_end).max(1e-6),
            0.0,
            1.0,
        );
        let top = self.belt_z - HOOD_DROP_FRAC * height * hood - 0.045 * height * end;
        let opening = if axle >= arch {
            0.0
        } else {
            (arch * arch - axle * axle).sqrt()
        };
        let arch_z = if opening > 0.0 {
            self.wheel_z + opening
        } else {
            sill
        };
        let low = (sill + (bumper - sill) * end).max(arch_z);
        let ledge = low.max(top - 0.10 * height);
        let shoulder = ledge.max(top - 0.034 * height);
        let lower_side = ledge.min(low + 0.10 * height);
        let left = [
            (-0.82, low),
            (-0.94, low),
            (-1.0, lower_side),
            (-1.0, ledge),
            (-0.952, shoulder),
            (-0.844, top),
        ];
        std::array::from_fn(|index| {
            let (x, z) = if index < 6 {
                left[index]
            } else {
                let (x, z) = left[11 - index];
                (-x, z)
            };
            self.corner(x * width, y - y * end * 0.044 * x.abs().powi(4), z)
        })
    }

    fn body(&self, colors: &Palette, out: &mut SedanGeometry) {
        let sections: Vec<_> = self.stations().iter().map(|y| self.section(*y)).collect();
        let (bumper, side, rear, body) = (colors.bumper, colors.side, colors.rear, colors.body);
        let panels = [
            bumper, bumper, side, rear, body, body, body, rear, side, bumper, bumper,
        ];
        for pair in sections.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            for (i, color) in panels.into_iter().enumerate() {
                out.quads.push(Quad {
                    points: [a[i], a[i + 1], b[i + 1], b[i]],
                    color,
                });
            }
            if colors.outlined {
                out.edges.extend([5, 6].map(|i| (a[i], b[i])));
            }
        }
        for (section, front) in [(sections.first(), false), (sections.last(), true)] {
            let Some(section) = section else { continue };
            for (i, color) in (1..).zip([bumper, rear, rear, body]) {
                let mut points = [section[i], section[11 - i], section[10 - i], section[i + 1]];
                if front {
                    points.reverse();
                }
                out.quads.push(Quad { points, color });
            }
        }
    }

    fn wheel(&self, side: f64, axle: f64, alpha: u8, out: &mut SedanGeometry) {
        let tire = rgba([51, 55, 61], alpha);
        let tread = rgba([39, 43, 49], alpha);
        let rim = rgba([169, 183, 197], alpha);
        let hub = rgba([93, 107, 121], alpha);
        let outer = side * self.half_w * 0.998;
        let inner = side * self.half_w * 0.775;
        let ring = |x: f64, radius: f64, index: u8| {
            let (sin, cos) =
                (f64::from(index % WHEEL_SIDES) * TAU / f64::from(WHEEL_SIDES)).sin_cos();
            self.corner(x, axle + radius * cos, self.wheel_z + radius * sin)
        };
        let radius = self.wheel_radius;
        let center = self.corner(outer, axle, self.wheel_z);
        for i in 0..WHEEL_SIDES {
            let j = i + 1;
            for (mut points, color) in [
                (
                    [
                        ring(outer, radius, i),
                        ring(inner, radius, i),
                        ring(inner, radius, j),
                        ring(outer, radius, j),
                    ],
                    tread,
                ),
                (
                    [
                        ring(outer, radius, i),
                        ring(outer, radius, j),
                        ring(outer, 0.73 * radius, j),
                        ring(outer, 0.73 * radius, i),
                    ],
                    tire,
                ),
                (
                    [
                        ring(outer, 0.73 * radius, i),
                        ring(outer, 0.73 * radius, j),
                        center,
                        center,
                    ],
                    if i % 2 == 0 { rim } else { hub },
                ),
            ] {
                if side < 0.0 {
                    points.reverse();
                }
                out.quads.push(Quad { points, color });
            }
        }
    }

    fn cabin(&self, colors: &Palette, out: &mut SedanGeometry) {
        let top = FLOOR_Z + self.height;
        let edge_z = top - 0.048 * self.height;
        let glass_w = self.half_w * GLASS_HALF_WIDTH_FRAC;
        let roof_w = glass_w * ROOF_WIDTH_FRAC;
        let cabin = CABIN_FRAC * self.length;
        let roof_rear = self.trunk_end + 0.5 * (1.0 - ROOF_LENGTH_FRAC) * cabin;
        let roof_front = roof_rear + ROOF_LENGTH_FRAC * cabin;
        // The roof narrows toward its crown without a separate floating panel.
        let xs = [-1.0, -0.86, 0.86, 1.0];
        let base = |y: f64| xs.map(|x| self.corner(x * glass_w, y, self.belt_z));
        let roof = |y: f64| {
            [(xs[0], edge_z), (xs[1], top), (xs[2], top), (xs[3], edge_z)]
                .map(|(x, z)| self.corner(x * roof_w, y, z))
        };
        let (rear_base, front_base) = (base(self.trunk_end), base(self.cabin_end));
        let (rear_roof, front_roof) = (roof(roof_rear), roof(roof_front));
        for (a, b, middle) in [
            (&rear_base, &rear_roof, colors.glass),
            (&rear_roof, &front_roof, colors.roof_glass),
            (&front_roof, &front_base, colors.glass),
        ] {
            for (i, color) in [colors.frame, middle, colors.frame].into_iter().enumerate() {
                out.quads.push(Quad {
                    points: [a[i], a[i + 1], b[i + 1], b[i]],
                    color,
                });
            }
        }
        // Close the sloping side windows from the beltline to the roof.
        let inset = 0.14;
        let window_w = glass_w + inset * (roof_w - glass_w);
        let window_z = self.belt_z + inset * (edge_z - self.belt_z);
        for (j, sign) in [(0, -1.0), (3, 1.0)] {
            let rear = self.corner(
                sign * window_w,
                self.trunk_end + inset * (roof_rear - self.trunk_end),
                window_z,
            );
            let front = self.corner(
                sign * window_w,
                self.cabin_end + inset * (roof_front - self.cabin_end),
                window_z,
            );
            for (mut points, color) in [
                ([rear_base[j], front_base[j], front, rear], colors.body),
                (
                    [rear, front, front_roof[j], rear_roof[j]],
                    colors.side_glass,
                ),
            ] {
                if sign < 0.0 {
                    points.reverse();
                }
                out.quads.push(Quad { points, color });
            }
        }
    }
}

/// Sedan panels, wheel arches and wheels in the detected car's pose.
#[must_use]
pub fn glass_dome_sedan_geometry(vehicle: &VehicleBox) -> SedanGeometry {
    let mut out = SedanGeometry::default();
    if vehicle.width_m <= 0.0 || vehicle.length_m <= 0.0 || vehicle.height_m <= 0.0 {
        return out;
    }
    let colors = palette(vehicle);
    let frame = Frame::new(vehicle);
    frame.body(&colors, &mut out);
    for sign in [-1.0, 1.0] {
        for axle in frame.axles {
            frame.wheel(sign, axle, vehicle.body_color[3], &mut out);
        }
    }
    frame.cabin(&colors, &mut out);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::{vehicle_box, VehicleGeometry, VehicleMetadata};

    fn car(color: [u8; 3], cut_in: bool) -> VehicleBox {
        vehicle_box(
            &VehicleGeometry {
                forward: 20.0,
                lane_width: 3.6,
                ..VehicleGeometry::default()
            },
            color,
            &VehicleMetadata {
                cut_in,
                ..VehicleMetadata::default()
            },
        )
    }

    #[test]
    fn sedan_stays_inside_its_measured_box() {
        let car = car(GLASS_DOME_BODY, false);
        let sedan = glass_dome_sedan_geometry(&car);
        for point in sedan.quads.iter().flat_map(|quad| quad.points) {
            assert!((point.x - car.center.x).abs() <= car.width_m * 0.5 + 1e-9);
            assert!((point.y - car.center.y).abs() <= car.length_m * 0.5);
            assert!((FLOOR_Z - 1e-9..=FLOOR_Z + car.height_m + 1e-9).contains(&point.z));
        }
        // 24 rings of panels, both ends, four wheels and the cabin.
        assert_eq!(sedan.quads.len(), 24 * 11 + 2 * 4 + 4 * 12 * 3 + 9 + 4);
    }

    #[test]
    fn only_warning_colours_get_an_outline() {
        assert!(glass_dome_sedan_geometry(&car(GLASS_DOME_BODY, false))
            .edges
            .is_empty());
        assert!(glass_dome_sedan_geometry(&car(LEAD_BLUE, false))
            .edges
            .is_empty());
        assert!(!glass_dome_sedan_geometry(&car([222, 72, 64], false))
            .edges
            .is_empty());
        assert!(!glass_dome_sedan_geometry(&car(GLASS_DOME_BODY, true))
            .edges
            .is_empty());
    }

    #[test]
    fn empty_boxes_have_no_shape() {
        let mut car = car(GLASS_DOME_BODY, false);
        car.height_m = 0.0;
        assert_eq!(glass_dome_sedan_geometry(&car), SedanGeometry::default());
    }
}
