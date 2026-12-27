//! Blind-spot warnings washed over the road beside the car.
use super::{
    cue::{warning_pulse, warning_side},
    mesh::{opacity, Mesh},
};
use crate::{
    config::EGO_VEHICLE_CENTER_FORWARD_M,
    models::{ClusterUiState, LaneMarking},
    scene::{
        display_lane_width_m, longitudinal_render_distance_scale,
        math::{clamp, rgba, smoothstep},
        model_line_lateral_at_forward, render_relative_forward_m_from_scene, road_world_x,
        vehicle_source_is_adas, vehicle_source_is_radar_track, ClusterScene, Vec3, VehicleBox,
    },
};

/// Distance from the lane line and opacity across the wash.
const PROFILE: [(f64, f64); 7] = [
    (-0.04, 0.0),
    (0.08, 0.13),
    (0.16, 1.0),
    (0.22, 0.48),
    (0.38, 0.22),
    (0.64, 0.09),
    (0.91, 0.0),
];
const ROWS: u32 = 16;
const AMBER_WASH: [u8; 3] = [231, 152, 66];
const RED_WASH: [u8; 3] = [255, 49, 43];

#[derive(Clone, Copy, Default)]
struct SideCue {
    visibility: f64,
    urgency: f64,
    center_y: Option<f64>,
}
impl SideCue {
    fn update(&mut self, active: bool, signaling: bool, target: f64, elapsed: f64) -> (f64, f64) {
        let center = match self.center_y.filter(|_| self.visibility > 0.0) {
            None => target,
            Some(center) if active => center + (target - center) * -(-elapsed / 0.18).exp_m1(),
            Some(center) => center,
        };
        self.center_y = Some(center);
        let fade =
            |on: bool, rise: f64, fall: f64| if on { elapsed / rise } else { -elapsed / fall };
        self.visibility = clamp(self.visibility + fade(active, 0.47, 0.70), 0.0, 1.0);
        self.urgency = clamp(
            self.urgency + fade(active && signaling, 0.30, 0.40),
            0.0,
            1.0,
        );
        let level = smoothstep(self.visibility) * (124.0 + 92.0 * smoothstep(self.urgency));
        (center, level)
    }
}

/// Beside the single plausible car in that lane, otherwise beside the driver.
fn cue_center(vehicles: &[VehicleBox], ego: (f64, f64), lane_width: f64, side: f64) -> f64 {
    let mut plausible = vehicles.iter().filter(|vehicle| {
        let lateral = side * (vehicle.center.x - ego.0);
        (vehicle_source_is_adas(&vehicle.source) || vehicle_source_is_radar_track(&vehicle.source))
            && !vehicle.primary
            && !vehicle.cut_in
            && vehicle.confidence >= 0.6
            && (0.55 * lane_width..=1.5 * lane_width).contains(&lateral)
            && (-3.5..=4.0).contains(&(vehicle.center.y - ego.1))
    });
    match (plausible.next(), plausible.next()) {
        (Some(only), None) => clamp(only.center.y, ego.1 - 1.8, ego.1 + 3.1),
        _ => ego.1 + 0.75,
    }
}

struct Wash {
    side: f64,
    center_y: f64,
    level: f64,
    rgb: [u8; 3],
}

fn nearest_lane(state: &ClusterUiState, offset: f64) -> Option<&LaneMarking> {
    state
        .lanes
        .iter()
        .filter(|mark| mark.visible && (mark.offset - offset).abs() < 0.45)
        .min_by(|a, b| {
            (a.offset - offset)
                .abs()
                .total_cmp(&(b.offset - offset).abs())
        })
}

fn paint(mesh: &mut Mesh, state: &ClusterUiState, lane_width: f64, wash: &Wash, ground_z: f64) {
    let offset = clamp(state.ego_lane_offset, -1.25, 1.25) + wash.side * 0.5;
    let lane = nearest_lane(state, offset);
    let scale = longitudinal_render_distance_scale(state);
    let (start, end) = (wash.center_y - 2.35, wash.center_y + 3.15);
    let row = |step: u32| {
        let y = start + (end - start) * f64::from(step) / f64::from(ROWS);
        let distance = render_relative_forward_m_from_scene(y, scale).max(0.0);
        let x = lane
            .and_then(|lane| {
                model_line_lateral_at_forward(
                    &lane.model_points,
                    distance,
                    lane.model_lateral_shift_m,
                )
            })
            .unwrap_or_else(|| road_world_x(offset, y, state.steering, lane_width));
        let fade = smoothstep((y - start) / 0.94) * smoothstep((end - y) / 1.1);
        PROFILE.map(|(lateral, falloff)| {
            (
                Vec3::new(x + wash.side * lateral, y, ground_z + 0.010),
                rgba(wash.rgb, opacity(wash.level * fade * falloff)),
            )
        })
    };
    for step in 0..ROWS {
        let (near, far) = (row(step), row(step + 1));
        for inner in 0..PROFILE.len() - 1 {
            // Keep both mirrored sides front-facing from above.
            let (left, right) = if wash.side > 0.0 {
                (inner, inner + 1)
            } else {
                (inner + 1, inner)
            };
            mesh.triangle([near[left], near[right], far[right]]);
            mesh.triangle([near[left], far[right], far[left]]);
        }
    }
}

/// Independent fades of the two blind-spot flags.
#[derive(Default)]
pub struct BlindSpotCue {
    last: Option<f64>,
    sides: [SideCue; 2],
}
impl BlindSpotCue {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// `motion` selects the red pulse of screen 9 while signalling towards a car.
    pub fn update(
        &mut self,
        scene: &ClusterScene,
        state: &ClusterUiState,
        now: f64,
        ground_z: f64,
        motion: bool,
    ) -> Mesh {
        let mut mesh = Mesh::default();
        if !state.blindspot_data_valid {
            self.reset();
            return mesh;
        }
        let mut elapsed = self.last.map_or(0.0, |last| now - last);
        if !(0.0..=1.0).contains(&elapsed) {
            self.reset();
            elapsed = 0.0;
        }
        self.last = Some(now);
        let lane_width = display_lane_width_m(state);
        let ego = scene
            .vehicles
            .iter()
            .find(|vehicle| vehicle.source.is_empty())
            .map_or(
                (-scene.scene_shift_x_m, EGO_VEHICLE_CENTER_FORWARD_M),
                |vehicle| (vehicle.center.x, vehicle.center.y),
            );
        let warning = if motion { warning_side(state) } else { 0 };
        let inputs = [
            (
                -1,
                state.left_blindspot,
                state.left_signal && !state.right_signal,
            ),
            (
                1,
                state.right_blindspot,
                state.right_signal && !state.left_signal,
            ),
        ];
        for (cue, (direction, active, signaling)) in self.sides.iter_mut().zip(inputs) {
            if !active && cue.visibility == 0.0 {
                continue;
            }
            let side = f64::from(direction);
            let target = if active {
                cue_center(&scene.vehicles, ego, lane_width, side)
            } else {
                ego.1 + 0.75
            };
            let (center_y, level) = cue.update(active, signaling, target, elapsed);
            if level < 1.0 {
                continue;
            }
            let (level, rgb) = if direction == warning {
                ((level * 1.35).min(255.0) * warning_pulse(now), RED_WASH)
            } else {
                (level, AMBER_WASH)
            };
            let wash = Wash {
                side,
                center_y,
                level,
                rgb,
            };
            paint(&mut mesh, state, lane_width, &wash, ground_z);
        }
        mesh
    }
}
