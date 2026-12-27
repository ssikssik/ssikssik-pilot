//! Accents a bend of the drawn path that matches the car's guidance.
use crate::{
    models::ClusterUiState,
    scene::{
        longitudinal_render_distance_scale, model_line_lateral_at_forward,
        model_path_lateral_at_forward, render_relative_forward_m_from_scene, strip_from_centerline,
        MeshStrip, Vec3,
    },
};

const LENGTH_M: f64 = 9.0;

/// The path really bends to `side`. Measured in physical metres, before the
/// surround camera compresses distance. A slight offset, a departing lane
/// change or an opposite bend is not enough.
fn path_bends(state: &ClusterUiState, side: f64) -> bool {
    let at = |forward| model_path_lateral_at_forward(state, forward).filter(|x| x.is_finite());
    let (Some(near), Some(mid), Some(far)) = (at(3.0), at(7.0), at(12.0)) else {
        return false;
    };
    side * (mid - near) >= 0.12 && side * (far - mid) >= 1.2
}

/// Centre of the drawn path up to 9 m, stopped short of a road edge or stripe.
fn centers(state: &ClusterUiState, path: &MeshStrip) -> Vec<Vec3> {
    let scale = longitudinal_render_distance_scale(state);
    let mut boundaries = vec![
        (
            &state.left_road_edge_points,
            state.left_road_edge_lateral_shift_m,
            -1.0,
        ),
        (
            &state.right_road_edge_points,
            state.right_road_edge_lateral_shift_m,
            1.0,
        ),
    ];
    boundaries.extend(
        state
            .lanes
            .iter()
            .filter(|lane| lane.visible && !lane.model_points.is_empty())
            .map(|lane| {
                let side = if lane.offset > state.ego_lane_offset {
                    1.0
                } else {
                    -1.0
                };
                (&lane.model_points, lane.model_lateral_shift_m, side)
            }),
    );
    let mut centers: Vec<Vec3> = Vec::new();
    let mut length = 0.0;
    for (p, q) in path.left.iter().zip(path.right.iter()) {
        let point = Vec3::new((p.x + q.x) * 0.5, (p.y + q.y) * 0.5, p.z + 0.016);
        let forward = render_relative_forward_m_from_scene(point.y, scale).max(0.0);
        if boundaries.iter().any(|(points, shift, side)| {
            model_line_lateral_at_forward(points, forward, *shift)
                .is_some_and(|x| side * (x - point.x) < 0.70)
        }) {
            break;
        }
        if let Some(&last) = centers.last() {
            let span = (point.x - last.x).hypot(point.y - last.y);
            if length + span > LENGTH_M {
                let fraction = (LENGTH_M - length) / span;
                centers.push(Vec3::new(
                    last.x + fraction * (point.x - last.x),
                    last.y + fraction * (point.y - last.y),
                    last.z,
                ));
                break;
            }
            length += span;
        }
        centers.push(point);
    }
    centers
}

fn chevrons(centers: &[Vec3]) -> Vec<MeshStrip> {
    let mut arrows = Vec::new();
    let (mut target, mut length) = (3.25, 0.0);
    for pair in centers.windows(2) {
        let (start, end) = (pair[0], pair[1]);
        let (dx, dy) = (end.x - start.x, end.y - start.y);
        let span = dx.hypot(dy);
        if span < 0.001 {
            continue;
        }
        while target <= length + span {
            let (unit_x, unit_y) = (dx / span, dy / span);
            let (x, y) = (
                start.x + unit_x * (target - length),
                start.y + unit_y * (target - length),
            );
            let z = start.z + 0.015;
            let wings = [
                Vec3::new(
                    x - unit_x * 0.48 - unit_y * 0.34,
                    y - unit_y * 0.48 + unit_x * 0.34,
                    z,
                ),
                Vec3::new(x, y, z),
                Vec3::new(
                    x - unit_x * 0.48 + unit_y * 0.34,
                    y - unit_y * 0.48 - unit_x * 0.34,
                    z,
                ),
            ];
            arrows.push(strip_from_centerline(&wings, 0.16, [239, 255, 252, 250]));
            target += 2.15;
        }
        length += span;
    }
    arrows
}

/// Never infers a destination lane. Empty when the path does not follow the turn.
#[must_use]
pub fn stock_route_markings(
    state: &ClusterUiState,
    path: &[MeshStrip],
    dark: bool,
) -> Vec<MeshStrip> {
    let (Some(path), Some(turn), true) = (
        path.first(),
        state.stock_turn,
        state.stock_route_can_follow_path(),
    ) else {
        return Vec::new();
    };
    let side = if matches!(turn.info, 1 | 3) {
        -1.0
    } else {
        1.0
    };
    if (state.left_signal && side > 0.0)
        || (state.right_signal && side < 0.0)
        || !path_bends(state, side)
    {
        return Vec::new();
    }
    let centers = centers(state, path);
    let Some(&end) = centers.last().filter(|_| centers.len() >= 2) else {
        return Vec::new();
    };
    let mut arrows = chevrons(&centers);
    if arrows.len() < 2 {
        return Vec::new();
    }
    let body = if dark {
        [30, 195, 168, 211]
    } else {
        [0, 126, 111, 231]
    };
    let strip = strip_from_centerline(&centers, 1.04, body);
    let pointed = |edge: &[Vec3]| {
        let mut edge = edge.to_vec();
        if let Some(last) = edge.last_mut() {
            *last = end;
        }
        edge
    };
    let mut result = vec![MeshStrip::new(
        pointed(&strip.left),
        pointed(&strip.right),
        body,
    )];
    result.append(&mut arrows);
    result
}
