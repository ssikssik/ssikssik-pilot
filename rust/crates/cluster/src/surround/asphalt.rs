//! Screen 9 asphalt between the drawn road edges.
use super::mesh::{opacity, Mesh};
use crate::{
    config::ClusterTheme,
    scene::{
        math::{clamp, rgba},
        MeshStrip, Vec3,
    },
};

const DEPTHS: [f64; 17] = [
    -16.0, 0.0, 4.0, 6.0, 9.0, 12.0, 15.0, 19.0, 23.0, 28.0, 34.0, 41.0, 49.0, 58.0, 69.0, 82.0,
    94.0,
];
type Samples = [f64; DEPTHS.len()];
/// Each road edge is drawn as shadow, body, line and crest.
const EDGE_LAYERS: usize = 4;
const LINE_LAYER: usize = 2;

fn sample_edge(strip: &MeshStrip) -> Option<Samples> {
    let mut points: Vec<(f64, f64)> = Vec::with_capacity(strip.left.len());
    for point in strip.left.iter() {
        let x = point.x + strip.x_offset_m;
        if x.is_finite() && point.y.is_finite() && points.last().is_none_or(|last| point.y > last.0)
        {
            points.push((point.y, x));
        }
    }
    if points.len() < 2 {
        return None;
    }
    let mut index = 0;
    Some(DEPTHS.map(|depth| {
        while index + 2 < points.len() && points[index + 1].0 < depth {
            index += 1;
        }
        let ((y0, x0), (y1, x1)) = (points[index], points[index + 1]);
        x0 + (x1 - x0) * clamp((depth - y0) / (y1 - y0), 0.0, 1.0)
    }))
}

/// Left and right limit of the asphalt at each depth.
#[must_use]
pub fn road_spans(edges: &[MeshStrip], lane_width: f64, shift: f64) -> Vec<(f64, f64, f64)> {
    let lines: Vec<_> = edges
        .chunks_exact(EDGE_LAYERS)
        .take(2)
        .map(|layers| sample_edge(&layers[LINE_LAYER]))
        .collect();
    let (left, right) = match lines.as_slice() {
        [left, right] => (*left, *right),
        [Some(side)] if side[2] < 0.0 => (Some(*side), None),
        [side] => (None, *side),
        _ => (None, None),
    };
    // Missing shoulder: continue the visible bend with room for adjacent lanes.
    // These widths are for display only, never a lane or a target.
    let lane = if lane_width == 0.0 { 3.6 } else { lane_width };
    let width = 3.0 * clamp(lane, 2.4, 4.6);
    let (left, right) = match (left, right) {
        (Some(left), Some(right)) => (left, right),
        (None, None) => ([-width * 0.5; DEPTHS.len()], [width * 0.5; DEPTHS.len()]),
        (None, Some(right)) => {
            let span = width.max(right[2] + width * 0.5);
            (right.map(|x| x - span), right)
        }
        (Some(left), None) => {
            let span = width.max(width * 0.5 - left[2]);
            (left, left.map(|x| x + span))
        }
    };
    let mut last = (-width * 0.5, width * 0.5);
    DEPTHS
        .iter()
        .enumerate()
        .map(|(index, depth)| {
            // Ignore a crossing or collapsed pair instead of flipping the mesh.
            if right[index] - left[index] >= 1.8 {
                last = (left[index], right[index]);
            }
            (*depth, last.0 + shift, last.1 + shift)
        })
        .collect()
}

#[must_use]
pub fn asphalt(
    edges: &[MeshStrip],
    lane_width: f64,
    shift: f64,
    theme: &ClusterTheme,
    z: f64,
) -> Mesh {
    let mix = |amount: f64| {
        rgba(
            std::array::from_fn(|index| {
                let far = f64::from(theme.bg[index]);
                opacity(far + (f64::from(theme.road[index]) - far) * amount)
            }),
            255,
        )
    };
    let rows: Vec<_> = road_spans(edges, lane_width, shift)
        .into_iter()
        .map(|(y, left, right)| {
            let fade = clamp((76.0 - y) / 52.0, 0.0, 1.0);
            let (outside, shoulder, road) = (mix(0.0), mix(0.72 * fade), mix(fade));
            [
                (left - 0.06, outside),
                (left + 0.21, shoulder),
                (left + 0.85, road),
                (right - 0.85, road),
                (right - 0.21, shoulder),
                (right + 0.06, outside),
            ]
            .map(|(x, color)| (Vec3::new(x, y, z), color))
        })
        .collect();
    let mut mesh = Mesh::default();
    for pair in rows.windows(2) {
        let (near, far) = (&pair[0], &pair[1]);
        for index in 0..near.len() - 1 {
            mesh.triangle([near[index], near[index + 1], far[index + 1]]);
            mesh.triangle([near[index], far[index + 1], far[index]]);
        }
    }
    mesh
}
