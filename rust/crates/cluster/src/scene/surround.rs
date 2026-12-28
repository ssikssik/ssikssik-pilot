//! Lane-following headings, paint and path of the surround screens.
use super::{
    geometry::strip_from_centerline,
    lines::{model_line_lateral_at_forward, render_relative_forward_m_from_scene},
    math::{clamp, rgba},
    path::model_path_centerline,
    Color, MeshStrip, PathBlocker, Vec3, VehicleBox,
};
use crate::{
    config::{ClusterTheme, BLUE, BLUE_SOFT, DEFAULT_LANE_WIDTH_M, PATH_START_M},
    models::ClusterUiState,
};

#[must_use]
pub fn vehicle_box_with_road_heading(mut vehicle: VehicleBox, heading_rad: f64) -> VehicleBox {
    let (forward_x, forward_y) = heading_rad.sin_cos();
    vehicle.forward_x = forward_x;
    vehicle.forward_y = forward_y;
    vehicle.right_x = forward_y;
    vehicle.right_y = -forward_x;
    vehicle.road_aligned = true;
    vehicle
}

/// Lane width usable for display geometry; zero means it was not measured.
#[must_use]
pub fn display_lane_width_m(state: &ClusterUiState) -> f64 {
    let width = if state.lane_width_m == 0.0 {
        DEFAULT_LANE_WIDTH_M
    } else {
        state.lane_width_m
    };
    clamp(width, 2.4, 4.6)
}

/// Lateral offset and slope of each lane line beside the vehicle.
fn nearby_lines(vehicle: &VehicleBox, state: &ClusterUiState, scale: f64) -> Vec<(f64, f64)> {
    let forward = render_relative_forward_m_from_scene(vehicle.center.y, scale);
    let half_wheelbase = vehicle.length_m * 0.30 / scale;
    let lane_width = display_lane_width_m(state);
    state
        .lanes
        .iter()
        .filter(|marking| marking.visible && marking.model_points.len() >= 2)
        .filter_map(|marking| {
            let points = &marking.model_points;
            let (first, last) = (points.first()?.forward_m, points.last()?.forward_m);
            if !(first..=last).contains(&forward) {
                return None;
            }
            let near = first.max(forward - half_wheelbase);
            let far = last.min(forward + half_wheelbase);
            if far - near < 2.0 {
                return None;
            }
            let lane_x =
                model_line_lateral_at_forward(points, forward, marking.model_lateral_shift_m)?;
            let near_x = model_line_lateral_at_forward(points, near, 0.0)?;
            let far_x = model_line_lateral_at_forward(points, far, 0.0)?;
            let offset = lane_x - vehicle.center.x;
            let slope = (far_x - near_x) / ((far - near) * scale);
            (offset.is_finite() && slope.is_finite() && offset.abs() < lane_width)
                .then_some((offset, slope))
        })
        .collect()
}

/// Align the car with a chord spanning its wheelbase in the rendered lane.
#[must_use]
pub fn surround_vehicle_heading(
    vehicle: VehicleBox,
    state: &ClusterUiState,
    scale: f64,
) -> VehicleBox {
    if vehicle.source.is_empty()
        || vehicle.source == "carState"
        || vehicle.cut_in
        || !vehicle.longitudinal_m.is_some_and(|range| range > 0.0)
        || vehicle.forward_y <= 0.0
        || vehicle.absolute_speed_kph.is_some_and(|speed| speed < 0.0)
    {
        return vehicle;
    }
    let lines = nearby_lines(&vehicle, state, scale);
    let by_offset = |a: &&(f64, f64), b: &&(f64, f64)| a.0.total_cmp(&b.0);
    let left = lines.iter().filter(|line| line.0 <= 0.0).max_by(by_offset);
    let right = lines.iter().filter(|line| line.0 >= 0.0).min_by(by_offset);
    let (lane_heading, weight) = match (left, right) {
        (Some(left), Some(right)) if right.0 - left.0 > 0.01 => {
            let fraction = -left.0 / (right.0 - left.0);
            ((left.1 + (right.1 - left.1) * fraction).atan(), 1.0)
        }
        _ => {
            let Some((offset, slope)) = lines.iter().min_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))
            else {
                return vehicle;
            };
            // Trust a single boundary less as the car moves away from it.
            let distance = offset.abs() / display_lane_width_m(state);
            (slope.atan(), clamp(2.0 * (1.0 - distance), 0.0, 1.0))
        }
    };
    let heading = vehicle.forward_x.atan2(vehicle.forward_y);
    vehicle_box_with_road_heading(vehicle, heading + (lane_heading - heading) * weight)
}

/// Neutral paint for grey and blue lane lines; other colours are kept.
#[must_use]
pub fn surround_marking_color(color: [u8; 3], theme: &ClusterTheme) -> Color {
    let spread = color
        .iter()
        .max()
        .zip(color.iter().min())
        .map_or(0, |(a, b)| a - b);
    if color != BLUE && color != BLUE_SOFT && spread > 18 {
        return rgba(color, 255);
    }
    if theme.is_dark {
        [171, 173, 177, 153]
    } else {
        [236, 232, 225, 176]
    }
}

/// One flat band over the next 20 m that narrows with distance.
#[must_use]
pub fn surround_path_strips(
    state: &ClusterUiState,
    lane_width: f64,
    blockers: &[PathBlocker],
    theme: &ClusterTheme,
) -> Vec<MeshStrip> {
    const TAPER: f64 = 0.78;
    let points: Vec<_> = model_path_centerline(state, lane_width, blockers)
        .into_iter()
        .filter(|point| point.y <= PATH_START_M + 20.0)
        .collect();
    let (Some(first), Some(last)) = (points.first(), points.last()) else {
        return Vec::new();
    };
    if points.len() < 2 || last.y <= first.y {
        return Vec::new();
    }
    let color = if state.lfa_active == Some(true) {
        theme.path_body
    } else {
        [148, 150, 153, 120]
    };
    let strip = strip_from_centerline(&points, 1.35, color);
    let (start, span) = (first.y, last.y - first.y);
    let taper = |edge: &[Vec3]| -> Vec<Vec3> {
        edge.iter()
            .zip(&points)
            .map(|(point, center)| {
                let width = 1.0 - TAPER * (center.y - start) / span;
                Vec3::new(
                    center.x + (point.x - center.x) * width,
                    center.y + (point.y - center.y) * width,
                    point.z,
                )
            })
            .collect()
    };
    vec![MeshStrip::new(
        taper(&strip.left),
        taper(&strip.right),
        color,
    )]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        config::{dark_theme, light_theme, YELLOW},
        models::{LaneMarking, ModelPathPoint},
        scene::{vehicle_box, VehicleGeometry, VehicleMetadata},
    };

    fn line(offset: f64, slope: f64) -> LaneMarking {
        LaneMarking {
            offset,
            visible: true,
            model_points: (0..40)
                .map(|index| {
                    let forward = f64::from(index) * 2.0;
                    ModelPathPoint {
                        forward_m: forward,
                        lateral_m: offset * 3.6 + slope * forward,
                        ..ModelPathPoint::default()
                    }
                })
                .collect(),
            ..LaneMarking::default()
        }
    }

    fn lead(x: f64) -> VehicleBox {
        vehicle_box(
            &VehicleGeometry {
                forward: 14.18,
                lane_width: 3.6,
                center_x: Some(x),
                ..VehicleGeometry::default()
            },
            [1, 2, 3],
            &VehicleMetadata {
                source: "radarState".into(),
                longitudinal: Some(20.0),
                ..VehicleMetadata::default()
            },
        )
    }

    #[test]
    fn heading_follows_the_two_surrounding_lines() {
        let state = ClusterUiState {
            lane_width_m: 3.6,
            lanes: vec![line(-0.5, 0.05), line(0.5, 0.05)],
            ..ClusterUiState::default()
        };
        let car = surround_vehicle_heading(lead(1.0), &state, 0.5);
        assert!(car.road_aligned);
        // The view halves longitudinal distance, so the drawn slope doubles.
        assert!((car.forward_x / car.forward_y - 0.1).abs() < 1e-9);
        assert!((car.right_y + car.forward_x).abs() < 1e-12);
    }

    #[test]
    fn heading_is_kept_without_lines_and_for_cut_in_or_oncoming_cars() {
        let empty = ClusterUiState::default();
        assert!(!surround_vehicle_heading(lead(0.0), &empty, 0.5).road_aligned);
        let state = ClusterUiState {
            lane_width_m: 3.6,
            lanes: vec![line(-0.5, 0.05), line(0.5, 0.05)],
            ..ClusterUiState::default()
        };
        let mut car = lead(0.0);
        car.cut_in = true;
        assert!(!surround_vehicle_heading(car, &state, 0.5).road_aligned);
        let mut car = lead(0.0);
        car.absolute_speed_kph = Some(-30.0);
        assert!(!surround_vehicle_heading(car, &state, 0.5).road_aligned);
    }

    #[test]
    fn neutral_paint_keeps_the_yellow_centre_line() {
        assert_eq!(surround_marking_color(BLUE, &dark_theme())[3], 153);
        assert_eq!(
            surround_marking_color([200, 205, 210], &light_theme())[3],
            176
        );
        assert_eq!(
            surround_marking_color(YELLOW, &dark_theme()),
            rgba(YELLOW, 255)
        );
    }

    #[test]
    fn path_narrows_and_is_grey_without_steering_assist() {
        let mut state = ClusterUiState {
            model_path: line(0.0, 0.0).model_points,
            ..ClusterUiState::default()
        };
        let theme = dark_theme();
        let off = surround_path_strips(&state, 3.6, &[], &theme);
        assert_eq!(off[0].color, [148, 150, 153, 120]);
        let width = |index: usize| off[0].right[index].x - off[0].left[index].x;
        assert!((width(0) - 1.35).abs() < 1e-9);
        assert!((width(off[0].left.len() - 1) - 1.35 * 0.22).abs() < 1e-9);
        state.lfa_active = Some(true);
        assert_eq!(
            surround_path_strips(&state, 3.6, &[], &theme)[0].color,
            theme.path_body
        );
    }
}
