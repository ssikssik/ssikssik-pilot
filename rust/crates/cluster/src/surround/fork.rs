//! Draws a confirmed, paired fork. Never infers a target lane.
use super::mesh::opacity;
use crate::{
    config::{cluster_camera_view_is_road_camera, EGO_FORWARD_M},
    models::{ClusterUiState, ForkCurves, ModelPathPoint, StockFork},
    scene::{
        longitudinal_render_distance_scale,
        math::{clamp, rgba, smoothstep},
        ClusterScene, MeshStrip, Vec3,
    },
};
use num_traits::ToPrimitive;

/// Lateral position of the lane centre at every metre ahead.
type Mid = [f64; 94];
const LEG_POINTS: usize = 41;

fn metre(index: usize) -> f64 {
    index.to_f64().unwrap_or(0.0)
}

/// Linear interpolation that holds the end values, like `numpy.interp`.
fn interpolate(at: f64, xs: &[f64], ys: &[f64]) -> f64 {
    let (Some(first), Some(last)) = (ys.first(), ys.last()) else {
        return 0.0;
    };
    match xs.partition_point(|x| *x <= at) {
        0 => *first,
        index if index >= xs.len() => *last,
        index => {
            let (x0, x1) = (xs[index - 1], xs[index]);
            ys[index - 1] + (ys[index] - ys[index - 1]) * (at - x0) / (x1 - x0)
        }
    }
}

/// Interpolation over a grid with one sample per `step` metres.
fn on_grid(at: f64, step: f64, ys: &[f64]) -> f64 {
    let xs: Vec<f64> = (0..ys.len()).map(|index| metre(index) * step).collect();
    interpolate(at, &xs, ys)
}

fn line(points: &[ModelPathPoint], shift: f64) -> Option<Mid> {
    let (first, last) = (points.first()?, points.last()?);
    if points.len() < 2 || first.forward_m > 4.0 || last.forward_m < 24.0 {
        return None;
    }
    let xs: Vec<f64> = points.iter().map(|point| point.forward_m).collect();
    let ys: Vec<f64> = points.iter().map(|point| point.lateral_m + shift).collect();
    if !xs.iter().chain(&ys).all(|value| value.is_finite())
        || xs.windows(2).any(|pair| pair[0] >= pair[1])
    {
        return None;
    }
    Some(std::array::from_fn(|index| {
        interpolate(metre(index), &xs, &ys)
    }))
}

/// Centre of the ego lane and how far ahead both of its lines are reliable.
fn corridor(state: &ClusterUiState) -> Option<(Mid, f64)> {
    // Inner lane offsets are relative to the ego lane, even while the view pans.
    let inner = |low: f64, high: f64| {
        state
            .lanes
            .iter()
            .find(|lane| lane.visible && lane.offset > low && lane.offset < high)
    };
    let (left, right) = (inner(-0.8, -0.2)?, inner(0.2, 0.8)?);
    let a = line(&left.model_points, left.model_lateral_shift_m)?;
    let b = line(&right.model_points, right.model_lateral_shift_m)?;
    let path = line(&state.model_path, 0.0)?;
    let mut mid: Mid = std::array::from_fn(|index| (a[index] + b[index]) * 0.5);
    let mut end = [&left.model_points, &right.model_points, &state.model_path]
        .into_iter()
        .filter_map(|points| points.last())
        .fold(93.0_f64, |end, point| end.min(point.forward_m))
        - 2.0;
    if let Some(index) = (0..mid.len())
        .find(|&index| !(2.5..=4.65).contains(&(b[index] - a[index])) || mid[index].abs() > 24.0)
    {
        end = end.min(metre(index) - 1.0);
    }
    if end < 24.0 || mid[3].abs() >= 0.91 || (mid[14] - path[14]).abs() >= 0.95 {
        return None;
    }
    for index in 0..16 {
        mid[index] +=
            clamp((path[index] - mid[index]) * 0.35, -0.18, 0.18) * (1.0 - metre(index) / 15.0);
    }
    Some((mid, end))
}

/// Keeps only the incoming direction and confirmation time, never an old route.
pub struct ForkRoad {
    last: f64,
    side: i64,
    since: f64,
    distance: f64,
    slope: f64,
}
impl Default for ForkRoad {
    fn default() -> Self {
        Self {
            last: f64::NEG_INFINITY,
            side: 0,
            since: 0.0,
            distance: 0.0,
            slope: 0.0,
        }
    }
}

pub struct ForkProjection {
    fork: StockFork,
    curves: ForkCurves,
    distance: f64,
    mid: Mid,
    tangent: f64,
    alpha: f64,
    now: f64,
    scale: f64,
}

impl ForkRoad {
    pub fn update(&mut self, state: &ClusterUiState, now: f64) -> Option<ForkProjection> {
        let projection = self.project(state, now);
        if projection.is_none() {
            *self = Self::default();
        }
        projection.flatten()
    }

    /// Outer `None` means the fork ended; inner `None` means it is not visible yet.
    #[expect(
        clippy::option_option,
        reason = "Losing the fork resets the confirmation, waiting for it does not"
    )]
    fn project(&mut self, state: &ClusterUiState, now: f64) -> Option<Option<ForkProjection>> {
        let turn = state.stock_turn?;
        let fork = turn.fork?;
        let curves = fork.curves?;
        if !turn.path_fresh
            || !state.onroad
            || matches!(state.gear_text.as_deref(), Some("P" | "R" | "N"))
            || state.external_nav_active
            || state.surround_view_active
            || cluster_camera_view_is_road_camera(state.camera_view_mode)
            || state.lane_change_phase != "idle"
            || (state.left_signal && turn.info == 4)
            || (state.right_signal && turn.info == 3)
            || !(turn.distance_m > 0.0 && turn.distance_m <= 105.0)
        {
            return None;
        }
        let (mid, limit) = corridor(state)?;
        let distance = turn.distance_m;
        let elapsed = now - self.last;
        let step = distance - self.distance;
        let fresh = !(0.0..0.35).contains(&elapsed)
            || turn.info != self.side
            || !(-(5.0_f64.max(elapsed * 60.0))..=2.0).contains(&step);
        self.last = now;
        self.side = turn.info;
        self.distance = distance;
        let join = limit.min(distance);
        let before = (join - 12.0).max(0.0);
        let after = if join >= 12.0 { join } else { join + 6.0 };
        let slope = (on_grid(after, 1.0, &mid) - on_grid(before, 1.0, &mid)) / (after - before);
        let slope = clamp(slope, -0.27, 0.27);
        if fresh {
            self.since = now;
            self.slope = slope;
        } else {
            self.slope += (elapsed * 6.0).min(1.0) * (slope - self.slope);
        }
        if now - self.since < 0.16 || distance > limit {
            return Some(None);
        }
        let alpha = smoothstep((limit - distance) / 14.0)
            * smoothstep(distance / 8.0)
            * smoothstep((now - self.since - 0.16) / 0.28);
        if alpha < 0.015 {
            return Some(None);
        }
        Some(Some(ForkProjection {
            fork,
            curves,
            distance,
            mid,
            tangent: self.slope.atan(),
            alpha,
            now,
            scale: longitudinal_render_distance_scale(state),
        }))
    }
}

/// Lateral and forward position in physical metres.
struct Centerline {
    xs: Vec<f64>,
    ds: Vec<f64>,
}

struct Paint {
    offsets: (f64, f64),
    rgb: [u8; 3],
    opacity: f64,
    z: f64,
}

struct Artwork {
    strips: Vec<MeshStrip>,
    shift: f64,
    scale: f64,
}
impl Artwork {
    fn push(&mut self, left: Vec<Vec3>, right: Vec<Vec3>, color: [u8; 4]) {
        let mut strip = MeshStrip::new(left, right, color);
        strip.x_offset_m = self.shift;
        self.strips.push(strip);
    }
    fn band(&mut self, line: &Centerline, span: (usize, usize), paint: &Paint) {
        let (start, end) = span;
        if end <= start || paint.opacity < 1.0 {
            return;
        }
        let edge = |offset: f64| {
            (start..=end)
                .map(|index| {
                    Vec3::new(
                        line.xs[index] + offset,
                        EGO_FORWARD_M + line.ds[index] * self.scale,
                        paint.z,
                    )
                })
                .collect::<Vec<_>>()
        };
        let (left, right) = (edge(paint.offsets.0), edge(paint.offsets.1));
        self.push(left, right, rgba(paint.rgb, opacity(paint.opacity)));
    }
    /// Chevron at a fractional sample position.
    fn arrow(&mut self, line: &Centerline, at: f64, size: f64, strength: f64) {
        let last = metre(line.xs.len()) - 2.0;
        if strength < 0.02 || !(at > 2.0 && at < last) {
            return;
        }
        let Some(index) = at.floor().to_usize() else {
            return;
        };
        let fraction = at - at.floor();
        let vx = line.xs[index + 1] - line.xs[index];
        let vy = (line.ds[index + 1] - line.ds[index]) * self.scale;
        let length = vx.hypot(vy).max(0.01);
        let cx = line.xs[index] + fraction * vx;
        let cy = EGO_FORWARD_M + line.ds[index] * self.scale + fraction * vy;
        let (vx, vy) = (vx / length, vy / length);
        let pair = |side: f64| {
            [-0.45, 0.45].map(|base: f64| {
                let u = base - side.abs() * 1.25;
                Vec3::new(
                    cx + size * (side * vy + u * vx),
                    cy + size * (u * vy - side * vx),
                    0.145,
                )
            })
        };
        let color = [223, 255, 245, opacity(253.0 * strength)];
        let tip = pair(0.0);
        self.push(pair(-1.0).to_vec(), tip.to_vec(), color);
        self.push(tip.to_vec(), pair(1.0).to_vec(), color);
    }
    fn ribbon(&mut self, line: &Centerline, span: (usize, usize), alpha: f64, dark: bool) {
        let ink = if dark { [10, 181, 156] } else { [0, 143, 124] };
        let rim = if dark { [102, 255, 217] } else { [0, 106, 93] };
        let mut band = |offsets, rgb, opacity| {
            self.band(
                line,
                span,
                &Paint {
                    offsets,
                    rgb,
                    opacity,
                    z: 0.092,
                },
            );
        };
        band((-0.95, 0.95), ink, 249.0 * alpha);
        for side in [-1.0, 1.0] {
            band((side - 0.06, side + 0.06), rim, 247.0 * alpha);
            band((side * 1.17 - 0.10, side * 1.17 + 0.10), rim, 32.0 * alpha);
        }
    }
}

impl ForkProjection {
    /// Ends measured paint at the split so it does not cross the drawing beyond it.
    #[must_use]
    pub fn approach(&self, state: &ClusterUiState) -> ClusterUiState {
        let stop = self.distance + (1.0 - self.alpha) * (91.0 - self.distance).max(0.0);
        let trim = |points: &mut Vec<ModelPathPoint>| {
            if points.last().is_none_or(|last| last.forward_m <= stop) {
                return;
            }
            let xs: Vec<f64> = points.iter().map(|point| point.forward_m).collect();
            let ys: Vec<f64> = points.iter().map(|point| point.lateral_m).collect();
            points.retain(|point| point.forward_m < stop);
            if !points.is_empty() {
                points.push(ModelPathPoint {
                    forward_m: stop,
                    lateral_m: interpolate(stop, &xs, &ys),
                    ..ModelPathPoint::default()
                });
            }
        };
        let mut state = state.clone();
        for lane in &mut state.lanes {
            trim(&mut lane.model_points);
        }
        trim(&mut state.left_road_edge_points);
        trim(&mut state.right_road_edge_points);
        state
    }

    fn leg(&self, side: f64, samples: &[i32; 10]) -> Centerline {
        let (selected, other) = (self.fork.selected_deg, self.fork.other_deg);
        let spread = clamp((selected - other).abs() * 0.68, 8.0, 18.0).to_radians();
        let bend = if other == 0.0 {
            // Anchor the through road to the approach instead of drawing a Y.
            if side * selected > 0.0 {
                side * (2.0 * spread).min(30.0_f64.to_radians())
            } else {
                0.0
            }
        } else {
            side * spread + ((selected + other) * 0.12).to_radians()
        };
        let samples = samples.map(f64::from);
        let mut x = on_grid(self.distance, 1.0, &self.mid);
        let mut distance = self.distance;
        let mut turned = 0.0;
        let mut line = Centerline {
            xs: Vec::with_capacity(LEG_POINTS),
            ds: Vec::with_capacity(LEG_POINTS),
        };
        // Diagrammatic separation for readability. Sampled curvature is +right.
        for index in 0..LEG_POINTS {
            line.xs.push(x);
            line.ds.push(distance);
            let along = metre(index) * 2.0;
            turned += on_grid(along, 10.0, &samples) * 0.000_01;
            let heading = clamp(
                self.tangent + bend * (along / 8.0).min(1.0) + turned * 2.0,
                -0.66,
                0.66,
            );
            x += heading.sin() * 2.0;
            distance += heading.cos() * 2.0;
        }
        line
    }

    /// Equal-opacity spans of a leg, split where the two inner borders separate.
    fn runs(&self, extent: f64, rise: Option<(f64, f64)>, road: Option<&Centerline>) -> Vec<Run> {
        let mut result = Vec::new();
        let mut start = 0;
        let mut previous: Option<(u8, bool)> = None;
        for index in (0..LEG_POINTS).step_by(2) {
            let along = 2.0 * metre(index);
            let mut level = self.alpha * smoothstep((extent - along) / 22.0);
            if let Some((rise, lead)) = rise {
                level *= smoothstep((along + lead) / rise);
            }
            let value = (
                opacity(255.0 * level),
                road.is_some_and(|line| line.ds[index] - self.distance >= 16.0),
            );
            if let Some(previous) = previous {
                if value != previous || index == LEG_POINTS - 1 {
                    if previous.0 > 2 {
                        result.push(((start, index), f64::from(previous.0) / 255.0));
                    }
                    start = index;
                }
            }
            previous = Some(value);
        }
        result
    }

    fn draw_roads(
        &self,
        art: &mut Artwork,
        legs: [(&Centerline, f64); 2],
        extent: f64,
        dark: bool,
    ) {
        let road = if dark { [19, 31, 42] } else { [215, 223, 228] };
        let border = if dark {
            [136, 162, 181]
        } else {
            [121, 138, 150]
        };
        for (line, side) in legs {
            for (span, level) in self.runs(extent, Some((9.0, 3.0)), Some(line)) {
                let mut band = |offsets, rgb, opacity| {
                    art.band(
                        line,
                        span,
                        &Paint {
                            offsets,
                            rgb,
                            opacity,
                            z: 0.060,
                        },
                    );
                };
                band((-1.78, 1.78), road, 243.0 * level);
                for edge in [-1.0, 1.0] {
                    #[expect(clippy::float_cmp, reason = "Both sides are exactly -1 or 1")]
                    if edge == side || line.ds[span.0] - self.distance >= 16.0 {
                        band(
                            (edge * 1.81 - 0.03, edge * 1.81 + 0.03),
                            border,
                            164.0 * level,
                        );
                    }
                }
            }
        }
        let other = legs[0].0;
        for (span, level) in self.runs(extent, Some((10.0, 2.0)), None) {
            let mut band = |offsets, rgb, opacity| {
                art.band(
                    other,
                    span,
                    &Paint {
                        offsets,
                        rgb,
                        opacity,
                        z: 0.077,
                    },
                );
            };
            band((-0.96, 0.96), [118, 139, 160], 164.0 * level);
            for side in [-1.0, 1.0] {
                band((side - 0.04, side + 0.04), border, 190.0 * level);
            }
        }
    }

    fn draw_stem(&self, art: &mut Artwork, dark: bool) {
        let count = (self.distance / 2.0)
            .to_usize()
            .map_or(3, |count| (count + 1).max(3));
        let ds: Vec<f64> = (0..count)
            .map(|index| self.distance * metre(index) / metre(count - 1))
            .collect();
        let stem = Centerline {
            xs: ds.iter().map(|at| on_grid(*at, 1.0, &self.mid)).collect(),
            ds,
        };
        art.ribbon(&stem, (0, count - 1), 1.0, dark);
        let samples = metre(count - 1) / self.distance;
        for start in [0.0, 27.0, 54.0, 81.0] {
            let at = start + (self.now * 9.0).rem_euclid(27.0);
            if at > 6.0 && at < self.distance - 5.0 {
                let power = smoothstep((self.distance - at) / 12.0) * smoothstep((at - 6.0) / 5.0);
                art.arrow(&stem, at * samples, 0.60, power);
                art.arrow(&stem, (at - 2.6) * samples, 0.57, power * 0.53);
            }
        }
    }

    /// Replaces the planned path of one frame. The result must not be cached.
    #[must_use]
    pub fn draw(&self, mut scene: ClusterScene, dark: bool) -> ClusterScene {
        let selected = if self.fork.selected_deg > self.fork.other_deg {
            1.0
        } else {
            -1.0
        };
        let chosen = self.leg(selected, &self.curves.selected);
        let other = self.leg(-selected, &self.curves.other);
        let extent = clamp(111.0 - self.distance, 25.0, 80.0);
        let mut art = Artwork {
            strips: Vec::new(),
            shift: -scene.scene_shift_x_m,
            scale: self.scale,
        };
        self.draw_roads(
            &mut art,
            [(&other, -selected), (&chosen, selected)],
            extent,
            dark,
        );
        for (span, level) in self.runs(extent, None, None) {
            art.ribbon(&chosen, span, level, dark);
        }
        for at in [15.0, 35.0, 55.0] {
            let power = self.alpha
                * smoothstep((extent - at) / 20.0)
                * (0.84 + 0.16 * (self.now * 4.7 - at * 0.1).sin());
            art.arrow(&chosen, at / 2.0, 0.76, power);
            art.arrow(&chosen, (at - 3.0) / 2.0, 0.74, power * 0.57);
        }
        self.draw_stem(&mut art, dark);
        scene.planned_path = art.strips;
        scene.fork_path = true;
        scene
    }
}
type Run = ((usize, usize), f64);
