//! Turn drawing from the car's own guidance. Distances stay in metres.
use super::route_markings::stock_route_markings;
use crate::{
    config::{cluster_camera_view_is_road_camera, EGO_FORWARD_M},
    models::{ClusterUiState, StockTurn},
    scene::{
        longitudinal_render_distance_scale,
        math::{clamp, rgba},
        strip_from_centerline, ClusterScene, MeshStrip, Vec3,
    },
};
use num_traits::ToPrimitive;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const Z: f64 = 0.156;
type Point = (f64, f64);

/// Drawn turn angle, positive to the right. An icon gives a direction, not a radius.
fn turn_angle(turn: &StockTurn) -> f64 {
    match turn.info {
        7 => -180.0,
        1 | 2 if turn.angle_deg != 0.0 => turn.angle_deg,
        1 | 2 => {
            let gentle = matches!(turn.display_type, 0x47 | 0x0D | 0x42 | 0x51 | 0x2C);
            (if turn.info == 1 { -1.0 } else { 1.0 }) * if gentle { 35.0 } else { 90.0 }
        }
        3 => -28.0,
        4 => 28.0,
        10 => match turn.display_type {
            0x43 => 60.0,
            0x44 => 35.0,
            0x45 => -70.0,
            _ => 0.0,
        },
        _ => 0.0,
    }
}

/// Bounded prefix of the live path. Never extends a road round a blind corner.
/// Also reports whether the path already bends towards `side`.
fn trace(state: &ClusterUiState, distance: f64, side: f64, scale: f64) -> (Vec<Point>, bool) {
    let mut points = vec![(0.0, 0.0)];
    let mut matched = false;
    for point in &state.model_path {
        let (mut x, mut y) = (point.lateral_m, point.forward_m);
        if !x.is_finite() || !y.is_finite() {
            return (Vec::new(), false);
        }
        let (px, py) = points[points.len() - 1];
        if y <= py + 0.1 {
            continue;
        }
        if y > distance {
            x = px + (x - px) * (distance - py) / (y - py);
            y = distance;
        }
        if x.abs() > 6.0 + 0.095 * y {
            break;
        }
        points.push((x, y));
        if side != 0.0 && y > 3.0 && y < 36.0 && side * x > 2.0 && side * (x - px) > 0.38 * (y - py)
        {
            matched = true;
        }
        if y >= distance || points.len() >= 36 {
            break;
        }
    }
    for point in &mut points {
        point.1 *= scale;
    }
    (points, matched)
}

fn arc(center: Point, heading: f64, sweep: f64, radius: f64) -> Vec<Point> {
    let sign = if sweep > 0.0 { 1.0 } else { -1.0 };
    let steps = (sweep.abs() * 7.0).ceil().to_u32().unwrap_or(6).max(6);
    (0..=steps)
        .map(|index| {
            let angle = heading + sweep * f64::from(index) / f64::from(steps);
            (
                center.0 + sign * radius * (heading.cos() - angle.cos()),
                center.1 + sign * radius * (angle.sin() - heading.sin()),
            )
        })
        .collect()
}

/// Latch so that a late distance countdown cannot draw the same turn twice.
pub struct ManeuverRoad {
    info: i64,
    distance: f64,
    last: f64,
    entered: bool,
    finished: bool,
    straight_since: Option<f64>,
}
impl Default for ManeuverRoad {
    fn default() -> Self {
        Self {
            info: 0,
            distance: 0.0,
            last: f64::NEG_INFINITY,
            entered: false,
            finished: false,
            straight_since: None,
        }
    }
}

impl ManeuverRoad {
    #[must_use]
    pub fn markings(
        &mut self,
        state: &ClusterUiState,
        scene: &ClusterScene,
        dark: bool,
        now: f64,
    ) -> Vec<MeshStrip> {
        let Some(turn) = state.stock_turn.filter(|turn| {
            matches!(turn.info, 1..=4 | 6..=8 | 10)
                && state.onroad
                && turn.fork.is_none_or(|fork| fork.curves.is_none())
                && !state.external_nav_active
                && !state.surround_view_active
                && !matches!(state.gear_text.as_deref(), Some("P" | "R" | "N"))
                && !cluster_camera_view_is_road_camera(state.camera_view_mode)
                && turn.distance_m > 0.0
                && turn.distance_m <= 90.0
        }) else {
            *self = Self::default();
            return Vec::new();
        };
        let distance = turn.distance_m;
        let elapsed = now - self.last;
        if self.info != turn.info
            || !(0.0..0.5).contains(&elapsed)
            || distance > self.distance + 12.0
        {
            *self = Self::default();
        }
        self.last = now;
        self.info = turn.info;
        self.distance = distance;
        let angle = turn_angle(&turn);
        let side = if angle == 0.0 { 0.0 } else { angle.signum() };
        // A turn signal can put the lane-change display into preparation before
        // an ordinary turn. Keep its cue until actual lateral movement begins.
        let preparing = state.lane_change_phase == "preparing"
            && state.lane_change_progress == 0.0
            && matches!(turn.info, 1 | 2 | 7)
            && state.lane_change.as_deref() == Some(if side < 0.0 { "left" } else { "right" });
        if self.finished
            || !turn.path_fresh
            || state.model_path.is_empty()
            || (state.lane_change_phase != "idle" && !preparing)
        {
            self.straight_since = None;
            return Vec::new();
        }
        if (side > 0.0 && state.left_signal) || (side < 0.0 && state.right_signal) {
            return Vec::new();
        }
        let scale = longitudinal_render_distance_scale(state);
        let (trace, mut matched) = trace(state, distance.max(16.0), side, scale);
        let Some(&end) = trace.last().filter(|end| trace.len() >= 2 && end.1 >= 1.0) else {
            return Vec::new();
        };
        if !self.follow_steering(state, &turn, side, end.0, &mut matched, now) {
            return Vec::new();
        }
        let paint = Paint {
            turn: &turn,
            dark,
            now,
            shift: scene.scene_shift_x_m,
            strips: Vec::new(),
        };
        // A model bend replaces the drawing once it is visible. Never append a
        // second 90-degree bend to a path that has already taken that turn.
        if matched && (matches!(turn.info, 1..=4) || self.entered) && distance < 58.0 {
            let measured = stock_route_markings(state, &scene.planned_path, dark);
            return if measured.is_empty() {
                paint.draw(&trace, &[], 1.0)
            } else {
                measured
            };
        }
        if self.entered && !matched {
            return Vec::new();
        }
        schematic(&trace, &turn, angle, (distance * scale).max(4.5))
            .map_or_else(Vec::new, |(prefix, future, size)| {
                paint.draw(&prefix, &future, size)
            })
    }

    /// The receiver may still report a distance after the car has turned.
    /// Require both the measured steering and a consistent model bend.
    /// Returns false while the car is straightening out of the turn.
    fn follow_steering(
        &mut self,
        state: &ClusterUiState,
        turn: &StockTurn,
        side: f64,
        end_x: f64,
        matched: &mut bool,
        now: f64,
    ) -> bool {
        let Some(steering) = state
            .steering_angle_deg
            .filter(|angle| matches!(turn.info, 1 | 2 | 7) && angle.is_finite())
        else {
            return true;
        };
        if *matched && turn.distance_m <= 55.0 && -side * steering >= 35.0 {
            self.entered = true;
        }
        if self.entered && -side * steering >= 25.0 && side * end_x > 1.0 {
            *matched = true;
        }
        if self.entered && !*matched && steering.abs() < 25.0 {
            let since = *self.straight_since.get_or_insert(now);
            if now - since >= 0.25 {
                self.finished = true;
            }
            return false;
        }
        self.straight_since = None;
        true
    }
}

/// Measured part, inferred part and size of the turn drawing.
fn schematic(
    trace: &[Point],
    turn: &StockTurn,
    angle: f64,
    end: f64,
) -> Option<(Vec<Point>, Vec<Point>, f64)> {
    let size = (0.67 + end / 42.0).min(1.35);
    let radius = if turn.info == 7 { 2.65 } else { 3.5 } * size;
    let start = (end - (angle.abs() / 90.0).min(1.0) * radius).max(4.0);
    let mut prefix: Vec<Point> = trace
        .iter()
        .copied()
        .filter(|point| point.1 < start)
        .collect();
    let &(x0, y0) = prefix.last()?;
    if trace.last()?.1 >= start {
        let (x1, y1) = trace[prefix.len()];
        prefix.push((x0 + (x1 - x0) * (start - y0) / (y1 - y0), start));
    }
    let &(mut x, mut y) = prefix.last()?;
    let (bx, by) = prefix
        .iter()
        .rev()
        .copied()
        .find(|point| point.1 <= y - 4.0)
        .unwrap_or(prefix[0]);
    let heading = clamp((x - bx).atan2(y - by), -0.5, 0.5);
    // Lane paint often ends at intersections. Beyond the last observed point
    // draw only a broken direction cue, never extra lane boundaries.
    let mut future = vec![(x, y)];
    if y < start {
        x += (start - y) * heading.tan();
        y = start;
        future.push((x, y));
    }
    if angle != 0.0 {
        let sweep = angle.to_radians();
        future.extend(arc((x, y), heading, sweep, radius).into_iter().skip(1));
        let tail = if turn.info == 7 { 2.3 } else { 4.1 } * size;
        let &(x, y) = future.last()?;
        future.push((
            x + tail * (heading + sweep).sin(),
            y + tail * (heading + sweep).cos(),
        ));
    }
    Some((prefix, future, size))
}

/// Solid along the model path, dashes along the inferred direction.
struct Paint<'a> {
    turn: &'a StockTurn,
    dark: bool,
    now: f64,
    shift: f64,
    strips: Vec<MeshStrip>,
}
impl Paint<'_> {
    fn point(&self, (x, y): Point, z: f64) -> Vec3 {
        Vec3::new(x - self.shift, EGO_FORWARD_M + y, z)
    }
    fn base(&self) -> [u8; 3] {
        if self.dark {
            [9, 176, 151]
        } else {
            [0, 132, 114]
        }
    }
    fn tip(&self) -> [u8; 3] {
        if self.dark {
            [117, 255, 221]
        } else {
            [0, 95, 84]
        }
    }
    fn band(&mut self, points: &[Point], width: f64, rgb: [u8; 3], alpha: u8) {
        if points.len() >= 2 {
            let points: Vec<_> = points.iter().map(|point| self.point(*point, Z)).collect();
            self.strips
                .push(strip_from_centerline(&points, width, rgba(rgb, alpha)));
        }
    }
    fn arrow(&mut self, (x, y): Point, heading: f64, size: (f64, f64), rgb: [u8; 3]) {
        let (u, v) = heading.sin_cos();
        let (length, width) = size;
        let tip = self.point((x + u * length, y + v * length), Z + 0.02);
        let left = self.point((x - v * width, y + u * width), Z + 0.02);
        let right = self.point((x + v * width, y - u * width), Z + 0.02);
        self.strips
            .push(MeshStrip::new([left, tip], [right, tip], rgba(rgb, 255)));
    }
    /// White chevrons flowing along the measured portion.
    fn chevrons(&mut self, prefix: &[Point]) {
        let mut left = 2.0 + (self.now * 3.0).rem_euclid(6.0);
        for pair in prefix.windows(2) {
            let ((x0, y0), (x1, y1)) = (pair[0], pair[1]);
            let span = (x1 - x0).hypot(y1 - y0);
            while left < span {
                let ratio = left / span;
                self.arrow(
                    (x0 + ratio * (x1 - x0), y0 + ratio * (y1 - y0)),
                    (x1 - x0).atan2(y1 - y0),
                    (0.84, 0.48),
                    [230, 255, 249],
                );
                left += 6.0;
            }
            left -= span;
        }
    }
    /// Dashes divided by arc length, not by frame count or the CAN update rate.
    fn dashes(&mut self, future: &[Point], size: f64) {
        let base = self.base();
        self.band(future, 1.42 * size, base, 62);
        let unit = 1.85 * size;
        let mut phase = 0.0;
        let mut run = vec![future[0]];
        for pair in future.windows(2) {
            let ((x0, y0), (x1, y1)) = (pair[0], pair[1]);
            let span = (x1 - x0).hypot(y1 - y0);
            let mut done = 0.0;
            while done < span - 1e-6 {
                let boundary = if run.is_empty() { unit } else { unit * 0.72 };
                let step = (span - done).min(boundary - phase);
                done += step;
                phase += step;
                let fraction = done / span;
                let point = (x0 + (x1 - x0) * fraction, y0 + (y1 - y0) * fraction);
                if !run.is_empty() {
                    run.push(point);
                }
                if phase >= boundary - 1e-6 {
                    if run.is_empty() {
                        run.push(point);
                        phase = 0.0;
                    } else {
                        self.band(&run, 1.30 * size, base, 233);
                        run.clear();
                    }
                }
            }
        }
        self.band(&run, 1.30 * size, base, 233);
    }
    fn draw(mut self, prefix: &[Point], future: &[Point], size: f64) -> Vec<MeshStrip> {
        let (base, tip) = (self.base(), self.tip());
        self.band(prefix, 1.34, base, 213);
        self.chevrons(prefix);
        if future.len() >= 2 {
            self.dashes(future, size);
        }
        let path = if future.len() > 1 { future } else { prefix };
        let [.., (a, b), (x, y)] = *path else {
            return self.strips;
        };
        match self.turn.info {
            6 => {
                for row in [-0.63, 0.0, 0.63] {
                    let y = y + row;
                    self.band(&[(x - 2.3 * size, y), (x + 2.3 * size, y)], 0.32, tip, 233);
                }
            }
            8 => {
                let ring = arc((x, y - 1.28 * size), FRAC_PI_2, -TAU, 1.28 * size);
                self.band(&ring, 0.54, tip, 233);
                self.band(&[(x, y - 0.47), (x, y + 0.47)], 0.94, base, 233);
            }
            10 if turn_angle(self.turn) == 0.0 => {
                // Enter/continue: the signal gives no exit number. Leave the ring open.
                let ring = arc((x, y), FRAC_PI_2, -1.6 * PI, 2.6 * size);
                self.band(&ring, 1.02, base, 233);
                if let Some(&end) = ring.last() {
                    self.arrow(end, -1.1 * PI, (1.48 * size, 1.15 * size), tip);
                }
            }
            _ => self.arrow((x, y), (x - a).atan2(y - b), (2.1 * size, 1.6 * size), tip),
        }
        self.strips
    }
}
