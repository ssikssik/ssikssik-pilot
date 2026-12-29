//! The Reality View, `ui/mici/onroad/reality_view.py`: the street around the car
//! from behind and above, in place of the camera. realityviewd draws the street
//! and our own car, about 4 times a second. In between the last picture goes on
//! here, with the car and with the finger, as if all of it lay on the road. The
//! screen shows the car where it was `SHOWN_BEHIND` s ago. The path of that
//! moment is drawn here too, under our own car.
use crate::{
    context::Context,
    paint::color,
    state::{messages, Status},
};
use openpilot_reality_view::{
    memory::{folder, Newest, Pictures, Wish, BEHIND},
    pose::{aim, dot, focal, wrap, EYE, HEIGHT, WIDTH},
};
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, PixelBuffer, TextureResource},
    geometry::{MouseEvent, Point, Rect},
    scroll::{ScrollPanel, ScrollState},
    text_layout::float,
    Error,
};
use std::{
    collections::VecDeque,
    f64::consts::PI,
    ops::Range,
    path::{Path as FilePath, PathBuf},
};

const STALE_SECONDS: f64 = 7.;
const MODEL_FREQ: f64 = 20.;
/// A picture comes .2 s after its work began. Then it shows this moment, and it
/// goes on from there until the next one is there.
const SHOWN_BEHIND: f64 = BEHIND + 0.2;
/// Of modeld's frames that a picture is moved at most.
const MOST_AHEAD: f64 = 14.;
const MOST_BACK: f64 = 2.;
/// m.
const FAR_GROUND: f64 = 300.;
/// px side by side go together when the street is turned.
const WIDE: usize = 4;
/// Of 255, how much of a place our own car covers at least. The net gives it a
/// wide thin edge, in which the lane lines can be seen.
const CAR_COVERS: u8 = 128;
/// Less of it is not seen.
const CAR_FAINT: u8 = 4;
/// px at the left and right edge of the screen that keep their own swipes.
const EDGE: f64 = 48.;
/// px, less is a tap.
const MOVED: f64 = 12.;
/// px/s: a touch only stops what goes on faster, as in the lists.
const CLICKING: f64 = 120.;
/// s, of the lists' gliding (`scroll.rs`).
const AUTO_SCROLL_TC: f64 = 0.18;
/// s: the pictures are asked for where the view will be in the middle of the
/// time that they are shown.
const LEAD_SECONDS: f64 = 0.33;
/// s: how fast the view turns is taken over so long.
const SPEED_SECONDS: f64 = 0.05;
/// m over the road.
const HEIGHT_RANGE: [f64; 2] = [0.5, 30.];
/// s after the last touch the view glides back.
const RETURN_SECONDS: f64 = 3.5;
const GLIDE_SHORTEST: f64 = 0.5;
/// From one picture to the next in these steps. Both show the same moment from
/// the same place then.
const FADE_PARTS: [f64; 2] = [0.33, 0.67];

/// The view turns into the planned path.
const TURN_GAIN: f64 = 1.7;
/// m/s: slower than the first the view keeps the turn that it has, from the
/// second on it follows the path. A standing car's plan points anywhere.
const TURN_SPEEDS: [f64; 2] = [5. * 0.44704, 10. * 0.44704];
/// m/s, and how fast the view of a standing car goes back to straight.
const STANDS: f64 = 0.3;
const STRAIGHT_SECONDS: f64 = 0.8;

/// m, and `PATH_WIDTH` to each side.
const PATH_START: f64 = 2.4;
const PATH_START_BACK: f64 = 3.2;
const PATH_END: f64 = 90.;
const PATH_WIDTH: f64 = 0.92;
const PATH_ALPHA: f64 = 0.62;
/// m of it that are drawn: not seen up to the first, at full strength from the
/// second on.
const PATH_FAINT: [f64; 2] = [2., 3.];
const SLOPES: usize = 24;
/// s: hills change more slowly than bumps.
const SLOPE_SECONDS: f64 = 0.3;
/// Share of the way up the screen on a straight road, and how clear the path is
/// there.
const PATH_STOPS: [f64; 3] = [0., 0.7, 1.];
const PATH_ALPHAS: [f64; 3] = [0., 0.8, 1.];
/// m/s^2: while engaged the path shows what the plan does with the speed.
const ACCELS: [f64; 4] = [-2.5, -1.5, -0.7, -0.3];
const ACCEL_COLORS: [[f64; 4]; 3] = [
    [235., 255., 255., 40.],
    [45., 130., 210., 225.],
    [40., 0., 0., 130.],
];
const SLOW_SECONDS: f64 = 0.3;
/// m/s^2.
const BRAKE_ACCEL: f64 = -0.4;
/// s that are kept: `BEHIND`, and as long as a picture stays.
const PAST_SECONDS: f64 = 8.;

#[derive(Clone, Copy, PartialEq, Eq)]
enum WorkStep {
    Street,
    Path,
    Both,
    New,
}
const AT_REST: [WorkStep; 3] = [WorkStep::Street, WorkStep::Path, WorkStep::New];
const TURNING: [WorkStep; 2] = [WorkStep::Both, WorkStep::New];

fn swipe_angle() -> f64 {
    50_f64.to_radians() / WIDTH as f64
}
fn swipe_height() -> f64 {
    3_f64.ln() / HEIGHT as f64
}
/// With less of a turn each row of the street only gets wider.
fn straight() -> f64 {
    1.5_f64.to_radians()
}
/// The most that a picture is turned, and its height changed, until the next
/// one comes.
fn follow_angle() -> f64 {
    50_f64.to_radians()
}
fn follow_height() -> f64 {
    1.6_f64.ln()
}
fn lead_angle() -> f64 {
    35_f64.to_radians()
}
fn back_angle() -> f64 {
    5_f64.to_radians()
}
/// Radians a second, and log height a second, when gliding back.
fn glide_angle() -> f64 {
    120_f64.to_radians()
}
fn glide_height() -> f64 {
    4_f64.ln()
}
fn turns_speed() -> f64 {
    5_f64.to_radians()
}

/// numpy.interp.
fn interp(x: f64, at: &[f64], values: &[f64]) -> f64 {
    let last = at.len() - 1;
    if x <= at[0] {
        return values[0];
    }
    if x >= at[last] {
        return values[last];
    }
    let after = at.partition_point(|&a| a <= x);
    let (a, b) = (at[after - 1], at[after]);
    values[after - 1] + (values[after] - values[after - 1]) * (x - a) / (b - a)
}
fn geometric<const N: usize>(from: f64, to: f64) -> [f64; N] {
    std::array::from_fn(|i| from * (to / from).powf(i as f64 / (N - 1) as f64))
}
/// m along the path.
fn slopes_at() -> [f64; SLOPES] {
    geometric(1., PATH_END)
}

type Path = Vec<[f64; 3]>;

/// m along a path up to each of its points.
fn path_meters(path: &[[f64; 3]]) -> Vec<f64> {
    let mut far = 0.;
    let mut last = path[0];
    path.iter()
        .map(|&p| {
            far += (p[0] - last[0]).hypot(p[1] - last[1]);
            last = p;
            far
        })
        .collect()
}
fn column(path: &[[f64; 3]], k: usize) -> Vec<f64> {
    path.iter().map(|p| p[k]).collect()
}

/// The camera's place, and `[forward, right, down]` unit axes, as `swung` and
/// `axes`.
fn camera(angle: f64, height: f64) -> ([f64; 3], [[f64; 3]; 3]) {
    let (s, c) = angle.sin_cos();
    let there = aim(height);
    let (ahead, up) = (there[0] - EYE[0], there[2] - height);
    let far = ahead.hypot(up);
    let (flat, slope) = (ahead / far, up / far);
    let eye = [EYE[0] * c, EYE[0] * s, height];
    let looks = [
        [flat * c, flat * s, slope],
        [s, -c, 0.],
        [slope * c, slope * s, -flat],
    ];
    (eye, looks)
}

/// A point in the car's frame -> px and m ahead of the camera.
#[cfg(test)]
fn on_screen(point: [f64; 3], seen_from: (f64, f64)) -> ([f64; 2], f64) {
    let (eye, looks) = camera(seen_from.0, seen_from.1);
    project_with(point, eye, looks)
}
fn project_with(point: [f64; 3], eye: [f64; 3], looks: [[f64; 3]; 3]) -> ([f64; 2], f64) {
    let diff = [point[0] - eye[0], point[1] - eye[1], point[2] - eye[2]];
    let v = looks.map(|axis| dot(diff, axis));
    let depth = v[0].max(0.05);
    let f = focal();
    (
        [
            v[1] * f / depth + WIDTH as f64 / 2.,
            v[2] * f / depth + HEIGHT as f64 / 2.,
        ],
        v[0],
    )
}

/// The rows and columns of a picture (`WIDTH x HEIGHT x 4`) in which our own
/// car is.
#[derive(Clone, Debug, PartialEq, Eq)]
struct CarBox {
    rows: Range<usize>,
    cols: Range<usize>,
}
fn car_box(picture: &[u8]) -> CarBox {
    let (mut min_r, mut max_r) = (HEIGHT, 0usize);
    let (mut min_c, mut max_c) = (WIDTH, 0usize);
    let mut found = false;
    for r in (0..HEIGHT).step_by(4) {
        let row = &picture[r * WIDTH * 4..(r + 1) * WIDTH * 4];
        for c in (0..WIDTH).step_by(4) {
            if row[c * 4 + 3] > CAR_FAINT {
                found = true;
                min_r = min_r.min(r);
                max_r = max_r.max(r);
                min_c = min_c.min(c);
                max_c = max_c.max(c);
            }
        }
    }
    if !found {
        return CarBox {
            rows: 0..0,
            cols: 0..0,
        };
    }
    CarBox {
        rows: min_r.saturating_sub(4)..(max_r + 8).min(HEIGHT),
        cols: min_c.saturating_sub(4)..(max_c + 8).min(WIDTH),
    }
}

/// Our own car alone, cropped to `car_box`, straight RGBA for `Draw::image`.
fn own_car_of(picture: &[u8], box_: &CarBox) -> Vec<u8> {
    if box_.rows.is_empty() || box_.cols.is_empty() {
        return Vec::new();
    }
    let cols = box_.cols.len();
    let mut out = Vec::with_capacity(box_.rows.len() * cols * 4);
    for r in box_.rows.clone() {
        let start = (r * WIDTH + box_.cols.start) * 4;
        out.extend_from_slice(&picture[start..start + cols * 4]);
    }
    out
}

/// The street as packed little-endian `u32` RGBA (`a = 255`), with what is
/// beside our own car in its place.
fn without_car(picture: &[u8], box_: &CarBox) -> Vec<u32> {
    let mut street = vec![0u32; WIDTH * HEIGHT];
    for (r, out_row) in street.chunks_exact_mut(WIDTH).enumerate() {
        let src_row = &picture[r * WIDTH * 4..(r + 1) * WIDTH * 4];
        for (dst, px) in out_row.iter_mut().zip(src_row.chunks_exact(4)) {
            *dst = u32::from_le_bytes([px[0], px[1], px[2], 255]);
        }
        // Goes on beyond the edge when the picture is moved.
        let left_edge = out_row[WIDE];
        out_row[..WIDE].fill(left_edge);
        let right_edge = out_row[WIDTH - WIDE - 1];
        out_row[WIDTH - WIDE..].fill(right_edge);
    }
    if box_.rows.is_empty() || box_.cols.is_empty() {
        return street;
    }
    let c0 = box_.cols.start;
    let width = box_.cols.len();
    let last = width - 1;
    for r in box_.rows.clone() {
        let src_row = &picture[(r * WIDTH + c0) * 4..(r * WIDTH + c0 + width) * 4];
        let covers = |px: &[u8]| px[3] > CAR_COVERS;
        let Some(from) = src_row.chunks_exact(4).position(covers) else {
            continue;
        };
        let to = src_row.chunks_exact(4).rposition(covers).unwrap_or(from);
        let left = from.saturating_sub(2);
        let right = (to + 2).min(last);
        if right <= left + 1 {
            continue;
        }
        let out_row = &mut street[r * WIDTH + c0..r * WIDTH + c0 + width];
        let a = out_row[left].to_le_bytes().map(f32::from);
        let b = out_row[right].to_le_bytes().map(f32::from);
        let span = (right - left) as f32;
        for x in left + 1..right {
            let part = (x - left) as f32 / span;
            let rgb = [0, 1, 2].map(|k| (a[k] + (b[k] - a[k]) * part).clamp(0., 255.) as u8);
            out_row[x] = u32::from_le_bytes([rgb[0], rgb[1], rgb[2], 255]);
        }
    }
    street
}

fn copy_u32_to_rgba(src: &[u32], dst: &mut [u8]) {
    for (&pixel, chunk) in src.iter().zip(dst.chunks_exact_mut(4)) {
        chunk.copy_from_slice(&pixel.to_le_bytes());
    }
}

/// Moves pictures of the street and mixes them, on the processor.
struct Mover {
    columns: [f32; WIDTH / WIDE],
}
impl Mover {
    fn new() -> Self {
        let columns = std::array::from_fn(|g| {
            // Mean of [g*WIDE .. (g+1)*WIDE] + 0.5 - WIDTH/2 = g*WIDE + WIDE/2 - WIDTH/2
            (g * WIDE + WIDE / 2) as f32 - WIDTH as f32 / 2.
        });
        Self { columns }
    }

    /// About how the street looks from another place (angle and height), and
    /// when the car has driven on by `way` (m ahead, m left, radians left).
    fn move_street(
        &self,
        street: &[u32],
        seen_from: (f64, f64),
        place: (f64, f64),
        way: [f64; 3],
        out: &mut [u32],
    ) {
        let (eye, axes_then) = camera(seen_from.0, seen_from.1);
        let (eye_now, axes_now) = camera(place.0, place.1);
        let (s, c) = way[2].sin_cos();
        let rot = |v: [f64; 3]| [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]];
        let ahead = rot(axes_now[0]);
        let right = rot(axes_now[1]);
        let down = rot(axes_now[2]);
        let eye_now = {
            let r = rot(eye_now);
            [r[0] + way[0], r[1] + way[1], r[2]]
        };
        let f = focal();
        let right_then = axes_then.map(|axis| dot(right, axis));
        let is_straight = wrap(place.0 - seen_from.0 + way[2]).abs() < straight();
        let edge = (WIDE / 2) as i32;
        let max_col = WIDTH as i32 - 1 - edge;
        let max_row = HEIGHT as i32 - 1;

        for (r, out_row) in out.chunks_exact_mut(WIDTH).enumerate() {
            let dy = r as f64 + 0.5 - HEIGHT as f64 / 2.;
            let ray = [
                f * ahead[0] + dy * down[0],
                f * ahead[1] + dy * down[1],
                f * ahead[2] + dy * down[2],
            ];
            let far = (eye_now[2] / (-ray[2]).max(1e-3)).min(FAR_GROUND / f);
            let diff = [
                eye_now[0] - eye[0] + far * ray[0],
                eye_now[1] - eye[1] + far * ray[1],
                eye_now[2] - eye[2] + far * ray[2],
            ];
            let middle = axes_then.map(|axis| dot(diff, axis));
            let step = right_then.map(|v| far * v);

            if is_straight {
                let depth = middle[0].max(0.05);
                let src_row = (middle[2] / depth * f + HEIGHT as f64 / 2.)
                    .clamp(0., (HEIGHT - 1) as f64) as usize;
                let src_slice = &street[src_row * WIDTH..(src_row + 1) * WIDTH];
                let wider = (step[1] - middle[1] / depth * step[0]) / depth * f;
                let first = middle[1] / depth * f + WIDTH as f64 / 2. + 0.01
                    - wider * (WIDTH as f64 / 2. - 0.5);
                let wider_q = (wider * 65536.).round_ties_even() as i64;
                let first_q = (first * 65536.).round_ties_even() as i64;
                for (x, dst) in out_row.iter_mut().enumerate() {
                    let col =
                        ((wider_q * x as i64 + first_q) >> 16).clamp(0, WIDTH as i64 - 1) as usize;
                    *dst = src_slice[col];
                }
            } else {
                let m = middle.map(|v| v as f32);
                let st = step.map(|v| v as f32);
                let f32_f = f as f32;
                let half_w = WIDTH as f32 / 2. + 0.1;
                let half_h = HEIGHT as f32 / 2. + 0.1;
                for (g, dst_group) in out_row.chunks_exact_mut(WIDE).enumerate() {
                    let cx = self.columns[g];
                    let inv_z = f32_f / (st[0] * cx + m[0]).max(0.05);
                    let col = ((st[1] * cx + m[1]) * inv_z + half_w)
                        .clamp(edge as f32, max_col as f32) as i32;
                    let row =
                        ((st[2] * cx + m[2]) * inv_z + half_h).clamp(0., max_row as f32) as i32;
                    let base = (row * WIDTH as i32 + col - edge) as usize;
                    dst_group.copy_from_slice(&street[base..base + WIDE]);
                }
            }
        }
    }

    /// `part` 0 to 1: from `before` to `after`.
    fn mix(before: &[u32], after: &[u32], part: f64, out: &mut [u32]) {
        let k = (256. * part).round_ties_even() as u32;
        let inv = 256 - k;
        for ((&a, &b), dst) in before.iter().zip(after).zip(out.iter_mut()) {
            let lo = ((a & 0x00ff_00ff) * inv + (b & 0x00ff_00ff) * k) >> 8;
            let hi = ((a >> 8) & 0x00ff_00ff) * inv + ((b >> 8) & 0x00ff_00ff) * k;
            *dst = (hi & 0xff00_ff00) | (lo & 0x00ff_00ff);
        }
    }
}

/// Where the car was at each of modeld's frames.
struct Way {
    /// `(frame, m ahead, m left, radians left)`.
    places: VecDeque<(i64, f64, f64, f64)>,
    /// modeld's frame at 0 s, steady although messages come early or late.
    first: f64,
}
impl Way {
    fn new() -> Self {
        Self {
            places: VecDeque::new(),
            first: 0.,
        }
    }
    fn update(&mut self, frame: i64, trans: [f64; 3], rot: [f64; 3], now: f64) {
        let first = frame as f64 - now * MODEL_FREQ;
        if let Some(&(last, ..)) = self.places.back() {
            if !(0 < frame - last && frame - last < MODEL_FREQ as i64) {
                self.places.clear();
            }
        }
        if self.places.is_empty() {
            self.places.push_back((frame - 1, 0., 0., 0.));
            self.first = first;
        }
        let &(last, x, y, angle) = self.places.back().unwrap();
        let dt = (frame - last) as f64 / MODEL_FREQ;
        let (ahead, left, turn) = (trans[0] * dt, -trans[1] * dt, -rot[2] * dt);
        let (s, c) = angle.sin_cos();
        if self.places.len() == (PAST_SECONDS * MODEL_FREQ) as usize {
            self.places.pop_front();
        }
        self.places.push_back((
            frame,
            x + c * ahead - s * left,
            y + s * ahead + c * left,
            angle + turn,
        ));
        let alpha = if (first - self.first).abs() < 3. {
            0.05
        } else {
            1.
        };
        self.first += (first - self.first) * alpha;
    }
    fn frame(&self, now: f64) -> Option<f64> {
        (!self.places.is_empty()).then_some(now * MODEL_FREQ + self.first)
    }
    fn sample(&self, target: f64) -> (f64, f64, f64) {
        let first = self.places.front().unwrap();
        if target <= first.0 as f64 {
            return (first.1, first.2, first.3);
        }
        let last = self.places.back().unwrap();
        if target >= last.0 as f64 {
            return (last.1, last.2, last.3);
        }
        let after = self.places.partition_point(|p| (p.0 as f64) <= target);
        let a = self.places[after - 1];
        let b = self.places[after];
        let t = (target - a.0 as f64) / (b.0 - a.0) as f64;
        (
            a.1 + (b.1 - a.1) * t,
            a.2 + (b.2 - a.2) * t,
            a.3 + (b.3 - a.3) * t,
        )
    }
    /// m ahead, m left, radians left from `before` to `after`.
    fn between(&self, before: f64, after: f64) -> [f64; 3] {
        if self.places.is_empty() {
            return [0.; 3];
        }
        let (x, y, angle) = self.sample(before);
        let (x_after, y_after, angle_after) = self.sample(after);
        let (s, c) = angle.sin_cos();
        let (dx, dy) = (x_after - x, y_after - y);
        [c * dx + s * dy, c * dy - s * dx, angle_after - angle]
    }
}

/// The planned path in the view's frame (ahead, left, up).
fn path_of(x: &[f64], y: &[f64], z: &[f64]) -> Option<Path> {
    if x.len() != y.len() || x.len() != z.len() || x.len() < 2 {
        return None;
    }
    let path: Path = (0..x.len()).map(|i| [x[i], -y[i], z[0] - z[i]]).collect();
    path.iter().flatten().all(|x| x.is_finite()).then_some(path)
}

/// What the plan does with the speed at `slopes_at` m along the path, m/s^2.
fn accels_of(accels: &[f64], path: &[[f64; 3]]) -> [f64; SLOPES] {
    if accels.len() != path.len() || !accels.iter().all(|x| x.is_finite()) {
        return [0.; SLOPES];
    }
    let far = path_meters(path);
    slopes_at().map(|x| interp(x, &far, accels))
}

/// How far the view turns to the left for a planned path, nothing when the path
/// is too short to tell.
fn turn_of(path: &[[f64; 3]], v_ego: f64) -> Option<f64> {
    let far = path_meters(path);
    let end = *far.last()?;
    if end < 4. {
        return None;
    }
    let s = 14_f64.min((1.6 * v_ego).max(6.)).min(end);
    let (x, y) = (
        interp(s, &far, &column(path, 0)),
        interp(s, &far, &column(path, 1)),
    );
    let most = 40_f64.to_radians();
    let a = (TURN_GAIN * y.atan2(x.max(0.3))).clamp(-most, most);
    Some(a.signum() * (a.abs() - 4_f64.to_radians()).max(0.))
}

/// How far the view turns by itself, for each of modeld's frames.
fn turn_on(turn: f64, path: Option<&Path>, v_ego: f64) -> f64 {
    let wanted = path.and_then(|path| turn_of(path, v_ego));
    if v_ego < STANDS {
        turn * (-1. / MODEL_FREQ / STRAIGHT_SECONDS).exp()
    } else if let Some(wanted) = wanted {
        turn + (wanted - turn) * interp(v_ego, &TURN_SPEEDS, &[0., 1.])
    } else {
        turn
    }
}

/// The plan's height nods with the car over bumps, the view does not. The path's
/// mean slope up to each distance, made slow, keeps it on the road.
struct Slopes {
    slopes: [f64; SLOPES],
    /// So many of them the path before reached.
    known: usize,
    last: f64,
}
impl Slopes {
    fn steady(&mut self, mut path: Path, now: f64) -> Path {
        let far = path_meters(&path);
        let end = far[far.len() - 1];
        let at = slopes_at();
        if end < at[0] {
            return path;
        }
        let mean: Vec<f64> = path
            .iter()
            .zip(&far)
            .map(|(p, far)| p[2] / far.max(0.1))
            .collect();
        let mut slopes = at.map(|x| interp(x, &far, &mean));
        if now - self.last < 1. {
            let old = ((self.last - now) / SLOPE_SECONDS).exp();
            for (new, before) in slopes.iter_mut().zip(self.slopes).take(self.known) {
                *new += (before - *new) * old;
            }
        }
        self.slopes = slopes;
        self.known = at.partition_point(|&x| x < end) + 1;
        self.last = now;
        for (p, far) in path.iter_mut().zip(far) {
            p[2] = far * interp(far, &at, &slopes);
        }
        path
    }
}

/// From where to where the path is drawn, m along it.
fn shown_part(path: &[[f64; 3]], end: f64) -> [f64; 2] {
    let back = path[path.len() - 1][0] < -0.5;
    let start = if back { PATH_START_BACK } else { PATH_START };
    [start, end.min(PATH_END)]
}

/// How clear the path is, 0 to 1, from its first m that are drawn to its end.
/// Goes by the m along the path so turns stay visible beside and behind the car.
fn clear_at(meter: f64, first: f64, end: f64) -> f64 {
    let share = |m: f64| (m - first) / (m - EYE[0]);
    interp(share(meter) / share(end), &PATH_STOPS, &PATH_ALPHAS)
}

/// The path as a triangle strip on the screen: left and right edges alternating.
struct PathStrip {
    points: Vec<Point>,
    colors: Vec<u32>,
}

fn outline_of(path: &[[f64; 3]], seen_from: (f64, f64)) -> Option<(Vec<Point>, Vec<f64>, f64)> {
    let far = path_meters(path);
    let [start, end] = shown_part(path, *far.last()?);
    if end < start + 0.1 {
        return None;
    }
    let s: [f64; 40] = geometric(start, end);
    let columns = [0, 1, 2].map(|k| column(path, k));
    let points = s.map(|s| [0, 1, 2].map(|k| interp(s, &far, &columns[k])));
    let (eye, looks) = camera(seen_from.0, seen_from.1);
    let mut strip = Vec::with_capacity(80);
    let mut meters = Vec::with_capacity(40);
    for (i, p) in points.iter().enumerate() {
        let (a, b) = (points[i.saturating_sub(1)], points[(i + 1).min(39)]);
        let way = [b[0] - a[0], b[1] - a[1]];
        let long = way[0].hypot(way[1]) + 1e-9;
        let side = [-way[1] / long * PATH_WIDTH, way[0] / long * PATH_WIDTH];
        let (left, depth_left) = project_with([p[0] + side[0], p[1] + side[1], p[2]], eye, looks);
        let (right, depth_right) = project_with([p[0] - side[0], p[1] - side[1], p[2]], eye, looks);
        // From the car on, up to where the path leaves the picture.
        if depth_left.min(depth_right) <= 1. {
            break;
        }
        strip.push(Point {
            x: float(left[0]),
            y: float(left[1]),
        });
        strip.push(Point {
            x: float(right[0]),
            y: float(right[1]),
        });
        meters.push(s[i]);
    }
    (meters.len() >= 3).then_some((strip, meters, end))
}

fn path_strip(moment: &Moment, seen_from: (f64, f64), now: &Now) -> Option<PathStrip> {
    let path = moment.path.as_ref()?;
    let (points, meters, end) = outline_of(path, seen_from)?;
    let first = meters[0];
    let at = slopes_at();
    let mut colors = Vec::with_capacity(points.len());
    for &m in &meters {
        let rgb = match now.status {
            Status::Engaged if now.longitudinal => {
                let accel = interp(m, &at, &moment.accels);
                ACCEL_COLORS.map(|c| interp(accel, &ACCELS, &c))
            }
            Status::Engaged => [40., 225., 130.],
            Status::Override => [255.; 3],
            Status::Disengaged => [205., 212., 220.],
        };
        let alpha = (255. * PATH_ALPHA * moment.strength * clear_at(m, first, end))
            .round_ties_even()
            .clamp(0., 255.) as u8;
        let [r, g, b] = rgb.map(|x| x.round_ties_even().clamp(0., 255.) as u8);
        let c = color(r, g, b, alpha);
        colors.push(c);
        colors.push(c);
    }
    Some(PathStrip { points, colors })
}

/// How much of the way back is left at this part of its time: slow at both ends.
fn glide_left(t: f64) -> f64 {
    1. - t * t * (3. - 2. * t)
}

/// What the view needs to know in one frame of the screen.
#[derive(Clone, Debug, Default)]
struct Now {
    time: f64,
    /// Brake, left, right.
    lamps: [bool; 3],
    reverse: bool,
    v_ego: f64,
    status: Status,
    /// The speed is ours.
    longitudinal: bool,
    /// Of modeld, when a new one came.
    plan: Option<Plan>,
    /// Of cameraOdometry, when a new one came.
    odometry: Option<Odometry>,
}
#[derive(Clone, Debug, Default)]
struct Plan {
    frame: i64,
    path: Option<Path>,
    /// At the path's points, m/s^2.
    accels: Vec<f64>,
}
#[derive(Clone, Copy, Debug)]
struct Odometry {
    frame: i64,
    trans: [f64; 3],
    rot: [f64; 3],
}
impl Now {
    fn read(context: &Context, time: f64) -> Result<Self, crate::Error> {
        let messages = context.messages.borrow();
        let ui = context.ui.borrow();
        let car = messages::car_state(&messages.state)?;
        let accel = messages::car_output(&messages.state)?
            .get_actuators_output()?
            .get_accel();
        let ours = ui.status == Status::Engaged && f64::from(accel) < BRAKE_ACCEL;
        use openpilot_cereal::car_capnp::car_state::GearShifter;
        let odometry = if messages.state.topic("cameraOdometry")?.updated {
            let odo = messages::camera_odometry(&messages.state)?;
            let trans = odo.get_trans()?;
            let rot = odo.get_rot()?;
            (trans.len() == 3 && rot.len() == 3).then(|| Odometry {
                frame: odo.get_frame_id().into(),
                trans: [
                    f64::from(trans.get(0)),
                    f64::from(trans.get(1)),
                    f64::from(trans.get(2)),
                ],
                rot: [
                    f64::from(rot.get(0)),
                    f64::from(rot.get(1)),
                    f64::from(rot.get(2)),
                ],
            })
        } else {
            None
        };
        let plan = if messages.state.topic("modelV2")?.updated {
            let model = messages::model(&messages.state)?;
            let list = |list: capnp::primitive_list::Reader<'_, f32>| -> Vec<f64> {
                list.iter().map(f64::from).collect()
            };
            let position = model.get_position()?;
            Some(Plan {
                frame: model.get_frame_id().into(),
                path: path_of(
                    &list(position.get_x()?),
                    &list(position.get_y()?),
                    &list(position.get_z()?),
                ),
                accels: list(model.get_acceleration()?.get_x()?),
            })
        } else {
            None
        };
        Ok(Self {
            time,
            lamps: [
                car.get_brake_pressed() || ours,
                car.get_left_blinker(),
                car.get_right_blinker(),
            ],
            reverse: matches!(car.get_gear_shifter(), Ok(GearShifter::Reverse)),
            v_ego: car.get_v_ego().into(),
            status: ui.status,
            longitudinal: ui.slow.has_longitudinal_control,
            plan,
            odometry,
        })
    }
}

/// What goes with a picture of this moment.
#[derive(Clone, Debug)]
struct Moment {
    time: f64,
    frame: i64,
    lamps: [bool; 3],
    reverse: bool,
    path: Option<Path>,
    /// Of the path.
    strength: f64,
    /// m/s^2 at `slopes_at` m along the path.
    accels: [f64; SLOPES],
    /// Of the view into the path, radians.
    turn: f64,
}
impl Moment {
    fn now(now: &Now) -> Self {
        Self {
            time: now.time,
            frame: 0,
            lamps: now.lamps,
            reverse: now.reverse,
            path: None,
            strength: 0.,
            accels: [0.; SLOPES],
            turn: 0.,
        }
    }
}

/// A picture that came from realityviewd, split into street and our own car.
#[derive(Clone)]
struct Scene {
    number: u64,
    street: Vec<u32>,
    own_car: Vec<u8>,
    own_place: (usize, usize),
    own_size: (usize, usize),
    seen_from: (f64, f64),
    frame: i64,
}

/// Metadata for our own car overlay on the screen.
#[derive(Clone)]
struct CarOverlay {
    number: u64,
    own_car: Vec<u8>,
    own_place: (usize, usize),
    own_size: (usize, usize),
}
impl CarOverlay {
    fn from_scene(scene: &Scene) -> Self {
        Self {
            number: scene.number,
            own_car: scene.own_car.clone(),
            own_place: scene.own_place,
            own_size: scene.own_size,
        }
    }
}

/// Multi-frame work to take a new picture and fade from the previous one.
enum TakeState {
    Prepare(Scene),
    Mix { scene: Scene, part: usize },
}

/// The way back to the usual view.
#[derive(Clone, Copy, Debug)]
struct Glide {
    /// Swiped and lifted at its start.
    from: [f64; 2],
    start: f64,
    seconds: f64,
}

pub struct RealityView {
    folder: PathBuf,
    pictures: Option<Pictures>,
    broken: bool,
    newest: Option<Newest>,
    now: Now,
    shown: Option<Scene>,
    shown_mixed: bool,
    number: u64,
    taking: Option<TakeState>,
    mover: Mover,
    raw_picture: Vec<u8>,
    street: Vec<u32>,
    next_street: Vec<u32>,
    before_street: Vec<u32>,
    mixed_street: Vec<u32>,
    street_rgba: Vec<u8>,
    street_tex: Option<Box<dyn TextureResource>>,
    street_dirty: bool,
    car_tex: Option<(u64, Box<dyn TextureResource>)>,
    next_view: Option<(CarOverlay, f64, (f64, f64))>,
    car: Option<CarOverlay>,
    step: usize,
    path: Option<PathStrip>,
    way: Way,
    speed: f64,
    last_angle: Option<(f64, f64)>,
    glide: Option<Glide>,
    past: VecDeque<Moment>,
    slopes: Slopes,
    strength: Option<f64>,
    accels: Option<[f64; SLOPES]>,
    /// Radians that the view turns by itself, and that it goes to.
    turn: f64,
    turn_alpha: f64,
    into_path: f64,
    /// Radians that the finger turned the view.
    swiped: f64,
    /// The finger's log of the camera's height over its usual one.
    lifted: f64,
    /// Where the finger came down.
    press: Option<Point>,
    /// Swiped and lifted there.
    from: [f64; 2],
    /// px that the finger went, and how it goes on when it is lifted.
    swipes: [ScrollPanel; 2],
    moved: bool,
    touch_time: f64,
}
impl RealityView {
    pub fn new(fps: f64) -> Self {
        Self::in_folder(&folder(), fps)
    }
    fn in_folder(folder: &FilePath, fps: f64) -> Self {
        let pixels = WIDTH * HEIGHT;
        Self {
            folder: folder.to_owned(),
            pictures: None,
            broken: false,
            newest: None,
            now: Now::default(),
            shown: None,
            shown_mixed: false,
            number: 0,
            taking: None,
            mover: Mover::new(),
            raw_picture: Vec::new(),
            street: vec![0; pixels],
            next_street: vec![0; pixels],
            before_street: vec![0; pixels],
            mixed_street: vec![0; pixels],
            street_rgba: vec![0; pixels * 4],
            street_tex: None,
            street_dirty: false,
            car_tex: None,
            next_view: None,
            car: None,
            step: 0,
            path: None,
            way: Way::new(),
            speed: 0.,
            last_angle: None,
            glide: None,
            past: VecDeque::new(),
            slopes: Slopes {
                slopes: [0.; SLOPES],
                known: 0,
                last: f64::NEG_INFINITY,
            },
            strength: None,
            accels: None,
            turn: 0.,
            turn_alpha: 1. / fps / (0.7 + 1. / fps),
            into_path: 0.,
            swiped: 0.,
            lifted: 0.,
            press: None,
            from: [0.; 2],
            swipes: [true, false].map(|horizontal| {
                let mut swipe = ScrollPanel::new(horizontal, true, true);
                swipe.endless = true;
                swipe
            }),
            moved: false,
            touch_time: f64::NEG_INFINITY,
        }
    }

    /// Is there a picture to show. Also asks for pictures.
    pub fn ready(&mut self, context: &Context, time: f64) -> Result<bool, crate::Error> {
        let wanted = {
            let ui = context.ui.borrow();
            ui.started && ui.slow.reality_view
        };
        if !wanted || self.broken {
            self.leave();
            return Ok(false);
        }
        self.now = Now::read(context, time)?;
        Ok(self.look_for_picture())
    }
    fn leave(&mut self) {
        self.newest = None;
        self.shown = None;
        self.shown_mixed = false;
        self.number = 0;
        self.taking = None;
        self.next_view = None;
        self.car = None;
        self.path = None;
        self.street_tex = None;
        self.street_dirty = false;
        self.car_tex = None;
    }
    /// An error of the shared memory ends the view, not the screen.
    fn look_for_picture(&mut self) -> bool {
        match self.ask() {
            Ok(newest) => self.newest = newest,
            Err(error) => {
                eprintln!("ui: no Reality View: {error}");
                self.broken = true;
                self.leave();
            }
        }
        self.newest.is_some()
    }
    fn ask(&mut self) -> std::io::Result<Option<Newest>> {
        let wish = self.wish();
        let pictures = match &mut self.pictures {
            Some(pictures) => pictures,
            none => none.insert(Pictures::open(&self.folder)?),
        };
        pictures.ask(&wish)?;
        let newest = pictures.newest()?;
        Ok(newest.filter(|newest| newest.age < STALE_SECONDS))
    }

    /// The moment that a picture shows that is begun now.
    fn late(&self) -> Moment {
        let then = self.now.time - BEHIND;
        let past = self.past.iter().rev().find(|m| m.time <= then);
        past.or(self.past.front())
            .cloned()
            .unwrap_or_else(|| Moment::now(&self.now))
    }
    fn wish(&self) -> Wish {
        // When the finger is up the view gets slower as the lists do.
        let seconds = if self.press.is_none() && self.swipes[0].state == ScrollState::Auto {
            AUTO_SCROLL_TC * (1. - (-LEAD_SECONDS / AUTO_SCROLL_TC).exp())
        } else {
            LEAD_SECONDS
        };
        let lead = (self.speed * seconds).clamp(-lead_angle(), lead_angle());
        Wish {
            angle: wrap(self.angle() + lead),
            height: self.height(),
            lamps: self.late().lamps.map(|lit| f64::from(u8::from(lit))),
        }
    }
    fn angle(&self) -> f64 {
        wrap(self.turn + self.swiped)
    }
    /// m from the road up to the camera.
    fn height(&self) -> f64 {
        (EYE[2] * self.lifted.exp()).clamp(HEIGHT_RANGE[0], HEIGHT_RANGE[1])
    }

    /// A finger is down that turns the view: the screens must not scroll.
    pub fn swiping(&self) -> bool {
        self.press.is_some()
    }
    /// The last touch turned the view: it was no tap.
    pub fn swiped(&self) -> bool {
        self.moved
    }

    pub fn mouse_event(&mut self, event: MouseEvent, rect: Rect, time: f64) {
        const EVERYWHERE: Rect = Rect {
            x: -1e4,
            y: -1e4,
            width: 2e4,
            height: 2e4,
        };
        let x = f64::from(event.pos.x);
        if event.pressed {
            let (left, right) = (f64::from(rect.x), f64::from(rect.x + rect.width));
            let inside = left + EDGE <= x && x < right - EDGE;
            self.press = inside.then_some(event.pos);
            self.glide = None;
            self.moved = false;
            if inside {
                self.from = [self.swiped, self.lifted];
                // It only stops the view, as in the lists.
                self.moved = self
                    .swipes
                    .iter()
                    .any(|s| s.state == ScrollState::Auto && s.velocity.abs() > CLICKING);
                for swipe in &mut self.swipes {
                    swipe.set_offset(0.);
                }
            }
        }
        if let Some(press) = self.press {
            let way = (event.pos.x - press.x).hypot(event.pos.y - press.y);
            self.moved |= f64::from(way) > MOVED;
            // px that the view goes on at most when the finger is lifted.
            let most = [
                17_f64.to_radians() / swipe_angle(),
                1.4_f64.ln() / swipe_height(),
            ];
            for (swipe, most) in self.swipes.iter_mut().zip(most) {
                swipe.update(EVERYWHERE, 0., &[event], 0.);
                let fastest = most / AUTO_SCROLL_TC;
                swipe.velocity = swipe.velocity.clamp(-fastest, fastest);
            }
            self.follow_finger();
            if event.released {
                self.press = None;
            }
        }
        self.touch_time = time;
    }
    /// The side of the car that we look at goes with the finger.
    fn follow_finger(&mut self) {
        let [aside, down] = [0, 1].map(|k| self.swipes[k].offset());
        self.swiped = self.from[0] - aside * swipe_angle();
        let [low, high] = HEIGHT_RANGE.map(|height| (height / EYE[2]).ln());
        self.lifted = (self.from[1] + down * swipe_height()).clamp(low, high);
    }
    /// The camera is shown. When the view went away under a finger, that touch
    /// still counts as a swipe up to its end.
    pub fn touched_without_view(&mut self, event: MouseEvent) {
        if event.pressed {
            self.moved = false;
        }
        if event.pressed || event.released {
            self.press = None;
        }
    }

    fn update(&mut self, dt: f64) {
        let time = self.now.time;
        if let Some(odo) = self.now.odometry.take() {
            self.way.update(odo.frame, odo.trans, odo.rot, time);
        }
        if let Some(plan) = self.now.plan.take() {
            self.into_path = turn_on(self.into_path, plan.path.as_ref(), self.now.v_ego);
            let part = 1. / MODEL_FREQ / (SLOW_SECONDS + 1. / MODEL_FREQ);
            let slow = |x: Option<f64>, new: f64| x.map_or(new, |x| x + (new - x) * part);
            let path = plan.path.map(|path| self.slopes.steady(path, time));
            if let Some(path) = &path {
                let far = path_meters(path);
                let [start, end] = shown_part(path, far[far.len() - 1]);
                let strength = interp(end - start, &PATH_FAINT, &[0., 1.]);
                self.strength = Some(slow(self.strength, strength));
                let (old, new) = (self.accels, accels_of(&plan.accels, path));
                self.accels = Some(std::array::from_fn(|i| slow(old.map(|x| x[i]), new[i])));
            }
            if self.past.len() == (PAST_SECONDS * MODEL_FREQ) as usize {
                self.past.pop_front();
            }
            self.past.push_back(Moment {
                frame: plan.frame,
                path,
                strength: self.strength.unwrap_or(0.),
                accels: self.accels.unwrap_or([0.; SLOPES]),
                turn: self.into_path,
                ..Moment::now(&self.now)
            });
        }
        let late = self.late();
        // Backing up: from the front, so that the street behind the car is in
        // the picture.
        let target = if late.reverse { PI } else { late.turn };
        self.turn = wrap(self.turn + wrap(target - self.turn) * self.turn_alpha);

        if self.press.is_none() {
            if self.swipes.iter().any(|s| s.state == ScrollState::Auto) {
                for swipe in &mut self.swipes {
                    swipe.update(Rect::default(), 0., &[], dt);
                }
                self.follow_finger();
                self.touch_time = time;
            }
            if (self.swiped != 0. || self.lifted != 0.) && time - self.touch_time > RETURN_SECONDS {
                self.glide_back(time);
            }
        }
        self.measure_speed(time);
    }

    fn glide_back(&mut self, now: f64) {
        if self.glide.is_none() {
            self.swiped = wrap(self.swiped);
            let way = (self.swiped.abs() / glide_angle()).max(self.lifted.abs() / glide_height());
            self.glide = Some(Glide {
                from: [self.swiped, self.lifted],
                start: now,
                // 1.5: it is fastest in the middle.
                seconds: GLIDE_SHORTEST.max(1.5 * way),
            });
        }
        let Some(Glide {
            from,
            start,
            seconds,
        }) = self.glide
        else {
            return;
        };
        let t = ((now - start) / seconds).clamp(0., 1.);
        let left = glide_left(t);
        [self.swiped, self.lifted] = from.map(|x| x * left);
        if t == 1. {
            self.glide = None;
        }
    }

    fn measure_speed(&mut self, now: f64) {
        let angle = self.angle();
        if let Some((last_time, last_angle)) = self.last_angle {
            if now > last_time {
                let seconds = now - last_time;
                let instant = wrap(angle - last_angle) / seconds;
                self.speed += (instant - self.speed) * (1. - (-seconds / SPEED_SECONDS).exp());
            }
        }
        self.last_angle = Some((now, angle));
    }

    fn read_scene(&mut self, newest: &Newest) -> std::io::Result<Option<Scene>> {
        let Some(pictures) = &self.pictures else {
            return Ok(None);
        };
        pictures.read(newest, &mut self.raw_picture)?;
        if self.shown.is_some() && pictures.newest()?.map(|x| x.number) != Some(newest.number) {
            return Ok(None);
        }
        Ok(Some(Self::scene_from(newest, &self.raw_picture)))
    }

    fn scene_from(newest: &Newest, picture: &[u8]) -> Scene {
        let box_ = car_box(picture);
        Scene {
            number: newest.number,
            street: without_car(picture, &box_),
            own_car: own_car_of(picture, &box_),
            own_place: (box_.cols.start, box_.rows.start),
            own_size: (box_.cols.len(), box_.rows.len()),
            seen_from: (newest.angle, newest.height),
            frame: newest.frame,
        }
    }

    fn place(seen_from: (f64, f64), wanted: (f64, f64)) -> (f64, f64) {
        let da = wrap(wanted.0 - seen_from.0);
        let dh = (wanted.1 / seen_from.1).ln();
        let angle = if da.abs() <= follow_angle() {
            wanted.0
        } else {
            seen_from.0 + da.clamp(-follow_angle(), follow_angle())
        };
        let height = if dh.abs() <= follow_height() {
            wanted.1
        } else {
            seen_from.1 * dh.clamp(-follow_height(), follow_height()).exp()
        };
        (angle, height)
    }

    fn nearer(&self, newest: &Newest) -> bool {
        let Some(shown) = &self.shown else {
            return false;
        };
        let angle = self.angle();
        let shown_diff = wrap(angle - shown.seen_from.0).abs();
        let new_diff = wrap(angle - newest.angle).abs();
        let Some(frame) = self.way.frame(self.now.time) else {
            return false;
        };
        shown_diff + back_angle() < new_diff
            && frame - SHOWN_BEHIND * MODEL_FREQ - (shown.frame as f64) < MOST_AHEAD
    }

    /// A part of the work for a new picture. `false`: there is none.
    fn take_part(&mut self, newest: &Newest) -> bool {
        if let Some(taking) = self.taking.take() {
            match taking {
                TakeState::Prepare(scene) => {
                    let can_fade = self.shown.as_ref().is_some_and(|before| {
                        Self::place(before.seen_from, scene.seen_from) == scene.seen_from
                            && (scene.frame - before.frame).abs() as f64 <= MOST_AHEAD
                    });
                    if can_fade {
                        let before = self.shown.as_ref().unwrap();
                        let way = self.way.between(before.frame as f64, scene.frame as f64);
                        self.mover.move_street(
                            &before.street,
                            before.seen_from,
                            scene.seen_from,
                            way,
                            &mut self.before_street,
                        );
                        Mover::mix(
                            &self.before_street,
                            &scene.street,
                            FADE_PARTS[0],
                            &mut self.mixed_street,
                        );
                        self.shown = Some(scene.clone());
                        self.shown_mixed = true;
                        self.taking = Some(TakeState::Mix { scene, part: 1 });
                        return true;
                    }
                    self.shown = Some(scene);
                    self.shown_mixed = false;
                }
                TakeState::Mix { scene, part } => {
                    if part < FADE_PARTS.len() {
                        Mover::mix(
                            &self.before_street,
                            &scene.street,
                            FADE_PARTS[part],
                            &mut self.mixed_street,
                        );
                        self.shown = Some(scene.clone());
                        self.shown_mixed = true;
                        self.taking = Some(TakeState::Mix {
                            scene,
                            part: part + 1,
                        });
                        return true;
                    }
                    self.shown = Some(scene);
                    self.shown_mixed = false;
                }
            }
        }
        if self.number == newest.number {
            return false;
        }
        if self.nearer(newest) {
            self.number = newest.number;
            return false;
        }
        match self.read_scene(newest) {
            Ok(Some(scene)) => {
                self.number = newest.number;
                self.taking = Some(TakeState::Prepare(scene));
                true
            }
            Ok(None) => false,
            Err(error) => {
                eprintln!("ui: no Reality View picture: {error}");
                self.broken = true;
                false
            }
        }
    }

    fn work(&mut self, newest: &Newest) {
        let turning = self.speed.abs() > turns_speed();
        let steps: &[WorkStep] = if turning { &TURNING } else { &AT_REST };
        self.step += 1;
        let mut step = steps[self.step % steps.len()];
        if step == WorkStep::New && !self.take_part(newest) && turning {
            step = WorkStep::Both;
        }
        if matches!(step, WorkStep::Street | WorkStep::Both) {
            self.move_street(self.now.time);
        }
        if matches!(step, WorkStep::Path | WorkStep::Both) {
            self.show_next();
        }
    }

    fn move_street(&mut self, now: f64) {
        let Some(scene) = &self.shown else {
            return;
        };
        let frame = self.way.frame(now).map_or(scene.frame as f64, |newest| {
            newest - SHOWN_BEHIND * MODEL_FREQ
        });
        let place = Self::place(scene.seen_from, (self.angle(), self.height()));
        let clamped = frame.clamp(
            scene.frame as f64 - MOST_BACK,
            scene.frame as f64 + MOST_AHEAD,
        );
        let way = self.way.between(scene.frame as f64, clamped);
        let src = if self.shown_mixed {
            &self.mixed_street
        } else {
            &scene.street
        };
        self.mover
            .move_street(src, scene.seen_from, place, way, &mut self.next_street);
        self.next_view = Some((CarOverlay::from_scene(scene), frame, place));
    }

    fn show_next(&mut self) {
        let Some((car, frame, place)) = self.next_view.take() else {
            return;
        };
        self.car = Some(car);
        let near = |m: &&Moment| ((m.frame as f64) - frame).abs().to_bits();
        self.path = self
            .past
            .iter()
            .min_by_key(near)
            .and_then(|moment| path_strip(moment, place, &self.now));
        std::mem::swap(&mut self.street, &mut self.next_street);
        self.street_dirty = true;
    }

    /// After `ready`. `dt`: s since the screen's last frame.
    pub fn draw(&mut self, rect: Rect, dt: f64, draw: &mut dyn Draw) -> Result<(), Error> {
        self.update(dt);
        let Some(newest) = self.newest.clone() else {
            return Ok(());
        };
        if self.shown.is_none() {
            match self.read_scene(&newest) {
                Ok(Some(scene)) => {
                    self.number = newest.number;
                    self.shown = Some(scene);
                    self.shown_mixed = false;
                    self.move_street(self.now.time);
                    self.show_next();
                }
                Ok(None) => return Ok(()),
                Err(error) => {
                    eprintln!("ui: no Reality View picture: {error}");
                    self.broken = true;
                    return Ok(());
                }
            }
        }
        self.work(&newest);
        if self.street_tex.is_none() {
            copy_u32_to_rgba(&self.street, &mut self.street_rgba);
            self.street_tex = Some(draw.upload_image(PixelBuffer {
                dimensions: (WIDTH as i32, HEIGHT as i32),
                rgba: &self.street_rgba,
            })?);
            self.street_dirty = false;
        } else if self.street_dirty {
            copy_u32_to_rgba(&self.street, &mut self.street_rgba);
            let id = self.street_tex.as_ref().unwrap().id();
            draw.update_image(
                id,
                PixelBuffer {
                    dimensions: (WIDTH as i32, HEIGHT as i32),
                    rgba: &self.street_rgba,
                },
            )?;
            self.street_dirty = false;
        }
        if let Some(tex) = &self.street_tex {
            draw.image(ImageDraw {
                id: tex.id(),
                source: Rect {
                    x: 0.,
                    y: 0.,
                    width: WIDTH as f32,
                    height: HEIGHT as f32,
                },
                destination: rect,
                origin: Point::default(),
                rotation: 0.,
                tint: color(255, 255, 255, 255),
            })?;
        }
        let sx = rect.width / WIDTH as f32;
        let sy = rect.height / HEIGHT as f32;
        if let Some(strip) = &self.path {
            let shifted: Vec<Point> = strip
                .points
                .iter()
                .map(|p| Point {
                    x: p.x * sx + rect.x,
                    y: p.y * sy + rect.y,
                })
                .collect();
            draw.colored_strip(&shifted, &strip.colors)?;
        }
        if let Some(car) = &self.car {
            if !car.own_car.is_empty() {
                let (w, h) = car.own_size;
                let upload_needed = self
                    .car_tex
                    .as_ref()
                    .is_none_or(|(num, _)| *num != car.number);
                if upload_needed {
                    let tex = draw.upload_image(PixelBuffer {
                        dimensions: (w as i32, h as i32),
                        rgba: &car.own_car,
                    })?;
                    self.car_tex = Some((car.number, tex));
                }
                if let Some((_, tex)) = &self.car_tex {
                    draw.image(ImageDraw {
                        id: tex.id(),
                        source: Rect {
                            x: 0.,
                            y: 0.,
                            width: w as f32,
                            height: h as f32,
                        },
                        destination: Rect {
                            x: rect.x + car.own_place.0 as f32 * sx,
                            y: rect.y + car.own_place.1 as f32 * sy,
                            width: w as f32 * sx,
                            height: h as f32 * sy,
                        },
                        origin: Point::default(),
                        rotation: 0.,
                        tint: color(255, 255, 255, 255),
                    })?;
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
