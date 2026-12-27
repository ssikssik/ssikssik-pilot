//! The Reality View, `ui/mici/onroad/reality_view.py`: the street around the car
//! from behind and above, in place of the camera. realityviewd draws the street
//! and our own car and may be late: the last picture stays until the next one
//! comes. It shows the car where it was `BEHIND` s ago. The path of that moment
//! is drawn here, from where that picture looks, under our own car.
use crate::{
    context::Context,
    paint::color,
    state::{messages, Status},
};
use openpilot_reality_view::{
    memory::{folder, Newest, Pictures, Wish, BEHIND},
    pose::{axes, focal, project, swung, wrap, EYE, HEIGHT, WIDTH},
};
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, PixelBuffer, TextureResource},
    geometry::{MouseEvent, Point, Rect},
    polygon::{self, Fill, Gradient},
    scroll::{ScrollPanel, ScrollState},
    text_layout::float,
    Error,
};
use std::{
    collections::VecDeque,
    f64::consts::PI,
    path::{Path as FilePath, PathBuf},
};

const STALE_SECONDS: f64 = 7.;
/// m.
const FAR_GROUND: f64 = 300.;
/// Of 255, how much of a place our own car covers at least. The net gives it a
/// wide thin edge, in which the lane lines can be seen.
const CAR_COVERS: u8 = 128;
/// px at the left and right edge of the screen that keep their own swipes.
const EDGE: f64 = 48.;
/// px, less is a tap.
const MOVED: f64 = 12.;
/// px/s: a touch only stops what goes on faster, as in the lists.
const CLICKING: f64 = 120.;
/// s, of the lists' gliding (`scroll.rs`).
const AUTO_SCROLL_TC: f64 = 0.18;
/// m over the road.
const HEIGHT_RANGE: [f64; 2] = [0.5, 30.];
/// s after the finger's last movement of the view: then the pictures of its last
/// place are there.
const FOLLOW_SECONDS: f64 = 1.;
/// s after the last touch the view glides back.
const RETURN_SECONDS: f64 = 3.5;
/// s from one picture to the next, a little less than they are apart.
const FADE_SECONDS: f64 = 0.25;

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
/// Share of the way from the path's near end to its far one, and how clear the
/// path is there.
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
const MODEL_FREQ: f64 = 20.;
/// s that are kept: `BEHIND`, and as long as a picture stays.
const PAST_SECONDS: f64 = 8.;

fn swipe_angle() -> f64 {
    50_f64.to_radians() / WIDTH as f64
}
fn swipe_height() -> f64 {
    3_f64.ln() / HEIGHT as f64
}
/// Radians, and log of the height: the most from one picture to the next.
fn glide_most() -> [f64; 2] {
    [45_f64.to_radians(), 2_f64.ln()]
}
/// The most that the shown picture is turned until the next one comes.
fn follow_angle() -> f64 {
    12_f64.to_radians()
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

/// The path as a band on the screen, in px.
struct Outline {
    /// The left side, then the right one back.
    band: Vec<[f64; 2]>,
    middle: Vec<[f64; 2]>,
    /// m along it.
    meters: Vec<f64>,
}
fn outline_of(path: &[[f64; 3]], (angle, height): (f64, f64)) -> Option<Outline> {
    let far = path_meters(path);
    let [start, end] = shown_part(path, *far.last()?);
    if end < start + 0.1 {
        return None;
    }
    let s: [f64; 40] = geometric(start, end);
    let columns = [0, 1, 2].map(|k| column(path, k));
    let points = s.map(|s| [0, 1, 2].map(|k| interp(s, &far, &columns[k])));
    let (eye, at) = swung(angle, height);
    let axes = axes(eye, at);
    let (mut left, mut right, mut middle) = (vec![], vec![], vec![]);
    for (i, p) in points.iter().enumerate() {
        let (a, b) = (points[i.saturating_sub(1)], points[(i + 1).min(39)]);
        let way = [b[0] - a[0], b[1] - a[1]];
        let long = way[0].hypot(way[1]) + 1e-9;
        let side = [-way[1] / long * PATH_WIDTH, way[0] / long * PATH_WIDTH];
        let seen = |k: f64| project([p[0] + k * side[0], p[1] + k * side[1], p[2]], eye, axes);
        let ((l, depth_left), (r, depth_right)) = (seen(1.), seen(-1.));
        // From the car on, up to where the path leaves the picture.
        if depth_left.min(depth_right) <= 1. {
            break;
        }
        left.push(l);
        right.push(r);
        middle.push(seen(0.).0);
    }
    if middle.len() < 3 {
        return None;
    }
    left.extend(right.into_iter().rev());
    Some(Outline {
        band: left,
        meters: s[..middle.len()].to_vec(),
        middle,
    })
}

/// The street, with what is beside our own car in its place.
fn without_car(picture: &[u8]) -> Vec<u8> {
    let mut street = picture.to_vec();
    let last = WIDTH as i64 - 1;
    for row in street.chunks_exact_mut(WIDTH * 4) {
        let covers = |x: &[u8]| x[3] > CAR_COVERS;
        let covered = row.chunks_exact(4).position(covers);
        if let (Some(from), Some(to)) = (covered, row.chunks_exact(4).rposition(covers)) {
            let left = (from as i64 - 2).max(0) as usize;
            let right = (to as i64 + 2).min(last) as usize;
            let pixel = |x: usize| [0, 1, 2].map(|k| f64::from(row[x * 4 + k]));
            let (a, b) = (pixel(left), pixel(right));
            for x in left + 1..right {
                let part = (x - left) as f64 / (right - left) as f64;
                for k in 0..3 {
                    row[x * 4 + k] = (a[k] + (b[k] - a[k]) * part) as u8;
                }
            }
        }
        for pixel in row.chunks_exact_mut(4) {
            pixel[3] = 255;
        }
    }
    street
}

/// About how the street looks when the camera goes on by this angle around the
/// car. Each row of the picture shifts as the ground in its middle does: the far
/// ones most, those at the car not at all.
fn turned(street: &[u8], (angle, height): (f64, f64), more: f64) -> Vec<u8> {
    let (eye, at) = swung(angle, height);
    let look = axes(eye, at);
    let (next_eye, next_at) = swung(angle + more, height);
    let next = axes(next_eye, next_at);
    let last = WIDTH as i64 - 1;
    let mut out = Vec::with_capacity(street.len());
    for (row, pixels) in street.chunks_exact(WIDTH * 4).enumerate() {
        let down = row as f64 + 0.5 - HEIGHT as f64 / 2.;
        let ray: [f64; 3] = std::array::from_fn(|k| focal() * look[0][k] + down * look[2][k]);
        let far = (eye[2] / (-ray[2]).max(1e-3)).min(FAR_GROUND / focal());
        let ground = std::array::from_fn(|k| eye[k] + ray[k] * far);
        let ([x, _], _) = project(ground, next_eye, next);
        let shift = (x - WIDTH as f64 / 2.).round_ties_even() as i64;
        for x in 0..=last {
            let from = (x - shift).clamp(0, last) as usize * 4;
            out.extend_from_slice(&pixels[from..from + 4]);
        }
    }
    out
}

/// How much of the way back is left after this step: slow at both ends.
fn glide_left(step: u32, steps: u32) -> f64 {
    let t = f64::from(step) / f64::from(steps);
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
}
#[derive(Clone, Debug, Default)]
struct Plan {
    frame: i64,
    path: Option<Path>,
    /// At the path's points, m/s^2.
    accels: Vec<f64>,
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

/// A picture that is shown.
struct Scene {
    number: u64,
    /// s, when it came.
    since: f64,
    pixels: Vec<u8>,
    /// The street without our own car, when a finger turned it.
    bare: Option<Vec<u8>>,
    street: Box<dyn TextureResource>,
    /// Our own car alone.
    car: Box<dyn TextureResource>,
    /// Angle and height.
    seen_from: (f64, f64),
    outline: Option<Outline>,
    moment: Moment,
}

fn upload(pixels: &[u8], draw: &mut dyn Draw) -> Result<Box<dyn TextureResource>, Error> {
    draw.upload_image(PixelBuffer {
        dimensions: (WIDTH as i32, HEIGHT as i32),
        rgba: pixels,
    })
}
/// `part`: how much of it is seen, 0 to 1.
fn show(
    texture: &dyn TextureResource,
    rect: Rect,
    part: f64,
    draw: &mut dyn Draw,
) -> Result<(), Error> {
    draw.image(ImageDraw {
        id: texture.id(),
        source: Rect {
            x: 0.,
            y: 0.,
            width: WIDTH as f32,
            height: HEIGHT as f32,
        },
        destination: rect,
        origin: Point::default(),
        rotation: 0.,
        tint: color(255, 255, 255, (255. * part).round() as u8),
    })
}

/// The way back to the usual view.
#[derive(Clone, Copy, Debug)]
struct Glide {
    /// Swiped and lifted at its start.
    from: [f64; 2],
    step: u32,
    steps: u32,
}

pub struct RealityView {
    folder: PathBuf,
    pictures: Option<Pictures>,
    broken: bool,
    newest: Option<Newest>,
    now: Now,
    shown: Option<Scene>,
    /// The one that fades out.
    before: Option<Scene>,
    turned: Option<Box<dyn TextureResource>>,
    glide: Option<Glide>,
    /// Angle and height before the glide's newest step.
    last_step: (f64, f64),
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
        Self {
            folder: folder.to_owned(),
            pictures: None,
            broken: false,
            newest: None,
            now: Now::default(),
            shown: None,
            before: None,
            turned: None,
            glide: None,
            last_step: (0., 0.),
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
        self.before = None;
        self.turned = None;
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
        Wish {
            angle: self.angle(),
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

        if self.press.is_some() {
            return;
        }
        if self.swipes.iter().any(|s| s.state == ScrollState::Auto) {
            for swipe in &mut self.swipes {
                swipe.update(Rect::default(), 0., &[], dt);
            }
            self.follow_finger();
            self.touch_time = time;
        }
        if (self.swiped != 0. || self.lifted != 0.) && time - self.touch_time > RETURN_SECONDS {
            self.glide_back();
        }
    }
    /// The view goes back in steps, one for each new picture.
    fn glide_back(&mut self) {
        if self.glide.is_none() {
            self.swiped = wrap(self.swiped);
            let [angle, height] = glide_most();
            let way = (self.swiped.abs() / angle).max(self.lifted.abs() / height);
            self.glide = Some(Glide {
                from: [self.swiped, self.lifted],
                step: 0,
                // 1.5: the middle steps are the largest.
                steps: (1.5 * way).ceil().max(1.) as u32,
            });
        } else if !self.step_shown() {
            return;
        }
        self.glide_step();
    }
    fn glide_step(&mut self) {
        let Some(Glide { from, step, steps }) = self.glide else {
            return;
        };
        self.last_step = (self.angle(), self.height());
        let left = glide_left(step + 1, steps);
        [self.swiped, self.lifted] = from.map(|x| x * left);
        let step = step + 1;
        self.glide = (step < steps).then_some(Glide { from, step, steps });
    }
    /// Is the newest picture one of the glide's newest step.
    fn step_shown(&self) -> bool {
        let Some(newest) = &self.newest else {
            return true;
        };
        let now = (self.angle(), self.height());
        let apart = |a: (f64, f64)| {
            let [angle, height] = glide_most();
            wrap(a.0 - now.0).abs() / angle + (a.1 / now.1).ln().abs() / height
        };
        apart((newest.angle, newest.height)) <= (apart(self.last_step) / 2.).max(0.1)
    }

    /// Takes the newest picture, when it is another one.
    fn take_picture(&mut self, draw: &mut dyn Draw) -> Result<(), Error> {
        let (Some(newest), Some(pictures)) = (&self.newest, &self.pictures) else {
            return Ok(());
        };
        let number = newest.number;
        if self.shown.as_ref().is_some_and(|s| s.number == number) {
            return Ok(());
        }
        let mut pixels = Vec::new();
        pictures.read(newest, &mut pixels)?;
        // A newer one came meanwhile, and the next one may be written over this:
        // take that instead, in the next frame.
        if self.shown.is_some() && pictures.newest()?.map(|x| x.number) != Some(number) {
            return Ok(());
        }
        let near = |m: &&Moment| (m.frame - newest.frame).abs();
        let moment = self.past.iter().min_by_key(near).cloned();
        let moment = moment.unwrap_or_else(|| Moment::now(&self.now));
        let seen_from = (newest.angle, newest.height);
        let mut street = pixels.clone();
        for pixel in street.chunks_exact_mut(4) {
            pixel[3] = 255;
        }
        let path = moment.path.as_ref();
        let scene = Scene {
            number,
            since: self.now.time,
            street: upload(&street, draw)?,
            car: upload(&pixels, draw)?,
            pixels,
            bare: None,
            seen_from,
            outline: path.and_then(|path| outline_of(path, seen_from)),
            moment,
        };
        self.before = self.shown.replace(scene);
        Ok(())
    }

    /// After `ready`. `dt`: s since the screen's last frame.
    pub fn draw(&mut self, rect: Rect, dt: f64, draw: &mut dyn Draw) -> Result<(), Error> {
        self.update(dt);
        self.take_picture(draw)?;
        let time = self.now.time;
        let angle = self.angle();
        let Some(shown) = &mut self.shown else {
            return Ok(());
        };
        if self.moved && time - self.touch_time < FOLLOW_SECONDS {
            // The finger moves the view, and the next picture is not there yet:
            // this one goes with it.
            self.before = None;
            let (seen, height) = shown.seen_from;
            let most = follow_angle();
            let more = most * (wrap(angle - seen) / most).tanh();
            let bare = shown.bare.get_or_insert_with(|| without_car(&shown.pixels));
            let street = upload(&turned(bare, shown.seen_from, more), draw)?;
            show(street.as_ref(), rect, 1., draw)?;
            // The one before was drawn in the last frame, this one is still
            // needed until the end of this frame.
            self.turned = Some(street);
            let path = shown.moment.path.as_ref();
            let outline = path.and_then(|path| outline_of(path, (seen + more, height)));
            if let Some(outline) = outline {
                draw_path(rect, &outline, &shown.moment, &self.now, 1., draw)?;
            }
            return show(shown.car.as_ref(), rect, 1., draw);
        }
        self.turned = None;
        let part = ((time - shown.since) / FADE_SECONDS).clamp(0., 1.);
        if part >= 1. {
            self.before = None;
        }
        let Some(before) = &self.before else {
            show(shown.street.as_ref(), rect, 1., draw)?;
            if let Some(outline) = &shown.outline {
                draw_path(rect, outline, &shown.moment, &self.now, 1., draw)?;
            }
            return show(shown.car.as_ref(), rect, 1., draw);
        };
        show(before.street.as_ref(), rect, 1., draw)?;
        show(shown.street.as_ref(), rect, part, draw)?;
        for (scene, part) in [(before, 1. - part), (&*shown, part)] {
            if let Some(outline) = &scene.outline {
                draw_path(rect, outline, &scene.moment, &self.now, part, draw)?;
            }
        }
        let car = if part >= 0.5 { &shown.car } else { &before.car };
        show(car.as_ref(), rect, 1., draw)
    }
}

/// `part`: how much of this scene is seen, 0 to 1.
fn draw_path(
    rect: Rect,
    outline: &Outline,
    moment: &Moment,
    now: &Now,
    part: f64,
    draw: &mut dyn Draw,
) -> Result<(), Error> {
    if part <= 0. {
        return Ok(());
    }
    let (near, far) = (outline.middle[0], outline.middle[outline.middle.len() - 1]);
    // Where the path's points lie on the straight line from its near to its far
    // end.
    let way = [far[0] - near[0], far[1] - near[1]];
    let long = (way[0] * way[0] + way[1] * way[1]).max(1e-6);
    let mut most: f64 = 0.;
    let stops: Vec<f64> = outline
        .middle
        .iter()
        .map(|p| {
            let at = ((p[0] - near[0]) * way[0] + (p[1] - near[1]) * way[1]) / long;
            most = most.max(at.clamp(0., 1.));
            most
        })
        .collect();
    let at = slopes_at();
    let paint = |stop: f64, meters: f64| {
        let rgb = match now.status {
            Status::Engaged if now.longitudinal => {
                let accel = interp(meters, &at, &moment.accels);
                ACCEL_COLORS.map(|c| interp(accel, &ACCELS, &c))
            }
            Status::Engaged => [40., 225., 130.],
            Status::Override => [255.; 3],
            Status::Disengaged => [205., 212., 220.],
        };
        let alpha = 255. * PATH_ALPHA * moment.strength * part;
        let alpha = alpha * interp(stop, &PATH_STOPS, &PATH_ALPHAS);
        let [r, g, b] = rgb.map(|x| x.round_ties_even() as u8);
        color(r, g, b, alpha.round_ties_even() as u8)
    };
    let few = stops.iter().zip(&outline.meters).step_by(3);
    let mut colors: Vec<u32> = few.map(|(&stop, &m)| paint(stop, m)).collect();
    let mut places: Vec<f64> = stops.iter().step_by(3).map(|stop| 1. - stop).collect();
    // The gradient begins at the far end, and its y goes from the bottom of the
    // screen up.
    colors.reverse();
    places.reverse();
    let (width, height) = (f64::from(rect.width), f64::from(rect.height));
    let end = |p: [f64; 2]| (p[0] / width, 1. - p[1] / height);
    let gradient = Gradient::new(end(near), end(far), colors, places);
    let band: Vec<Point> = outline
        .band
        .iter()
        .map(|p| Point {
            x: float(p[0] + f64::from(rect.x)),
            y: float(p[1] + f64::from(rect.y)),
        })
        .collect();
    polygon::polygon(draw, &band, (rect, Fill::Gradient(&gradient)))
}

#[cfg(test)]
mod tests;
