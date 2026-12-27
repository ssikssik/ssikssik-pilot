use super::*;
use openpilot_ui_framework::{
    draw::{PolygonPaint, TextDraw},
    text::{Font, Measure},
};
use std::rc::Rc;

const FPS: f64 = 60.;
const RECT: Rect = Rect {
    x: 0.,
    y: 0.,
    width: WIDTH as f32,
    height: HEIGHT as f32,
};

struct Test {
    view: RealityView,
    _folder: tempfile::TempDir,
}
fn test(v_ego: f64) -> Test {
    let folder = tempfile::tempdir().unwrap();
    let mut view = RealityView::in_folder(folder.path(), FPS);
    view.now = Now {
        time: 100.,
        lamps: [true, false, false],
        v_ego,
        ..Now::default()
    };
    Test {
        view,
        _folder: folder,
    }
}
impl Test {
    fn event(&mut self, (x, y): (f64, f64), (pressed, released): (bool, bool), time: f64) {
        let event = MouseEvent {
            pos: Point {
                x: x as f32,
                y: y as f32,
            },
            slot: 0,
            pressed,
            released,
            down: !released,
            time,
        };
        self.view.mouse_event(event, RECT, self.view.now.time);
    }
    /// It moves so slowly that nothing goes on when it is lifted. `down`: px a step.
    fn touch(&mut self, xs: &[f64], down: f64) {
        for (i, &x) in xs.iter().enumerate() {
            let t = self.view.now.time + 1000. * i as f64;
            let step = x - xs[0];
            if i == 1 && step.abs().max(down.abs()) > 13. {
                // A swipe begins to count after the first few px, as in the lists.
                let some = |x: f64| if x == 0. { 0. } else { 13. * x.signum() };
                let at = (xs[0] + some(step), 100. + some(down));
                self.event(at, (false, false), t - 500.);
            }
            self.event((x, 100. + down * i as f64), (i == 0, false), t);
        }
    }
    fn lift(&mut self, xs: &[f64], down: f64) {
        let last = xs.len() - 1;
        let time = self.view.now.time + 1000. * last as f64 + 1.;
        self.event((xs[last], 100. + down * last as f64), (false, true), time);
    }
    fn swipe(&mut self, xs: &[f64], down: f64) {
        self.touch(xs, down);
        self.lift(xs, down);
    }
    fn wait(&mut self, seconds: f64) {
        for _ in 0..(seconds * FPS).round() as usize {
            self.view.now.time += 1. / FPS;
            self.view.update(1. / FPS);
        }
    }
    /// px/s, up to so many px, at `rate` events a second.
    fn flick(&mut self, from: f64, speed: f64, way: f64, rate: f64) {
        let start = self.view.now.time;
        let mut k = 0.;
        loop {
            self.view.now.time = start + k / rate;
            let at = (from + (speed * k / rate).min(way), 100.);
            self.event(at, (k == 0., false), self.view.now.time);
            k += 1.;
            if speed * k / rate > way {
                return self.event(at, (false, true), self.view.now.time);
            }
        }
    }
}
fn close(a: f64, b: f64, within: f64) {
    assert!((a - b).abs() <= within, "{a} {b}");
}
fn seen(angle: f64, height: f64) -> Option<Newest> {
    Some(Newest {
        number: 1,
        angle,
        height,
        rows: HEIGHT,
        columns: WIDTH,
        frame: 0,
        age: 0.,
    })
}

#[test]
fn the_view_goes_with_the_finger_and_back() {
    let mut t = test(0.);
    let xs = [200., 250., 300.];
    t.touch(&xs, 0.);
    assert!(t.view.swiping() && t.view.swiped());
    close(t.view.angle(), -87. * swipe_angle(), 1e-6);
    t.lift(&xs, 0.);
    assert!(!t.view.swiping() && t.view.swiped());
    t.wait(3.);
    close(t.view.angle(), -87. * swipe_angle(), 1e-6);
    t.wait(2.);
    close(t.view.angle(), 0., 0.01);
}

#[test]
fn a_flick_goes_on_slower_and_slower_and_a_touch_stops_it() {
    for speed in [600., 6000.] {
        for stopped in [false, true] {
            let mut t = test(10.);
            t.flick(100., speed, speed * 7. / 120. + 0.1, 120.);
            let mut angles = vec![t.view.swiped];
            for _ in 0..if stopped { 6 } else { 120 } {
                t.wait(1. / FPS);
                angles.push(t.view.swiped);
            }
            if stopped {
                t.touch(&[300.], 0.);
                t.wait(0.5);
                assert!(t.view.swiped());
                assert_eq!(t.view.swiped, angles[angles.len() - 1]);
                t.lift(&[300.], 0.);
                assert!(t.view.swiped(), "no tap");
            } else {
                let steps: Vec<f64> = angles.windows(2).map(|a| a[0] - a[1]).collect();
                assert!(steps[0] > 0. && steps.windows(2).all(|s| s[1] - s[0] <= 1e-6));
                let expected = (speed * AUTO_SCROLL_TC * swipe_angle()).min(17_f64.to_radians());
                let part = steps.iter().sum::<f64>() / expected;
                assert!(0.75 < part && part < 1.1, "{speed} {part}");
            }
            t.wait(20.);
            close(t.view.angle(), 0., 0.01);
        }
    }
    // Over half to two thirds of the screen: about 45 degrees.
    for (share, speed) in [(0.5, 3000.), (0.6, 4000.), (0.66, 8000.)] {
        let mut t = test(10.);
        t.flick(60., speed, share * WIDTH as f64, 103.);
        t.wait(1.5);
        let angle = t.view.swiped.to_degrees().abs();
        assert!(35. < angle && angle < 52., "{share} {angle}");
    }
}

#[test]
fn it_goes_back_in_steps_that_wait_for_their_pictures() {
    let mut t = test(10.);
    t.view.newest = seen(0., 3.7);
    for _ in 0..4 {
        t.swipe(&[60., 60. + WIDTH as f64 * 0.8], 20.);
    }
    let start = (t.view.angle(), t.view.height());
    t.view.newest = seen(start.0, start.1);
    t.wait(5.);
    let first = (t.view.angle(), t.view.height());
    assert!(0. < first.0.abs() && first.0.abs() < start.0.abs());
    assert!(3.7 < first.1 && first.1 < start.1);
    t.wait(10.);
    assert_eq!((t.view.angle(), t.view.height()), first, "not there yet");
    let mut angles = vec![start.0.abs()];
    while t.view.glide.is_some() {
        angles.push(t.view.angle().abs());
        t.view.newest = seen(t.view.angle(), t.view.height());
        t.wait(1. / FPS);
    }
    angles.push(t.view.angle().abs());
    let turns: Vec<f64> = angles.windows(2).map(|a| a[0] - a[1]).collect();
    let most = turns.iter().copied().fold(0., f64::max);
    assert!(
        turns.len() > 2 && most <= glide_most()[0] + 1e-6,
        "{turns:?}"
    );
    assert!(turns[0] < most && turns[turns.len() - 1] < most);
    close(t.view.angle(), 0., 1e-9);
    close(t.view.height(), 3.7, 1e-6);

    // A new touch ends it.
    for _ in 0..3 {
        t.swipe(&[60., 450.], 0.);
    }
    t.wait(4.);
    assert!(t.view.glide.is_some());
    let held = t.view.angle();
    t.touch(&[200., 200.], 0.);
    t.wait(10.);
    assert!(t.view.glide.is_none());
    assert_eq!(t.view.angle(), held);
}

#[test]
fn taps_edges_height_and_reverse() {
    let mut t = test(10.);
    t.swipe(&[200., 205.], 0.);
    assert!(!t.view.swiped() && t.view.angle().abs() < 0.01);
    // These are for the home screen and the bookmark.
    for x in [10., WIDTH as f64 - 10.] {
        t.touch(&[x, 268.], 0.);
        assert!(!t.view.swiping() && !t.view.swiped());
        close(t.view.angle(), 0., 0.01);
        t.lift(&[x, 268.], 0.);
    }
    // Down: the camera goes up, and comes back too.
    t.swipe(&[200., 200.], 60.);
    assert!(t.view.swiped());
    close(t.view.height(), 3.7 * 3_f64.powf(47. / 240.), 1e-4);
    t.wait(20.);
    close(t.view.height(), 3.7, 0.01);
    for (down, height) in [(-1500., HEIGHT_RANGE[0]), (1500., HEIGHT_RANGE[1])] {
        t.swipe(&[200., 200.], down);
        close(t.view.height(), height, 1e-6);
        t.wait(30.);
    }
    t.view.now.reverse = true;
    t.wait(10.);
    close(t.view.angle().abs(), PI, 0.02);
}

#[test]
fn a_touch_of_the_camera_is_no_swipe() {
    let mut t = test(10.);
    t.touch(&[200., 300.], 0.);
    // The view went away under the finger: still a swipe up to its end.
    let mut event = MouseEvent {
        pressed: false,
        released: true,
        down: false,
        ..MouseEvent::default()
    };
    t.view.touched_without_view(event);
    assert!(!t.view.swiping() && t.view.swiped());
    (event.pressed, event.released) = (true, false);
    t.view.touched_without_view(event);
    assert!(!t.view.swiped());
}

fn line(end: f64, nod: f64) -> Path {
    let x: Vec<f64> = (0..33).map(|i| end * f64::from(i) / 32.).collect();
    let z: Vec<f64> = x.iter().map(|x| x * nod.tan()).collect();
    path_of(&x, &[0.; 33], &z).unwrap()
}

#[test]
fn paths_slopes_and_accels() {
    let angles = (0..33).map(|i| 270_f64.to_radians() * (f64::from(i) / 32.).powi(2));
    let angles: Vec<f64> = angles.collect();
    let x: Vec<f64> = angles.iter().map(|a| 10. * a.sin()).collect();
    let y: Vec<f64> = angles.iter().map(|a| -10. * (1. - a.cos())).collect();
    let z: Vec<f64> = angles.iter().map(|a| 0.4 * a).collect();
    for (p, a) in path_of(&x, &y, &z).unwrap().iter().zip(&angles) {
        close(p[0], 10. * a.sin(), 1e-9);
        close(p[1], 10. * (1. - a.cos()), 1e-9);
        close(p[2], -0.4 * a, 1e-9);
    }
    assert!(path_of(&[], &[], &[]).is_none());
    assert!(path_of(&[0., f64::NAN], &[0.; 2], &[0.; 2]).is_none());

    // A bump: 1 degree up and down 1.5 times a second.
    let new = || Slopes {
        slopes: [0.; SLOPES],
        known: 0,
        last: f64::NEG_INFINITY,
    };
    let mut slopes = new();
    for i in 0..80 {
        let t = 0.05 * f64::from(i);
        let nod = 1_f64.to_radians() * (2. * PI * 1.5 * t).sin();
        let end = slopes.steady(line(80., nod), t)[32][2];
        assert!(i < 20 || end.abs() < 0.5 * 80. * 1_f64.to_radians().tan());
    }
    // A short plan of a car that stops, and a long one again: no slope from
    // before beyond its end.
    slopes.steady(line(5., 3_f64.to_radians()), 4.);
    let path = slopes.steady(line(80., 0.), 4.05);
    assert!(path[4..].iter().all(|p| p[2].abs() < 1e-6), "{path:?}");

    let accels: Vec<f64> = line(80., 0.).iter().map(|p| -p[0] / 40.).collect();
    let seen = accels_of(&accels, &line(80., 0.));
    for i in [0, 12] {
        close(seen[i], -slopes_at()[i] / 40., 1e-9);
    }
    assert_eq!(accels_of(&[], &line(80., 0.)), [0.; SLOPES]);
}

#[test]
fn the_turn_of_a_standing_car() {
    let path = |angle: f64| -> Path {
        let far = (0..33).map(|i| 12. * f64::from(i) / 32.);
        far.map(|s| [s * angle.cos(), s * angle.sin(), 0.])
            .collect()
    };
    let wanted = turn_of(&path(0.4), 8.).unwrap();
    let mut turn = 0.;
    for _ in 0..20 {
        turn = turn_on(turn, Some(&path(0.4)), 8.);
    }
    close(turn, wanted, 1e-9);
    for angle in [-0.5, 0.5] {
        assert_eq!(turn_on(turn, Some(&path(angle)), 1.5), turn, "slowing down");
    }
    // It stands: its plan points anywhere.
    for frame in 0..200 {
        let new = turn_on(turn, Some(&path(f64::from(frame % 7) * 0.4 - 1.2)), 0.);
        assert!(0. <= new && new <= turn && (frame < 60 || new < 1_f64.to_radians()));
        turn = new;
    }
    // It drives off.
    for i in 0..100 {
        let new = turn_on(turn, Some(&path(0.4)), 0.3 + 7.7 * f64::from(i) / 99.);
        assert!(new >= turn - 1e-9 && new - turn < 5_f64.to_radians());
        turn = new;
    }
    close(turn, wanted, 1e-3);
}

fn plan(frame: i64, end: f64) -> Option<Plan> {
    Some(Plan {
        frame,
        path: Some(line(end, 0.)),
        accels: vec![],
    })
}

#[test]
fn lamps_are_those_of_the_pictures_moment() {
    let mut t = test(10.);
    let mut lit = None;
    for k in 0..60 {
        t.view.now.time += 0.05;
        t.view.now.lamps = [false, k >= 20, false];
        t.view.now.plan = plan(k, 80.);
        t.view.update(0.05);
        if t.view.wish().lamps[1] > 0. {
            lit = lit.or(Some(k));
        }
    }
    let late = lit.unwrap() - 20 - (BEHIND / 0.05).round() as i64;
    assert!(late.abs() <= 1, "{late}");
    assert_eq!(t.view.past.back().unwrap().frame, 59);
}

#[test]
fn a_standing_cars_short_plan_fades() {
    let mut t = test(0.);
    let mut ends = vec![9.; 40];
    ends.extend([6., 4.5, 3., 6.].repeat(10));
    ends.extend([4.; 40]);
    ends.extend([9.; 40]);
    let mut strengths = vec![];
    for end in ends {
        t.view.now.time += 0.05;
        t.view.now.plan = plan(0, end);
        t.view.update(0.05);
        strengths.push(t.view.strength.unwrap());
    }
    assert!(strengths[0] > 0.98 && strengths[39] > 0.98 && strengths[159] > 0.98);
    assert!(strengths[119] < 0.01);
    assert!(strengths.windows(2).all(|s| (s[1] - s[0]).abs() < 0.2));
}

#[test]
fn the_shown_picture_goes_with_the_finger() {
    let (seen_from, angle) = ((0.3_f64, 3.7), 8_f64.to_radians());
    // White points on the ground, some at our car and some far ahead of it.
    let points = [0., 8., 40.].map(|d| [d * seen_from.0.cos(), d * seen_from.0.sin(), 0.]);
    let look = |angle: f64| {
        let (eye, at) = swung(angle, seen_from.1);
        points.map(|p| project(p, eye, axes(eye, at)).0)
    };
    let (before, after) = (look(seen_from.0), look(seen_from.0 + angle));
    let mut street = [0, 0, 0, 255].repeat(WIDTH * HEIGHT);
    for [x, y] in before {
        for row in y as usize - 1..y as usize + 2 {
            let at = (row * WIDTH + x as usize - 1) * 4;
            street[at..at + 12].fill(255);
        }
    }
    assert_eq!(turned(&street, seen_from, 0.), street);
    let shown = turned(&street, seen_from, angle);
    for ([x, _], [x_before, row]) in after.into_iter().zip(before) {
        let row = &shown[row as usize * WIDTH * 4..][..WIDTH * 4];
        let white = (0..WIDTH).filter(|x| row[x * 4] > 0);
        let white: Vec<f64> = white.map(|x| x as f64).collect();
        let found = white.iter().sum::<f64>() / white.len() as f64;
        assert!((found - x).abs() < 0.1 * (x - x_before).abs() + 2.);
    }
    assert!(after[2][0] - before[2][0] > 40. && (after[0][0] - before[0][0]).abs() < 1.);
}

#[test]
fn our_own_cars_place_is_filled() {
    let shade = |x: usize| (200 * x / (WIDTH - 1)) as u8;
    let mut picture: Vec<u8> = (0..WIDTH * HEIGHT)
        .flat_map(|i| [shade(i % WIDTH), 0, 0, 0])
        .collect();
    for y in 150..200 {
        for x in 200..300 {
            picture[(y * WIDTH + x) * 4..][..4].copy_from_slice(&[7, 7, 7, 200]);
        }
    }
    for (i, pixel) in without_car(&picture).chunks(4).enumerate() {
        assert!(pixel[0].abs_diff(shade(i % WIDTH)) <= 2);
        assert_eq!(pixel[1..], [0, 0, 255]);
    }
}

struct Texture(u32, #[allow(dead_code)] Rc<()>);
impl TextureResource for Texture {
    fn id(&self) -> u32 {
        self.0
    }
    fn dimensions(&self) -> (i32, i32) {
        (WIDTH as i32, HEIGHT as i32)
    }
}
#[derive(Debug)]
enum Op {
    /// The uploaded picture, and how much of it is seen.
    Image(u32, u32),
    /// Its colours, from the far end to the near one.
    Path(Vec<u32>, Vec<f32>),
}
#[derive(Default)]
struct Recorder {
    images: Vec<Vec<u8>>,
    alive: Rc<()>,
    ops: Vec<Op>,
}
impl Measure for Recorder {
    fn measure(&self, _: Font, _: &str, _: f32, _: f32) -> Point {
        unreachable!()
    }
}
impl Draw for Recorder {
    fn upload_image(&mut self, pixels: PixelBuffer<'_>) -> Result<Box<dyn TextureResource>, Error> {
        assert_eq!(pixels.rgba.len(), WIDTH * HEIGHT * 4);
        self.images.push(pixels.rgba.to_vec());
        let id = self.images.len() as u32 - 1;
        Ok(Box::new(Texture(id, self.alive.clone())))
    }
    fn image(&mut self, image: ImageDraw) -> Result<(), Error> {
        self.ops.push(Op::Image(image.id, image.tint >> 24));
        Ok(())
    }
    fn shaded_strip(&mut self, _: &[Point], paint: PolygonPaint<'_>) -> Result<(), Error> {
        let PolygonPaint::Gradient { colors, stops, .. } = paint else {
            unreachable!()
        };
        assert!(colors.len() <= 20 && stops.windows(2).all(|s| s[0] <= s[1]));
        self.ops.push(Op::Path(colors.to_vec(), stops.to_vec()));
        Ok(())
    }
    fn text(&mut self, _: TextDraw<'_>) -> Result<(), Error> {
        unreachable!()
    }
    fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
        unreachable!()
    }
    fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
        unreachable!()
    }
    fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
        unreachable!()
    }
    fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
        unreachable!()
    }
}

#[test]
fn draws_the_street_the_path_and_our_car() {
    let mut t = test(10.);
    let net = Pictures::open(t._folder.path()).unwrap();
    assert!(
        !t.view.look_for_picture(),
        "it asks, and has no picture yet"
    );
    assert!(net.wished().unwrap().is_some());
    let wish = t.view.wish();
    let picture = |shade: u8| [shade, shade, shade, 0].repeat(WIDTH * HEIGHT);
    let mut draw = Recorder::default();
    let frame = |t: &mut Test, draw: &mut Recorder| {
        assert!(t.view.look_for_picture());
        t.view.draw(RECT, 1. / FPS, draw).unwrap();
        std::mem::take(&mut draw.ops)
    };

    net.write(&picture(30), &wish, 0).unwrap();
    let ops = frame(&mut t, &mut draw);
    assert!(matches!(ops[..], [Op::Image(0, 255), Op::Image(1, 255)]));
    assert_eq!(draw.images[0][..4], [30, 30, 30, 255]);
    assert_eq!(draw.images[1][..4], [30, 30, 30, 0]);
    // The one before fades out.
    net.write(&picture(90), &wish, 0).unwrap();
    for (part, car) in [(0, 1), (128, 3)] {
        let ops = frame(&mut t, &mut draw);
        let [Op::Image(0, 255), Op::Image(2, seen), Op::Image(own, 255)] = ops[..] else {
            panic!("{ops:?}")
        };
        assert_eq!((seen, own), (part, car));
        t.view.now.time += FADE_SECONDS / 2.;
    }
    let ops = frame(&mut t, &mut draw);
    assert!(matches!(ops[..], [Op::Image(2, 255), Op::Image(3, 255)]));
    assert_eq!(
        Rc::strong_count(&draw.alive),
        3,
        "only the shown one is kept"
    );

    // Each picture has the path of its own moment. It slows down there: green
    // at the car, red further on. A car whose speed is not ours has it all green.
    let slowing = slopes_at().map(|x| interp(x, &[6., 12.], &[0., -3.]));
    for (frame, end) in [(7, 33.), (8, 33.), (30, 3.)] {
        t.view.past.push_back(Moment {
            frame,
            path: Some(line(end, 0.)),
            strength: 1.,
            accels: slowing,
            ..Moment::now(&t.view.now)
        });
    }
    net.write(&picture(90), &wish, 8).unwrap();
    frame(&mut t, &mut draw);
    t.view.now.time += 1.;
    t.view.now.status = Status::Engaged;
    for ours in [true, false] {
        t.view.now.longitudinal = ours;
        let ops = frame(&mut t, &mut draw);
        let [Op::Image(4, 255), Op::Path(colors, stops), Op::Image(5, 255)] = &ops[..] else {
            panic!("{ops:?}")
        };
        let rgb = |color: u32| [color & 255, color >> 8 & 255];
        let ([far_red, far_green], [red, green]) = (rgb(colors[0]), rgb(colors[colors.len() - 1]));
        assert!(green > red && (far_red > far_green + 40) == ours);
        assert_eq!(colors[colors.len() - 1] >> 24, 0, "not seen at the car");
        assert!(stops[0] < 0.1 && stops[stops.len() - 1] == 1.);
    }

    // Under a finger the shown picture turns until the next one is there.
    t.touch(&[200., 300.], 0.);
    let ops = frame(&mut t, &mut draw);
    assert!(matches!(
        ops[..],
        [Op::Image(6, 255), Op::Path(..), Op::Image(5, 255)]
    ));
    t.view.leave();
    assert_eq!(Rc::strong_count(&draw.alive), 1);
}
