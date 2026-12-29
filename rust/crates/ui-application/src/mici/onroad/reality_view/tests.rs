use super::*;
use openpilot_reality_view::pose::{axes, project, swung};
use openpilot_ui_framework::{
    draw::TextDraw,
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
fn it_glides_back_smoothly_and_leads_its_wishes() {
    let mut t = test(10.);
    for _ in 0..4 {
        t.swipe(&[60., 60. + WIDTH as f64 * 0.8], 20.);
    }
    let start = (t.view.angle(), t.view.height());
    t.wait(RETURN_SECONDS - 0.1);
    assert_eq!((t.view.angle(), t.view.height()), start);
    close(t.view.wish().angle, start.0, 1e-6);

    let mut angles = Vec::new();
    let mut asked = Vec::new();
    for _ in 0..(4. * FPS) as usize {
        t.wait(1. / FPS);
        angles.push(t.view.angle());
        asked.push(t.view.wish().angle);
    }
    assert!(angles.windows(2).all(|a| a[1].abs() - a[0].abs() <= 1e-9));
    close(t.view.angle(), 0., 1e-9);
    close(t.view.height(), 3.7, 1e-6);
    let speeds: Vec<f64> = angles
        .windows(2)
        .map(|a| (a[1] - a[0]).abs() * FPS)
        .collect();
    let max_speed = speeds.iter().copied().fold(0., f64::max);
    assert!(max_speed < 1.05 * glide_angle(), "{max_speed}");
    let max_accel = speeds
        .windows(2)
        .map(|s| (s[1] - s[0]).abs())
        .fold(0., f64::max);
    assert!(max_accel < 0.1 * max_speed, "{max_accel} {max_speed}");

    // The pictures are asked for where the view will be when the screen shows them.
    let later = (LEAD_SECONDS * FPS).round() as usize;
    let lead_err = asked[..asked.len() - later]
        .iter()
        .zip(&angles[later..])
        .map(|(a, b)| (a - b).abs())
        .fold(0., f64::max);
    let raw_err = angles[..angles.len() - later]
        .iter()
        .zip(&angles[later..])
        .map(|(a, b)| (a - b).abs())
        .fold(0., f64::max);
    assert!(lead_err < 0.4 * raw_err, "{lead_err} vs {raw_err}");
    close(*asked.last().unwrap(), 0., 1e-9);

    // A new touch ends it.
    for _ in 0..3 {
        t.swipe(&[60., 450.], 0.);
    }
    t.wait(4.);
    assert!(t.view.glide.is_some() && t.view.angle() != 0.);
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
    let mut slopes = Slopes {
        slopes: [0.; SLOPES],
        known: 0,
        last: f64::NEG_INFINITY,
    };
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
fn clear_at_matches_straight_road_and_keeps_u_turns_visible() {
    let meters: Vec<f64> = (0..60)
        .map(|i| PATH_START + (PATH_END - PATH_START) * f64::from(i) / 59.)
        .collect();
    let (eye, at) = swung(0., EYE[2]);
    let look = axes(eye, at);
    let rows: Vec<f64> = meters
        .iter()
        .map(|&m| project([m, 0., 0.], eye, look).0[1])
        .collect();
    for (&m, &r) in meters.iter().zip(&rows) {
        let up_the_screen = (r - rows[0]) / (rows[rows.len() - 1] - rows[0]);
        let expected = interp(up_the_screen, &PATH_STOPS, &PATH_ALPHAS);
        close(clear_at(m, meters[0], PATH_END), expected, 0.02);
    }

    // U-turn path stays visible beside and behind the car from every angle.
    let u_turn: Path = (0..60)
        .map(|i| {
            let bow = 1.3 * PI * f64::from(i) / 59.;
            [9. * bow.sin(), 9. * (1. - bow.cos()), 0.]
        })
        .collect();
    let now = Now {
        status: Status::Engaged,
        longitudinal: false,
        ..Now::default()
    };
    let moment = Moment {
        path: Some(u_turn),
        strength: 1.,
        ..Moment::now(&now)
    };
    for seen_from in [(0., 3.7), (0.6, 3.7), (PI / 2., 3.7), (0., 18.)] {
        let strip = path_strip(&moment, seen_from, &now).unwrap();
        assert!(strip.points.len() >= 12);
        // Far half of the U-turn remains well above minimum alpha.
        let far_colors = &strip.colors[strip.colors.len() / 2..];
        assert!(
            far_colors.iter().all(|&c| (c >> 24) > 80),
            "{seen_from:?}: {:?}",
            far_colors.iter().map(|c| c >> 24).collect::<Vec<_>>()
        );
    }
}

#[test]
fn camera_matches_pose_project() {
    for (angle, height) in [(0., 3.7), (0.7, 0.5), (-3., 30.), (2., 9.)] {
        let (eye, at) = swung(angle, height);
        let look = axes(eye, at);
        for i in -5..5 {
            let p = [
                f64::from(i) * 5. + 3.,
                f64::from(i) * -2.5,
                f64::from(i) * 0.4,
            ];
            let (ours_px, ours_d) = on_screen(p, (angle, height));
            let (theirs_px, theirs_d) = project(p, eye, look);
            close(ours_px[0], theirs_px[0], 1e-6);
            close(ours_px[1], theirs_px[1], 1e-6);
            close(ours_d, theirs_d, 1e-6);
        }
    }
}

#[test]
fn picture_goes_with_the_car_and_the_finger() {
    let seen_from = (0., 3.7);
    let mover = Mover::new();
    let mut out = vec![0u32; WIDTH * HEIGHT];
    let pattern: Vec<u32> = (0..WIDTH * HEIGHT)
        .map(|i| (i as u32).wrapping_mul(2654435761) | 0xff00_0000)
        .collect();
    mover.move_street(&pattern, seen_from, seen_from, [0.; 3], &mut out);
    assert_eq!(out, pattern);

    let mut points = Vec::new();
    for x in [9., 15., 30., 60.] {
        for y in [-3.5, 0., 4.] {
            points.push([x, y, 0.]);
        }
    }
    let before: Vec<[f64; 2]> = points.iter().map(|&p| on_screen(p, seen_from).0).collect();
    let mut street = vec![0u32; WIDTH * HEIGHT];
    let mut checked = 0;
    for (place, way) in [
        ((0., 3.7), [7.0_f64, 0., 0.]),
        ((0.35, 3.7), [0., 0., 0.]),
        ((-0.6, 5.), [0., 0., 0.]),
        ((0.35, 4.2), [6., 0.3, 0.03]),
    ] {
        let (s, c) = way[2].sin_cos();
        for (&p, &[u, v]) in points.iter().zip(&before) {
            let (dx, dy) = (p[0] - way[0], p[1] - way[1]);
            let ([u_now, v_now], depth) = on_screen([c * dx + s * dy, c * dy - s * dx, 0.], place);
            if u.min(v).min(u_now).min(v_now) < 5.
                || u.max(u_now) > (WIDTH - 6) as f64
                || v.max(v_now) > (HEIGHT - 6) as f64
                || depth < 1.
            {
                continue;
            }
            street.fill(0);
            for r in (v as usize - 1)..=(v as usize + 1) {
                for col in (u as usize - 1)..=(u as usize + 1) {
                    street[r * WIDTH + col] = 1;
                }
            }
            mover.move_street(&street, seen_from, place, way, &mut out);
            let (mut sum_r, mut sum_c, mut count) = (0., 0., 0usize);
            for (idx, &val) in out.iter().enumerate() {
                if val != 0 {
                    sum_r += (idx / WIDTH) as f64;
                    sum_c += (idx % WIDTH) as f64;
                    count += 1;
                }
            }
            assert!(count > 0);
            let found_v = sum_r / count as f64 + 0.5;
            let found_u = sum_c / count as f64 + 0.5;
            assert!(
                (found_v - v_now).abs().max((found_u - u_now).abs()) < 2.5,
                "{place:?} {way:?} ({u_now}, {v_now}) vs ({found_u}, {found_v})"
            );
            checked += 1;
        }
    }
    assert!(checked > 25);
}

#[test]
fn mix_blends_channels_accurately() {
    let a: Vec<u32> = (0..WIDTH * HEIGHT)
        .map(|i| u32::from_le_bytes([(i % 256) as u8, ((i * 3) % 256) as u8, 40, 255]))
        .collect();
    let b: Vec<u32> = (0..WIDTH * HEIGHT)
        .map(|i| u32::from_le_bytes([((i * 7) % 256) as u8, 200, ((i * 5) % 256) as u8, 255]))
        .collect();
    let mut out = vec![0u32; WIDTH * HEIGHT];
    for part in [0., 0.3, 0.5, 1.] {
        Mover::mix(&a, &b, part, &mut out);
        for ((&pa, &pb), &pm) in a.iter().zip(&b).zip(&out) {
            let (ba, bb, bm) = (pa.to_le_bytes(), pb.to_le_bytes(), pm.to_le_bytes());
            for k in 0..4 {
                let expected = f64::from(ba[k]) * (1. - part) + f64::from(bb[k]) * part;
                assert!((f64::from(bm[k]) - expected).abs() < 1.6);
            }
        }
    }
}

#[test]
fn street_without_our_car_and_car_box() {
    let shade = |x: usize| (200 * x / (WIDTH - 1)) as u8;
    let mut picture: Vec<u8> = (0..WIDTH * HEIGHT)
        .flat_map(|i| [shade(i % WIDTH), 0, 0, 0])
        .collect();
    for y in 150..200 {
        for x in 200..300 {
            picture[(y * WIDTH + x) * 4..][..4].copy_from_slice(&[7, 7, 7, 200]);
        }
    }
    let box_ = car_box(&picture);
    assert!(box_.rows.start <= 150 && (200..=208).contains(&box_.rows.end));
    assert!(box_.cols.start <= 200 && (300..=308).contains(&box_.cols.end));
    let bare = without_car(&picture, &box_);
    for r in 0..HEIGHT {
        for c in WIDE..WIDTH - WIDE {
            let px = bare[r * WIDTH + c].to_le_bytes();
            assert!(px[0].abs_diff(shade(c)) <= 2);
            assert_eq!(&px[1..], &[0, 0, 255]);
        }
    }
    let car = own_car_of(&picture, &box_);
    assert_eq!(car.len(), box_.rows.len() * box_.cols.len() * 4);
    let inner_r = 160 - box_.rows.start;
    let inner_c = 250 - box_.cols.start;
    assert_eq!(
        &car[(inner_r * box_.cols.len() + inner_c) * 4..][..4],
        &[7, 7, 7, 200]
    );

    // No car in picture (looking past it).
    for px in picture.chunks_exact_mut(4) {
        px[3] = 0;
    }
    let empty_box = car_box(&picture);
    assert!(own_car_of(&picture, &empty_box).is_empty());
    let bare_empty = without_car(&picture, &empty_box);
    for r in 0..HEIGHT {
        for c in WIDE..WIDTH - WIDE {
            assert_eq!(
                &bare_empty[r * WIDTH + c].to_le_bytes()[..3],
                &picture[(r * WIDTH + c) * 4..][..3]
            );
        }
    }
}

#[test]
fn way_tracks_odometry_and_resets() {
    let mut way = Way::new();
    assert!(way.frame(1.).is_none());
    assert_eq!(way.between(3., 8.), [0.; 3]);
    let mut shown = Vec::new();
    for frame in 100..200 {
        if frame != 150 {
            let jitter = ((frame * 17) % 20) as f64 * 0.001;
            let now = 50. + frame as f64 / 20. + jitter;
            way.update(frame, [20., 0., 0.], [0., 0., -0.2], now);
            shown.push(way.frame(50. + frame as f64 / 20.).unwrap() - frame as f64);
        }
    }
    let tail = &shown[60..];
    let min_s = tail.iter().copied().fold(f64::INFINITY, f64::min);
    let max_s = tail.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(max_s - min_s < 0.15 && min_s > -0.5, "{min_s}..{max_s}");
    let [ahead, left, turn] = way.between(145.5, 155.5);
    close(ahead.hypot(left), 10., 0.01);
    close(turn, 0.1, 1e-6);
    close(left, 10. * 0.05, 0.07);

    // modeld began anew.
    way.update(3, [20., 0., 0.], [0., 0., 0.], 70.);
    close(way.frame(70.).unwrap(), 3., 0.01);
    close(way.between(2., 3.)[0], 1., 1e-6);
}

#[test]
fn finger_turns_back_skips_farther_picture_until_old() {
    let mut t = test(20.);
    let now = t.view.now.time;
    for frame in 1..60 {
        t.view.way.update(
            frame,
            [20., 0., 0.],
            [0., 0., 0.],
            now + (frame - 59) as f64 / 20.,
        );
    }
    let shown_frame = 59 - (SHOWN_BEHIND * 20.).round() as i64;
    let empty_pic = vec![0u8; WIDTH * HEIGHT * 4];
    let mut takes = |shown_angle: f64, new_angle: f64, frame: i64| -> bool {
        let shown_meta = Newest {
            number: 1,
            angle: shown_angle,
            height: 3.7,
            rows: HEIGHT,
            columns: WIDTH,
            frame,
            age: 0.,
        };
        t.view.shown = Some(RealityView::scene_from(&shown_meta, &empty_pic));
        t.view.taking = None;
        t.view.number = 1;
        t.view.swiped = 0.3;
        let new_meta = Newest {
            number: 2,
            angle: new_angle,
            height: 3.7,
            rows: HEIGHT,
            columns: WIDTH,
            frame: frame + 5,
            age: 0.,
        };
        !t.view.nearer(&new_meta)
    };
    assert!(takes(0., 0.3, shown_frame));
    assert!(takes(0.3, 0.35, shown_frame));
    assert!(takes(0., 0.5, shown_frame));
    assert!(!takes(0.4, 0.9, shown_frame));
    assert!(takes(0.4, 0.9, shown_frame - MOST_AHEAD as i64 - 1));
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

struct Texture(u32, (i32, i32), #[allow(dead_code)] Rc<()>);
impl TextureResource for Texture {
    fn id(&self) -> u32 {
        self.0
    }
    fn dimensions(&self) -> (i32, i32) {
        self.1
    }
}
#[derive(Debug)]
enum Op {
    Image(u32),
    Path(Vec<u32>),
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
        let (w, h) = pixels.dimensions;
        assert_eq!(pixels.rgba.len(), (w * h * 4) as usize);
        self.images.push(pixels.rgba.to_vec());
        let id = self.images.len() as u32 - 1;
        Ok(Box::new(Texture(id, (w, h), self.alive.clone())))
    }
    fn update_image(&mut self, texture: u32, pixels: PixelBuffer<'_>) -> Result<(), Error> {
        let dst = &mut self.images[texture as usize];
        assert_eq!(dst.len(), pixels.rgba.len());
        dst.copy_from_slice(pixels.rgba);
        Ok(())
    }
    fn image(&mut self, image: ImageDraw) -> Result<(), Error> {
        self.ops.push(Op::Image(image.id));
        Ok(())
    }
    fn colored_strip(&mut self, points: &[Point], colors: &[u32]) -> Result<(), Error> {
        assert_eq!(points.len(), colors.len());
        assert!(points.len() >= 6);
        self.ops.push(Op::Path(colors.to_vec()));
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
fn draws_the_street_fades_in_steps_and_draws_path_and_car() {
    let mut t = test(10.);
    let net = Pictures::open(t._folder.path()).unwrap();
    assert!(
        !t.view.look_for_picture(),
        "it asks, and has no picture yet"
    );
    assert!(net.wished().unwrap().is_some());
    let wish = t.view.wish();
    let make_picture = |shade: u8| {
        let mut pic = [shade, shade, shade, 0].repeat(WIDTH * HEIGHT);
        for y in 150..200 {
            for x in 250..290 {
                pic[(y * WIDTH + x) * 4..][..4].copy_from_slice(&[30, 60, 200, 255]);
            }
        }
        pic
    };
    let mut draw = Recorder::default();
    let step_cycle = |t: &mut Test, draw: &mut Recorder| {
        let mut last = Vec::new();
        for _ in AT_REST {
            assert!(t.view.look_for_picture());
            t.view.draw(RECT, 1. / FPS, draw).unwrap();
            last = std::mem::take(&mut draw.ops);
        }
        last
    };

    net.write(&make_picture(30), &wish, 0).unwrap();
    let ops = step_cycle(&mut t, &mut draw);
    assert!(matches!(ops[..], [Op::Image(0), Op::Image(1)]));
    assert_eq!(
        draw.images[0][(5 * WIDTH + 5) * 4..][..4],
        [30, 30, 30, 255]
    );

    // Fades from 30 -> 50 -> 70 -> 90 across cycles, reusing texture 0.
    net.write(&make_picture(90), &wish, 0).unwrap();
    let mut shades = Vec::new();
    for _ in 0..7 {
        step_cycle(&mut t, &mut draw);
        shades.push(draw.images[0][(5 * WIDTH + 5) * 4]);
    }
    assert!(shades.windows(2).all(|w| w[1] >= w[0]), "{shades:?}");
    assert_eq!(*shades.last().unwrap(), 90);
    let mut unique = shades.clone();
    unique.dedup();
    assert_eq!(unique.len(), 4, "{unique:?}");
    for (got, expected) in unique.iter().zip([30u8, 50, 70, 90]) {
        assert!(got.abs_diff(expected) <= 2, "{unique:?}");
    }

    // Each picture has the path of its own moment: green near the car, red
    // further on when longitudinal control is ours.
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
    net.write(&make_picture(90), &wish, 8).unwrap();
    t.view.now.status = Status::Engaged;
    for ours in [true, false] {
        t.view.now.longitudinal = ours;
        t.view.shown = None;
        assert!(t.view.look_for_picture());
        t.view.draw(RECT, 1. / FPS, &mut draw).unwrap();
        let ops = std::mem::take(&mut draw.ops);
        let [Op::Image(0), Op::Path(colors), Op::Image(_)] = &ops[..] else {
            panic!("{ops:?}")
        };
        let rgb = |c: u32| [c & 255, (c >> 8) & 255];
        let [near_r, near_g] = rgb(colors[0]);
        let [far_r, far_g] = rgb(*colors.last().unwrap());
        assert!(near_g > near_r && (far_r > far_g + 40) == ours);
        assert_eq!(colors[0] >> 24, 0, "not seen at the car");
        assert!((*colors.last().unwrap() >> 24) > 100);
    }

    t.view.leave();
    assert_eq!(Rc::strong_count(&draw.alive), 1);
}
