use super::*;
use capnp::message::{Builder, HeapAllocator};

type Message = Builder<HeapAllocator>;

// Draw independently in camera coordinates, including padding on both planes.
fn painted(bend: f64, offset: f64, uv: [u8; 2]) -> Vec<u8> {
    const H: usize = 760;
    const S: usize = 1408;
    const UV: usize = S * (H + 8);
    let f = 425.25;
    let mut data = vec![128; UV + S * H / 2];
    data[..UV].fill(55);
    for v in (0..H).step_by(2) {
        let x = f * 1.24 / (v as f64 + 1. - 380.).max(1.);
        for u in (0..S).step_by(2) {
            let y = (u as f64 + 1. - 672.) * x / f;
            if (y + bend * x * x - offset).abs() < 0.19 {
                let p = UV + v / 2 * S + u;
                data[p..p + 2].copy_from_slice(&uv);
            }
        }
    }
    data
}
fn image(data: &[u8]) -> Image<'_> {
    let f = 425.25;
    Image {
        width: 1344,
        height: 760,
        stride: 1408,
        uv_offset: 1408 * 768,
        pixels: data,
        warp: [
            f / 455.,
            0.,
            672. - 256. * f / 455.,
            0.,
            f / 455.,
            380. - 151.8 * f / 455.,
            0.,
            0.,
            1.,
        ],
        camera_height: 1.24,
    }
}

fn scene(lane: u8, prob: f32, desire: Desire, bend: f32) -> Message {
    let mut msg = Builder::new_default();
    let mut m = msg.init_root::<md::Builder>();
    let mut meta = m.reborrow().init_meta();
    meta.set_desire(desire);
    let mut pos = meta.init_lane_position();
    pos.set_current_lane(lane);
    pos.set_lane_count(4);
    pos.set_confidence_percent(65);
    m.set_lane_line_probs(&[0., prob, prob, 0.][..]).unwrap();
    let xs: [f32; 33] = std::array::from_fn(|i| i as f32);
    let mut lanes = m.reborrow().init_lane_lines(4);
    for i in 0..4 {
        let mut line = lanes.reborrow().get(i);
        line.set_x(&xs[..]).unwrap();
        line.set_y(&xs.map(|x| 3.4 * (i as f32 - 1.5) - bend * x * x)[..])
            .unwrap();
    }
    let mut path = m.reborrow().init_position();
    path.set_x(&xs[..]).unwrap();
    path.set_y(&xs.map(|x| -0.036 * x * x)[..]).unwrap();
    m.init_action().set_desired_curvature(-0.06);
    msg
}

#[test]
fn nv12_projected_markings_and_layout_guards() {
    let road = scene(2, 0.8, Desire::None, 0.);
    let m = road.get_root_as_reader::<Model>().unwrap();
    for (uv, code) in [([109, 110], 1), ([141, 158], 2)] {
        let lock = entrance(m, &image(&painted(0., 0.2, uv)).scan().unwrap()).unwrap();
        assert_eq!(lock.0, code);
        assert!((lock.1 - 0.2).abs() < 0.04);
        let data = painted(0.015, 0.2, uv);
        let mut image = image(&data);
        let mut rows = image.scan().unwrap();
        let p = follow(&rows, lock).unwrap();
        for (k, y) in p.iter().enumerate() {
            assert!((y + 0.015 * ((k + 3) * (k + 3)) as f64).abs() < 0.06)
        }
        let fork = rows[3][0].1 + 0.2;
        rows[3].push((code, fork));
        assert!(follow(&rows, lock).is_none());
        image.height += 2;
        assert!(image.scan().is_none());
        image.height -= 2;
        image.uv_offset = usize::MAX - 1;
        assert!(image.scan().is_none());
        image.uv_offset = image.stride * image.height;
        image.stride = usize::MAX - 1;
        assert!(image.scan().is_none());
    }
    for uv in [[128, 128], [90, 190]] {
        assert!(entrance(m, &image(&painted(0., 0., uv)).scan().unwrap()).is_none())
    }
}

fn sample(frame: u32) -> Sample {
    Sample {
        frame,
        stamp: 1. + f64::from(frame) * 0.05,
        speed: 5.,
        left: true,
        active: true,
        steering: 55.,
        yaw_rate: -0.2,
        ..Default::default()
    }
}
fn stripe(bend: f64) -> Rows {
    std::array::from_fn(|i| vec![(1, -bend * ((i + 3) * (i + 3)) as f64)])
}
fn step(t: &mut TurnGuide, mut msg: Message, s: Sample, rows: Rows) -> Message {
    let m = msg.get_root::<md::Builder>().unwrap();
    t.update(m, s, || Some(rows));
    msg
}
fn guide(msg: &Message) -> md::turn_guide::Reader<'_> {
    msg.get_root_as_reader::<Model>()
        .unwrap()
        .get_turn_guide()
        .unwrap()
}
fn turn(t: &mut TurnGuide, i: u32) -> Message {
    step(
        t,
        scene(2, 0.03, Desire::TurnLeft, 0.),
        sample(i),
        stripe(0.015),
    )
}
fn wait(mode: i32, lane: u8, n: u32) -> TurnGuide {
    wait_with_speed(mode, lane, n, 0.)
}

fn wait_with_speed(mode: i32, lane: u8, n: u32, speed: f64) -> TurnGuide {
    let mut t = TurnGuide::new(speed);
    t.select(mode);
    for i in 1..=10 {
        let mut msg = scene(lane, 0.8, Desire::None, 0.);
        t.update(msg.get_root::<md::Builder>().unwrap(), sample(i), || {
            panic!("approach requested an image")
        });
    }
    for i in 11..=n {
        let s = Sample {
            standstill: true,
            speed: 0.,
            yaw_rate: 0.,
            active: false,
            ..sample(i)
        };
        let msg = step(&mut t, scene(3, 0.8, Desire::None, 0.), s, stripe(0.));
        if i == n && lane == 2 && matches!(mode, 1 | 2) {
            let g = guide(&msg);
            assert_eq!(
                (g.get_phase(), g.get_entry_lane(), g.get_color()),
                (WAITING, 2, 1)
            );
        }
    }
    t
}

#[test]
fn speed_limited_rollout_observes_only_and_cannot_rearm_after_disengagement() {
    let mut t = wait_with_speed(2, 2, 50, 3.1);
    for i in 51..=80 {
        let s = Sample {
            speed: 0.6 + 2.6 * f64::from(i - 51) / 29.,
            yaw_rate: 0.,
            steering: 0.,
            active: false,
            ..sample(i)
        };
        let m = step(&mut t, scene(2, 0.8, Desire::None, 0.), s, stripe(0.));
        let g = guide(&m);
        assert!(g.get_matches() > 0);
        assert_eq!((g.get_support(), g.get_curvature()), (0, 0.));
    }
    for i in 81..=84 {
        let m = step(
            &mut t,
            scene(2, 0.03, Desire::TurnLeft, 0.),
            sample(i),
            stripe(0.015 * f64::from(i - 80) / 4.),
        );
        assert_eq!(guide(&m).get_curvature(), 0.);
    }
    for i in 85..=90 {
        turn(&mut t, i);
    }
    assert!(guide(&turn(&mut t, 91)).get_curvature() < 0.);
    let s = Sample {
        speed: 2.9,
        active: false,
        ..sample(92)
    };
    step(
        &mut t,
        scene(2, 0.03, Desire::TurnLeft, 0.),
        s,
        stripe(0.015),
    );
    assert_eq!(guide(&turn(&mut t, 93)).get_phase(), 0);
    for limit in [13.4, f64::NAN] {
        let mut t = wait_with_speed(2, 2, 50, limit);
        for i in 51..=68 {
            assert_eq!(guide(&turn(&mut t, i)).get_curvature(), 0.)
        }
    }
}

#[test]
fn stationary_entry_survives_a_long_wait_and_exit_uses_the_painted_corridor() {
    for mode in [1, 2] {
        let mut t = wait(mode, 2, 1840);
        for i in 1841..=1904 {
            let m = turn(&mut t, i);
            let g = guide(&m);
            assert_eq!(g.get_mode(), mode as u8);
            assert_eq!(g.get_entry_lane(), 2);
            assert_eq!(g.get_curvature() < 0., i >= 1846);
            assert!((g.get_path_error() - 1.344).abs() < 1e-5);
            assert_eq!(
                m.get_root_as_reader::<Model>()
                    .unwrap()
                    .get_action()
                    .unwrap()
                    .get_desired_curvature(),
                -0.06
            );
        }
        for i in 1905..=1908 {
            let m = step(
                &mut t,
                scene(1, 0.85, Desire::TurnLeft, 0.015),
                sample(i),
                stripe(0.015),
            );
            let g = guide(&m);
            assert_eq!(g.get_curvature(), 0.);
            if i == 1908 {
                assert_eq!((g.get_phase(), g.get_exit_pair()), (CONNECTED, 2))
            }
        }
        assert_eq!(guide(&turn(&mut t, 1909)).get_phase(), 0)
    }
}

#[test]
fn idle_diagnostics_and_failed_scan_do_not_grant_support() {
    let mut t = TurnGuide::new(0.);
    t.select(2);
    for i in 1..=10 {
        let msg = step(
            &mut t,
            scene(2, 0.8, Desire::None, 0.),
            sample(i),
            stripe(0.),
        );
        let g = guide(&msg);
        assert_eq!(g.get_diagnostic(), if i < 6 { 3 } else { 2 });
        assert_eq!((g.get_phase(), g.get_curvature()), (0, 0.));
    }
    for i in 11..=41 {
        let s = Sample {
            standstill: true,
            speed: 0.,
            yaw_rate: 0.,
            active: false,
            ..sample(i)
        };
        let mut msg = scene(2, 0.8, Desire::None, 0.);
        t.update(msg.get_root::<md::Builder>().unwrap(), s, || {
            (i != 24).then(|| stripe(0.))
        });
        let g = guide(&msg);
        assert_eq!((g.get_phase(), g.get_curvature()), (WAITING, 0.));
        assert_eq!(g.get_diagnostic(), if i == 41 { 4 } else { 5 });
        assert_eq!(g.get_color(), u8::from(i == 41));
    }
}

#[test]
fn no_arm_on_first_lane_or_unsupported_mode() {
    for (mode, lane) in [(0, 2), (2, 1), (-1, 2), (3, 2)] {
        let mut t = wait(mode, lane, 50);
        for i in 51..=65 {
            assert_eq!(guide(&turn(&mut t, i)).get_mode(), 0);
        }
    }
}

fn underway() -> TurnGuide {
    let mut t = wait(2, 2, 50);
    for i in 51..=60 {
        turn(&mut t, i);
    }
    assert!(t.support >= 4);
    t
}

#[test]
fn fresh_departure_required_after_block_and_occlusion() {
    let mut t = underway();
    let s = Sample {
        blocked: true,
        ..sample(61)
    };
    let m = step(
        &mut t,
        scene(2, 0.03, Desire::TurnLeft, 0.),
        s,
        stripe(0.015),
    );
    assert_eq!(guide(&m).get_support(), 0);
    for i in 62..=65 {
        assert_eq!(guide(&turn(&mut t, i)).get_curvature() < 0., i == 65)
    }
    for i in 66..=78 {
        let mut rows = stripe(0.015);
        if i == 66 {
            rows[4].clear()
        } else {
            for row in &mut rows {
                row[0].1 += 0.5
            }
        }
        let m = step(
            &mut t,
            scene(2, 0.03, Desire::TurnLeft, 0.),
            sample(i),
            rows,
        );
        assert_eq!(guide(&m).get_matches(), 0)
    }
    for i in 79..=90 {
        assert_eq!(guide(&turn(&mut t, i)).get_phase(), 0)
    }
}

#[test]
fn discontinuity_override_or_direction_change_disarms_until_new_stop() {
    let s = sample(61);
    for bad in [
        sample(62),
        sample(60),
        Sample {
            driver_override: true,
            ..s
        },
        Sample { active: false, ..s },
        Sample { left: false, ..s },
        Sample { speed: 10., ..s },
        Sample {
            yaw_rate: f64::NAN,
            ..s
        },
        Sample {
            stamp: f64::INFINITY,
            ..s
        },
    ] {
        let mut t = underway();
        let m = step(
            &mut t,
            scene(2, 0.03, Desire::TurnLeft, 0.),
            bad,
            stripe(0.015),
        );
        assert_eq!(guide(&m).get_curvature(), 0.);
        for i in 62..=74 {
            assert_eq!(guide(&turn(&mut t, i)).get_phase(), 0)
        }
    }
    let mut t = underway();
    t.select(1);
    assert_eq!(guide(&turn(&mut t, 61)).get_phase(), 0);
}

#[test]
fn hipass_single_blue_stripe_requires_fresh_anchor_and_progress() {
    let pixels = painted(0., 0., [143, 110]);
    let rows = image(&pixels).scan_blue().unwrap();
    for case in [
        "assist",
        "monitor",
        "unanchored",
        "ambiguous",
        "lost",
        "jump",
        "override",
        "skipped",
        "frozen",
        "inactive",
        "direction",
        "expire",
        "switched",
        "strong",
        "reversed",
    ] {
        let mut h = hipass::HiPassGuide::new(0.);
        let mode = if case == "monitor" { 1 } else { 2 };
        h.select(mode);
        let end = if case == "expire" { 23 } else { 10 };
        for i in 0..=end {
            let prob = if i < 5 && case != "unanchored" || i == end && case == "strong" {
                0.85
            } else {
                0.2
            };
            let desire = if i == end && case == "direction" {
                Desire::TurnLeft
            } else {
                Desire::None
            };
            let mut msg = scene(1, prob, desire, 0.);
            let mut m = msg.get_root::<md::Builder>().unwrap();
            let bend = if i == end && case == "reversed" {
                0.003
            } else {
                -0.003
            };
            let path: [f32; 33] = std::array::from_fn(|k| bend * (k * k) as f32);
            m.reborrow()
                .get_position()
                .unwrap()
                .set_y(&path[..])
                .unwrap();
            let mut paint = rows.clone();
            let mut allowed = Some(true);
            let mut frame = i;
            if i == end {
                match case {
                    "lost" => paint[2].clear(),
                    "jump" => paint.iter_mut().for_each(|row| row[0].1 += 0.3),
                    "ambiguous" => paint[6].push((1, 0.85)),
                    "override" => allowed = None,
                    "inactive" => allowed = Some(false),
                    "skipped" => frame += 1,
                    "switched" => h.select(1),
                    _ => {}
                }
            }
            let d = if case == "frozen" {
                120
            } else {
                120 - i as u16
            };
            h.update(
                m,
                frame,
                10_000_000_000 + u64::from(i) * 50_000_000,
                d,
                allowed,
                || Some(paint),
            );
            let model = msg.get_root_as_reader::<Model>().unwrap();
            let g = model.get_hi_pass_guide().unwrap();
            if i == end {
                let valid = matches!(case, "assist" | "monitor");
                assert_eq!(g.get_diagnostic() == 5, valid, "{case}");
                if valid {
                    assert_eq!(g.get_mode(), mode as u8);
                    assert_eq!(g.get_support(), 6);
                    assert_eq!(g.get_matches(), 11);
                    assert!((g.get_path_error() + 0.192).abs() < 0.04);
                }
            }
            assert_eq!(model.get_action().unwrap().get_desired_curvature(), -0.06);
        }
    }
}

#[test]
fn hipass_wrong_color_or_bad_buffer_cannot_produce_a_stripe() {
    for uv in [[109, 110], [141, 158], [128, 128], [135, 125]] {
        let pixels = painted(0., 0., uv);
        assert!(image(&pixels)
            .scan_blue()
            .unwrap()
            .iter()
            .all(Vec::is_empty));
    }
    assert!(image(&[0; 8]).scan_blue().is_none());
}
