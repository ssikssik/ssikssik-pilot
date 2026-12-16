//! Reference values computed with the source `clock_face.py` and
//! `sun_position.py` (Python 3.12), plus the drawing calls the source makes,
//! checked with a recording [`Draw`].
use super::*;
use openpilot_ui_framework::{draw::ImageDraw, text::Measure};

const VIEW: Rect = Rect {
    x: 0.,
    y: 0.,
    width: 536.,
    height: 240.,
};

#[derive(Clone, Debug, PartialEq)]
enum Op {
    Fill(u32),
    Line {
        start: (f32, f32),
        end: (f32, f32),
        thick: f32,
        color: u32,
    },
    Circle {
        center: (f32, f32),
        radius: f32,
        color: u32,
    },
    Text {
        text: String,
        position: (f32, f32),
        size: f32,
        color: u32,
        font: Font,
    },
    Image {
        destination: (f32, f32, f32, f32),
        tint: u32,
    },
}

#[derive(Default)]
struct Recorder {
    ops: Vec<Op>,
}

impl Recorder {
    fn lines(&self) -> Vec<&Op> {
        self.ops
            .iter()
            .filter(|op| matches!(op, Op::Line { .. }))
            .collect()
    }
    fn texts(&self) -> Vec<(String, (f32, f32), f32, u32)> {
        self.ops
            .iter()
            .filter_map(|op| match op {
                Op::Text {
                    text,
                    position,
                    size,
                    color,
                    font,
                } => {
                    assert_eq!(*font, Font::SemiBoldRaw);
                    Some((text.clone(), *position, *size, *color))
                }
                _ => None,
            })
            .collect()
    }
    fn image(&self) -> ((f32, f32, f32, f32), u32) {
        self.ops
            .iter()
            .find_map(|op| match op {
                Op::Image { destination, tint } => Some((*destination, *tint)),
                _ => None,
            })
            .unwrap()
    }
}

/// Every character 0.5 of the font size wide, one font size high.
impl Measure for Recorder {
    fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
        Point {
            x: 0.5 * size * text.chars().count() as f32,
            y: size,
        }
    }
}

impl Draw for Recorder {
    fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
        self.ops.push(Op::Text {
            text: text.text.into(),
            position: (text.position.x, text.position.y),
            size: text.size,
            color: text.color,
            font: text.font,
        });
        Ok(())
    }
    fn rounded(&mut self, rect: Rect, roundness: f32, color: u32) -> Result<(), Error> {
        assert_eq!(
            (rect.x, rect.y, rect.width, rect.height),
            (0., 0., 536., 240.)
        );
        assert_eq!(roundness, 0.);
        self.ops.push(Op::Fill(color));
        Ok(())
    }
    fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
        unreachable!("the face has no outline")
    }
    fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
        unreachable!("the face uses no spinner texture")
    }
    fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
        unreachable!("the road view owns clipping")
    }
    fn line(&mut self, start: Point, end: Point, thick: f32, color: u32) -> Result<(), Error> {
        self.ops.push(Op::Line {
            start: (start.x, start.y),
            end: (end.x, end.y),
            thick,
            color,
        });
        Ok(())
    }
    fn circle(&mut self, center: Point, radius: f32, color: u32) -> Result<(), Error> {
        self.ops.push(Op::Circle {
            center: (center.x, center.y),
            radius,
            color,
        });
        Ok(())
    }
    fn image(&mut self, image: ImageDraw) -> Result<(), Error> {
        assert_eq!(image.id, 7);
        let d = image.destination;
        self.ops.push(Op::Image {
            destination: (d.x, d.y, d.width, d.height),
            tint: image.tint,
        });
        Ok(())
    }
}

fn face() -> ClockFace {
    ClockFace::with_wheel(
        Texture {
            id: 7,
            width: 19.,
            height: 19.,
        },
        20.,
    )
}

/// 2025-12-16 21:00 KST (Tuesday), sun -43.7 deg: night.
const NIGHT_TS: f64 = 1765886400.75;
/// 2025-12-16 08:59:59 KST, sun 12.1 deg: day.
const DAY_TS: f64 = 1765843199.25;

fn inputs(timestamp: f64) -> Inputs {
    Inputs {
        timestamp,
        started_frame: 5,
        speed: Some((10., 0.)),
        lateral_active: true,
        metric: true,
    }
}

/// Screen positions go through f32 measurements; compare to 1e-3 px.
fn at(actual: (f32, f32), x: f64, y: f64) {
    assert!(
        (f64::from(actual.0) - x).abs() < 1e-3 && (f64::from(actual.1) - y).abs() < 1e-3,
        "{actual:?} != ({x}, {y})"
    );
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
}

#[test]
fn only_new_ui_2_replaces_the_onroad_view() {
    assert!(replaces_view(true, 2));
    for mode in [0, 1, 3, 4] {
        assert!(!replaces_view(true, mode), "{mode}");
    }
    assert!(!replaces_view(false, 2));
}

#[test]
fn sun_elevation_matches_the_source() {
    for (wall, expected) in [
        (1765843200.0, 12.137892232157366),
        (1765886400.5, -43.662319632358404),
        (1750000000.25, -28.91509334404773),
        (1781000000.0, 5.833984823620182),
        // 2024 is a leap year: 366 days.
        (1709251200.0, 20.798147028109113),
        // Microseconds round half-even into the next second (and year).
        (1735689599.9999996, 11.159886790281861),
        (1767225600.0, 11.159886790281861),
        (1765873980.0, -3.949928963521962),
        (1765874040.0, -4.1275196980059485),
    ] {
        close(seoul_sun(wall).unwrap(), expected);
    }
    close(
        sun_elevation_deg(1765886400.0, 51.5, -0.12).unwrap(),
        15.222618201455065,
    );
    assert!(seoul_sun(f64::NAN).is_none());
    assert!(seoul_sun(1e300).is_none());
}

#[test]
fn korean_time_and_hand_angles_match_the_source() {
    for (ts, iso, weekday, angles) in [
        (
            1765886400.75,
            "2025-12-16 21:00:00.750",
            1,
            (270.00625, 0.07500000000000001, 4.5),
        ),
        (
            1765843199.25,
            "2025-12-16 08:59:59.250",
            1,
            (269.99375, 359.92499999999995, 355.5),
        ),
        // Rounded up to the next second; the sweep still uses ts - floor(ts).
        (
            1735689599.9999996,
            "2025-01-01 09:00:00.000",
            2,
            (270.0083333293597, 0.0999999523162842, 5.999997138977051),
        ),
    ] {
        let local = kst_now(ts).unwrap();
        assert_eq!(local.format("%Y-%m-%d %H:%M:%S%.3f").to_string(), iso);
        assert_eq!(local.weekday().num_days_from_monday(), weekday);
        let (h, m, s) = hand_angles(local, ts - ts.floor());
        close(h, angles.0);
        close(m, angles.1);
        close(s, angles.2);
    }
}

#[test]
fn dial_marks_match_the_source() {
    let marks = dial_marks(536., 240.);
    assert_eq!(marks.len(), 60);
    let expected = [
        (0.0, -86.16, 0.0, -99.36, Part::Hour),
        (
            9.055780910490684,
            -86.16,
            10.443156815997613,
            -99.36,
            Part::Minute,
        ),
        (
            32.423991117689376,
            -56.160000000000004,
            57.36552274668121,
            -99.36,
            Part::Hour,
        ),
        (
            193.51852843958724,
            -86.16,
            223.16621385512292,
            -99.36,
            Part::Minute,
        ),
        (
            217.08,
            -70.53356765823932,
            231.552,
            -75.23580550212193,
            Part::Minute,
        ),
        (
            187.064,
            -1.1454366441785024e-14,
            231.552,
            -1.4178470781808396e-14,
            Part::Hour,
        ),
    ];
    for (index, want) in [0, 1, 5, 11, 12, 15].into_iter().zip(expected) {
        let got = marks[index];
        close(got.0, want.0);
        close(got.1, want.1);
        close(got.2, want.2);
        close(got.3, want.3);
        assert_eq!(got.4, want.4, "{index}");
    }
    // 12 and 6 keep only the outer tick; every fifth mark is an hour line.
    let hours = marks.iter().filter(|m| m.4 == Part::Hour).count();
    assert_eq!(hours, 12);
    close(marks[30].1, 86.16);
}

#[test]
fn colours_blend_like_the_source() {
    assert_eq!(
        mix((200, 200, 200), (210, 44, 33), 0.5, 1.),
        color(205, 122, 116, 255)
    );
    assert_eq!(
        mix((255, 159, 10), (235, 50, 38), 0.25, 0.75),
        color(250, 132, 17, 191)
    );
    assert_eq!(mix((1, 2, 3), (4, 5, 6), 2.0, 1.), color(4, 5, 6, 255));
    assert_eq!(part_color(Part::Weekday, 0.), color(255, 69, 58, 255));
    assert_eq!(part_color(Part::Weekday, 1.), color(235, 50, 38, 255));
}

#[test]
fn night_follows_the_sun_with_hysteresis() {
    let values =
        std::cell::RefCell::new([-3.6, -3.9, -4.0, -3.5, -3.0, -2.9, -3.5, -4.0, -4.1].into_iter());
    let mut night = NightMode::default();
    let seen: Vec<_> = (0..9)
        .map(|_| night.update(1.8e9, |_| values.borrow_mut().next()))
        .collect();
    assert_eq!(
        seen,
        [true, true, true, true, true, false, false, true, true]
    );

    // First decision at the midpoint; an unset clock, NaN or a failed sun
    // calculation keeps the previous decision (day before the first).
    let mut night = NightMode::default();
    assert!(!night.update(1.8e9, |_| Some(-3.4)));
    assert!(night.known);
    let mut night = NightMode::default();
    assert!(!night.update(1.0e9, |_| Some(-90.)));
    assert!(!night.update(f64::NAN, |_| Some(-90.)));
    assert!(!night.update(1.8e9, |_| None));
    assert!(!night.update(1.8e9, |_| Some(f64::NAN)));
    assert!(!night.known);
    assert!(night.update(1.8e9, |_| Some(-3.6)));
    night.reset();
    assert!(!night.night && !night.known);

    // Seoul dusk on 2025-12-16: still day at -3.95, night past -4.
    let mut night = NightMode::default();
    assert!(!night.update(1765869000.0, seoul_sun));
    assert!(!night.update(1765873980.0, seoul_sun));
    assert!(night.update(1765874040.0, seoul_sun));
}

#[test]
fn speed_text_matches_the_source() {
    for (speed, metric, text) in [
        (10., true, "36"),
        (-1., true, "0"),
        (13.4112, false, "30"),
        (29.0576, false, "65"),
        (0.69444, true, "2"),
        // Python round(): ties to even.
        (1.25 / 3.6, true, "1"),
        (2.5 / 3.6, true, "2"),
        (0.5 / 3.6, true, "0"),
    ] {
        assert_eq!(speed_text(speed, metric), text, "{speed} {metric}");
    }
}

#[test]
fn numeral_stretch_keeps_the_wide_digit_aspect() {
    close(numeral_stretch(20.88), 1.1 * 125. / 94.);
    close(scale_for_cap(12.5), 0.1);
}

#[test]
fn day_face_draws_marks_numerals_complications_and_sweep() {
    let mut face = face();
    let mut draw = Recorder::default();
    face.paint(&mut draw, VIEW, inputs(DAY_TS)).unwrap();
    assert_eq!(draw.ops[0], Op::Fill(color(0, 0, 0, 255)));
    // 60 marks, two hands of two lines each and the second hand.
    let lines = draw.lines();
    assert_eq!(lines.len(), 60 + 4 + 1);
    assert_eq!(
        lines[0],
        &Op::Line {
            start: (268., float(120. - 86.16)),
            end: (268., float(120. - 99.36)),
            thick: 2.4,
            color: color(200, 200, 200, 255),
        }
    );
    let Op::Line {
        thick, color: c, ..
    } = lines[1]
    else {
        unreachable!()
    };
    assert_eq!(
        (*thick, *c),
        (float(0.006 * 240.), color(100, 100, 100, 255))
    );
    // Second hand: day orange, opaque, 0.415H long at 355.5 degrees.
    let a = 355.5_f64.to_radians();
    assert_eq!(
        lines[64],
        &Op::Line {
            start: (268., 120.),
            end: (
                float(268. + a.sin() * 0.415 * 240.),
                float(120. - a.cos() * 0.415 * 240.)
            ),
            thick: float(0.007 * 240.),
            color: color(255, 159, 10, 255),
        }
    );
    let texts = draw.texts();
    let names: Vec<_> = texts.iter().map(|t| t.0.as_str()).collect();
    assert_eq!(names, ["12", "3", "6", "9", "36", "km/h", "TUE", "16"]);
    // Numerals: 0.087H cap, centred on their fractions of the face.
    let cap = 0.087 * 240.;
    let scale = cap / 125.;
    let size = 200. * scale;
    let stretch = 1.1 * 125. / 94.;
    let top = |cy: f64, scale: f64| cy - (38. + 62.5) * scale;
    let (_, position, numeral_size, numeral_color) = &texts[1];
    let width = 0.5 * size * stretch;
    // Without a native renderer the run starts where the stretched one would.
    at(
        *position,
        268. + 0.305 * 536. - width / 2.,
        top(120., scale),
    );
    assert_eq!(*numeral_size, float(size));
    assert_eq!(*numeral_color, color(250, 250, 250, 255));
    // Left complication: wheel, speed, then the smaller unit on the same baseline.
    let cap = 0.054 * 240.;
    let scale = cap / 125.;
    let size = 200. * scale;
    let icon = 19.;
    let total = icon + cap * 0.35 + size + cap * 0.15 + 0.7 * size * 2.;
    let x = 268. - 0.186 * 536. - total / 2.;
    let (destination, tint) = draw.image();
    at((destination.0, destination.1), x, 120. - icon / 2.);
    assert_eq!((destination.2, destination.3), (19., 19.));
    assert_eq!(tint, color(0, 255, 0, 255));
    let speed_x = x + icon + cap * 0.35;
    at(texts[4].1, speed_x, top(120., scale));
    assert_eq!(texts[4].3, color(245, 245, 245, 255));
    let unit_cy = 120. + (cap - cap * 0.7) / 2.;
    at(
        texts[5].1,
        speed_x + size + cap * 0.15,
        top(unit_cy, scale * 0.7),
    );
    close(
        f64::from(texts[5].2),
        f64::from(float(200. * (scale * 0.7))),
    );
    // Right complication: weekday in red, then the day.
    let total = 1.5 * size + cap * 0.4 + size;
    let x = 268. + 0.2 * 536. - total / 2.;
    at(texts[6].1, x, top(120., scale));
    assert_eq!(texts[6].3, color(255, 69, 58, 255));
    at(texts[7].1, x + 1.5 * size + cap * 0.4, top(120., scale));
    // Hub and its hole are the last drawn.
    let n = draw.ops.len();
    assert_eq!(
        draw.ops[n - 2..],
        [
            Op::Circle {
                center: (268., 120.),
                radius: float(0.021 * 240.),
                color: color(255, 159, 10, 255),
            },
            Op::Circle {
                center: (268., 120.),
                radius: float(0.009 * 240.),
                color: color(0, 0, 0, 255),
            },
        ]
    );
}

#[test]
fn night_snaps_red_at_the_first_decision_and_hides_the_second_hand() {
    let mut face = face();
    let mut draw = Recorder::default();
    let mut frame = inputs(NIGHT_TS);
    frame.lateral_active = false;
    face.paint(&mut draw, VIEW, frame).unwrap();
    assert_eq!(draw.lines().len(), 60 + 4);
    assert!(draw.texts().iter().all(|t| t.3 == color(235, 50, 38, 255)));
    assert_eq!(draw.image().1, color(110, 26, 20, 255));

    // Back to day in the same drive: the colours fade (rc 0.7 s at 20 Hz)
    // and the second hand returns once the blend leaves full night.
    let mut draw = Recorder::default();
    face.paint(&mut draw, VIEW, inputs(DAY_TS)).unwrap();
    let t = 1. - 0.05 / 0.75;
    assert_eq!(draw.lines().len(), 65);
    assert_eq!(
        draw.texts()[0].3,
        mix((250, 250, 250), (235, 50, 38), t, 1.)
    );

    // A new drive snaps to the new decision without a fade.
    let mut draw = Recorder::default();
    let mut frame = inputs(DAY_TS);
    frame.started_frame = 9;
    face.paint(&mut draw, VIEW, frame).unwrap();
    assert_eq!(draw.texts()[0].3, color(250, 250, 250, 255));
}

#[test]
fn speed_uses_cluster_once_seen_and_dashes_without_car_state() {
    let mut face = face();
    let speed = |face: &mut ClockFace, frame: Inputs| {
        let mut draw = Recorder::default();
        face.paint(&mut draw, VIEW, frame).unwrap();
        draw.texts()[4].0.clone()
    };
    let mut frame = inputs(DAY_TS);
    frame.speed = Some((10., 0.));
    assert_eq!(speed(&mut face, frame), "36");
    frame.speed = Some((10., 12.5));
    assert_eq!(speed(&mut face, frame), "45");
    // Latched for the drive even if the cluster speed reads zero again.
    frame.speed = Some((10., 0.));
    assert_eq!(speed(&mut face, frame), "0");
    frame.speed = None;
    assert_eq!(speed(&mut face, frame), "--");
    frame.metric = false;
    frame.speed = Some((13.4112, 0.));
    frame.started_frame = 6;
    assert_eq!(speed(&mut face, frame), "30");
    let mut draw = Recorder::default();
    face.paint(&mut draw, VIEW, frame).unwrap();
    assert_eq!(draw.texts()[5].0, "mph");
}

#[test]
fn out_of_range_time_fails_like_the_source() {
    let mut face = face();
    let mut draw = Recorder::default();
    assert!(face.paint(&mut draw, VIEW, inputs(1e300)).is_err());
}
