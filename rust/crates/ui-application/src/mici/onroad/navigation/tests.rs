//! Values from `mici/tests/test_ssikssik_presentation.py`, plus the drawing
//! calls the source makes, checked with a recording [`Draw`].
use super::*;
use openpilot_cereal::log_capnp::event;
use openpilot_ui_framework::{draw::TextDraw, text::Measure};

const VIEW: Rect = Rect {
    x: 0.,
    y: 0.,
    width: 536.,
    height: 240.,
};

#[derive(Clone, Debug, PartialEq)]
enum Op {
    Rounded {
        rect: (f32, f32, f32, f32),
        roundness: f32,
        segments: i32,
        color: u32,
    },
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
}

#[derive(Default)]
struct Recorder {
    ops: Vec<Op>,
}

impl Recorder {
    fn rounded(&self) -> Vec<(f32, f32, f32, f32)> {
        self.ops
            .iter()
            .filter_map(|op| match op {
                Op::Rounded { rect, .. } => Some(*rect),
                _ => None,
            })
            .collect()
    }
    fn texts(&self) -> Vec<(String, f32, u32)> {
        self.ops
            .iter()
            .filter_map(|op| match op {
                Op::Text {
                    text, size, color, ..
                } => Some((text.clone(), *size, *color)),
                _ => None,
            })
            .collect()
    }
    fn count(&self, line: bool) -> usize {
        self.ops
            .iter()
            .filter(|op| {
                if line {
                    matches!(op, Op::Line { .. })
                } else {
                    matches!(op, Op::Circle { .. })
                }
            })
            .count()
    }
}

/// Every character 0.75 of the font size wide, one font size high.
impl Measure for Recorder {
    fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
        Point {
            x: 0.75 * size * text.chars().count() as f32,
            y: size,
        }
    }
}

fn tuple(rect: Rect) -> (f32, f32, f32, f32) {
    (rect.x, rect.y, rect.width, rect.height)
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
        self.rounded_segments(rect, roundness, -1, color, false)
    }
    fn rounded_segments(
        &mut self,
        rect: Rect,
        roundness: f32,
        segments: i32,
        color: u32,
        border: bool,
    ) -> Result<(), Error> {
        assert!(!border);
        self.ops.push(Op::Rounded {
            rect: tuple(rect),
            roundness,
            segments,
            color,
        });
        Ok(())
    }
    fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
        unreachable!("the panel has no outline")
    }
    fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
        unreachable!("the panel uses no texture")
    }
    fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
        Ok(())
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
}

fn identity(text: &str) -> String {
    text.to_owned()
}

fn sample(valid: bool, alive: bool, frame: i64, age: f64) -> Sample {
    Sample {
        valid,
        alive,
        receive_frame: frame,
        // int((100-age) * 1e9)
        log_mono_time: ((100. - age) * 1e9).trunc().to_u64().unwrap(),
    }
}

#[test]
fn distance_units() {
    for (meters, metric, text) in [
        (350., true, "350 m"),
        (1200., true, "1.2 km"),
        (100., false, "350 ft"),
        (1609., false, "1.0 mi"),
        // Python round() and format(): ties to even, exact binary values.
        (345., true, "340 m"),
        (355., true, "360 m"),
        (25., true, "20 m"),
        (5., true, "0 m"),
        (0., true, "0 m"),
        (1250., true, "1.2 km"),
        (1350., true, "1.4 km"),
        (2450., true, "2.5 km"),
        (300., false, "0.2 mi"),
    ] {
        assert_eq!(distance_text(meters, metric), text, "{meters} {metric}");
    }
    // maneuverDistance is a Float32, widened like Python does.
    for (meters, metric, text) in [
        (999.4_f32, true, "1000 m"),
        (38.1, false, "100 ft"),
        (299.9, false, "1000 ft"),
        (2414.016, false, "1.5 mi"),
        (4023.36, false, "2.5 mi"),
    ] {
        assert_eq!(distance_text(f64::from(meters), metric), text);
    }
}

#[test]
fn guidance_tracks_the_published_maneuver() {
    for (valid, alive, frame, age, kind, distance, shown) in [
        (true, true, 10, 0.1, "fork", 350., true),
        (true, true, 11, 0.1, "arrive", 0., true),
        (false, true, 10, 0., "turn", 10., false),
        (true, false, 10, 0., "turn", 10., false),
        (true, true, 9, 0., "turn", 10., false),
        (true, true, 10, 2., "turn", 10., false),
        (true, true, 10, -1., "turn", 10., false),
        (true, true, 10, 0., "invalid", 10., false),
        (true, true, 10, 0., "turn", f64::NAN, false),
        (true, true, 10, 0., "turn", -1., false),
    ] {
        let instruction = Instruction {
            kind: kind.into(),
            primary: "강남대로·남부순환로".into(),
            distance,
            ..Default::default()
        };
        let result = sample(valid, alive, frame, age).fresh(10, 100., 2.) && instruction.accepted();
        assert_eq!(
            result, shown,
            "{valid} {alive} {frame} {age} {kind} {distance}"
        );
    }
    let empty = Instruction {
        distance: 1.,
        ..Default::default()
    };
    assert!(!empty.accepted());
    assert!(!sample(true, true, 0, 0.).fresh(0, 100., 2.));
}

fn navigation_event(kind: &str, distance: f32, log_mono_time: u64) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(true);
    event.set_log_mono_time(log_mono_time);
    let mut instruction = event.init_nav_instruction_carrot();
    instruction.set_maneuver_type(kind);
    instruction.set_maneuver_modifier("slight right");
    instruction.set_maneuver_primary_text("강남대로·남부순환로");
    instruction.set_maneuver_distance(distance);
    capnp::serialize::write_message_to_words(&message)
}

#[test]
fn guidance_reads_the_published_message() {
    let mut sm = State::new(&messages::services(false), Default::default()).unwrap();
    assert!(current_instruction(&sm, 0, 100.).unwrap().is_none());
    // SubMaster frames start at 0, which the source never accepts.
    sm.update(99., &[navigation_event("turn", 350., 99_000_000_000)])
        .unwrap();
    assert!(current_instruction(&sm, 0, 99.).unwrap().is_none());
    sm.update(100., &[navigation_event("turn", 350., 99_900_000_000)])
        .unwrap();
    let instruction = current_instruction(&sm, 1, 100.).unwrap().unwrap();
    assert_eq!(
        instruction,
        Instruction {
            kind: "turn".into(),
            modifier: "slight right".into(),
            primary: "강남대로·남부순환로".into(),
            secondary: String::new(),
            distance: 350.,
        }
    );
    // A sample from before this drive, or published 2 s ago.
    assert!(current_instruction(&sm, 2, 100.).unwrap().is_none());
    assert!(current_instruction(&sm, 1, 101.8).unwrap().is_some());
    assert!(current_instruction(&sm, 1, 101.95).unwrap().is_none());
    assert!(current_instruction(&sm, 1, 99.8).unwrap().is_none());
    sm.update(101., &[navigation_event("invalid", 350., 101_000_000_000)])
        .unwrap();
    assert!(current_instruction(&sm, 1, 101.).unwrap().is_none());
}

#[test]
fn only_the_compact_ui_subscribes_to_guidance() {
    let compact = messages::services(false);
    let big = messages::services(true);
    assert!(compact.contains(&"navInstructionCarrot") && compact.contains(&"obdData"));
    assert!(!big.contains(&"navInstructionCarrot") && big.contains(&"obdData"));
    assert_eq!(compact.len(), big.len() + 1);
    assert!(State::new(&big, Default::default()).is_ok());
}

fn lane(input: LaneInput, car: Sample, model: Sample, can_valid: bool) -> String {
    lane_text(
        lane_position(car, model, can_valid, input, 10, 100.),
        &identity,
    )
}

#[test]
fn lane_debug_uses_published_estimate() {
    let fresh = sample(true, true, 10, 0.);
    for (current, count, sensor_estimate, confidence, text) in [
        (2, 4, false, 100, "Lane 2 / 4"),
        (2, 0, false, 0, "Lane 2 / ?"),
        (2, 4, true, 65, "Est. lane 2 / 4"),
        (2, 4, true, 64, "Lane unknown"),
        (1, 1, true, 80, "Lane unknown"),
        (0, 0, false, 0, "Lane unknown"),
        (4, 3, false, 100, "Lane unknown"),
        (2, 15, false, 100, "Lane unknown"),
    ] {
        let input = LaneInput {
            current,
            count,
            sensor_estimate,
            confidence,
        };
        assert_eq!(lane(input, fresh, fresh, true), text, "{input:?}");
    }
    let korean = |text: &str| match text {
        "Lane {lane} / {total}" => "현재 {lane} / {total}차로".to_owned(),
        text => text.to_owned(),
    };
    assert_eq!(
        lane_text(Lane::Known { lane: 2, total: 0 }, &korean),
        "현재 2 / ?차로"
    );
}

#[test]
fn lane_debug_rejects_stale_or_invalid_inputs() {
    let input = LaneInput {
        current: 1,
        count: 3,
        ..Default::default()
    };
    let fresh = sample(true, true, 10, 0.);
    assert_eq!(lane(input, fresh, fresh, true), "Lane 1 / 3");
    for stale in [
        sample(true, true, 9, 0.),
        sample(true, true, 10, 0.5),
        sample(true, false, 10, 0.),
        sample(false, true, 10, 0.),
    ] {
        assert_eq!(lane(input, stale, fresh, true), "Lane unknown");
        assert_eq!(lane(input, fresh, stale, true), "Lane unknown");
    }
    assert_eq!(lane(input, fresh, fresh, false), "Lane unknown");
}

fn instruction(kind: &str, modifier: &str) -> Instruction {
    Instruction {
        kind: kind.into(),
        modifier: modifier.into(),
        primary: "강남대로".into(),
        distance: 350.,
        ..Default::default()
    }
}

#[test]
fn lane_debug_stays_clear_of_compact_warning() {
    for gpu in [false, true] {
        let mut placement = Placement {
            lowered: gpu,
            jetlink: true,
            ..Default::default()
        };
        let guidance = instruction("turn", "right");
        let mut draw = Recorder::default();
        let at = origin(VIEW, placement, true).unwrap();
        render(&mut draw, at, Some(&guidance), None, true, &identity).unwrap();
        assert_eq!(draw.rounded(), [(at.0 as f32, at.1 as f32, 224., 92.)]);

        placement.debug = true;
        let (x, y) = origin(VIEW, placement, true).unwrap();
        let mut draw = Recorder::default();
        render(
            &mut draw,
            (x, y),
            Some(&guidance),
            Some("Lane unknown"),
            true,
            &identity,
        )
        .unwrap();
        let bounds = draw.rounded()[1];
        assert_eq!(bounds, (x as f32, y as f32 + 96., 224., 34.));
        assert!(bounds.1 + bounds.3 <= VIEW.height);
        if gpu {
            assert_eq!((x, y), (208., 84.));
            assert!(bounds.0 + bounds.2 <= 436. - 4.);
        } else {
            assert_eq!((x, y), (304., 8.));
            assert!(bounds.1 + bounds.3 <= 142. - 4.);
        }

        // The lane label keeps the panel up even next to a right warning.
        placement.right_blindspot = true;
        assert_eq!(origin(VIEW, placement, true), Some((x, y)));
        assert_eq!(origin(VIEW, placement, false), Some((x, y)));
        let mut draw = Recorder::default();
        render(
            &mut draw,
            (x, y),
            None,
            Some("Lane unknown"),
            true,
            &identity,
        )
        .unwrap();
        assert_eq!(draw.rounded(), [(x as f32, y as f32, 224., 34.)]);

        // Without it, a lowered panel yields to the warning.
        placement.debug = false;
        assert_eq!(origin(VIEW, placement, true).is_none(), gpu);
        assert_eq!(origin(VIEW, placement, false), None);
    }
}

#[test]
fn guidance_leaves_room_for_the_obd_column_above_the_badges() {
    let placement = Placement {
        obd: true,
        jetlink: true,
        ..Default::default()
    };
    let at = origin(VIEW, placement, true).unwrap();
    let mut draw = Recorder::default();
    render(
        &mut draw,
        at,
        Some(&instruction("turn", "right")),
        None,
        true,
        &identity,
    )
    .unwrap();
    let panel = draw.rounded()[0];
    assert!(panel.0 + panel.2 < 536. - 87.);
    assert_eq!(at, (220., 8.));
    // Only a lowered panel moves for the Jetson badge.
    let lowered = Placement {
        lowered: true,
        jetlink: true,
        ..Default::default()
    };
    assert_eq!(origin(VIEW, lowered, true), Some((220., 84.)));
    let jetson_only = Placement {
        jetlink: true,
        ..Default::default()
    };
    assert_eq!(origin(VIEW, jetson_only, true), Some((304., 8.)));
    let offset = Rect {
        x: 12.,
        y: 4.,
        ..VIEW
    };
    assert_eq!(origin(offset, jetson_only, true), Some((316., 12.)));
}

#[test]
fn panel_draws_the_source_shapes_and_text() {
    let mut draw = Recorder::default();
    render(
        &mut draw,
        (304., 8.),
        Some(&instruction("turn", "slight right")),
        Some("Lane 2 / 4"),
        true,
        &identity,
    )
    .unwrap();
    let mut ops = draw.ops.iter();
    assert_eq!(
        ops.next(),
        Some(&Op::Rounded {
            rect: (304., 8., 224., 92.),
            roundness: 0.18,
            segments: 8,
            color: PANEL_BACKGROUND,
        })
    );
    // Seven points 1.4x around (334, 37): six 7 px strokes, then round joins.
    let shape = [
        (-9, 14),
        (-9, -4),
        (-2, -9),
        (9, -9),
        (3, -15),
        (9, -9),
        (3, -3),
    ];
    let point = |(px, py): (i32, i32)| {
        (
            float(334. + f64::from(px) * 1.4),
            float(37. + f64::from(py) * 1.4),
        )
    };
    for pair in shape.windows(2) {
        assert_eq!(
            ops.next(),
            Some(&Op::Line {
                start: point(pair[0]),
                end: point(pair[1]),
                thick: 7.,
                color: ACCENT,
            })
        );
    }
    for &p in &shape {
        assert_eq!(
            ops.next(),
            Some(&Op::Circle {
                center: point(p),
                radius: 3.5,
                color: ACCENT,
            })
        );
    }
    // "350 m" is 157.5 px at 42: int(6720 / 157.5) = 42.
    assert_eq!(
        ops.next(),
        Some(&Op::Text {
            text: "350 m".into(),
            position: (360., 8. + (58. - 42.) / 2.),
            size: 42.,
            color: WHITE,
            font: Font::SemiBold,
        })
    );
    assert_eq!(
        ops.next(),
        Some(&Op::Text {
            text: "강남대로".into(),
            position: (312., 66. + (32. - 22.) / 2.),
            size: 22.,
            color: ACCENT,
            font: Font::SemiBold,
        })
    );
    assert_eq!(
        ops.next(),
        Some(&Op::Rounded {
            rect: (304., 104., 224., 34.),
            roundness: 0.35,
            segments: 8,
            color: PANEL_BACKGROUND,
        })
    );
    // Centred: 10 characters at 22 are 165 px of 224.
    assert_eq!(
        ops.next(),
        Some(&Op::Text {
            text: "Lane 2 / 4".into(),
            position: (304. + (224. - 165.) / 2., 104. + (34. - 22.) / 2.),
            size: 22.,
            color: WHITE,
            font: Font::SemiBold,
        })
    );
    assert_eq!(ops.next(), None);
}

#[test]
fn text_shrinks_to_fit_with_the_source_bounds() {
    let mut guidance = instruction("turn", "right");
    guidance.distance = 299.9;
    guidance.primary = "가".repeat(30);
    let mut draw = Recorder::default();
    render(&mut draw, (0., 0.), Some(&guidance), None, false, &identity).unwrap();
    let texts = draw.texts();
    // "1000 ft": 220.5 px at 42, int(6720 / 220.5) = 30.
    assert_eq!(texts[0], ("1000 ft".into(), 30., WHITE));
    // 495 px at 22: int(22 * 208 / 495) = 9, clamped to 17 (then elided).
    assert_eq!(texts[1].1, 17.);
    assert!(texts[1].0.ends_with("..."));
}

#[test]
fn caption_and_arrow_follow_the_maneuver() {
    // The translated caption, which the tests' measure would elide if long.
    let asked = std::cell::RefCell::new(Vec::new());
    let tr = |text: &str| {
        asked.borrow_mut().push(text.to_owned());
        "번역".to_owned()
    };
    for (kind, modifier, caption) in [
        ("turn", "uturn", "U-turn"),
        ("off ramp", "slight right", "Exit ramp"),
        ("on ramp", "left", "Entry ramp"),
        ("rotary", "", "Roundabout"),
        ("notification", "", "Notice"),
        ("continue", "straight", "Continue straight"),
        ("new name", "", "Turn"),
    ] {
        let mut guidance = instruction(kind, modifier);
        guidance.primary.clear();
        let mut draw = Recorder::default();
        render(&mut draw, (0., 0.), Some(&guidance), None, true, &tr).unwrap();
        assert_eq!(draw.texts().last().unwrap().0, "번역", "{kind}");
        assert_eq!(asked.borrow_mut().drain(..).collect::<Vec<_>>(), [caption]);
    }
    let mut guidance = instruction("turn", "");
    guidance.primary.clear();
    guidance.secondary = "테헤란로".into();
    let mut draw = Recorder::default();
    render(&mut draw, (0., 0.), Some(&guidance), None, true, &tr).unwrap();
    assert_eq!(draw.texts()[1].0, "테헤란로");
    assert_eq!((draw.count(true), draw.count(false)), (0, 0));

    for (kind, modifier, lines) in [
        ("turn", "uturn", 8),
        ("turn", "sharp left", 6),
        ("turn", "straight", 4),
        ("fork", "", 4),
        ("fork", "slight left", 6),
        ("merge", "", 0),
    ] {
        let mut draw = Recorder::default();
        render(
            &mut draw,
            (0., 0.),
            Some(&instruction(kind, modifier)),
            None,
            true,
            &identity,
        )
        .unwrap();
        assert_eq!(draw.count(true), lines, "{kind} {modifier}");
        assert_eq!(draw.count(false), if lines > 0 { lines + 1 } else { 0 });
    }
    assert_eq!(arrow("arrive", "left"), Arrow::Symbol("END"));
    assert_eq!(arrow("roundabout", "uturn"), Arrow::Symbol("O"));
    let mut draw = Recorder::default();
    render(
        &mut draw,
        (10., 20.),
        Some(&instruction("arrive", "")),
        None,
        true,
        &identity,
    )
    .unwrap();
    // Centred in (15, 25, 50, 48): "END" is 49.5 px at 22.
    assert_eq!(
        draw.ops[1],
        Op::Text {
            text: "END".into(),
            position: (15.25, 25. + 13.),
            size: 22.,
            color: ACCENT,
            font: Font::SemiBold,
        }
    );
    // The left shape mirrors the right one.
    let (Arrow::Shape(left), Arrow::Shape(right)) = (arrow("turn", "left"), arrow("turn", "right"))
    else {
        panic!("sided turns have shapes");
    };
    assert!(left
        .iter()
        .zip(&right)
        .all(|(l, r)| l.0 == -r.0 && l.1 == r.1));
}

#[test]
fn live_right_bsd_warning_always_hides_the_panel() {
    for debug in [false, true] {
        for lowered in [false, true] {
            for obd in [false, true] {
                let placement = Placement {
                    debug,
                    lowered,
                    obd,
                    bsd_warning: true,
                    ..Placement::default()
                };
                assert_eq!(origin(VIEW, placement, true), None);
                assert_eq!(origin(VIEW, placement, false), None);
            }
        }
    }
}

fn car_event(right: bool, valid: bool) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(valid);
    event.set_log_mono_time(1);
    event.init_car_state().set_right_blindspot(right);
    capnp::serialize::write_message_to_words(&message)
}

#[test]
fn bsd_warning_follows_the_vision_renderer_condition() {
    let mut sm = State::new(&messages::services(false), Default::default()).unwrap();
    assert!(!bsd_warning(&sm, 0).unwrap());
    sm.update(100., &[car_event(true, true)]).unwrap();
    let frame = sm.topic("carState").unwrap().receive_frame;
    assert!(bsd_warning(&sm, frame).unwrap());
    assert!(!bsd_warning(&sm, frame + 1).unwrap(), "before this drive");
    sm.update(100.1, &[car_event(true, false)]).unwrap();
    assert!(!bsd_warning(&sm, 0).unwrap(), "invalid carState");
    sm.update(100.2, &[car_event(false, true)]).unwrap();
    assert!(!bsd_warning(&sm, 0).unwrap());
}

#[test]
fn share_data_card_is_never_covered() {
    // Compact camera area: the full view minus the old 60 px side panel.
    let content = Rect {
        width: VIEW.width - 60.,
        ..VIEW
    };
    let card = super::super::vision_renderer::share_data_card(content);
    assert_eq!(
        (card.x, card.y, card.width, card.height),
        (VIEW.width - 158., VIEW.height - 96., 84., 78.)
    );
    let top = origin(VIEW, Placement::default(), true).unwrap();
    assert!(!covers(top, true, false, card));
    assert!(!covers(top, true, true, card));
    let lowered = Placement {
        lowered: true,
        ..Placement::default()
    };
    let below = origin(VIEW, lowered, true).unwrap();
    assert!(covers(below, true, false, card));
    let beside = origin(
        VIEW,
        Placement {
            debug: true,
            ..lowered
        },
        true,
    )
    .unwrap();
    assert!(covers(beside, true, true, card));
    assert!(covers(beside, false, true, card) == (beside.1 + 34. > f64::from(card.y)));
    assert!(!covers(beside, false, false, card));
    // Touching edges do not overlap.
    let edge = (f64::from(card.x) - PANEL_WIDTH, f64::from(card.y));
    assert!(!covers(edge, true, true, card));
}
