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
    char_width: Option<f32>,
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

/// Default to 0.75 em per character for the panel layout tests.
impl Measure for Recorder {
    fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
        Point {
            x: self.char_width.unwrap_or(0.75) * size * text.chars().count() as f32,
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
    fn image(&mut self, _: openpilot_ui_framework::draw::ImageDraw) -> Result<(), Error> {
        Ok(())
    }
    fn rounded_outline(
        &mut self,
        _: Rect,
        outline: openpilot_ui_framework::draw::RoundedOutline,
    ) -> Result<(), Error> {
        assert_eq!(outline.thickness, 1.9);
        assert_eq!(outline.roundness, 0.70);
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
    assert_eq!(compact.len(), 22);
    assert_eq!(big.len(), 30);
    for big_only in [
        "liveTracks",
        "managerState",
        "gpsLocationExternal",
        "peripheralState",
        "liveDelay",
        "liveTorqueParameters",
        "lateralPlan",
        "customReservedRawData0",
        "customReservedRawData1",
    ] {
        assert!(
            !compact.contains(&big_only),
            "compact should not include {big_only}"
        );
        assert!(big.contains(&big_only), "big should include {big_only}");
    }
    assert!(!compact.contains(&"rawAudioData") && !big.contains(&"rawAudioData"));
    assert!(State::new(&compact, Default::default()).is_ok());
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
    for b1 in [false, true] {
        let mut placement = Placement {
            lowered: b1,
            ..Default::default()
        };
        let guidance = instruction("turn", "right");
        let mut draw = Recorder::default();
        let at = origin(VIEW, placement, true).unwrap();
        render(&mut draw, at, Some(&guidance), None, true, &identity).unwrap();
        assert_eq!(draw.rounded(), [(at.0 as f32, at.1 as f32, 224., 92.)]);

        placement.debug = true;
        let (x, y) = origin(VIEW, placement, true).unwrap();
        assert_eq!((x, y), at);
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
        if b1 {
            assert_eq!((x, y), (208., 84.));
            assert!(bounds.0 + bounds.2 <= 436. - 4.);
        } else {
            assert_eq!((x, y), (308., 4.));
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
        assert_eq!(origin(VIEW, placement, true).is_none(), b1);
        assert_eq!(origin(VIEW, placement, false), None);
    }
}

#[test]
fn noo_sits_above_the_model_and_clear_of_the_lane_label() {
    use crate::{
        mici::onroad::hud::badges,
        onroad::hud::noo::NooHud,
        state::{Badge, SlowParams},
    };
    use openpilot_ui_framework::assets::Texture;

    let wordmark = Texture {
        id: 1,
        width: 246.,
        height: 87.,
    };
    let mut noo = NooHud::default();
    noo.state = Some(openpilot_mapsd::noo::State::Waiting);
    let mut slow = SlowParams::default();
    slow.jetlink_badge = Some(Badge {
        text: "jetSON".into(),
        style: "active".into(),
    });
    slow.usbgpu_compiled = true;
    for nav in [
        None,
        Some((wordmark, badges::NAVI_COLOR)),
        Some((wordmark, badges::VNAVI_COLOR)),
    ] {
        for egpu in [false, true] {
            slow.usbgpu_active = egpu;
            // The 20.9 px eGPU label spans 54.2 px in the C4 font.
            let mut draw = Recorder {
                char_width: Some(0.65),
                ..Default::default()
            };
            let height =
                badges::draw_stack(&mut draw, VIEW, 0.5, nav, wordmark, &slow, noo.colors())
                    .unwrap();
            let frames = draw.rounded();
            let i = usize::from(nav.is_some());
            assert_eq!(frames.len(), i + 2);
            assert!(frames.iter().all(|b| (b.0, b.2, b.3) == (466.1, 64., 26.)));
            assert_eq!(height, if i == 0 { 68. } else { 102. });
            let (model, label) = (frames[i], frames[i + 1]);
            assert!((VIEW.width - (model.0 + model.2 + 1.9) - 4.).abs() < 0.001);
            let bottom = if i == 0 { 234.1 } else { frames[0].1 - 7.8 };
            assert!((model.1 + model.3 - bottom).abs() < 0.001);
            assert_eq!(label.0, model.0);
            assert!((VIEW.height - (frames[0].1 + frames[0].3 + 1.9) - 4.).abs() < 0.001);
            assert!((label.1 + label.3 + 7.8 - model.1).abs() < 0.001);
            assert!(240. - height <= f64::from(label.1) - 1.9);
            let labels = draw.texts();
            assert_eq!(
                labels.last().unwrap(),
                &("NOO".into(), 20.9, color(255, 255, 255, 105))
            );
            if egpu {
                assert_eq!(labels[0], ("eGPU".into(), 20.9, color(0, 255, 0, 115)));
            }
            let placement = Placement {
                debug: true,
                ..Default::default()
            };
            let at = origin(VIEW, placement, true).unwrap();
            assert_eq!(at, (308., 4.));
            let mut panel = Recorder::default();
            render(
                &mut panel,
                at,
                Some(&instruction("turn", "right")),
                Some("Lane 2 / 4"),
                true,
                &identity,
            )
            .unwrap();
            let lane = panel.rounded()[1];
            assert_eq!(lane.0 + lane.2, VIEW.width - 4.);
            assert!(lane.1 + lane.3 <= label.1 - 1.9);
        }
    }
}

#[test]
fn long_model_status_keeps_both_words_in_the_same_box() {
    use crate::{mici::onroad::hud::badges, state::SlowParams};
    let slow = SlowParams {
        usbgpu_present: true,
        usbgpu_compile_pending: true,
        ..Default::default()
    };
    let logo = openpilot_ui_framework::assets::Texture {
        id: 1,
        width: 246.,
        height: 87.,
    };
    let mut draw = Recorder::default();
    let height = badges::draw_stack(&mut draw, VIEW, 1., None, logo, &slow, None).unwrap();
    assert_eq!(height, 34.);
    assert_eq!(draw.rounded(), [(466.1, 208.1, 64., 26.)]);
    let text = draw.texts();
    assert_eq!(text.len(), 2);
    assert_eq!((&*text[0].0, &*text[1].0), ("eGPU", "REBOOT"));
    for op in &draw.ops {
        if let Op::Text {
            text,
            position,
            size,
            ..
        } = op
        {
            assert_eq!(*size, 12.35);
            assert!((position.0 + 0.375 * size * text.len() as f32 - 498.1).abs() < 0.001);
            // A 12.35 px line includes leading. The C4 atlas paints these glyphs
            // within 4.5 px of the centre of each 13 px row.
            let center = position.1 + size / 2.;
            let expected = if text == "eGPU" { 214.6 } else { 227.6 };
            assert!((center - expected).abs() < 0.001);
            assert!(center - 4.5 >= 208.1 && center + 4.5 <= 234.1);
        }
    }
}

#[test]
fn guidance_leaves_room_for_the_obd_column_above_the_badges() {
    let placement = Placement {
        obd: true,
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
    assert_eq!(at, (220., 4.));
    // Below B1 the compact warning area stays reserved.
    let lowered = Placement {
        lowered: true,
        ..Default::default()
    };
    assert_eq!(origin(VIEW, lowered, true), Some((208., 84.)));
    let normal = Placement::default();
    assert_eq!(origin(VIEW, normal, true), Some((308., 4.)));
    let offset = Rect {
        x: 12.,
        y: 4.,
        ..VIEW
    };
    assert_eq!(origin(offset, normal, true), Some((320., 8.)));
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
            roundness: 0.40,
            segments: 8,
            color: PANEL_BACKGROUND,
        })
    );
    // Seven points 1.3x around (336, 38): six 7 px strokes, then round joins.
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
            float(336. + f64::from(px) * 1.3),
            float(38. + f64::from(py) * 1.3),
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
    // At 0.75 em per character the 148.5 px pair scales to fit 146 px plus a 6 px gap.
    assert_eq!(
        ops.next(),
        Some(&Op::Text {
            text: "350".into(),
            position: (362., 10.5),
            size: 53.,
            color: WHITE,
            font: Font::SemiBold,
        })
    );
    assert_eq!(
        ops.next(),
        Some(&Op::Text {
            text: "m".into(),
            position: (362. + 119.25 + 6., 14.12 + (58. - 35.) / 2.),
            size: 35.,
            color: WHITE,
            font: Font::SemiBold,
        })
    );
    assert_eq!(
        ops.next(),
        Some(&Op::Text {
            text: "강남대로".into(),
            position: (318., 64.),
            size: 28.,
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
    assert_eq!(texts[0], ("1000".into(), 36., WHITE));
    assert_eq!(texts[1], ("ft".into(), 24., WHITE));
    assert_eq!(texts[2].1, 17.);
    assert!(texts[2].0.ends_with("..."));
}

#[test]
fn short_guidance_uses_the_full_type_sizes_without_moving_the_lane_row() {
    let mut guidance = instruction("turn", "left");
    guidance.distance = 30.;
    guidance.primary = "좌회전".into();
    let mut draw = Recorder::default();
    render(
        &mut draw,
        (308., 4.),
        Some(&guidance),
        Some("Lane 1 / 2"),
        true,
        &identity,
    )
    .unwrap();
    assert_eq!(
        draw.rounded(),
        [(308., 4., 224., 92.), (308., 100., 224., 34.)]
    );
    assert_eq!(
        draw.texts(),
        [
            ("30".into(), 54., WHITE),
            ("m".into(), 36., WHITE),
            ("좌회전".into(), 28., ACCENT),
            ("Lane 1 / 2".into(), 22., WHITE),
        ]
    );
}

#[test]
fn sharp_right_points_down_and_right_inside_the_top_row() {
    assert_eq!(arrow("notification", ""), Arrow::Symbol("i"));
    for kind in ["notification", "turn"] {
        let Arrow::Shape(points) = arrow(kind, "sharp right") else {
            panic!()
        };
        let ((x, y), (tip_x, tip_y)) = (points[3], points[4]);
        assert!(tip_x > x && ((tip_y - y) / (tip_x - x) - 0.58).abs() < 0.05);
        assert!(points
            .iter()
            .all(|(x, y)| x.abs() <= 18.5 && y.abs() <= 19.5));
    }
}

#[test]
fn ten_oclock_notification_points_up_and_left() {
    let Arrow::Shape(points) = arrow("notification", "slight left") else {
        panic!()
    };
    let ((x, y), (tx, ty)) = (points[2], points[3]);
    assert!(tx < x && ty < y && ((ty - y) / (tx - x) - 0.58).abs() < 0.05);
    assert!(points
        .iter()
        .all(|(x, y)| x.abs() <= 18.5 && y.abs() <= 19.5));
    assert_eq!(arrow("roundabout", "slight left"), Arrow::Symbol("O"));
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
    assert_eq!(draw.texts()[2].0, "테헤란로");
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
    // Centred in (20, 26, 44, 48): "END" is 42.75 px at 19.
    assert_eq!(
        draw.ops[1],
        Op::Text {
            text: "END".into(),
            position: (20.625, 40.5),
            size: 19.,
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

fn obd_event(
    log_mono_time: u64,
    state: &str,
    connected: bool,
    profile: &str,
    pack_voltage: f32,
    tires_mono_time: u64,
    tires: &[(f32, f32)],
) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(true);
    event.set_log_mono_time(log_mono_time);
    let mut obd = event.init_obd_data();
    obd.set_state(state);
    obd.set_connected(connected);
    obd.set_profile(profile);
    obd.set_batt_temp_max(f32::NAN);
    obd.set_pack_voltage(pack_voltage);
    obd.set_pack_power(f32::NAN);
    obd.set_avail_discharge_power(f32::NAN);
    obd.set_avail_charge_power(f32::NAN);
    obd.set_tires_mono_time(tires_mono_time);
    if !tires.is_empty() {
        let mut list = obd.init_tires(tires.len() as u32);
        for (i, &(psi, temp)) in tires.iter().enumerate() {
            let mut item = list.reborrow().get(i as u32);
            item.set_pressure_psi(psi);
            item.set_temperature_c(temp);
        }
    }
    capnp::serialize::write_message_to_words(&message)
}

#[test]
fn obd_margin_requires_visible_side_rows() {
    let mut sm = State::new(&messages::services(false), Default::default()).unwrap();
    assert!(!obd_column_visible(true, &sm, 100.).unwrap());

    // Live error/heartbeat frame: obdData is alive, yet draw_obd_side draws nothing.
    sm.update(
        100.,
        &[obd_event(
            100_000_000_000,
            "error:not an FFF0 ELM327",
            false,
            "",
            f32::NAN,
            0,
            &[],
        )],
    )
    .unwrap();
    assert!(sm.topic("obdData").unwrap().alive);
    let obd = obd_column_visible(true, &sm, 100.).unwrap();
    assert!(!obd);
    assert_eq!(
        origin(
            VIEW,
            Placement {
                debug: true,
                obd,
                ..Default::default()
            },
            true,
        ),
        Some((308., 4.))
    );

    // Connected EV profile before any reading arrives: still no side rows.
    sm.update(
        101.,
        &[obd_event(
            101_000_000_000,
            "polling",
            true,
            "ev",
            f32::NAN,
            0,
            &[],
        )],
    )
    .unwrap();
    assert!(!obd_column_visible(true, &sm, 101.).unwrap());

    // Valid EV battery voltage populates the side column and shifts the panel left.
    sm.update(
        102.,
        &[obd_event(
            102_000_000_000,
            "polling",
            true,
            "ev",
            742.0,
            0,
            &[],
        )],
    )
    .unwrap();
    assert!(obd_column_visible(true, &sm, 102.).unwrap());
    assert!(!obd_column_visible(false, &sm, 102.).unwrap());
    assert_eq!(
        origin(
            VIEW,
            Placement {
                debug: true,
                obd: true,
                ..Default::default()
            },
            true,
        ),
        Some((220., 4.))
    );

    // Fresh tire readings reserve the column until they expire past 30 s.
    let four_tires = [(40.0, 20.0); 4];
    sm.update(
        105.,
        &[obd_event(
            105_000_000_000,
            "polling",
            true,
            "ice",
            f32::NAN,
            100_000_000_000,
            &four_tires,
        )],
    )
    .unwrap();
    assert!(obd_column_visible(true, &sm, 105.).unwrap());
    assert!(!obd_column_visible(true, &sm, 131.).unwrap());
}
