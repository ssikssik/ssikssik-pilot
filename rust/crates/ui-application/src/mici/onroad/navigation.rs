//! Read-only turn guidance over the C4 camera viewport (`mici/onroad/navigation.py`).
//!
//! The panel shows the next published `navInstructionCarrot` maneuver, and with
//! `ShowLanePosition` the lane estimate of `modelV2.meta.lanePosition` below it.
use crate::{cache::TimedCache, context::Context, paint::color, params::Read, state::messages};
use num_traits::ToPrimitive;
use openpilot_messaging::state::{State, Topic};
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    label::gui_label,
    text::Font,
    text_layout::{self, float, Horizontal, TextStyle, Vertical},
    Error,
};

const ACCENT: u32 = color(155, 230, 185, 255);
const PANEL_BACKGROUND: u32 = color(7, 13, 18, 205);
const WHITE: u32 = color(255, 255, 255, 255);
const PANEL_WIDTH: f64 = 224.;
use super::hud::blind_spot::{COMPACT_WIDTH, SIDE_MARGIN};
const NAVIGATION: &str = "navInstructionCarrot";

fn kind_label(kind: &str) -> &'static str {
    match kind {
        "turn" => "Turn",
        "fork" => "Fork",
        "merge" => "Merge",
        "off ramp" => "Exit ramp",
        "on ramp" => "Entry ramp",
        "arrive" => "Destination",
        "roundabout" | "rotary" => "Roundabout",
        "notification" => "Notice",
        "continue" => "Continue straight",
        _ => "Turn",
    }
}

/// The SubMaster fields the source checks before using a service.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sample {
    pub valid: bool,
    pub alive: bool,
    pub receive_frame: i64,
    pub log_mono_time: u64,
}

impl Sample {
    pub(crate) fn of(topic: &Topic) -> Self {
        Self {
            valid: topic.valid,
            alive: topic.alive,
            receive_frame: topic.receive_frame,
            log_mono_time: topic.log_mono_time,
        }
    }

    /// Received in this drive and published less than `max_age` seconds ago.
    pub(crate) fn fresh(self, started_frame: i64, now: f64, max_age: f64) -> bool {
        let age = now - self.log_mono_time.to_f64().unwrap_or(0.) * 1e-9;
        self.valid
            && self.alive
            && self.receive_frame > 0
            && self.receive_frame >= started_frame
            && (0. ..max_age).contains(&age)
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Instruction {
    pub kind: String,
    pub modifier: String,
    pub primary: String,
    pub secondary: String,
    pub distance: f64,
}

impl Instruction {
    /// A usable maneuver: a known type and a finite, non-negative distance.
    pub(crate) fn accepted(&self) -> bool {
        !matches!(self.kind.as_str(), "" | "invalid")
            && self.distance.is_finite()
            && self.distance >= 0.
    }
}

fn text(value: capnp::Result<capnp::text::Reader<'_>>) -> Result<String, crate::Error> {
    Ok(String::from_utf8_lossy(value?.as_bytes()).into_owned())
}

/// `current_instruction`: the published maneuver of this drive, at most 2 s old.
pub(crate) fn current_instruction(
    sm: &State,
    started_frame: i64,
    now: f64,
) -> Result<Option<Instruction>, crate::Error> {
    if !Sample::of(sm.topic(NAVIGATION)?).fresh(started_frame, now, 2.) {
        return Ok(None);
    }
    let reader = messages::nav_instruction_carrot(sm)?;
    let instruction = Instruction {
        kind: text(reader.get_maneuver_type())?,
        modifier: text(reader.get_maneuver_modifier())?,
        primary: text(reader.get_maneuver_primary_text())?,
        secondary: text(reader.get_maneuver_secondary_text())?,
        distance: f64::from(reader.get_maneuver_distance()),
    };
    Ok(instruction.accepted().then_some(instruction))
}

pub(crate) fn distance_text(meters: f64, metric: bool) -> String {
    // Python round(): ties to even.
    let round = |value: f64| value.round_ties_even().to_i64().unwrap_or(0);
    if metric {
        if meters < 1000. {
            format!("{} m", round(meters / 10.) * 10)
        } else {
            format!("{:.1} km", meters / 1000.)
        }
    } else if meters < 300. {
        format!("{} ft", round(meters / 0.3048 / 50.) * 50)
    } else {
        format!("{:.1} mi", meters / 1609.344)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct LaneInput {
    pub current: u8,
    pub count: u8,
    pub sensor_estimate: bool,
    pub confidence: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Lane {
    Unknown,
    Estimated { lane: u8, total: u8 },
    Known { lane: u8, total: u8 },
}

/// `lane_position_text` without translation: both inputs at most 0.5 s old.
pub(crate) fn lane_position(
    car: Sample,
    model: Sample,
    can_valid: bool,
    input: LaneInput,
    started_frame: i64,
    now: f64,
) -> Lane {
    if !car.fresh(started_frame, now, 0.5) || !model.fresh(started_frame, now, 0.5) || !can_valid {
        return Lane::Unknown;
    }
    let LaneInput {
        current: lane,
        count,
        ..
    } = input;
    if !(1..15).contains(&lane) || (count != 0 && !(lane..15).contains(&count)) {
        return Lane::Unknown;
    }
    if input.sensor_estimate {
        // The same minimum confidence and lane count as the highway fallback.
        if !(65..=100).contains(&input.confidence) || count < 2 {
            return Lane::Unknown;
        }
        return Lane::Estimated { lane, total: count };
    }
    // Camera and map may agree on the current lane but disagree on the total.
    Lane::Known { lane, total: count }
}

pub(crate) fn lane_text(lane: Lane, tr: &dyn Fn(&str) -> String) -> String {
    let format = |template: &str, lane: u8, total: String| {
        tr(template)
            .replace("{lane}", &lane.to_string())
            .replace("{total}", &total)
    };
    match lane {
        Lane::Unknown => tr("Lane unknown"),
        Lane::Estimated { lane, total } => {
            format("Est. lane {lane} / {total}", lane, total.to_string())
        }
        Lane::Known { lane, total } => format(
            "Lane {lane} / {total}",
            lane,
            if total == 0 {
                "?".into()
            } else {
                total.to_string()
            },
        ),
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Arrow {
    Symbol(&'static str),
    Shape(Vec<(f64, f64)>),
    None,
}

/// Keep the round joins inside the top row. An unsided fork must not imply a turn.
pub(crate) fn arrow(kind: &str, modifier: &str) -> Arrow {
    let sharp_right = matches!(kind, "notification" | "turn") && modifier == "sharp right";
    let ten_oclock = kind == "notification" && modifier == "slight left";
    match kind {
        "roundabout" | "rotary" => return Arrow::Symbol("O"),
        "arrive" => return Arrow::Symbol("END"),
        "notification" if !sharp_right && !ten_oclock => return Arrow::Symbol("i"),
        _ => {}
    }
    let shape: Vec<(i32, i32)> = if modifier == "uturn" {
        vec![
            (9, 14),
            (9, -6),
            (5, -11),
            (-5, -11),
            (-9, -6),
            (-9, 6),
            (-14, 0),
            (-9, 6),
            (-4, 0),
        ]
    } else if ten_oclock {
        vec![
            (8, 14),
            (8, 5),
            (6, 1),
            (-11, -9),
            (-8, -1),
            (-11, -9),
            (-2, -10),
        ]
    } else if sharp_right {
        vec![
            (-9, 14),
            (-9, -2),
            (-6, -6),
            (-1, -6),
            (11, 1),
            (8, -7),
            (11, 1),
            (3, 3),
        ]
    } else if modifier.ends_with("left") || modifier.ends_with("right") {
        let side = if modifier.ends_with("left") { -1 } else { 1 };
        vec![
            (-9 * side, 14),
            (-9 * side, -4),
            (-2 * side, -9),
            (9 * side, -9),
            (3 * side, -15),
            (9 * side, -9),
            (3 * side, -3),
        ]
    } else if modifier == "straight" {
        vec![(0, 14), (0, -12), (-6, -5), (0, -12), (6, -5)]
    } else if kind == "fork" {
        vec![(0, 14), (0, 1), (-11, -11), (0, 1), (11, -11)]
    } else {
        return Arrow::None;
    };
    Arrow::Shape(
        shape
            .into_iter()
            .map(|(x, y)| (f64::from(x) * 1.3, f64::from(y) * 1.3))
            .collect(),
    )
}

/// What decides where (and whether) the panel goes.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Placement {
    /// `ShowLanePosition`.
    pub debug: bool,
    /// B1 status is shown at the top right.
    pub lowered: bool,
    pub right_blindspot: bool,
    /// The OBD dongle is enabled and the right-edge OBD column has rows to draw.
    pub obd: bool,
}

/// Whether the right-edge OBD column actually renders rows that the navigation
/// panel must stay clear of. `obdData` stays alive with heartbeat/error frames
/// when disconnected or idle, so liveness alone must not shift the panel left.
pub(crate) fn obd_column_visible(
    enabled: bool,
    sm: &State,
    now: f64,
) -> Result<bool, crate::Error> {
    Ok(enabled && !super::hud::obd::side_rows(sm, now)?.is_empty())
}

/// `draw_navigation`'s top-left corner, or none when nothing is drawn.
pub(crate) fn origin(rect: Rect, placement: Placement, instruction: bool) -> Option<(f64, f64)> {
    let Placement {
        debug,
        lowered,
        right_blindspot,
        obd,
    } = placement;
    if !instruction && !debug {
        return None;
    }
    let y = f64::from(rect.y) + if lowered { 84. } else { 4. };
    if lowered && !debug && right_blindspot {
        return None;
    }
    // The lane row ends above the three corner badges. Toggling it must not move the panel.
    let right_margin = if lowered {
        // Below B1, reserve the compact blind-spot warning area with or without the lane row.
        SIDE_MARGIN + COMPACT_WIDTH + 4.
    } else if obd {
        92.
    } else {
        4.
    };
    Some((
        f64::from(rect.x) + f64::from(rect.width) - PANEL_WIDTH - right_margin,
        y,
    ))
}

fn bounds(x: f64, y: f64, width: f64, height: f64) -> Rect {
    Rect {
        x: float(x),
        y: float(y),
        width: float(width),
        height: float(height),
    }
}

fn label(
    draw: &mut dyn Draw,
    rect: Rect,
    value: &str,
    size: f64,
    color: u32,
    horizontal: Horizontal,
) -> Result<(), Error> {
    gui_label(
        draw,
        rect,
        value,
        TextStyle {
            font: Font::SemiBold,
            size,
            spacing: 0.,
            color,
        },
        (horizontal, Vertical::Middle),
        true,
    )
}

fn text_width(draw: &dyn Draw, text: &str, size: f64) -> f64 {
    f64::from(text_layout::measure(draw, Font::SemiBold, text, size, 0.).x)
}

fn fit_size(draw: &dyn Draw, text: &str, width: f64, maximum: f64) -> f64 {
    maximum.min((maximum * width / text_width(draw, text, maximum).max(1.)).trunc())
}

fn draw_arrow(draw: &mut dyn Draw, x: f64, y: f64, arrow: &Arrow) -> Result<(), Error> {
    match arrow {
        Arrow::Symbol(symbol) => {
            let size = fit_size(draw, symbol, 44., 48.);
            label(
                draw,
                bounds(x - 22., y - 24., 44., 48.),
                symbol,
                size,
                ACCENT,
                Horizontal::Center,
            )
        }
        Arrow::Shape(shape) => {
            let points: Vec<_> = shape
                .iter()
                .map(|&(px, py)| Point {
                    x: float(x + px),
                    y: float(y + py),
                })
                .collect();
            for pair in points.windows(2) {
                draw.line(pair[0], pair[1], 7., ACCENT)?;
            }
            for &point in &points {
                draw.circle(point, 3.5, ACCENT)?;
            }
            Ok(())
        }
        Arrow::None => Ok(()),
    }
}

fn draw_instruction(
    draw: &mut dyn Draw,
    x: f64,
    y: f64,
    instruction: &Instruction,
    metric: bool,
    tr: &dyn Fn(&str) -> String,
) -> Result<(), Error> {
    let (kind, modifier) = (instruction.kind.as_str(), instruction.modifier.as_str());
    let caption = if !instruction.primary.is_empty() {
        instruction.primary.clone()
    } else if !instruction.secondary.is_empty() {
        instruction.secondary.clone()
    } else if modifier == "uturn" {
        tr("U-turn")
    } else {
        tr(kind_label(kind))
    };
    draw.rounded_segments(
        bounds(x, y, PANEL_WIDTH, 92.),
        0.40, // 18.4 px radius inside the 24.5 px C4 screen corners.
        8,
        PANEL_BACKGROUND,
        false,
    )?;
    draw_arrow(draw, x + 32., y + 30., &arrow(kind, modifier))?;
    // Keep the digits large and scale both parts together on longer distances.
    let distance = distance_text(instruction.distance, metric);
    let (number, unit) = distance.split_once(' ').unwrap_or((&distance, ""));
    // Inset both lines 14 px and reserve the first 44 px for the arrow.
    let (inset, arrow_width) = (14., 44.);
    let caption_width = PANEL_WIDTH - 2. * inset;
    let (width, gap) = (caption_width - arrow_width, 6.);
    let left = x + inset + arrow_width;
    let (digits, units) = (54., 36.);
    let total = text_width(draw, number, digits) + text_width(draw, unit, units);
    let scale = 1f64.min((width - gap) / total.max(1.));
    let digits = (digits * scale).trunc().max(1.);
    let units = (units * scale).trunc().max(1.);
    let offset = text_width(draw, number, digits) + gap;
    // Wanted Sans digits and units share a baseline 0.34 em below the line centre.
    let baseline = (digits - units) * 0.34;
    label(
        draw,
        bounds(left, y, offset, 58.),
        number,
        digits,
        WHITE,
        Horizontal::Left,
    )?;
    label(
        draw,
        bounds(left + offset, y + baseline, width - offset, 58.),
        unit,
        units,
        WHITE,
        Horizontal::Left,
    )?;
    let caption_size = fit_size(draw, &caption, caption_width, 28.).max(17.);
    label(
        draw,
        bounds(x + inset, y + 54., caption_width, 32.),
        &caption,
        caption_size,
        ACCENT,
        Horizontal::Left,
    )
}

/// The panel at its origin: guidance first, then the lane label below it.
pub(crate) fn render(
    draw: &mut dyn Draw,
    (x, mut y): (f64, f64),
    instruction: Option<&Instruction>,
    lane: Option<&str>,
    metric: bool,
    tr: &dyn Fn(&str) -> String,
) -> Result<(), Error> {
    if let Some(instruction) = instruction {
        draw_instruction(draw, x, y, instruction, metric, tr)?;
        y += 96.;
    }
    if let Some(lane) = lane {
        let rect = bounds(x, y, PANEL_WIDTH, 34.);
        draw.rounded_segments(rect, 0.35, 8, PANEL_BACKGROUND, false)?;
        label(draw, rect, lane, 22., WHITE, Horizontal::Center)?;
    }
    Ok(())
}

/// One frame's panel: where it goes and what it shows.
struct Panel {
    origin: (f64, f64),
    instruction: Option<Instruction>,
    lane: Option<String>,
    metric: bool,
}

/// `draw_navigation`, drawn by the compact road view when no alert is shown.
pub struct Navigation {
    context: Context,
    /// `ShowLanePosition`, in its own 0.5 s cache like the source, so a read
    /// failure cannot hold back the other realtime settings.
    lane_position: TimedCache<bool>,
}

impl Navigation {
    pub fn new(context: Context) -> Self {
        Self {
            context,
            lane_position: TimedCache::new(false),
        }
    }

    /// `ui_state.show_lane_position` (`ShowLanePosition`), also read by the
    /// HUD to lay out its blind-spot warning beside the lane label.
    pub fn lane_position(&mut self, now: f64) -> bool {
        let params = &self.context.params;
        *self
            .lane_position
            .refresh(now, || params.boolean("ShowLanePosition"))
    }

    fn panel(&self, rect: Rect, now: f64, debug: bool) -> Result<Option<Panel>, crate::Error> {
        let context = &self.context;
        let ui = context.ui.borrow();
        let subscriber = context.messages.borrow();
        let sm = &subscriber.state;
        let started_frame = ui.started_frame;
        let instruction = current_instruction(sm, started_frame, now)?;
        if instruction.is_none() && !debug {
            return Ok(None);
        }
        let slow = &ui.slow;
        let lowered = crate::indicator_display::b1_current_status(now).is_some();
        let placement = Placement {
            debug,
            lowered,
            // Read only when it can hide the panel, as in the source.
            right_blindspot: lowered && !debug && messages::car_state(sm)?.get_right_blindspot(),
            obd: obd_column_visible(slow.obd_ble_dongle, sm, now)?,
        };
        let Some(origin) = origin(rect, placement, instruction.is_some()) else {
            return Ok(None);
        };
        let lane = if debug {
            let position = messages::model(sm)?.get_meta()?.get_lane_position();
            Some(lane_text(
                lane_position(
                    Sample::of(sm.topic("carState")?),
                    Sample::of(sm.topic("modelV2")?),
                    messages::car_state(sm)?.get_can_valid(),
                    LaneInput {
                        current: position.get_current_lane(),
                        count: position.get_lane_count(),
                        sensor_estimate: position.get_sensor_estimate(),
                        confidence: position.get_confidence_percent(),
                    },
                    started_frame,
                    now,
                ),
                &|text| context.tr(text),
            ))
        } else {
            None
        };
        Ok(Some(Panel {
            origin,
            instruction,
            lane,
            metric: ui.realtime.value.is_metric,
        }))
    }

    /// Like the source, reads the clock when the panel is drawn, not when the
    /// frame started, so a sample cannot outlive its age limit by one frame.
    /// `rect` is the full view (the source's content rect). `new_ui` is the
    /// alert renderer's mode for this frame: 2 (clock) and 3 (robot) hide
    /// guidance in the source.
    /// `debug` is this frame's `lane_position`, shared with the HUD.
    pub fn draw(
        &mut self,
        rect: Rect,
        new_ui: i32,
        debug: bool,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        if matches!(new_ui, 2 | 3) {
            return Ok(());
        }
        let now = (self.context.now_monotonic)();
        let Some(panel) = self.panel(rect, now, debug)? else {
            return Ok(());
        };
        render(
            draw,
            panel.origin,
            panel.instruction.as_ref(),
            panel.lane.as_deref(),
            panel.metric,
            &|text| self.context.tr(text),
        )
    }
}

#[cfg(test)]
mod tests;
