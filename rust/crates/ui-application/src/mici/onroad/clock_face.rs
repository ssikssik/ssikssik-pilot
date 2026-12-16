//! Wide analog clock that replaces the C4 onroad view when `NewUi` is 2
//! (`mici/onroad/clock_face.py` with `sun_position.py`).
//!
//! Display only: alerts are still drawn on top by the road view, and nothing
//! here reads or changes driving control. Geometry is expressed as fractions
//! of the face (x of width, y of height): 60 radial marks at 6 degree steps
//! that stop on a box, long hour lines, 12/3/6/9 numerals, a speed
//! complication on the left and the date on the right. After dark (sun height
//! for Seoul) the face turns red and the second hand is hidden.
use crate::{
    context::Context,
    paint::{self, color},
    state::messages,
};
use chrono::{DateTime, Datelike, NaiveDateTime, Timelike};
use num_traits::ToPrimitive;
use openpilot_ui_framework::{
    animation::Filter,
    assets::Texture,
    canvas::Canvas,
    draw::{Draw, TextDraw},
    geometry::{Point, Rect},
    text::Font,
    text_layout::float,
    Error,
};

#[cfg(test)]
mod tests;

const KST_OFFSET_SECONDS: f64 = 9. * 60. * 60.;

/// `sun_position.SUN_DOWN_DEG`: night once the sun is this far below the horizon.
pub(crate) const SUN_DOWN_DEG: f64 = -4.0;
/// `sun_position.SUN_UP_DEG`: day again once the sun is above this (dawn).
pub(crate) const SUN_UP_DEG: f64 = -3.0;
const SEOUL_LAT_LON: (f64, f64) = (37.5, 127.0);
/// 2023-11-14: an earlier wall clock is not set; the sun check is skipped.
const MIN_VALID_WALL: f64 = 1_700_000_000.0;

// Half extents of the boxes the radial marks run between.
const OUTER: (f64, f64) = (0.432, 0.414);
const MINUTE_INNER: (f64, f64) = (0.405, 0.359);
const HOUR_INNER: (f64, f64) = (0.349, 0.234);

const NUMERALS: [(&str, f64, f64); 4] = [
    ("12", 0.0, -0.275),
    ("3", 0.305, 0.0),
    ("6", 0.0, 0.272),
    ("9", -0.305, 0.0),
];
/// Digit height / face height.
const NUMERAL_CAP: f64 = 0.087;
/// Digit width / digit height (wide face).
const NUMERAL_ASPECT: f64 = 1.1;

const HOUR_LINE_W: f64 = 0.010;
const MINUTE_TICK_W: f64 = 0.006;

const HOUR_HAND: f64 = 0.225;
const MINUTE_HAND: f64 = 0.382;
const SECOND_HAND: f64 = 0.415;
const HAND_W: f64 = 0.030;
const STEM_W: f64 = 0.012;
const STEM_LEN: f64 = 0.058;
const SECOND_W: f64 = 0.007;
const HUB_R: f64 = 0.021;
const HUB_HOLE_R: f64 = 0.009;

/// The reference complications are 0.036H tall; 1.5x keeps them legible on
/// the 240 px C4 panel at windshield distance.
const COMPLICATION_CAP: f64 = 0.036 * 1.5;
const LEFT_COMPLICATION_X: f64 = -0.186;
const RIGHT_COMPLICATION_X: f64 = 0.200;

const WEEKDAYS: [&str; 7] = ["MON", "TUE", "WED", "THU", "FRI", "SAT", "SUN"];

/// The source draws its glyphs straight from the bold atlas (WantedSans
/// SemiBold on C4). The Rust renderer has no Wanted Sans, so the clock uses
/// the language-independent Inter SemiBold atlas, whose 200 px "0" box
/// (94x125 at y 38, the source's is 95x124 at y 38) carries the same layout.
const FONT: Font = Font::SemiBoldRaw;
const ATLAS_SIZE: f64 = 200.;
const ZERO_WIDTH: f64 = 94.;
const ZERO_HEIGHT: f64 = 125.;
const ZERO_TOP: f64 = 38.;

/// The wheel icon size on the 240 px C4 panel: max(round(cap * 1.45), 8).
const WHEEL_ICON: i32 = 19;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Part {
    Numeral,
    Hour,
    Minute,
    Hand,
    Second,
    Hub,
    Text,
    Weekday,
    LatOn,
    LatOff,
}

type Rgb = (u8, u8, u8);

/// The `DAY` and `NIGHT` palettes.
pub(crate) const fn palette(part: Part) -> (Rgb, Rgb) {
    match part {
        Part::Numeral => ((250, 250, 250), (235, 50, 38)),
        Part::Hour => ((200, 200, 200), (210, 44, 33)),
        Part::Minute => ((100, 100, 100), (140, 30, 24)),
        Part::Hand => ((250, 250, 250), (235, 50, 38)),
        Part::Second => ((255, 159, 10), (235, 50, 38)),
        Part::Hub => ((255, 159, 10), (235, 50, 38)),
        Part::Text => ((245, 245, 245), (235, 50, 38)),
        Part::Weekday => ((255, 69, 58), (235, 50, 38)),
        Part::LatOn => ((0, 255, 0), (255, 72, 52)),
        Part::LatOff => ((150, 150, 150), (110, 26, 20)),
    }
}

/// Python `int(round(value))` for a colour channel.
fn channel(value: f64) -> u8 {
    value.round_ties_even().clamp(0., 255.).to_u8().unwrap_or(0)
}

/// `mix(day, night, t, alpha)`: day->night blend with t clamped to 0..1.
pub(crate) fn mix(day: Rgb, night: Rgb, t: f64, alpha: f64) -> u32 {
    let t = t.clamp(0., 1.);
    let lerp = |d: u8, n: u8| channel(f64::from(d) + (f64::from(n) - f64::from(d)) * t);
    color(
        lerp(day.0, night.0),
        lerp(day.1, night.1),
        lerp(day.2, night.2),
        channel(255. * alpha),
    )
}

fn part_color(part: Part, t: f64) -> u32 {
    let (day, night) = palette(part);
    mix(day, night, t, 1.)
}

/// `ui_state.clock_ui` while onroad: only `NewUi` 2 shows the clock. The
/// source's 3 draws its robot face, which is not ported, so 3 keeps the
/// camera view here instead of falling back to the clock.
pub fn replaces_view(started: bool, new_ui: i32) -> bool {
    started && new_ui == 2
}

/// `datetime.fromtimestamp(timestamp, UTC)` (naive): microseconds rounded
/// half to even, carrying into the second like CPython.
fn utc_from(timestamp: f64) -> Option<NaiveDateTime> {
    if !timestamp.is_finite() {
        return None;
    }
    let mut seconds = timestamp.trunc();
    let mut micros = ((timestamp - seconds) * 1e6).round_ties_even();
    if micros >= 1e6 {
        seconds += 1.;
        micros -= 1e6;
    } else if micros < 0. {
        seconds -= 1.;
        micros += 1e6;
    }
    let time = DateTime::from_timestamp(seconds.to_i64()?, micros.to_u32()? * 1000)?.naive_utc();
    // Python datetime only covers years 1..=9999.
    (1..=9999).contains(&time.year()).then_some(time)
}

/// `kst_now`: the Korean wall time of a Unix timestamp.
pub(crate) fn kst_now(timestamp: f64) -> Option<NaiveDateTime> {
    utc_from(timestamp + KST_OFFSET_SECONDS)
}

/// `sun_elevation_deg`: sun height above the horizon in degrees at Unix
/// time `wall` (NOAA approximation, within about 0.5 deg). None where the
/// source would raise.
pub(crate) fn sun_elevation_deg(wall: f64, lat: f64, lon: f64) -> Option<f64> {
    let t = utc_from(wall)?;
    let hours = f64::from(t.hour()) + f64::from(t.minute()) / 60.0 + f64::from(t.second()) / 3600.0;
    let year = t.year();
    let days = if year % 4 == 0 && (year % 100 != 0 || year % 400 == 0) {
        366.0
    } else {
        365.0
    };
    let g =
        2.0 * std::f64::consts::PI / days * (f64::from(t.ordinal()) - 1. + (hours - 12.0) / 24.0);
    let declination = 0.006918 - 0.399912 * g.cos() + 0.070257 * g.sin()
        - 0.006758 * (2. * g).cos()
        + 0.000907 * (2. * g).sin()
        - 0.002697 * (3. * g).cos()
        + 0.00148 * (3. * g).sin();
    let equation_min = 229.18
        * (0.000075 + 0.001868 * g.cos()
            - 0.032077 * g.sin()
            - 0.014615 * (2. * g).cos()
            - 0.040849 * (2. * g).sin());
    let hour_angle = ((hours * 60.0 + equation_min + 4.0 * lon) / 4.0 - 180.0).to_radians();
    let latitude = lat.to_radians();
    let height = (latitude.sin() * declination.sin()
        + latitude.cos() * declination.cos() * hour_angle.cos())
    .asin();
    Some(height.to_degrees())
}

fn seoul_sun(wall: f64) -> Option<f64> {
    sun_elevation_deg(wall, SEOUL_LAT_LON.0, SEOUL_LAT_LON.1)
}

/// `NightMode`: night after the sun is `SUN_DOWN_DEG` below the horizon
/// (Seoul), day again above `SUN_UP_DEG`.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct NightMode {
    pub night: bool,
    pub known: bool,
}

impl NightMode {
    pub(crate) fn reset(&mut self) {
        *self = Self::default();
    }

    pub(crate) fn update(&mut self, wall: f64, sun: impl Fn(f64) -> Option<f64>) -> bool {
        if !wall.is_finite() || wall < MIN_VALID_WALL {
            // The comma clock is not set yet: keep the last decision (day before the first one).
            return self.night;
        }
        let Some(elevation) = sun(wall).filter(|value| value.is_finite()) else {
            return self.night;
        };
        if !self.known {
            self.night = elevation <= (SUN_DOWN_DEG + SUN_UP_DEG) / 2.;
            self.known = true;
        } else if self.night {
            self.night = elevation <= SUN_UP_DEG;
        } else {
            self.night = elevation <= SUN_DOWN_DEG;
        }
        self.night
    }
}

/// `ray_to_box`: where a ray from the centre at a clock angle (0 = 12
/// o'clock, clockwise) meets a box.
pub(crate) fn ray_to_box(angle_deg: f64, half_w: f64, half_h: f64) -> (f64, f64) {
    let a = angle_deg.to_radians();
    let (dx, dy) = (a.sin(), -a.cos());
    let tx = if dx.abs() > 1e-9 {
        half_w / dx.abs()
    } else {
        f64::INFINITY
    };
    let ty = if dy.abs() > 1e-9 {
        half_h / dy.abs()
    } else {
        f64::INFINITY
    };
    let t = tx.min(ty);
    (dx * t, dy * t)
}

/// `dial_marks`: sixty radial marks as (x0, y0, x1, y1, kind) relative to
/// the face centre; kind is `Part::Hour` or `Part::Minute`.
pub(crate) fn dial_marks(width: f64, height: f64) -> Vec<(f64, f64, f64, f64, Part)> {
    let outer = (OUTER.0 * width, OUTER.1 * height);
    let minute_inner = (MINUTE_INNER.0 * width, MINUTE_INNER.1 * height);
    let hour_inner = (HOUR_INNER.0 * width, HOUR_INNER.1 * height);
    (0..60_u32)
        .map(|minute| {
            let angle = f64::from(minute) * 6.0;
            let (inner, kind) = if minute % 5 != 0 {
                (minute_inner, Part::Minute)
            } else if matches!(minute, 0 | 30) {
                // The 12 and 6 numerals sit in the hour band, so only the outer tick remains.
                (minute_inner, Part::Hour)
            } else {
                (hour_inner, Part::Hour)
            };
            let (x0, y0) = ray_to_box(angle, inner.0, inner.1);
            let (x1, y1) = ray_to_box(angle, outer.0, outer.1);
            (x0, y0, x1, y1, kind)
        })
        .collect()
}

/// `hand_angles`: hour, minute and sweeping second hand angles in clock degrees.
pub(crate) fn hand_angles(local: NaiveDateTime, fraction: f64) -> (f64, f64, f64) {
    let seconds = f64::from(local.second()) + fraction;
    let minutes = f64::from(local.minute()) + seconds / 60.0;
    let hours = f64::from(local.hour() % 12) + minutes / 60.0;
    (hours * 30.0, minutes * 6.0, seconds * 6.0)
}

/// `_speed_text` once carState is usable: whole km/h or mph, never negative.
pub(crate) fn speed_text(speed_ms: f64, metric: bool) -> String {
    let conversion = if metric { 3.6 } else { 3.6 * (1. / 1.609344) };
    let value = (speed_ms * conversion)
        .round_ties_even()
        .to_i64()
        .unwrap_or(0);
    value.max(0).to_string()
}

/// What the face reads from the UI state in one frame.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Inputs {
    /// Unix wall time with fraction.
    pub timestamp: f64,
    pub started_frame: i64,
    /// (vEgo, vEgoCluster) while carState is alive in this drive.
    pub speed: Option<(f64, f64)>,
    pub lateral_active: bool,
    pub metric: bool,
}

pub struct ClockFace {
    night: NightMode,
    blend: Filter,
    started_frame: Option<i64>,
    snap_blend: bool,
    cluster_speed_seen: bool,
    wheel: Texture,
}

impl ClockFace {
    pub fn new(canvas: &mut Canvas, fps: f64) -> Result<Self, Error> {
        Ok(Self::with_wheel(
            paint::texture(canvas, "icons_mici/wheel.png", (WHEEL_ICON, WHEEL_ICON))?,
            fps,
        ))
    }

    pub(crate) fn with_wheel(wheel: Texture, fps: f64) -> Self {
        Self {
            night: NightMode::default(),
            blend: Filter::new(0.0, 0.7, fps),
            started_frame: None,
            snap_blend: true,
            cluster_speed_seen: false,
            wheel,
        }
    }

    /// Reads this frame's inputs like the source: the wall clock, and
    /// carState/carControl only while alive and received in this drive.
    pub fn render(
        &mut self,
        context: &Context,
        rect: Rect,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        let wall = (context.now_wall)();
        let timestamp = wall.timestamp().to_f64().unwrap_or(0.)
            + f64::from(wall.timestamp_subsec_nanos()) * 1e-9;
        let (started_frame, metric) = {
            let ui = context.ui.borrow();
            (ui.started_frame, ui.realtime.value.is_metric)
        };
        let messages = context.messages.borrow();
        let state = &messages.state;
        let usable = |name: &str| -> Result<bool, Error> {
            let topic = state.topic(name).map_err(crate::Error::from)?;
            Ok(topic.alive && topic.receive_frame >= started_frame)
        };
        let speed = if usable("carState")? {
            let car = messages::car_state(state)?;
            Some((
                f64::from(car.get_v_ego()),
                f64::from(car.get_v_ego_cluster()),
            ))
        } else {
            None
        };
        let lateral_active =
            usable("carControl")? && messages::car_control(state)?.get_lat_active();
        drop(messages);
        self.paint(
            draw,
            rect,
            Inputs {
                timestamp,
                started_frame,
                speed,
                lateral_active,
                metric,
            },
        )
    }

    pub(crate) fn paint(
        &mut self,
        draw: &mut dyn Draw,
        rect: Rect,
        inputs: Inputs,
    ) -> Result<(), Error> {
        if self.started_frame != Some(inputs.started_frame) {
            self.started_frame = Some(inputs.started_frame);
            self.night.reset();
            self.cluster_speed_seen = false;
            self.snap_blend = true;
        }
        let ts = inputs.timestamp;
        let is_night = self.night.update(ts, seoul_sun);
        if self.night.known && self.snap_blend {
            // The first decision of a drive shows at once, without a fade.
            self.blend.x = f64::from(u8::from(is_night));
            self.snap_blend = false;
        }
        let t = self.blend.update(f64::from(u8::from(is_night)));

        let (w, h) = (f64::from(rect.width), f64::from(rect.height));
        let (cx, cy) = (f64::from(rect.x) + w / 2., f64::from(rect.y) + h / 2.);
        draw.rounded(rect, 0.0, color(0, 0, 0, 255))?;

        for (x0, y0, x1, y1, kind) in dial_marks(w, h) {
            let width = if kind == Part::Hour {
                HOUR_LINE_W
            } else {
                MINUTE_TICK_W
            } * h;
            draw.line(
                point(cx + x0, cy + y0),
                point(cx + x1, cy + y1),
                float(width),
                part_color(kind, t),
            )?;
        }

        let numeral_color = part_color(Part::Numeral, t);
        for (value, fx, fy) in NUMERALS {
            draw_numeral(
                draw,
                value,
                cx + fx * w,
                cy + fy * h,
                NUMERAL_CAP * h,
                numeral_color,
            )?;
        }

        // Python: a timestamp outside datetime's range raises; nothing is drawn after it.
        let local = kst_now(ts).ok_or(Error::Contract("clock timestamp out of range"))?;
        self.draw_complications(draw, (cx, cy, w, h), t, local, &inputs)?;

        let (hour_a, minute_a, second_a) = hand_angles(local, ts - ts.floor());
        let hand_color = part_color(Part::Hand, t);
        draw_hand(draw, cx, cy, hour_a, HOUR_HAND, h, hand_color)?;
        draw_hand(draw, cx, cy, minute_a, MINUTE_HAND, h, hand_color)?;
        if t < 0.99 {
            let a = second_a.to_radians();
            let (day, night) = palette(Part::Second);
            draw.line(
                point(cx, cy),
                point(
                    cx + a.sin() * SECOND_HAND * h,
                    cy - a.cos() * SECOND_HAND * h,
                ),
                float(SECOND_W * h),
                mix(day, night, t, 1.0 - t),
            )?;
        }
        draw.circle(point(cx, cy), float(HUB_R * h), part_color(Part::Hub, t))?;
        draw.circle(point(cx, cy), float(HUB_HOLE_R * h), color(0, 0, 0, 255))?;
        Ok(())
    }

    fn draw_complications(
        &mut self,
        draw: &mut dyn Draw,
        (cx, cy, w, h): (f64, f64, f64, f64),
        t: f64,
        local: NaiveDateTime,
        inputs: &Inputs,
    ) -> Result<(), Error> {
        let cap = COMPLICATION_CAP * h;
        let scale = scale_for_cap(cap);
        let small = scale * 0.7;
        let text_color = part_color(Part::Text, t);

        // Left: steering state + speed (the reference shows an alarm here).
        let speed = match inputs.speed {
            Some((v_ego, cluster)) => {
                self.cluster_speed_seen |= cluster != 0.0;
                speed_text(
                    if self.cluster_speed_seen {
                        cluster
                    } else {
                        v_ego
                    },
                    inputs.metric,
                )
            }
            None => "--".into(),
        };
        let unit = if inputs.metric { "km/h" } else { "mph" };
        let icon = f64::from((cap * 1.45).round_ties_even().to_i32().unwrap_or(0).max(8));
        let gap = cap * 0.35;
        let total = icon
            + gap
            + text_width(draw, &speed, scale, 1.)
            + cap * 0.15
            + text_width(draw, unit, small, 1.);
        let mut x = cx + LEFT_COMPLICATION_X * w - total / 2.;
        let lat = if inputs.lateral_active {
            Part::LatOn
        } else {
            Part::LatOff
        };
        paint::image(
            draw,
            paint::Image {
                texture: self.wheel,
                rect: Rect {
                    x: float(x),
                    y: float(cy - icon / 2.),
                    width: float(icon),
                    height: float(icon),
                },
                origin: Point::default(),
                rotation: 0.0,
                tint: part_color(lat, t),
            },
        )?;
        x += icon + gap;
        x += draw_text(draw, &speed, x, cy, scale, 1., text_color)? + cap * 0.15;
        // Share the baseline with the speed digits.
        let unit_cy = cy + (cap - cap * 0.7) / 2.;
        draw_text(draw, unit, x, unit_cy, small, 1., text_color)?;

        // Right: weekday + day of month.
        let weekday = WEEKDAYS
            .get(usize::try_from(local.weekday().num_days_from_monday()).unwrap_or(0))
            .copied()
            .unwrap_or("MON");
        let day = local.day().to_string();
        let space = cap * 0.4;
        let total =
            text_width(draw, weekday, scale, 1.) + space + text_width(draw, &day, scale, 1.);
        let mut x = cx + RIGHT_COMPLICATION_X * w - total / 2.;
        x += draw_text(
            draw,
            weekday,
            x,
            cy,
            scale,
            1.,
            part_color(Part::Weekday, t),
        )? + space;
        draw_text(draw, &day, x, cy, scale, 1., text_color)?;
        Ok(())
    }
}

fn point(x: f64, y: f64) -> Point {
    Point {
        x: float(x),
        y: float(y),
    }
}

/// `_scale_for_cap`: atlas pixels to screen pixels so a "0" is `cap_px` tall.
pub(crate) fn scale_for_cap(cap_px: f64) -> f64 {
    cap_px / ZERO_HEIGHT.max(1.)
}

/// `_text_width`: the glyph advances at `scale`, widened by `stretch`.
fn text_width(draw: &dyn Draw, text: &str, scale: f64, stretch: f64) -> f64 {
    f64::from(draw.measure(FONT, text, float(ATLAS_SIZE * scale), 0.0).x) * stretch
}

/// `_draw_text`: text whose digit cap box is centred on `center_y`, starting
/// at `x`; returns the advance. The source places atlas glyphs directly
/// (no global font scale); a stretched run widens every glyph and advance
/// about `x`, which here uses the renderer's transform.
pub(crate) fn draw_text(
    draw: &mut dyn Draw,
    text: &str,
    x: f64,
    center_y: f64,
    scale: f64,
    stretch: f64,
    color: u32,
) -> Result<f64, Error> {
    let top = center_y - (ZERO_TOP + ZERO_HEIGHT / 2.) * scale;
    let size = float(ATLAS_SIZE * scale);
    let stretched = (stretch - 1.).abs() > f64::EPSILON;
    let transformed = stretched
        && match draw.native_renderer() {
            Some(renderer) => {
                renderer.push_matrix();
                renderer.translate([float(x), 0., 0.]);
                renderer.scale([float(stretch), 1., 1.]);
                true
            }
            None => false,
        };
    let result = draw.text(TextDraw {
        font: FONT,
        text,
        position: point(if transformed { 0. } else { x }, top),
        size,
        spacing: 0.0,
        color,
    });
    if transformed {
        if let Some(renderer) = draw.native_renderer() {
            renderer.pop_matrix();
        }
    }
    result?;
    Ok(text_width(draw, text, scale, stretch))
}

/// `_draw_numeral`: a numeral `cap_px` tall and `NUMERAL_ASPECT` wide per
/// digit, centred on (cx, cy).
fn draw_numeral(
    draw: &mut dyn Draw,
    text: &str,
    cx: f64,
    cy: f64,
    cap_px: f64,
    color: u32,
) -> Result<(), Error> {
    let scale = scale_for_cap(cap_px);
    let stretch = numeral_stretch(cap_px);
    let width = text_width(draw, text, scale, stretch);
    draw_text(draw, text, cx - width / 2., cy, scale, stretch, color)?;
    Ok(())
}

/// The numeral's horizontal stretch: `NUMERAL_ASPECT * cap / zero width`.
pub(crate) fn numeral_stretch(cap_px: f64) -> f64 {
    NUMERAL_ASPECT * cap_px / (ZERO_WIDTH * scale_for_cap(cap_px)).max(1.)
}

/// `_draw_hand`: a thin stem from the hub, then the wide hand with round ends.
fn draw_hand(
    draw: &mut dyn Draw,
    cx: f64,
    cy: f64,
    angle: f64,
    length: f64,
    h: f64,
    color: u32,
) -> Result<(), Error> {
    let a = angle.to_radians();
    let (ux, uy) = (a.sin(), -a.cos());
    let stem_end = point(cx + ux * STEM_LEN * h, cy + uy * STEM_LEN * h);
    let tip = point(cx + ux * length * h, cy + uy * length * h);
    draw.line(point(cx, cy), stem_end, float(STEM_W * h), color)?;
    draw.line(stem_end, tip, float(HAND_W * h), color)?;
    draw.circle(stem_end, float(HAND_W * h / 2.), color)?;
    draw.circle(tip, float(HAND_W * h / 2.), color)?;
    Ok(())
}
