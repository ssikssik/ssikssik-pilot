//! C4 drive mode on the left and navigation, jetSON or eGPU, then NOO on the right.
use crate::{
    onroad::hud::presentation::external_connected,
    paint::{color, Image},
    state::{messages, SlowParams},
};
use openpilot_cereal::car_capnp::car_state::VehicleDriveMode;
use openpilot_messaging::state::State;
use openpilot_ui_framework::{
    assets::Texture,
    draw::{Draw, RoundedOutline},
    geometry::{Point, Rect},
    text::Font,
    text_layout::{self, float},
    Error,
};

pub(crate) const BADGE_WIDTH: u8 = 64;
const BADGE_HEIGHT: f64 = 26.;
// Keep the wordmarks and text independent of the box dimensions.
const BADGE_SCALE: f64 = 0.95;
const BADGE_OUTLINE_MARGIN: f64 = 2. * BADGE_SCALE;
// The outline extends outward. Measure the 4 px screen inset from its outer edge.
const BADGE_INSET: f64 = 4. + BADGE_OUTLINE_MARGIN;
// An 11 px outer radius clears the C4's rounded lower corner at this inset.
const BADGE_ROUNDNESS: f32 = 0.70;
pub(crate) const BADGE_GAP: f64 = 4. + 2. * BADGE_OUTLINE_MARGIN;
pub(crate) const VNAVI_COLOR: u32 = color(199, 125, 255, 230);
pub(crate) const NAVI_COLOR: u32 = color(244, 172, 54, 230);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Navigation {
    External,
    Vehicle,
}

/// `navigation_status_presentation` over `_navigation_status`'s inputs.
pub(crate) fn navigation(vehicle_available: bool, external_active: bool) -> Option<Navigation> {
    if external_active {
        Some(Navigation::External)
    } else if vehicle_available {
        Some(Navigation::Vehicle)
    } else {
        None
    }
}

/// `_navigation_status`: availability is independent of speed control.
/// `carrotMan.remote` counts only while carrotMan is alive and valid; the
/// stock navigation flag is read as published.
pub(crate) fn navigation_status(sm: &State) -> Result<Option<Navigation>, crate::Error> {
    let man_topic = sm.topic("carrotMan")?;
    let man = messages::carrot_man(sm)?;
    let navi_topic = sm.topic("carrotNavi")?;
    let connected =
        navi_topic.alive && navi_topic.valid && messages::carrot_navi(sm)?.get_connected();
    let remote = if man_topic.alive && man_topic.valid {
        String::from_utf8_lossy(man.get_remote()?.as_bytes()).into_owned()
    } else {
        String::new()
    };
    Ok(navigation(
        man.get_vehicle_navi_available(),
        external_connected(&remote, connected),
    ))
}

/// `JETLINK_COLORS` for the Rust Jetlink badge. The source keys the colour
/// on `hud_badge()`'s phase; the Rust status carries the equivalent style:
/// running (active), ready, joining (loading), retrying (a RETRY badge) and
/// unavailable (other errors). Any other style is not drawn, like an
/// unknown phase in the source.
pub(crate) fn jetlink_color(text: &str, style: &str) -> Option<u32> {
    Some(match style {
        "active" | "running" => color(0, 255, 0, 230),
        "ready" => color(255, 255, 255, 210),
        "loading" | "joining" => color(255, 255, 0, 230),
        "retrying" => color(255, 165, 0, 230),
        "error" if text.ends_with("RETRY") || text.contains("재연결") => color(255, 165, 0, 230),
        "error" | "unavailable" => color(255, 0, 0, 230),
        _ => return None,
    })
}

fn badge_bounds(right: f64, bottom: f64) -> Rect {
    let width = f64::from(BADGE_WIDTH);
    Rect {
        x: float(right - width),
        y: float(bottom - BADGE_HEIGHT),
        width: float(width),
        height: float(BADGE_HEIGHT),
    }
}

fn faded(tint: u32, opacity: f64) -> u32 {
    if opacity >= 1. {
        return tint;
    }
    let [r, g, b, a] = tint.to_le_bytes();
    color(r, g, b, alpha(f64::from(a) * opacity))
}

/// Python `round()` of a colour channel.
fn alpha(value: f64) -> u8 {
    num_traits::ToPrimitive::to_u8(&value.clamp(0., 255.).round_ties_even()).unwrap_or(0)
}

fn draw_box(draw: &mut dyn Draw, bounds: Rect, fill: u32, outline: u32) -> Result<Rect, Error> {
    draw.rounded_segments(bounds, BADGE_ROUNDNESS, 8, fill, false)?;
    draw.rounded_outline(
        bounds,
        RoundedOutline {
            roundness: BADGE_ROUNDNESS,
            segments: 8,
            thickness: float(BADGE_OUTLINE_MARGIN),
            color: outline,
        },
    )?;
    Ok(bounds)
}

fn drive_mode_style(mode: VehicleDriveMode) -> Option<(&'static str, f64, u32)> {
    use VehicleDriveMode::*;
    Some(match mode {
        Eco => ("ECO", 18., color(64, 229, 193, 255)),
        Normal => ("NORM", 15., color(255, 225, 0, 255)),
        Sport => ("SPORT", 14., color(255, 53, 53, 255)),
        Snow => ("SNOW", 15., color(255, 255, 255, 255)),
        Gt => ("GT", 20., color(182, 255, 0, 255)),
        MyDrive => ("MY", 20., color(186, 123, 255, 255)),
        Unknown => return None,
    })
}

fn drive_mode_bounds(rect: Rect) -> Rect {
    Rect {
        x: rect.x + 79.,
        y: rect.y + rect.height - 37.,
        width: 56.,
        height: 26.,
    }
}

pub(crate) fn draw_drive_mode(
    draw: &mut dyn Draw,
    rect: Rect,
    mode: VehicleDriveMode,
) -> Result<(), Error> {
    let Some((text, mut size, tint)) = drive_mode_style(mode) else {
        return Ok(());
    };
    let bounds = draw_box(draw, drive_mode_bounds(rect), color(4, 7, 11, 222), tint)?;
    let font = Font::SemiBold;
    let mut measured = text_layout::measure(draw, font, text, size, 0.);
    if measured.x > 52. {
        size *= 52. / f64::from(measured.x);
        measured = text_layout::measure(draw, font, text, size, 0.);
    }
    crate::paint::text(
        draw,
        Point {
            x: bounds.x + (bounds.width - measured.x) / 2.,
            y: bounds.y + (bounds.height - measured.y) / 2.,
        },
        crate::paint::Text {
            value: text,
            font,
            size,
            color: tint,
            spacing: 0.,
        },
    )
}

fn draw_wordmark(
    draw: &mut dyn Draw,
    wordmark: Texture,
    tint: u32,
    right: f64,
    bottom: f64,
    opacity: f64,
) -> Result<Rect, Error> {
    let tint = faded(tint, opacity);
    let bounds = draw_box(
        draw,
        badge_bounds(right, bottom),
        color(0, 0, 0, alpha(150. * opacity)),
        tint,
    )?;
    let scale = float(0.25 * BADGE_SCALE);
    let width = wordmark.width * scale;
    let height = wordmark.height * scale;
    crate::paint::image(
        draw,
        Image {
            texture: wordmark,
            rect: Rect {
                x: bounds.x + (bounds.width - width) / 2.,
                y: bounds.y + (bounds.height - height) / 2.,
                width,
                height,
            },
            origin: Point::default(),
            rotation: 0.,
            tint,
        },
    )?;
    Ok(bounds)
}

/// The height to reserve on the right rail above the lowest badge top.
pub(crate) fn reserved_height(rect: Rect, top: Option<f64>) -> f64 {
    top.map_or(0., |top| {
        (f64::from(rect.y) + f64::from(rect.height) - top + BADGE_OUTLINE_MARGIN).ceil()
    })
}

/// `usbgpu_badge_state`.
pub(crate) fn usbgpu_state(
    compiled: bool,
    loading: bool,
    active: bool,
    startup_failed: bool,
    compile_pending: bool,
) -> &'static str {
    if startup_failed {
        "error"
    } else if loading {
        "loading"
    } else if compile_pending {
        "compile_pending"
    } else if active {
        "active"
    } else if !compiled {
        "not_compiled"
    } else {
        "ready"
    }
}

/// `_draw_egpu_badge`'s text and state, or none when nothing is drawn.
/// With a Jetlink badge the corner wordmark replaces it unless the eGPU is
/// active or a recovery badge is shown.
pub(crate) fn egpu(slow: &SlowParams) -> Option<(&str, &str)> {
    let jetlink = slow.jetlink_badge.is_some();
    if jetlink && !slow.usbgpu_active && slow.recovery_badge.is_none() {
        return None;
    }
    // Stay visible while the shared USB hub re-enumerates.
    if !(jetlink
        || slow.delivery_badge.is_some()
        || slow.usbgpu_present
        || slow.usbgpu_active
        || slow.usbgpu_loading
        || slow.usbgpu_startup_failed)
    {
        return None;
    }
    let mut state = usbgpu_state(
        slow.usbgpu_compiled,
        slow.usbgpu_loading,
        slow.usbgpu_active,
        slow.usbgpu_startup_failed,
        slow.usbgpu_compile_pending,
    );
    let mut text = match state {
        "compile_pending" => "eGPU REBOOT",
        "error" => "eGPU ERROR",
        _ => "eGPU",
    };
    if let Some(badge) = &slow.delivery_badge {
        if !(slow.usbgpu_active || slow.usbgpu_loading || slow.usbgpu_startup_failed) {
            (text, state) = (badge.text.as_str(), badge.style.as_str());
        }
    }
    if let Some(badge) = &slow.recovery_badge {
        if !slow.usbgpu_active {
            (text, state) = (badge.text.as_str(), badge.style.as_str());
        }
    }
    Some((text, state))
}

fn egpu_colors(state: &str) -> (u32, u32, u32) {
    let tint = match state {
        "active" => color(0, 255, 0, 230),
        "loading" => color(255, 255, 0, 230),
        "error" => color(255, 0, 0, 230),
        "compile_pending" | "not_compiled" => color(255, 165, 0, 230),
        // "ready"; the source has no other states.
        _ => color(255, 255, 255, 210),
    };
    (color(0, 0, 0, 150), tint, tint)
}

fn draw_label(
    draw: &mut dyn Draw,
    text: &str,
    colors: (u32, u32, u32),
    right: f64,
    bottom: f64,
    opacity: f64,
) -> Result<Rect, Error> {
    let (fill, outline, tint) = colors;
    let badge = draw_box(
        draw,
        badge_bounds(right, bottom),
        faded(fill, opacity),
        faded(outline, opacity),
    )?;
    // A status such as "eGPU REBOOT" stays legible on two centered lines.
    let two_lines = text.contains(' ');
    let row_height = if two_lines {
        BADGE_HEIGHT / 2.
    } else {
        BADGE_HEIGHT
    };
    let limit = f64::from(BADGE_WIDTH) - 4.;
    for (index, line) in text.splitn(2, ' ').enumerate() {
        let font = if line.is_ascii() {
            Font::SemiBold
        } else {
            Font::Display
        };
        let mut size = (if two_lines { 13. } else { 22. }) * BADGE_SCALE;
        let mut measured = text_layout::measure(draw, font, line, size, 0.);
        if f64::from(measured.x) > limit {
            size *= limit / f64::from(measured.x);
            measured = text_layout::measure(draw, font, line, size, 0.);
        }
        crate::paint::text(
            draw,
            Point {
                x: badge.x + (badge.width - measured.x) / 2.,
                y: badge.y
                    + float(index as f64 * row_height + (row_height - f64::from(measured.y)) / 2.),
            },
            crate::paint::Text {
                value: line,
                font,
                size,
                color: faded(tint, opacity),
                spacing: 0.,
            },
        )?;
    }
    Ok(badge)
}

/// Every badge shares the same right edge. Only a visible badge advances the stack.
pub(crate) fn draw_stack(
    draw: &mut dyn Draw,
    rect: Rect,
    opacity: f64,
    navigation: Option<(Texture, u32)>,
    jetson: Texture,
    slow: &SlowParams,
    noo: Option<(u32, u32, u32)>,
) -> Result<f64, Error> {
    let right = f64::from(rect.x) + f64::from(rect.width) - BADGE_INSET;
    let mut bottom = f64::from(rect.y) + f64::from(rect.height) - BADGE_INSET;
    let mut top = None;
    if let Some((wordmark, tint)) = navigation {
        let bounds = draw_wordmark(draw, wordmark, tint, right, bottom, opacity)?;
        top = Some(f64::from(bounds.y));
        bottom = f64::from(bounds.y) - BADGE_GAP;
    }
    let model = if let Some((text, state)) = egpu(slow) {
        Some(draw_label(
            draw,
            text,
            egpu_colors(state),
            right,
            bottom,
            opacity,
        )?)
    } else if let Some(tint) = slow
        .jetlink_badge
        .as_ref()
        .and_then(|b| jetlink_color(&b.text, &b.style))
    {
        Some(draw_wordmark(draw, jetson, tint, right, bottom, opacity)?)
    } else {
        None
    };
    if let Some(bounds) = model {
        top = Some(f64::from(bounds.y));
        bottom = f64::from(bounds.y) - BADGE_GAP;
    }
    if let Some(colors) = noo {
        let bounds = draw_label(draw, "NOO", colors, right, bottom, opacity)?;
        top = Some(f64::from(bounds.y));
    }
    Ok(reserved_height(rect, top))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::Badge;

    fn badge(text: &str, style: &str) -> Option<Badge> {
        Some(Badge {
            text: text.into(),
            style: style.into(),
        })
    }

    #[test]
    fn external_navigation_wins_over_the_stock_navigation() {
        assert_eq!(navigation(true, true), Some(Navigation::External));
        assert_eq!(navigation(true, false), Some(Navigation::Vehicle));
        assert_eq!(navigation(false, true), Some(Navigation::External));
        assert_eq!(navigation(false, false), None);
    }

    #[test]
    fn drive_mode_matches_approved_position_and_colors() {
        use VehicleDriveMode::*;
        let bounds = drive_mode_bounds(Rect {
            x: 3.,
            y: 4.,
            width: 536.,
            height: 240.,
        });
        assert_eq!(
            (bounds.x, bounds.y, bounds.width, bounds.height),
            (82., 207., 56., 26.)
        );
        assert_eq!(drive_mode_style(Unknown), None);
        for (mode, label, rgb) in [
            (Eco, "ECO", 0x40E5C1),
            (Normal, "NORM", 0xFFE100),
            (Sport, "SPORT", 0xFF3535),
            (Snow, "SNOW", 0xFFFFFF),
            (Gt, "GT", 0xB6FF00),
            (MyDrive, "MY", 0xBA7BFF),
        ] {
            let (text, _, tint) = drive_mode_style(mode).unwrap();
            assert_eq!((text, tint.swap_bytes() >> 8), (label, rgb));
        }
    }

    #[test]
    fn badges_stack_from_the_bottom_right() {
        let view = Rect {
            x: 0.,
            y: 0.,
            width: 536.,
            height: 240.,
        };
        let right = f64::from(view.width) - BADGE_INSET;
        let mut bottom = f64::from(view.height) - BADGE_INSET;
        let bounds = badge_bounds(right, bottom);
        assert_eq!(
            (bounds.x, bounds.y, bounds.width, bounds.height),
            (466.1, 208.1, 64., 26.)
        );
        for expected in [34., 68., 102.] {
            let top = f64::from(badge_bounds(right, bottom).y);
            assert_eq!(reserved_height(view, Some(top)), expected);
            bottom = top - BADGE_GAP;
        }
        assert_eq!(BADGE_GAP - 2. * BADGE_OUTLINE_MARGIN, 4.);
        assert_eq!(reserved_height(view, None), 0.);
        assert_eq!(faded(NAVI_COLOR, 0.5), color(244, 172, 54, 115));
        assert_eq!(faded(NAVI_COLOR, 1.), NAVI_COLOR);
        assert_eq!(alpha(150. * 0.25), 38);
    }

    #[test]
    fn jetlink_wordmark_colors_follow_the_link_state() {
        assert_eq!(
            jetlink_color("jetSON", "active"),
            Some(color(0, 255, 0, 230))
        );
        assert_eq!(
            jetlink_color("jetSON READY", "ready"),
            Some(color(255, 255, 255, 210))
        );
        assert_eq!(
            jetlink_color("jetSON WAIT", "loading"),
            Some(color(255, 255, 0, 230))
        );
        assert_eq!(
            jetlink_color("jetSON RETRY", "error"),
            Some(color(255, 165, 0, 230))
        );
        assert_eq!(
            jetlink_color("jetSON ERROR", "error"),
            Some(color(255, 0, 0, 230))
        );
        // Also cover hud_badge() phase names directly.
        assert_eq!(
            jetlink_color("jetSON", "running"),
            Some(color(0, 255, 0, 230))
        );
        assert_eq!(
            jetlink_color("jetSON", "joining"),
            Some(color(255, 255, 0, 230))
        );
        assert_eq!(
            jetlink_color("jetSON", "retrying"),
            Some(color(255, 165, 0, 230))
        );
        assert_eq!(
            jetlink_color("jetSON", "unavailable"),
            Some(color(255, 0, 0, 230))
        );
        assert_eq!(jetlink_color("jetSON", "unknown"), None);
    }

    #[test]
    fn egpu_badge_follows_the_source_priorities() {
        let mut slow = SlowParams::default();
        assert_eq!(egpu(&slow), None);
        slow.usbgpu_present = true;
        assert_eq!(egpu(&slow), Some(("eGPU", "not_compiled")));
        slow.usbgpu_compiled = true;
        assert_eq!(egpu(&slow).unwrap().1, "ready");
        slow.usbgpu_compile_pending = true;
        assert_eq!(egpu(&slow), Some(("eGPU REBOOT", "compile_pending")));
        slow.usbgpu_startup_failed = true;
        assert_eq!(egpu(&slow), Some(("eGPU ERROR", "error")));
        // Delivery is hidden by runtime states, recovery only by an active eGPU.
        slow.delivery_badge = badge("eGPU 다운로드", "loading");
        assert_eq!(egpu(&slow).unwrap().0, "eGPU ERROR");
        slow.usbgpu_startup_failed = false;
        assert_eq!(egpu(&slow).unwrap().0, "eGPU 다운로드");
        slow.recovery_badge = badge("eGPU 복구", "error");
        assert_eq!(egpu(&slow).unwrap().0, "eGPU 복구");
        slow.usbgpu_active = true;
        assert_eq!(egpu(&slow), Some(("eGPU REBOOT", "compile_pending")));
        // Jetlink moves to the corner unless the eGPU is active or recovering.
        let mut slow = SlowParams {
            jetlink_badge: badge("jetSON", "active"),
            ..Default::default()
        };
        assert_eq!(egpu(&slow), None);
        slow.recovery_badge = badge("eGPU 복구", "error");
        assert_eq!(egpu(&slow).unwrap().0, "eGPU 복구");
        slow.recovery_badge = None;
        slow.usbgpu_active = true;
        slow.usbgpu_compiled = true;
        assert_eq!(egpu(&slow), Some(("eGPU", "active")));
    }
}
