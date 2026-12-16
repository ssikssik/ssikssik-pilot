//! The C4 status badges of `mici/onroad/hud_renderer.py`: the NAVI/vNAVI and
//! jetSON wordmarks from the bottom-right corner (`draw_corner_badges` with
//! `onroad/jetlink_badge.py`) and the top-right eGPU badge.
use crate::{
    onroad::hud::presentation::external_connected,
    paint::{color, Image},
    state::{messages, SlowParams},
};
use openpilot_messaging::state::State;
use openpilot_ui_framework::{
    assets::Texture,
    draw::{Draw, RoundedOutline},
    geometry::{Point, Rect},
    text::Font,
    text_layout::{self, float},
    Error,
};

pub(crate) const BADGE_SCALE: f64 = 0.90;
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
        "active" => color(0, 255, 0, 230),
        "ready" => color(255, 255, 255, 210),
        "loading" => color(255, 255, 0, 230),
        "error" if text.ends_with("RETRY") => color(255, 165, 0, 230),
        "error" => color(255, 0, 0, 230),
        _ => return None,
    })
}

/// `draw_jetlink_badge`'s bounds for a wordmark of `size`, anchored at its
/// bottom-right corner.
pub(crate) fn wordmark_bounds(size: (f64, f64), right: f64, bottom: f64) -> Rect {
    let wordmark_scale = 0.25 * BADGE_SCALE;
    let scale = 0.85 * BADGE_SCALE;
    let width = size.0 * wordmark_scale + 2. * 10. * scale;
    let height = size.1 * wordmark_scale + 2. * 5. * scale;
    Rect {
        x: float(right - width),
        y: float(bottom - height),
        width: float(width),
        height: float(height),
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

/// `draw_jetlink_badge`.
pub(crate) fn draw_wordmark(
    draw: &mut dyn Draw,
    wordmark: Texture,
    tint: u32,
    right: f64,
    bottom: f64,
    opacity: f64,
) -> Result<Rect, Error> {
    let wordmark_scale = 0.25 * BADGE_SCALE;
    let scale = 0.85 * BADGE_SCALE;
    let bounds = wordmark_bounds(
        (f64::from(wordmark.width), f64::from(wordmark.height)),
        right,
        bottom,
    );
    let tint = faded(tint, opacity);
    draw.rounded_segments(
        bounds,
        0.35,
        8,
        color(0, 0, 0, alpha(150. * opacity)),
        false,
    )?;
    draw.rounded_outline(
        bounds,
        RoundedOutline {
            roundness: 0.35,
            segments: 8,
            thickness: float(2. * scale),
            color: tint,
        },
    )?;
    crate::paint::image(
        draw,
        Image {
            texture: wordmark,
            rect: Rect {
                x: float(f64::from(bounds.x) + 10. * scale),
                y: float(f64::from(bounds.y) + 5. * scale),
                width: float(f64::from(wordmark.width) * wordmark_scale),
                height: float(f64::from(wordmark.height) * wordmark_scale),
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
        (f64::from(rect.y) + f64::from(rect.height) - top + 1.).ceil()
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
pub(crate) fn egpu(slow: &SlowParams) -> Option<(String, String)> {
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
    )
    .to_owned();
    let mut text = match state.as_str() {
        "compile_pending" => "eGPU REBOOT",
        "error" => "eGPU ERROR",
        _ => "eGPU",
    }
    .to_owned();
    if let Some(badge) = &slow.delivery_badge {
        if !(slow.usbgpu_active || slow.usbgpu_loading || slow.usbgpu_startup_failed) {
            (text, state) = (badge.text.clone(), badge.style.clone());
        }
    }
    if let Some(badge) = &slow.recovery_badge {
        if !slow.usbgpu_active {
            (text, state) = (badge.text.clone(), badge.style.clone());
        }
    }
    Some((text, state))
}

fn egpu_color(state: &str) -> u32 {
    match state {
        "active" => color(0, 255, 0, 230),
        "loading" => color(255, 255, 0, 230),
        "error" => color(255, 0, 0, 230),
        "compile_pending" | "not_compiled" => color(255, 165, 0, 230),
        // "ready"; the source has no other states.
        _ => color(255, 255, 255, 210),
    }
}

/// `_draw_egpu_badge`'s drawing; returns where it went.
pub(crate) fn draw_egpu(
    draw: &mut dyn Draw,
    rect: Rect,
    text: &str,
    state: &str,
) -> Result<Rect, Error> {
    let font = if text.is_ascii() {
        Font::SemiBold
    } else {
        Font::Display
    };
    let mut size = 22.;
    let mut measured = text_layout::measure(draw, font, text, size, 0.);
    if f64::from(measured.x) > 108. {
        size *= 108. / f64::from(measured.x);
        measured = text_layout::measure(draw, font, text, size, 0.);
    }
    let (pad_x, pad_y) = (10., 5.);
    let width = f64::from(measured.x) + pad_x * 2.;
    let badge = Rect {
        x: float(f64::from(rect.x) + f64::from(rect.width) - width - 24.),
        y: float(f64::from(rect.y) + 12.),
        width: float(width),
        height: float(f64::from(measured.y) + pad_y * 2.),
    };
    let tint = egpu_color(state);
    draw.rounded_segments(badge, 0.35, 8, color(0, 0, 0, 150), false)?;
    draw.rounded_outline(
        badge,
        RoundedOutline {
            roundness: 0.35,
            segments: 8,
            thickness: 2.,
            color: tint,
        },
    )?;
    crate::paint::text(
        draw,
        Point {
            x: float(f64::from(badge.x) + pad_x),
            y: float(f64::from(badge.y) + pad_y),
        },
        crate::paint::Text {
            value: text,
            font,
            size,
            color: tint,
            spacing: 0.,
        },
    )?;
    Ok(badge)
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
    fn wordmarks_stack_from_the_bottom_right() {
        // 246 x 87 canvases at 0.225, padding 7.65 x 3.825.
        let bounds = wordmark_bounds((246., 87.), 528., 232.);
        let width = 246. * 0.225 + 15.3;
        let height = 87. * 0.225 + 7.65;
        assert!((f64::from(bounds.width) - width).abs() < 1e-4);
        assert!((f64::from(bounds.height) - height).abs() < 1e-4);
        assert!((f64::from(bounds.x) - (528. - width)).abs() < 1e-4);
        assert!((f64::from(bounds.y) - (232. - height)).abs() < 1e-4);
        let view = Rect {
            x: 0.,
            y: 0.,
            width: 536.,
            height: 240.,
        };
        // One badge: ceil(240 - 204.775 + 1) = 37.
        assert_eq!(reserved_height(view, Some(240. - 8. - height)), 37.);
        // A second badge 4 px above the first.
        let second = 240. - 8. - height - 4. - height;
        assert_eq!(
            reserved_height(view, Some(second)),
            (240. - second + 1.).ceil()
        );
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
        assert_eq!(jetlink_color("jetSON", "unknown"), None);
    }

    #[test]
    fn egpu_badge_follows_the_source_priorities() {
        let mut slow = SlowParams::default();
        assert_eq!(egpu(&slow), None);
        slow.usbgpu_present = true;
        assert_eq!(egpu(&slow), Some(("eGPU".into(), "not_compiled".into())));
        slow.usbgpu_compiled = true;
        assert_eq!(egpu(&slow).unwrap().1, "ready");
        slow.usbgpu_compile_pending = true;
        assert_eq!(
            egpu(&slow),
            Some(("eGPU REBOOT".into(), "compile_pending".into()))
        );
        slow.usbgpu_startup_failed = true;
        assert_eq!(egpu(&slow), Some(("eGPU ERROR".into(), "error".into())));
        // Delivery is hidden by runtime states, recovery only by an active eGPU.
        slow.delivery_badge = badge("eGPU 다운로드", "loading");
        assert_eq!(egpu(&slow).unwrap().0, "eGPU ERROR");
        slow.usbgpu_startup_failed = false;
        assert_eq!(egpu(&slow).unwrap().0, "eGPU 다운로드");
        slow.recovery_badge = badge("eGPU 복구", "error");
        assert_eq!(egpu(&slow).unwrap().0, "eGPU 복구");
        slow.usbgpu_active = true;
        assert_eq!(
            egpu(&slow),
            Some(("eGPU REBOOT".into(), "compile_pending".into()))
        );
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
        assert_eq!(egpu(&slow), Some(("eGPU".into(), "active".into())));
    }
}
