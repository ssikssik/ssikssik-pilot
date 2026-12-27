use super::style::{self, Anchor, Text};
use crate::{context::Context, onroad::model_renderer::math, paint::color, state::messages};
use openpilot_ui_framework::{draw::Draw, geometry::Rect, text::Font, text_layout, Error};
use std::borrow::Cow;

pub const WHITE: u32 = color(255, 255, 255, 255);
pub const GREEN: u32 = color(0, 255, 0, 230);

pub fn torque(context: &Context) -> Result<f64, crate::Error> {
    let messages = context.messages.borrow();
    let controls = messages::controls_state(&messages.state)?;
    if matches!(
        controls.get_lateral_control_state().which()?,
        openpilot_cereal::log_capnp::controls_state::lateral_control_state::Which::AngleState(_)
    ) {
        let speed = f64::from(messages::car_state(&messages.state)?.get_v_ego());
        let actual = f64::from(controls.get_curvature()) * speed.powi(2);
        let desired = f64::from(controls.get_desired_curvature()) * speed.powi(2);
        let difference = desired - actual;
        let compensation = f64::from(messages::live_parameters(&messages.state)?.get_roll())
            * 9.81
            * math::interp(speed, &[5.0, 15.0], &[0.0, 1.0])?;
        let maximum = context
            .ui
            .borrow()
            .slow
            .car
            .map_or(3.0, |car| car.max_lateral_accel);
        Ok(
            if messages::car_control(&messages.state)?.get_lat_active() {
                math::clip((actual - compensation + difference) / maximum, -1.0, 1.0)
            } else {
                0.0
            },
        )
    } else {
        Ok(-f64::from(
            messages::car_output(&messages.state)?
                .get_actuators_output()?
                .get_torque(),
        ))
    }
}

pub fn gear(context: &Context) -> Result<String, crate::Error> {
    use openpilot_cereal::car_capnp::car_state::GearShifter;
    let messages = context.messages.borrow();
    let car = messages::car_state(&messages.state)?;
    Ok(match car.get_gear_shifter() {
        Ok(GearShifter::Drive) => {
            if car.get_gear_step() > 0 {
                car.get_gear_step().to_string()
            } else {
                "D".into()
            }
        }
        Ok(GearShifter::Park) => "P".into(),
        Ok(GearShifter::Reverse) => "R".into(),
        Ok(GearShifter::Neutral) => "N".into(),
        Ok(GearShifter::Sport) => "S".into(),
        Ok(GearShifter::Low) => "L".into(),
        Ok(GearShifter::Brake) => "B".into(),
        Ok(GearShifter::Eco) => "E".into(),
        Ok(GearShifter::Unknown) => "U".into(),
        Ok(GearShifter::Manumatic) | Err(_) => "M".into(),
    })
}

pub(crate) fn section_uses_control(section: u8) -> bool {
    matches!(section, 1 | 3..=5)
}

pub(crate) fn section_label(section: u8, active: bool, cruise: bool) -> Option<(&'static str, [u8; 3])> {
    match section {
        2 => None, // explicitly disabled, even with conventional cruise engaged
        1 | 3..=5 if active => Some(("Carrot", [0, 255, 0])),
        1 | 3..=6 => Some(("Carrot", [180, 180, 180])),
        0 if cruise => Some(("Carrot", [0, 255, 0])),
        _ => None,
    }
}

#[test]
fn section_label_needs_actual_actuator_use() {
    let standby = Some(("Carrot", [180, 180, 180]));
    let active = Some(("Carrot", [0, 255, 0]));
    for section in [1, 3, 4, 5] {
        assert_eq!(section_label(section, false, true), standby);
        assert_eq!(section_label(section, true, true), active);
    }
    assert_eq!(section_label(6, true, true), standby);
    assert_eq!(section_label(0, false, true), active);
    assert_eq!(section_label(0, true, false), None);
    assert_eq!(section_label(2, true, true), None);
    assert_eq!(section_label(7, true, true), None);
}

pub(super) fn cruise_label(sm: &openpilot_messaging::state::State) -> Result<Option<(&'static str, [u8; 3])>, Error> {
    let fresh = |name: &str| sm.topic(name).is_ok_and(|t| t.alive && t.valid);
    if !fresh("carState") {
        return Ok(None);
    }
    let car = messages::car_state(sm)?;
    if car.get_brake_hold_active() || car.get_soft_hold_active() != 0 {
        return Ok(None);
    }
    let section = car.get_parallax_auto_state();
    let applied = section_uses_control(section)
        && fresh("carControl")
        && messages::car_control(sm)?.get_actuators().map_err(crate::Error::from)?.get_parallax_active();
    Ok(section_label(section, applied, car.get_carrot_cruise() > 0))
}

pub fn driving_mode(context: &Context) -> Result<(String, u32), crate::Error> {
    let messages = context.messages.borrow();
    let (text, tint) = match messages::longitudinal_plan(&messages.state)?.get_my_driving_mode() {
        1 => ("eco", color(0, 255, 0, 200)),
        2 => ("safe", color(255, 165, 0, 200)),
        3 => ("norm", color(255, 255, 255, 200)),
        4 => ("high", color(255, 0, 0, 200)),
        _ => ("", color(255, 255, 255, 200)),
    };
    Ok((context.tr(text), tint))
}

/// Shared 50/65/80/90 °C green -> yellow -> orange -> red gradient used by both
/// comma and Jetlink temperature badges.
pub fn temperature_rgb(temperature: f64) -> [u8; 3] {
    let t = temperature.clamp(50.0, 90.0);
    let red = (255.0 * ((t - 50.0) / 15.0).min(1.0)).round_ties_even() as u8;
    let green = if t <= 80.0 {
        (255.0 - 6.0 * (t - 65.0).max(0.0)).round_ties_even() as u8
    } else {
        (165.0 * (90.0 - t) / 10.0).round_ties_even() as u8
    };
    [red, green, 0]
}

/// Port of `openpilot/selfdrive/ui/device_temperature.py:comma_temperature_badge`
/// returning `(label, [r, g, b])` for OverlayState caching and HUD drawing.
pub fn comma_temperature_rgb(
    sm: &openpilot_messaging::state::State,
    now: f64,
) -> Option<(String, [u8; 3])> {
    let topic = sm.topic("deviceState").ok()?;
    if !topic.alive || !topic.valid || !(0.0..=5.0).contains(&(now - topic.receive_time)) {
        return None;
    }
    let state = messages::device_state(sm).ok()?;
    let cpu = state.get_cpu_temp_c().ok()?;
    let gpu = state.get_gpu_temp_c().ok()?;
    let temperature = cpu
        .iter()
        .chain(gpu.iter())
        .map(f64::from)
        .filter(|t| t.is_finite() && *t > 0.0 && *t <= 150.0)
        .fold(None, |acc: Option<f64>, v| Some(acc.map_or(v, |a| a.max(v))))?;
    Some((format!("C {temperature:.1}°C"), temperature_rgb(temperature)))
}

/// Port of `openpilot/selfdrive/ui/device_temperature.py:comma_temperature_badge`.
pub fn comma_temperature_badge(
    sm: &openpilot_messaging::state::State,
    now: f64,
) -> Option<(String, u32)> {
    let (label, [r, g, b]) = comma_temperature_rgb(sm, now)?;
    Some((label, color(r, g, b, 230)))
}

/// Port of `openpilot/common/jetlink_status.py:temperature_badge`.
pub fn jetlink_temperature_badge(
    health: Option<&openpilot_jetlink::status::Diagnostics>,
) -> Option<(String, [u8; 3])> {
    let health = health?;
    if !health.fresh || health.label != "jetSON" {
        return None;
    }
    let temperature = health.temp_c.as_ref()?.as_f64()?;
    if !temperature.is_finite() || !(-20.0..=150.0).contains(&temperature) {
        return None;
    }
    Some((format!("J {temperature:.1}°C"), temperature_rgb(temperature)))
}

/// Localize JetLink HUD badge text for the big UI, matching
/// `openpilot/jetlink_adapter.py:badge()` (`jetSON`, `jetSON 연결 오류`,
/// `jetSON 준비됨`, `jetSON 연결 중`, `jetSON 재연결 중`).
pub fn localize_big_jetlink_badge<'a>(text: &'a str, style: &str) -> Cow<'a, str> {
    if !text.is_ascii() {
        return Cow::Borrowed(text);
    }
    if let Some(prefix) = text.strip_suffix(" ERROR") {
        return Cow::Owned(format!("{prefix} 연결 오류"));
    }
    if let Some(prefix) = text.strip_suffix(" READY") {
        return Cow::Owned(format!("{prefix} 준비됨"));
    }
    if let Some(prefix) = text.strip_suffix(" WAIT") {
        return Cow::Owned(format!("{prefix} 연결 중"));
    }
    if let Some(prefix) = text.strip_suffix(" RETRY") {
        return Cow::Owned(format!("{prefix} 재연결 중"));
    }
    if let Some(prefix) = text.strip_suffix(" HOT") {
        return Cow::Owned(format!("{prefix} 과열"));
    }
    if let Some(prefix) = text.strip_suffix(" DATA?") {
        return Cow::Owned(format!("{prefix} 연결 중"));
    }
    match style {
        // C4 can also use the big UI. Its connected label includes the model name.
        "active" | "running" if text == "jetSON" || text.starts_with("jetSON ") => {
            Cow::Borrowed(text)
        }
        "active" | "running" => Cow::Owned(format!("{text} 사용 중")),
        "error" | "unavailable" => Cow::Owned(format!("{text} 연결 오류")),
        "ready" => Cow::Owned(format!("{text} 준비됨")),
        "loading" | "joining" => Cow::Owned(format!("{text} 연결 중")),
        "retrying" => Cow::Owned(format!("{text} 재연결 중")),
        _ => Cow::Borrowed(text),
    }
}

fn draw_big_temperature_row(
    draw: &mut dyn Draw,
    temperatures: &[(String, u32)],
    mut right: f64,
    top: f64,
) -> Result<(), Error> {
    for (text, tint) in temperatures {
        let badge = draw_big_temperature_badge(draw, text, *tint, right, top)?;
        right = f64::from(badge.x) - 8.0;
    }
    Ok(())
}

fn draw_big_temperature_badge(
    draw: &mut dyn Draw,
    text: &str,
    tint: u32,
    right: f64,
    top: f64,
) -> Result<Rect, Error> {
    let scale = 0.85;
    let font = if text.is_ascii() || text.ends_with("°C") {
        Font::SemiBold
    } else {
        Font::Display
    };
    let font_size = (if text.is_ascii() || text.ends_with("°C") {
        38.0
    } else {
        30.0
    }) * scale;
    let (pad_x, pad_y) = (18.0 * scale, 8.0 * scale);
    let size = text_layout::measure(draw, font, text, font_size, 0.0);
    let width = f64::from(size.x) + pad_x * 2.0;
    let badge = Rect {
        x: math::float(right - width),
        y: math::float(top),
        width: math::float(width),
        height: math::float(f64::from(size.y) + pad_y * 2.0),
    };
    draw.rounded_segments(badge, 0.35, 8, color(0, 0, 0, 150), false)?;
    draw.rounded_outline(
        badge,
        openpilot_ui_framework::draw::RoundedOutline {
            roundness: 0.35,
            segments: 8,
            thickness: math::float(3.0 * scale),
            color: tint,
        },
    )?;
    crate::paint::text(
        draw,
        openpilot_ui_framework::geometry::Point {
            x: math::float(f64::from(badge.x) + pad_x),
            y: math::float(f64::from(badge.y) + pad_y),
        },
        crate::paint::Text {
            value: text,
            font,
            size: font_size,
            spacing: 0.0,
            color: tint,
        },
    )?;
    Ok(badge)
}

pub fn styled(
    draw: &mut dyn Draw,
    text: &str,
    position: [f64; 2],
    size: f64,
    tint: u32,
    anchor: Anchor,
) -> Result<(), Error> {
    style::text(
        draw,
        Text {
            value: text,
            position,
            size,
            font: Font::Display,
            color: tint,
            anchor,
            border: 1.0,
            shadow: 3.0,
            y_offset: 0.0,
        },
    )
}

/// Resolve runtime badge color matching `origin/main`:
/// - On C3 (`big`), `openpilot/selfdrive/ui/onroad/hud_renderer.py:_draw_runtime_badge`
///   uses orange only for eGPU compile states; Jetlink retrying/error badges draw red
///   (`COLORS.RED_210`), matching `jetlink_status.py:216` (`"<label> RETRY", "error"`)
///   and `jetlink_adapter.py:228`.
/// - On compact (`!big`), retrying draws orange matching
///   `openpilot/selfdrive/ui/onroad/jetlink_badge.py:JETLINK_COLORS["retrying"]`.
pub(crate) fn runtime_badge_tint(text: &str, style: &str, big: bool) -> u32 {
    match style {
        "active" | "running" => color(0, 255, 0, if big { 210 } else { 230 }),
        "loading" | "joining" => color(255, 255, 0, if big { 210 } else { 230 }),
        "retrying" if big => color(255, 0, 0, 210),
        "retrying" => color(255, 165, 0, 230),
        "error" if !big && (text.ends_with("RETRY") || text.contains("재연결")) => {
            color(255, 165, 0, 230)
        }
        "error" | "unavailable" => color(255, 0, 0, if big { 210 } else { 230 }),
        "compile_pending" | "not_compiled" => color(255, 165, 0, 230),
        _ => color(255, 255, 255, 210),
    }
}

/// The driving model's badge; where it was drawn, for what sits beside it.
pub(crate) fn badge(
    context: &Context,
    jetson: &mut super::jetson::JetsonHud,
    draw: &mut dyn Draw,
    rect: Rect,
) -> Result<Option<Rect>, Error> {
    let ui = context.ui.borrow();
    let status = &ui.slow;
    let mici = context.device_type == "mici";
    let jetlink = if mici {
        jetson.refresh(context);
        jetson
            .badge
            .as_ref()
            .map(|b| (b.text.as_str(), b.style.as_str()))
    } else {
        status
            .jetlink_badge
            .as_ref()
            .map(|b| (b.text.as_str(), b.style.as_str()))
    };
    let mut big_temperatures: Vec<(String, u32)> = Vec::with_capacity(2);
    if context.big {
        if let Some((temp_text, [r, g, b])) = &status.jetlink_temperature_badge {
            big_temperatures.push((temp_text.clone(), color(*r, *g, *b, 230)));
        }
        let sm = context.messages.borrow();
        if let Some(comma_temp) = comma_temperature_badge(&sm.state, (context.now_monotonic)()) {
            big_temperatures.push(comma_temp);
        }
    }
    let big_right = f64::from(rect.x) + f64::from(rect.width) - (30.0 + 192.0) - 24.0;
    let big_top = f64::from(rect.y) + 24.0;
    if !(jetlink.is_some()
        || status.recovery_badge.is_some()
        || status.delivery_badge.is_some()
        || status.usbgpu_present
        || status.usbgpu_active
        || status.usbgpu_loading
        || status.usbgpu_startup_failed
        || status.internal_model_badge.is_some())
    {
        draw_big_temperature_row(draw, &big_temperatures, big_right, big_top)?;
        return Ok(None);
    }
    let mut style = if status.usbgpu_startup_failed {
        "error"
    } else if status.usbgpu_loading {
        "loading"
    } else if status.usbgpu_compile_pending {
        "compile_pending"
    } else if status.usbgpu_active {
        "active"
    } else if !status.usbgpu_compiled {
        "not_compiled"
    } else {
        "ready"
    };
    let mut text: Cow<'_, str> = Cow::Borrowed(if style == "compile_pending" {
        "eGPU REBOOT"
    } else if style == "error" {
        "eGPU ERROR"
    } else {
        "eGPU"
    });
    let mut scale = 1.0;
    // The internal model's badge has the lowest priority: any eGPU state,
    // delivery or Jetlink badge replaces it.
    if !(status.usbgpu_present
        || status.usbgpu_active
        || status.usbgpu_loading
        || status.usbgpu_startup_failed)
    {
        if let Some(badge) = &status.internal_model_badge {
            text = Cow::Borrowed(&badge.text);
            style = &badge.style;
        }
    }
    if !(status.usbgpu_active || status.usbgpu_loading || status.usbgpu_startup_failed) {
        if let Some(badge) = &status.delivery_badge {
            text = Cow::Borrowed(&badge.text);
            style = &badge.style;
        }
    }
    if !status.usbgpu_active {
        if let Some((label, tone)) = jetlink {
            text = if context.big {
                scale = 0.85;
                localize_big_jetlink_badge(label, tone)
            } else {
                Cow::Borrowed(label)
            };
            style = tone;
        }
        if let Some(badge) = &status.recovery_badge {
            text = Cow::Borrowed(&badge.text);
            style = &badge.style;
            scale = 1.0;
        }
    }
    if mici && !status.usbgpu_active && status.recovery_badge.is_none() {
        if let Some((value, tint)) = &jetson.timing {
            return jetson
                .paint_connected(draw, rect, context.big, &text, value, *tint)
                .map(Some);
        }
    }
    let big = context.big;
    let tint = runtime_badge_tint(text.as_ref(), style, big);
    let text_ref = text.as_ref();
    let numeric_or_ascii = text_ref.is_ascii() || text_ref.ends_with("°C");
    let font = if numeric_or_ascii {
        Font::SemiBold
    } else {
        Font::Display
    };
    let font_size = if big {
        (if numeric_or_ascii { 38.0 } else { 30.0 }) * scale
    } else {
        22.0
    };
    let (pad_x, pad_y) = if big {
        (18.0 * scale, 8.0 * scale)
    } else {
        (10.0, 5.0)
    };
    let size = text_layout::measure(draw, font, text_ref, font_size, 0.0);
    let width = f64::from(size.x) + pad_x * 2.0;
    let badge = Rect {
        x: math::float(
            f64::from(rect.x) + f64::from(rect.width)
                - if big { 30.0 + 192.0 } else { 0.0 }
                - width
                - 24.0,
        ),
        y: math::float(f64::from(rect.y) + if big { 24.0 } else { 12.0 }),
        width: math::float(width),
        height: math::float(f64::from(size.y) + pad_y * 2.0),
    };
    draw.rounded_segments(badge, 0.35, 8, color(0, 0, 0, 150), false)?;
    draw.rounded_outline(
        badge,
        openpilot_ui_framework::draw::RoundedOutline {
            roundness: 0.35,
            segments: 8,
            thickness: if big { math::float(3.0 * scale) } else { 2.0 },
            color: tint,
        },
    )?;
    crate::paint::text(
        draw,
        openpilot_ui_framework::geometry::Point {
            x: math::float(f64::from(badge.x) + pad_x),
            y: math::float(f64::from(badge.y) + pad_y),
        },
        crate::paint::Text {
            value: text_ref,
            font,
            size: font_size,
            spacing: 0.0,
            color: tint,
        },
    )?;
    draw_big_temperature_row(
        draw,
        &big_temperatures,
        big_right,
        f64::from(badge.y) + f64::from(badge.height) + 8.0,
    )?;
    Ok(Some(badge))
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::State;

    #[test]
    fn comma_temperature_badge_matches_python_gradient_and_freshness() {
        let mut sm = State::new(&["deviceState"], Default::default()).unwrap();
        let make = |cpu: &[f32], gpu: &[f32], valid: bool| {
            let mut msg = capnp::message::Builder::new_default();
            let mut ev = msg.init_root::<event::Builder<'_>>();
            ev.set_valid(valid);
            let mut ds = ev.init_device_state();
            let mut c = ds.reborrow().init_cpu_temp_c(cpu.len() as u32);
            for (i, v) in cpu.iter().enumerate() {
                c.set(i as u32, *v);
            }
            let mut g = ds.init_gpu_temp_c(gpu.len() as u32);
            for (i, v) in gpu.iter().enumerate() {
                g.set(i as u32, *v);
            }
            capnp::serialize::write_message_to_words(&msg)
        };

        sm.update(100.0, &[make(&[48.0, 65.0], &[62.0], true)])
            .unwrap();
        assert_eq!(
            comma_temperature_badge(&sm, 100.0),
            Some(("C 65.0°C".into(), color(255, 255, 0, 230)))
        );
        // Stale (> 5.0s) or negative age returns None.
        assert_eq!(comma_temperature_badge(&sm, 105.1), None);
        assert_eq!(comma_temperature_badge(&sm, 99.9), None);

        // Hot reading >= 90°C saturates to pure red.
        sm.update(101.0, &[make(&[95.0], &[f32::NAN], true)])
            .unwrap();
        assert_eq!(
            comma_temperature_badge(&sm, 101.0),
            Some(("C 95.0°C".into(), color(255, 0, 0, 230)))
        );

        // Invalid sample returns None.
        sm.update(102.0, &[make(&[60.0], &[], false)]).unwrap();
        assert_eq!(comma_temperature_badge(&sm, 102.0), None);
    }

    #[test]
    fn jetlink_temperature_badge_formats_and_filters_fresh_jetson_telemetry() {
        use openpilot_jetlink::status::Diagnostics;
        use serde_json::json;

        let mut diag = Diagnostics {
            label: "jetSON".into(),
            state: "ready".into(),
            severity: "ok".into(),
            reason: String::new(),
            addresses: Vec::new(),
            reports_ip: false,
            temp_c: Some(json!(60.0)),
            gpu_load_pct: None,
            gpu_clock_mhz: None,
            power_w: None,
            fan_rpm: None,
            active: true,
            fresh: true,
            sha256: None,
            noo_v8: false,
            preparation: serde_json::Value::Null,
        };
        assert_eq!(
            jetlink_temperature_badge(Some(&diag)),
            Some(("J 60.0°C".into(), [170, 255, 0]))
        );

        diag.fresh = false;
        assert_eq!(jetlink_temperature_badge(Some(&diag)), None);

        diag.fresh = true;
        diag.label = "MAC".into();
        assert_eq!(jetlink_temperature_badge(Some(&diag)), None);

        diag.label = "jetSON".into();
        diag.temp_c = None;
        assert_eq!(jetlink_temperature_badge(Some(&diag)), None);
    }

    #[test]
    fn big_jetlink_badge_keeps_connected_jetson_model_names() {
        for label in ["jetSON LS2 A0", "jetSON N16 T6w5 (v9)", "jetSON N16 Nav"] {
            for style in ["active", "running"] {
                assert_eq!(localize_big_jetlink_badge(label, style), label);
            }
        }
        assert_eq!(
            localize_big_jetlink_badge("jetSON LS2 A0", "error"),
            "jetSON LS2 A0 연결 오류"
        );
        assert_eq!(
            localize_big_jetlink_badge("MAC N16 Nav", "active"),
            "MAC N16 Nav 사용 중"
        );
    }

    #[test]
    fn big_jetlink_badge_localizes_status_labels_to_korean() {
        assert_eq!(localize_big_jetlink_badge("jetSON", "active"), "jetSON");
        assert_eq!(localize_big_jetlink_badge("jetSON", "running"), "jetSON");
        assert_eq!(localize_big_jetlink_badge("MAC", "active"), "MAC 사용 중");
        assert_eq!(
            localize_big_jetlink_badge("jetSON ERROR", "error"),
            "jetSON 연결 오류"
        );
        assert_eq!(
            localize_big_jetlink_badge("jetSON READY", "ready"),
            "jetSON 준비됨"
        );
        assert_eq!(
            localize_big_jetlink_badge("jetSON WAIT", "loading"),
            "jetSON 연결 중"
        );
        assert_eq!(
            localize_big_jetlink_badge("jetSON RETRY", "error"),
            "jetSON 재연결 중"
        );
        assert_eq!(
            localize_big_jetlink_badge("jetSON HOT", "loading"),
            "jetSON 과열"
        );
        assert_eq!(
            localize_big_jetlink_badge("jetSON 사용 중", "active"),
            "jetSON 사용 중"
        );
        assert_eq!(
            localize_big_jetlink_badge("Jetson 업데이트 확인 중", "loading"),
            "Jetson 업데이트 확인 중"
        );
    }

    #[test]
    fn runtime_badge_tint_matches_origin_main_c3_and_compact_colors() {
        // C3 (`big = true`): Jetlink retrying and error both draw RED_210; orange is reserved
        // for eGPU compile states (`hud_renderer.py:_draw_runtime_badge`).
        assert_eq!(
            runtime_badge_tint("jetSON 재연결 중", "error", true),
            color(255, 0, 0, 210)
        );
        assert_eq!(
            runtime_badge_tint("jetSON 재연결 중", "retrying", true),
            color(255, 0, 0, 210)
        );
        assert_eq!(
            runtime_badge_tint("jetSON 연결 오류", "error", true),
            color(255, 0, 0, 210)
        );
        assert_eq!(
            runtime_badge_tint("jetSON", "active", true),
            color(0, 255, 0, 210)
        );
        assert_eq!(
            runtime_badge_tint("jetSON 연결 중", "loading", true),
            color(255, 255, 0, 210)
        );
        assert_eq!(
            runtime_badge_tint("jetSON 준비됨", "ready", true),
            color(255, 255, 255, 210)
        );
        assert_eq!(
            runtime_badge_tint("eGPU REBOOT", "compile_pending", true),
            color(255, 165, 0, 230)
        );
        assert_eq!(
            runtime_badge_tint("eGPU", "not_compiled", true),
            color(255, 165, 0, 230)
        );

        // Compact (`big = false`): retrying draws orange matching `jetlink_badge.py`.
        assert_eq!(
            runtime_badge_tint("jetSON RETRY", "error", false),
            color(255, 165, 0, 230)
        );
        assert_eq!(
            runtime_badge_tint("jetSON", "retrying", false),
            color(255, 165, 0, 230)
        );
        assert_eq!(
            runtime_badge_tint("jetSON ERROR", "error", false),
            color(255, 0, 0, 230)
        );
    }

    #[test]
    fn big_temperature_row_places_jetlink_on_right_and_comma_to_its_left() {
        use openpilot_ui_framework::{
            draw::TextDraw,
            geometry::Point,
            text::Measure,
        };

        #[derive(Default)]
        struct Recorder {
            texts: Vec<(String, f32, f32)>,
        }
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
                self.texts
                    .push((text.text.into(), text.position.x, text.position.y));
                Ok(())
            }
            fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
                Ok(())
            }
            fn rounded_outline(
                &mut self,
                _: Rect,
                _: openpilot_ui_framework::draw::RoundedOutline,
            ) -> Result<(), Error> {
                Ok(())
            }
            fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
                Ok(())
            }
            fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
                Ok(())
            }
            fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
                Ok(())
            }
        }

        let mut draw = Recorder::default();
        let temps = vec![
            ("J 60.0°C".into(), color(170, 255, 0, 230)),
            ("C 65.0°C".into(), color(255, 255, 0, 230)),
        ];
        draw_big_temperature_row(&mut draw, &temps, 1914.0, 80.0).unwrap();
        assert_eq!(draw.texts.len(), 2);
        assert_eq!(draw.texts[0].0, "J 60.0°C");
        assert_eq!(draw.texts[1].0, "C 65.0°C");
        assert!(draw.texts[1].1 < draw.texts[0].1);
        assert_eq!(draw.texts[0].2, draw.texts[1].2);
    }
}
