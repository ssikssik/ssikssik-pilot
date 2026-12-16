//! The signal countdown of `hud_renderer.py` (`_get_traffic_light_info`,
//! `_draw_traffic_light_info`).
use super::*;
use crate::onroad::model_renderer::math;
use crate::{
    onroad::hud::style::{self, Anchor, Text},
    paint::color,
    params::Read,
};
use openpilot_ui_framework::{geometry::Point, text::Font, text_layout};
impl Hud {
    pub(super) fn traffic_info(&self) -> Result<Option<TrafficInfo>, crate::Error> {
        if crate::signal_status::Status::from_messages(&self.context.messages.borrow().state)?
            .paused
        {
            return Ok(Some(("paused".into(), "0".into())));
        }
        let Some(raw) = self.context.memory.bytes("TrafficLight")? else {
            return Ok(None);
        };
        use openpilot_logmessaged::{JsonValue, JsonView};
        let Some(value) = std::str::from_utf8(&raw)
            .ok()
            .and_then(|raw| JsonValue::parse(raw).ok())
        else {
            return Ok(None);
        };
        let Some(lamp) = value.get("lamp").and_then(|value| value.to_utf8()) else {
            return Ok(None);
        };
        let lamp = openpilot_ui_framework::text::trim(&lamp);
        if !matches!(lamp, "red" | "green" | "left" | "right" | "uturn") {
            return Ok(None);
        }
        let remain = value
            .get("remain")
            .map_or(Some("0".into()), |value| match value.view() {
                JsonView::Text(_) => crate::params::typed::integer_text(&value.to_utf8()?),
                JsonView::Bool(value) => Some(i32::from(value).to_string()),
                JsonView::Integer(value) => Some(value.to_owned()),
                JsonView::Float(value) if value.is_finite() => {
                    Some(format!("{:.0}", value.trunc()))
                }
                JsonView::Null | JsonView::Float(_) | JsonView::Array(_) | JsonView::Object(_) => {
                    None
                }
            });
        let Some(remain) = remain.filter(|value| value != "0" && !value.starts_with('-')) else {
            return Ok(None);
        };
        let timestamp = value
            .get("ts")
            .map_or(Some(0.0), |value| match value.view() {
                JsonView::Text(_) => openpilot_hardware_info::parse_float(&value.to_utf8()?).ok(),
                JsonView::Bool(value) => Some(f64::from(value)),
                JsonView::Integer(value) => {
                    value.parse::<f64>().ok().filter(|value| value.is_finite())
                }
                JsonView::Float(value) => Some(value),
                JsonView::Null | JsonView::Array(_) | JsonView::Object(_) => None,
            });
        let Some(timestamp) = timestamp else {
            return Ok(None);
        };
        if timestamp > 0.0 && (self.context.now_monotonic)() - timestamp > 2.5 {
            return Ok(None);
        }
        Ok(Some((lamp.into(), remain.to_string())))
    }
    pub(super) fn traffic(&self, draw: &mut dyn Draw, position: [f64; 2]) -> Result<bool, Error> {
        let Some((lamp, remain)) = &self.traffic else {
            return Ok(false);
        };
        let [x, y] = position;
        if lamp == "paused" {
            crate::signal_status::draw_pause(draw, x + 24., y, 24.)?;
            return Ok(true);
        }
        let center = Point {
            x: math::float(x + 24.0),
            y: math::float(y),
        };
        match lamp.as_str() {
            "red" | "green" => {
                draw.circle(
                    center,
                    24.0,
                    if lamp == "red" {
                        color(255, 70, 70, 245)
                    } else {
                        color(0, 220, 80, 245)
                    },
                )?;
                draw.circle_lines(
                    (math::integer(x + 24.0)?, math::integer(y)?),
                    24.0,
                    color(255, 255, 255, 220),
                )?;
            }
            "left" | "right" | "uturn" => {
                let (text, tint) = match lamp.as_str() {
                    "left" => ("<-", color(0, 255, 100, 240)),
                    "right" => ("->", color(0, 255, 100, 240)),
                    _ => ("U", color(255, 220, 80, 240)),
                };
                style::text(
                    draw,
                    Text {
                        value: text,
                        position: [x + 24.0, y],
                        size: 48.0,
                        font: Font::Display,
                        color: tint,
                        anchor: Anchor::Center,
                        border: 1.0,
                        shadow: 8.0,
                        y_offset: 0.0,
                    },
                )?;
            }
            _ => return Ok(false),
        }
        let size = text_layout::measure(draw, Font::SemiBold, remain, 28.0, 0.0);
        style::text(
            draw,
            Text {
                value: remain,
                position: [x + 24.0 + 24.0 + 5.0, (y - f64::from(size.y) / 2.0).trunc()],
                size: 28.0,
                font: Font::Display,
                color: color(255, 255, 255, 235),
                anchor: Anchor::LeftTop,
                border: 1.0,
                shadow: 8.0,
                y_offset: 0.0,
            },
        )?;
        Ok(true)
    }
}
