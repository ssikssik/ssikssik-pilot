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
const TRAFFIC_LIGHT_READ_INTERVAL_S: f64 = 0.25;

#[derive(Default)]
pub(super) struct TrafficCache {
    next_read: f64,
    cached: Option<TrafficInfo>,
    cached_ts: f64,
}

impl TrafficCache {
    pub(super) fn read(
        &mut self,
        now: f64,
        memory: &impl Read,
    ) -> Result<Option<TrafficInfo>, crate::Error> {
        if now >= self.next_read {
            self.next_read = now + TRAFFIC_LIGHT_READ_INTERVAL_S;
            let (cached, cached_ts) = Self::parse(memory)?;
            self.cached = cached;
            self.cached_ts = cached_ts;
        }
        if self.cached_ts > 0.0 && now - self.cached_ts > 2.5 {
            return Ok(None);
        }
        Ok(self.cached.clone())
    }

    fn parse(memory: &impl Read) -> Result<(Option<TrafficInfo>, f64), crate::Error> {
        let Some(raw) = memory.bytes("TrafficLight")? else {
            return Ok((None, 0.0));
        };
        use openpilot_logmessaged::{JsonValue, JsonView};
        let Some(value) = std::str::from_utf8(&raw)
            .ok()
            .and_then(|raw| JsonValue::parse(raw).ok())
        else {
            return Ok((None, 0.0));
        };
        let Some(lamp) = value.get("lamp").and_then(|value| value.to_utf8()) else {
            return Ok((None, 0.0));
        };
        let lamp = openpilot_ui_framework::text::trim(&lamp);
        if !matches!(lamp, "red" | "green" | "left" | "right" | "uturn") {
            return Ok((None, 0.0));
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
            return Ok((None, 0.0));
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
            return Ok((None, 0.0));
        };
        Ok((Some((lamp.into(), remain.to_string())), timestamp))
    }
}

impl Hud {
    pub(super) fn traffic_info(&mut self) -> Result<Option<TrafficInfo>, crate::Error> {
        if crate::signal_status::Status::from_messages(&self.context.messages.borrow().state)?
            .paused
        {
            return Ok(None);
        }
        self.traffic_cache
            .read((self.context.now_monotonic)(), self.context.memory.as_ref())
    }
    pub(super) fn traffic(&self, draw: &mut dyn Draw, position: [f64; 2]) -> Result<bool, Error> {
        let Some((lamp, remain)) = &self.traffic else {
            return Ok(false);
        };
        let [x, y] = position;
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::{Cell, RefCell};

    struct CountingMemory {
        payload: RefCell<Option<Vec<u8>>>,
        reads: Cell<usize>,
    }
    impl Read for CountingMemory {
        fn bytes(&self, key: &str) -> Result<Option<Vec<u8>>, crate::Error> {
            assert_eq!(key, "TrafficLight");
            self.reads.set(self.reads.get() + 1);
            Ok(self.payload.borrow().clone())
        }
    }

    #[test]
    fn traffic_cache_throttles_reads_to_quarter_second_and_expires_stale_samples() {
        let mem = CountingMemory {
            payload: RefCell::new(Some(br#"{"lamp":"green","remain":9,"ts":10.0}"#.to_vec())),
            reads: Cell::new(0),
        };
        let mut cache = TrafficCache::default();

        // First read at t=10.0 hits memory.
        assert_eq!(
            cache.read(10.0, &mem).unwrap(),
            Some(("green".into(), "9".into()))
        );
        assert_eq!(mem.reads.get(), 1);

        // Updated payload within 0.25s does NOT re-read /dev/shm.
        *mem.payload.borrow_mut() = Some(br#"{"lamp":"red","remain":5,"ts":10.2}"#.to_vec());
        assert_eq!(
            cache.read(10.24, &mem).unwrap(),
            Some(("green".into(), "9".into()))
        );
        assert_eq!(mem.reads.get(), 1);

        // At t=10.25, throttle expires and refreshes from /dev/shm.
        assert_eq!(
            cache.read(10.25, &mem).unwrap(),
            Some(("red".into(), "5".into()))
        );
        assert_eq!(mem.reads.get(), 2);

        // Stale sample (> 2.5s after ts=10.2) returns None even when cached.
        assert_eq!(cache.read(12.8, &mem).unwrap(), None);
    }
}
