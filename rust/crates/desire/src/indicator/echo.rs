//! Bounded recognition of our one-touch echo, never a general stalk mask.
//! Port of carrot's `desire_lib/indicator_feedback.py`.
use crate::types::Car;
use serde_json::Value;

#[derive(Clone, Debug, Default)]
pub struct TapEcho {
    ident: Option<String>,
    since: Option<f64>,
    finished: bool,
}

impl TapEcho {
    pub fn matches(
        &mut self,
        now: f64,
        car: &Car,
        direction: u8,
        request_time: f64,
        value: Option<&Value>,
    ) -> bool {
        value
            .and_then(|value| self.inner(now, car, direction, request_time, value))
            .unwrap_or(false)
    }

    fn inner(
        &mut self,
        now: f64,
        car: &Car,
        direction: u8,
        request_time: f64,
        value: &Value,
    ) -> Option<bool> {
        let tap = value.get("tap")?;
        let id = tap.get("id")?.as_str()?;
        let stamp = value.get("stamp")?.as_f64()?;
        let start = tap.get("start")?.as_f64()?;
        let request = tap.get("request")?.as_f64()?;
        if id.is_empty()
            || tap.get("direction")?.as_i64()? != i64::from(direction)
            || (request - request_time).abs() > 1e-6
            || ![now, stamp, start, request].iter().all(|v| v.is_finite())
            || !(0. ..0.15).contains(&(now - stamp))
            || !(0. ..0.6).contains(&(now - start))
        {
            return Some(false);
        }
        if self.ident.as_deref() != Some(id) {
            self.ident = Some(id.to_owned());
            self.since = None;
            self.finished = false;
        }
        if car.blinker_lever == 0 {
            return Some(false);
        }
        let counts = [
            i64::from(car.stalk_counts[0]),
            i64::from(car.stalk_counts[1]),
        ];
        let baseline: Vec<i64> = tap
            .get("counts")?
            .as_array()?
            .iter()
            .map(Value::as_i64)
            .collect::<Option<_>>()?;
        let ok = matches!(direction, 1 | 2) && baseline.len() == 2 && {
            let i = usize::from(direction - 1);
            let limit = if direction == 1 { 3 } else { 4 };
            !self.finished
                && car.blinker_lever == 1
                && baseline.iter().all(|x| (0..256).contains(x))
                && (1..=limit).contains(&(counts[i] - baseline[i]).rem_euclid(256))
                && counts[1 - i] == baseline[1 - i]
                && !(if direction == 1 {
                    car.right_blinker
                } else {
                    car.left_blinker
                })
        };
        if !ok {
            self.finished = true;
            return Some(false);
        }
        let since = *self.since.get_or_insert(now);
        Some((0. ..0.25).contains(&(now - since)))
    }
}

/// B1 lane output only. A driver override blocks re-acquisition for this request.
#[derive(Default)]
pub(crate) struct LaneEcho {
    request: u8,
    side: u8,
    started: f64,
    blocked: bool,
    dark: u8,
    tail: u8,
}

#[derive(Debug, PartialEq, Clone, Copy)]
pub(crate) struct Signal {
    pub driver: u8,
    pub changed: bool,
    pub enabled: bool,
    pub physical: u8,
    pub press: u8,
    pub lever: u8,
}

impl LaneEcho {
    pub fn update(&mut self, now: f64, direction: u8, lane: bool) {
        let request = if lane { direction } else { 0 };
        if !lane && direction != 0 {
            self.side = 0;
        }
        if request != self.request {
            self.request = request;
            self.blocked = false;
            if request != 0 {
                self.started = now;
                self.side = 0;
                self.tail = 0;
                self.dark = 0;
            }
        }
    }

    fn command(&self, now: f64, status: &Value) -> Option<f64> {
        let cmd = status.get("last_command")?;
        let sent = cmd.get("time")?.as_f64()?;
        let stamp = status.get("time")?.as_f64()?;
        let lane = if self.request == 1 { "left" } else { "right" };
        (matches!(
            status.get("state")?.as_str()?,
            "ready" | "sending" | "waiting"
        ) && status.get("source_ready")?.as_bool()?
            && cmd.get("lane")?.as_str()? == lane
            && self.started <= sent
            && sent <= stamp
            && stamp <= now
            && stamp > now - 0.6)
            .then_some(sent)
    }

    pub fn filter(
        &mut self,
        car: &Car,
        now: f64,
        enabled: bool,
        status: Option<&Value>,
        mut s: Signal,
    ) -> Signal {
        use crate::lever::LEVER_LATCHED;
        let side = if self.request != 0 {
            self.request
        } else {
            self.side
        };
        if !matches!(side, 1 | 2) || self.blocked {
            return s;
        }
        let other = 3 - side;
        let independent = car.turn_signal_driver_valid && car.turn_signal_driver_direction != 0;
        let mut stop = !enabled
            || !car.can_valid
            || s.lever > 1
            || independent
            || s.physical == other
            || s.driver == other
            || if side == 1 {
                car.right_blinker
            } else {
                car.left_blinker
            };
        if !stop && self.request != 0 {
            match status.and_then(|v| self.command(now, v)) {
                Some(sent) if (s.physical != 0 || s.lever != 0) && now - sent > 0.5 => stop = true,
                Some(_) => self.side = side,
                None if self.side == 0 && s.physical == 0 && s.driver == 0 && s.lever == 0 => {
                    return s
                }
                None => stop = true,
            }
        } else if !stop {
            // At 20 Hz, allow 0.6 s of darkness or at most 1.5 s of lamp tail.
            self.tail += 1;
            self.dark = if car.left_blinker || car.right_blinker {
                0
            } else {
                self.dark + 1
            };
            stop = s.physical != 0 || s.lever != 0 || self.dark >= 12 || self.tail >= 30;
        }
        if stop {
            self.blocked = self.request != 0;
            s.changed |= self.side == side
                && s.driver == side
                && (s.physical == side
                    || (independent && car.turn_signal_driver_direction == side)
                    || s.lever == LEVER_LATCHED);
            self.side = 0;
            return s;
        }
        if s.driver == side {
            s.driver = 0;
            s.enabled = false;
            s.changed = false;
        }
        s.physical = 0;
        s.press = 0;
        s.lever = 0;
        s
    }
}

#[cfg(test)]
mod lane_tests {
    use super::*;
    use serde_json::json;
    const TAP: Signal = Signal {
        driver: 2,
        enabled: true,
        changed: true,
        physical: 2,
        press: 2,
        lever: 1,
    };
    const LAMP: Signal = Signal {
        changed: false,
        physical: 0,
        press: 0,
        lever: 0,
        ..TAP
    };
    const OFF: Signal = Signal {
        driver: 0,
        enabled: false,
        ..LAMP
    };

    fn badge() -> Value {
        json!({"state":"ready","time":10.1,"source_ready":true,"last_command":{"time":10.05,"lane":"right"}})
    }
    #[test]
    fn lane_echo_needs_a_matching_recent_command_and_preserves_override() {
        let car = Car {
            can_valid: true,
            right_blinker: true,
            ..Default::default()
        };
        for case in 0..12 {
            let mut echo = LaneEcho::default();
            echo.update(10., 2, true);
            let mut input = car.clone();
            let mut status = badge();
            let mut tap = TAP;
            match case {
                0 => status = Value::Null,
                1 => status["last_command"]["lane"] = json!("left"),
                2 => status["last_command"]["time"] = json!(9.99),
                3 => status["source_ready"] = json!(false),
                4 => status["state"] = json!("driver_override"),
                5 => input.left_blinker = true,
                6 => input.can_valid = false,
                7 => {
                    input.turn_signal_driver_valid = true;
                    input.turn_signal_driver_direction = 2;
                }
                8 => tap.lever = 2,
                9 => tap.physical = 1,
                10 => (),
                _ => echo.update(10., 2, false),
            }
            assert_eq!(
                echo.filter(&input, 10.12, case != 10, Some(&status), tap),
                tap
            );
            assert_eq!(echo.filter(&car, 10.15, true, Some(&badge()), TAP), TAP);
        }
        for now in [10.04, 10.6, 10.9] {
            let mut echo = LaneEcho::default();
            echo.update(10., 2, true);
            assert_eq!(echo.filter(&car, now, true, Some(&badge()), TAP), TAP);
        }
    }

    #[test]
    fn lane_tail_is_bounded_and_new_taps_pass_immediately() {
        for frames in [0, 12, 30] {
            let mut echo = LaneEcho::default();
            let mut car = Car {
                can_valid: true,
                right_blinker: true,
                ..Default::default()
            };
            echo.update(10., 2, true);
            for now in [10.1, 10.15] {
                assert_eq!(echo.filter(&car, now, true, Some(&badge()), TAP), OFF);
            }
            echo.update(10.2, 0, false);
            car.right_blinker = frames != 12;
            for i in 0..frames {
                let s = if car.right_blinker { LAMP } else { OFF };
                assert_eq!(
                    echo.filter(&car, 10.25 + f64::from(i) * 0.05, true, None, s),
                    if i == frames - 1 { s } else { OFF }
                );
            }
            if frames != 0 {
                assert_eq!(echo.side, 0);
            }
            assert_eq!(
                echo.filter(&car, 10.25 + f64::from(frames) * 0.05, true, None, TAP),
                TAP
            );
        }
    }
}
