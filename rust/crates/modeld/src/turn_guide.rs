//! Stopped left-turn observer. Never edits a model action. Mirrors
//! openpilot/selfdrive/modeld/turn_guide.py, including the camera/road signs.
pub mod hipass;
mod paint;
pub use paint::{Image, Rows};

use openpilot_cereal::log_capnp::{
    model_data_v2 as md, x_y_z_t_data as line, Desire, LaneChangeState,
};
type Model<'a> = md::Reader<'a>;
type Stripe = (u8, f64);
const WAITING: u8 = 1;
const FOLLOWING: u8 = 2;
const CONNECTED: u8 = 3;

fn y(line: line::Reader<'_>, x: f64) -> Option<f64> {
    let (xs, ys) = (line.get_x().ok()?, line.get_y().ok()?);
    if xs.is_empty() || xs.len() != ys.len() {
        return None;
    }
    let mut prev = f64::from(xs.get(0));
    if !prev.is_finite() || prev >= x {
        return None;
    }
    for n in 1..xs.len().min(33) {
        let cur = f64::from(xs.get(n));
        if !cur.is_finite() || prev >= cur {
            return None;
        }
        if x <= cur {
            let (a, b) = (f64::from(ys.get(n - 1)), f64::from(ys.get(n)));
            let value = a + (b - a) * (x - prev) / (cur - prev);
            return value.is_finite().then_some(value);
        }
        prev = cur;
    }
    None
}

fn center(m: Model<'_>, pair: u32, x: f64) -> Option<f64> {
    let (lines, probs) = (m.get_lane_lines().ok()?, m.get_lane_line_probs().ok()?);
    if lines.len() < 4
        || probs.len() < 4
        || !(pair..=pair + 1).all(|i| (0.45..=1.).contains(&f64::from(probs.get(i))))
    {
        return None;
    }
    let (l, r) = (y(lines.get(pair), x)?, y(lines.get(pair + 1), x)?);
    (2.7..=4.6).contains(&(r - l)).then_some((l + r) * 0.5)
}

fn entrance(m: Model<'_>, rows: &Rows) -> Option<Stripe> {
    let (mut count, mut color, mut sum) = (0, 0, 0.);
    let (mut min, mut max) = (f64::INFINITY, f64::NEG_INFINITY);
    for (k, row) in rows.iter().take(4).enumerate() {
        let c = center(m, 1, (k + 3) as f64)?;
        if c.abs() > 0.7 {
            return None;
        }
        let mut candidates = row.iter().filter(|(_, v)| (*v - c).abs() <= 0.45);
        if let Some(&(code, v)) = candidates.next() {
            if candidates.next().is_some() || (count > 0 && code != color) {
                return None;
            }
            color = code;
            let offset = v - c;
            min = min.min(offset);
            max = max.max(offset);
            sum += offset;
            count += 1;
        }
    }
    (count >= 3 && max - min <= 0.25).then(|| (color, sum / f64::from(count)))
}

fn follow(rows: &Rows, (color, offset): Stripe) -> Option<[f64; 8]> {
    let mut points = [0.; 8];
    let mut slope = 0.;
    for (k, row) in rows.iter().enumerate() {
        let guess = if k == 0 { 0. } else { points[k - 1] + slope };
        let radius = match k {
            0 => 0.85,
            1 => 0.65,
            _ => 0.35,
        };
        let mut hits = row
            .iter()
            .filter(|(_, v)| (*v - offset - guess).abs() <= radius);
        let &(code, v) = hits.next()?;
        if hits.next().is_some() || color != code {
            return None;
        }
        points[k] = v - offset;
        if k > 0 {
            slope = points[k] - points[k - 1]
        }
    }
    Some(points)
}

fn exit_pair(m: Model<'_>, points: &[f64; 8]) -> u8 {
    let mut pairs = (0..3).filter(|&pair| {
        [4_usize, 8]
            .into_iter()
            .all(|x| center(m, pair, x as f64).is_some_and(|v| (v - points[x - 3]).abs() <= 0.55))
    });
    match (pairs.next(), pairs.next()) {
        (Some(pair), None) => pair as u8 + 1,
        _ => 0,
    }
}

#[derive(Clone, Copy, Default)]
pub struct Sample {
    pub frame: u32,
    pub stamp: f64,
    pub speed: f64,
    pub yaw_rate: f64,
    pub left: bool,
    pub active: bool,
    pub blocked: bool,
    pub driver_override: bool,
    pub steering: f64,
    pub standstill: bool,
}

#[derive(Default)]
struct Observation {
    diagnostic: u8,
    phase: u8,
    entry: (u8, u8),
    color: u8,
    matches: u8,
    support: u8,
    pair: u8,
    center_y: f64,
    error: f64,
    curvature: f64,
}

impl Observation {
    fn publish(self, mode: u8, mut out: md::turn_guide::Builder<'_>) {
        out.set_mode(mode);
        out.set_phase(self.phase);
        out.set_diagnostic(self.diagnostic);
        out.set_entry_lane(self.entry.0);
        out.set_entry_count(self.entry.1);
        out.set_color(self.color);
        out.set_matches(self.matches);
        out.set_support(self.support);
        out.set_exit_pair(self.pair);
        out.set_center_y(self.center_y as f32);
        out.set_path_error(self.error as f32);
        out.set_curvature(self.curvature as f32);
    }
}

#[derive(Default)]
pub struct TurnGuide {
    mode: u8,
    min_steer_speed: f64,
    last: Option<Sample>,
    pending: Option<(u8, u8)>,
    entry: Option<(u8, u8)>,
    paint: Option<Stripe>,
    track: Option<[f64; 8]>,
    votes: u8,
    paint_votes: u8,
    matches: u8,
    support: u8,
    pair: u8,
    pair_votes: u8,
    last_entry: f64,
    stop: f64,
    start: f64,
    distance: f64,
    angle: f64,
    lost_time: f64,
    lost_distance: f64,
    seen_left: bool,
    was_active: bool,
}

impl TurnGuide {
    pub fn new(min_steer_speed: f64) -> Self {
        Self {
            min_steer_speed: if min_steer_speed.is_finite() {
                min_steer_speed.max(0.3)
            } else {
                f64::INFINITY
            },
            ..Self::default()
        }
    }

    pub fn reset(&mut self) {
        *self = Self {
            mode: self.mode,
            min_steer_speed: self.min_steer_speed,
            ..Self::default()
        };
    }

    pub fn select(&mut self, value: i32) {
        let mode = if matches!(value, 1 | 2) {
            value as u8
        } else {
            0
        };
        if mode != self.mode {
            self.reset();
            self.mode = mode;
        }
    }

    pub fn enabled(&self) -> bool {
        self.mode != 0
    }

    fn approach(&mut self, m: Model<'_>, now: f64) -> capnp::Result<()> {
        let pos = m.get_meta()?.get_lane_position();
        let lane = (pos.get_current_lane(), pos.get_lane_count());
        if lane.0 >= 2
            && lane.0 <= lane.1
            && lane.1 <= 12
            && (65..=100).contains(&pos.get_confidence_percent())
            && [3., 6.]
                .into_iter()
                .all(|x| center(m, 1, x).is_some_and(|v| v.abs() <= 0.7))
        {
            self.votes = if self.pending == Some(lane) {
                self.votes.saturating_add(1)
            } else {
                1
            };
            self.pending = Some(lane);
            if self.votes >= 6 {
                self.entry = Some(lane);
                self.last_entry = now;
            }
        } else {
            self.votes = 0;
            if lane.0 == 1 && pos.get_confidence_percent() >= 65 {
                self.entry = None
            }
        }
        if now - self.last_entry > 1.5 {
            self.entry = None
        }
        Ok(())
    }

    fn acquire(&mut self, m: Model<'_>, rows: &Rows) {
        let Some(c) = entrance(m, rows) else {
            self.paint_votes = 0;
            return;
        };
        if self
            .paint
            .is_none_or(|p| c.0 != p.0 || (c.1 - p.1).abs() > 0.18)
        {
            self.paint_votes = 0
        }
        self.paint_votes = self.paint_votes.saturating_add(1);
        self.paint = Some(c);
    }

    /// The image supplier is lazy. Off, unarmed and locked stopped frames
    /// should never cause a CPU read of the wide camera buffer.
    pub fn update(
        &mut self,
        model: md::Builder<'_>,
        s: Sample,
        scan: impl FnOnce() -> Option<Rows>,
    ) {
        if !self.enabled() {
            return;
        }
        match self.step(model.reborrow_as_reader(), s, scan) {
            Ok(Some(out)) => out.publish(self.mode, model.init_turn_guide()),
            Ok(None) if s.left && s.speed <= 9. => {
                // Idle diagnostics leave mode, phase and curvature at zero.
                let code = if self.last.is_none() {
                    1
                } else if !s.standstill && self.entry.is_some() {
                    2
                } else {
                    3
                };
                model.init_turn_guide().set_diagnostic(code);
            }
            Ok(None) => {}
            Err(_) => self.reset(),
        }
    }

    fn step(
        &mut self,
        m: Model<'_>,
        s: Sample,
        scan: impl FnOnce() -> Option<Rows>,
    ) -> capnp::Result<Option<Observation>> {
        let meta = m.get_meta()?;
        let desire = meta.get_desire().ok();
        if s.stamp <= 0.
            || !s.stamp.is_finite()
            || !(0.0..=9.).contains(&s.speed)
            || !s.yaw_rate.is_finite()
            || s.yaw_rate.abs() >= 1.
            || !s.steering.is_finite()
            || s.driver_override
            || (s.standstill && s.speed > 0.55)
            || meta.get_lane_change_state() != Ok(LaneChangeState::Off)
            || !matches!(desire, Some(Desire::None | Desire::TurnLeft))
        {
            self.reset();
            return Ok(None);
        }
        let dt = self.last.map_or(0., |last| s.stamp - last.stamp);
        if let Some(last) = self.last {
            let gap = s.frame.wrapping_sub(last.frame);
            if gap != 1 || dt <= 0.015 || dt >= 0.10 {
                if self.stop != 0.
                    && self.start == 0.
                    && last.standstill
                    && s.standstill
                    && last.speed.max(s.speed) <= 0.2
                    && (2..=6).contains(&gap)
                    && (0.05..=0.3).contains(&dt)
                {
                    self.paint = None;
                    self.paint_votes = 0;
                } else {
                    self.reset();
                    return Ok(None);
                }
            }
        }
        self.last = Some(s);
        if self.stop == 0. {
            if !s.standstill || s.speed > 0.2 {
                if s.speed > 0.05 {
                    self.approach(m, s.stamp)?;
                }
                return Ok(None);
            }
            if self.entry.is_none() || s.stamp - self.last_entry > 1.5 {
                return Ok(None);
            }
            self.stop = s.stamp;
        }
        let Some(entry) = self.entry else {
            self.reset();
            return Ok(None);
        };
        let mut out = Observation {
            phase: WAITING,
            entry,
            ..Observation::default()
        };
        if self.start == 0. {
            self.seen_left |= s.left;
            out.diagnostic = 4;
            if s.stamp - self.stop > 180. {
                self.reset();
                return Ok(Some(out));
            }
            if s.speed < 0.55 {
                if self.paint_votes >= 4 {
                    out.color = self.paint.map_or(0, |p| p.0);
                } else if self.seen_left {
                    out.diagnostic = 5;
                    if s.frame.is_multiple_of(4) {
                        if let Some(rows) = scan() {
                            self.acquire(m, &rows)
                        } else {
                            self.paint = None;
                            self.paint_votes = 0;
                        }
                    }
                }
                return Ok(Some(out));
            }
            if s.stamp - self.stop < 1.5 || !self.seen_left || !s.left {
                self.reset();
                return Ok(Some(out));
            }
            self.start = s.stamp;
        }
        self.distance += s.speed * dt;
        self.angle -= s.yaw_rate * dt;
        // Keep only the observation during a straight, speed-limited rollout.
        // A mid-turn start or a later disengagement cannot resume this lock.
        let waiting_for_speed =
            !self.was_active && s.speed <= (self.min_steer_speed + 0.25).min(8.33);
        if s.speed < 0.2
            || s.stamp - self.start > 18.
            || self.distance > 80.
            || !(-0.08..=2.36).contains(&self.angle)
            || (!self.was_active && (self.distance > 14. || self.angle.abs() > 0.06))
            || (!s.active && !waiting_for_speed)
            || (!s.left && self.angle < 0.35)
        {
            self.reset();
            return Ok(Some(out));
        }
        self.was_active = s.active;
        out.phase = FOLLOWING;
        out.diagnostic = 0;
        let Some(rows) = scan() else {
            out.diagnostic = 1;
            self.reset();
            return Ok(Some(out));
        };
        if self.paint_votes < 4 {
            out.diagnostic = 5;
            if self.distance > 14. || self.angle > 0.06 || desire != Some(Desire::None) {
                self.reset()
            } else {
                self.acquire(m, &rows)
            }
            return Ok(Some(out));
        }
        let Some(paint) = self.paint else {
            self.reset();
            return Ok(Some(out));
        };
        out.color = paint.0;
        let points = follow(&rows, paint).filter(|p| {
            self.track
                .is_none_or(|last| [1, 5].into_iter().all(|i| (p[i] - last[i]).abs() <= 0.4))
        });
        let Some(p) = points else {
            self.matches = 0;
            self.pair_votes = 0;
            self.support = 0;
            self.lost_time += dt;
            self.lost_distance += s.speed * dt;
            if self.lost_time >= 0.5 || self.lost_distance >= 2.5 {
                self.reset()
            }
            return Ok(Some(out));
        };
        self.lost_time = 0.;
        self.lost_distance = 0.;
        self.track = Some(p);
        self.matches = self.matches.saturating_add(1);
        out.matches = self.matches;
        out.center_y = p[5];
        if self.angle >= 0.6 {
            let pair = exit_pair(m, &p);
            self.pair_votes = if pair != 0 && pair == self.pair {
                self.pair_votes + 1
            } else {
                u8::from(pair != 0)
            };
            self.pair = pair;
            if self.pair_votes >= 4 {
                out.pair = pair;
                out.phase = CONNECTED;
                self.reset();
                return Ok(Some(out));
            }
        }
        let previous = std::mem::take(&mut self.support);
        let path = m.get_position()?;
        let Some(y8) = y(path, 8.) else {
            return Ok(Some(out));
        };
        let error = p[5] - y8;
        out.error = error;
        let probs = m.get_lane_line_probs()?;
        if s.active
            && s.speed > self.min_steer_speed
            && s.left
            && !s.blocked
            && (2.5..=8.33).contains(&s.speed)
            && self.angle > 0.025
            && self.angle < 1.45
            && s.yaw_rate < -0.04
            && (10.0..=175.).contains(&s.steering)
            && desire == Some(Desire::TurnLeft)
            && self.pair_votes == 0
            && probs.len() >= 3
            && (1..=2).all(|i| (0.0..0.35).contains(&f64::from(probs.get(i))))
            && (0.45..=1.8).contains(&error)
            && y(path, 6.).is_some_and(|v| (0.08..=error).contains(&(p[3] - v)))
            && (-3.0..=-0.35).contains(&p[5])
            && p[7] < p[5] - 0.2
            && p[7] - 2. * p[4] + p[1] <= -0.08
        {
            self.support = previous.saturating_add(1);
            out.support = self.support;
            if self.support >= 4 {
                out.curvature = 2. * p[5] / (64. + p[5] * p[5])
            }
        }
        Ok(Some(out))
    }
}

#[cfg(test)]
mod tests;
