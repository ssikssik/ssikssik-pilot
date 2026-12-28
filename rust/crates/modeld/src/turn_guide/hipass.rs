//! Calibrated blue paint observation for a fresh navigation toll cue.
//! Independent from left-turn tracking. No model action is edited here.
use super::{center, md, y, Desire, LaneChangeState, Model, Rows};

fn stripe(rows: &Rows) -> Option<[f64; 8]> {
    let mut points = [0.; 8];
    for (k, row) in rows.iter().enumerate() {
        let mut hits = row.iter().filter(|(_, y)| y.abs() <= 1.9);
        let &(_, point) = hits.next()?;
        if hits.next().is_some()
            || point.abs() > 0.48
            || (k > 0 && (point - points[k - 1]).abs() > 0.12)
        {
            return None;
        }
        points[k] = point;
    }
    ((points[7] - points[0]).abs() <= 0.35).then_some(points)
}

#[derive(Default)]
struct Track {
    last: Option<(u32, u64, u16, [f64; 8])>,
    matches: u8,
    anchors: u8,
    anchor_ns: u64,
    progress_ns: u64,
    support: u8,
    error: f64,
}

#[derive(Default)]
struct Report {
    matches: u8,
    anchored: bool,
    support: u8,
    center_y: f64,
    path_error: f64,
    diagnostic: u8,
}

pub struct HiPassGuide {
    pub min_speed: f64,
    mode: u8,
    track: Track,
}

impl HiPassGuide {
    pub fn new(min_speed: f64) -> Self {
        Self {
            min_speed,
            mode: 0,
            track: Track::default(),
        }
    }
    pub fn reset(&mut self) {
        self.track = Track::default();
    }
    pub fn select(&mut self, mode: i32) {
        if i32::from(self.mode) != mode {
            self.reset();
            self.mode = if matches!(mode, 1 | 2) { mode as u8 } else { 0 };
        }
    }
    pub fn enabled(&self) -> bool {
        self.mode != 0
    }

    pub fn update(
        &mut self,
        model: md::Builder<'_>,
        frame: u32,
        stamp: u64,
        distance: u16,
        eligible: Option<bool>,
        scan: impl FnOnce() -> Option<Rows>,
    ) {
        if !self.enabled() || !(1..=300).contains(&distance) {
            self.reset();
            return;
        }
        let mut r = Report {
            diagnostic: 1,
            ..Report::default()
        };
        let m = model.reborrow_as_reader();
        let steady = m.get_meta().is_ok_and(|meta| {
            meta.get_desire() == Ok(Desire::None)
                && meta.get_lane_change_state() == Ok(LaneChangeState::Off)
        });
        if let Some(active) = eligible.filter(|_| steady && stamp > 0) {
            if let Some(points) = scan().as_ref().and_then(stripe) {
                self.track.accept(frame, stamp, distance, points);
                if self
                    .track
                    .assess(m, stamp, distance, active, &mut r)
                    .is_none()
                {
                    self.reset();
                }
            } else {
                r.diagnostic = 2;
                self.reset();
            }
        } else {
            self.reset();
        }
        let mut out = model.init_hi_pass_guide();
        out.set_mode(self.mode);
        out.set_distance(distance);
        out.set_matches(r.matches);
        out.set_anchored(r.anchored);
        out.set_support(r.support);
        out.set_center_y(r.center_y as f32);
        out.set_path_error(r.path_error as f32);
        out.set_diagnostic(r.diagnostic);
    }
}

impl Track {
    fn accept(&mut self, frame: u32, stamp: u64, distance: u16, points: [f64; 8]) {
        if let Some((f, t, d, prior)) = self.last {
            if f.checked_add(1) != Some(frame)
                || !(25_000_000..=85_000_000).contains(&stamp.saturating_sub(t))
                || distance > d
                || d - distance > 8
                || points.iter().zip(prior).any(|(a, b)| (a - b).abs() > 0.15)
            {
                *self = Self::default();
            } else if distance < d {
                self.progress_ns = stamp;
            }
        }
        self.last = Some((frame, stamp, distance, points));
        self.matches = self.matches.saturating_add(1);
    }

    fn assess(
        &mut self,
        m: Model<'_>,
        stamp: u64,
        distance: u16,
        eligible: bool,
        out: &mut Report,
    ) -> Option<()> {
        let points = self.last?.3;
        out.matches = self.matches;
        out.center_y = points[5];
        out.diagnostic = 3;
        let probs = m.get_lane_line_probs().ok()?;
        if probs.len() != 4 || !(1..=2).all(|i| (0.0..=1.).contains(&probs.get(i))) {
            return None;
        }
        // Never acquire the initial stripe without a reliable ego lane.
        if probs.get(1).min(probs.get(2)) >= 0.65 {
            for k in [1, 5, 7] {
                if (center(m, 1, (k + 3) as f64)? - points[k]).abs() > 0.25 {
                    return None;
                }
            }
            self.anchors = (self.anchors + 1).min(5);
            if self.anchors == 5 {
                self.anchor_ns = stamp;
            }
        } else {
            self.anchors = 0;
        }
        if stamp - self.anchor_ns > 650_000_000 {
            self.anchor_ns = 0;
        }
        out.anchored = self.anchor_ns != 0;
        if out.anchored {
            out.diagnostic = 4;
        }
        let path = m.get_position().ok()?;
        let near = y(path, 6.)? - points[3];
        let error = y(path, 8.)? - points[5];
        let far = y(path, 10.)? - points[7];
        out.path_error = error;
        let previous = std::mem::take(&mut self.support);
        if !eligible
            || !out.anchored
            || self.progress_ns == 0
            || stamp - self.progress_ns > 350_000_000
            || !(20..=180).contains(&distance)
            || probs.get(1).max(probs.get(2)) >= 0.45
            || !(0.10..=0.35).contains(&error.abs())
            || near * error <= 0.
            || far * error <= 0.
            || !(0.025..=error.abs()).contains(&near.abs())
            || !(error.abs()..=0.50).contains(&far.abs())
        {
            return Some(());
        }
        self.support = if previous > 0 && (self.error - error).abs() <= 0.08 {
            previous.saturating_add(1)
        } else {
            1
        };
        self.error = error;
        out.support = self.support;
        if out.support >= 4 {
            out.diagnostic = 5;
        }
        Some(())
    }
}
