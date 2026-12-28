//! EV4 corner radar distance history sampled at model frame rate.
use crate::types::DT;
use serde::Serialize;
use std::collections::VecDeque;

const FAR: f64 = 24.85;
const SAMPLES: usize = 11; // 0.5 seconds between endpoints at 20 Hz

#[derive(Default, Serialize)]
pub struct Rear {
    bsd_history: VecDeque<f64>,
    last_valid: f64,
    jump_hold: u8,
    last: f64,
    last_delta: f64,
    far_approaching: bool,
    far_hold: u8,
    grace: u8,
    pub receded_out: bool,
    ttc_history: VecDeque<f64>,
    ttc_hold: u8,
    closing: bool,
    pub receding: bool,
}

fn append(window: &mut VecDeque<f64>, value: f64) {
    if window.len() == SAMPLES {
        window.pop_front();
    }
    window.push_back(value);
}

impl Rear {
    pub fn far_blocked(&self) -> bool {
        self.far_hold > 0
    }
    pub fn approaching(&self) -> bool {
        self.closing
    }
    pub fn ttc_blocked(&self) -> bool {
        self.ttc_hold > 0
    }

    pub fn update(
        &mut self,
        speed: f64,
        distance: f64,
        lateral: f64,
        masked: bool,
        ignore_bsd: bool,
        far_clear: bool,
    ) {
        let d = if distance.is_finite() { distance } else { 0. };
        let visible = if masked { 0. } else { d };
        if self.last_valid > 0. && self.last_valid < 8. && visible - self.last_valid >= 2. {
            self.jump_hold = 40;
        } else {
            self.jump_hold = self.jump_hold.saturating_sub(1);
        }
        if visible > 0. {
            self.last_valid = visible;
        }
        append(&mut self.bsd_history, visible);
        self.receding = self.jump_hold == 0
            && self.bsd_history.len() == SAMPLES
            && visible >= 8.
            && self.bsd_history.iter().all(|&x| x > 0. && x < 24.8)
            && self
                .bsd_history
                .iter()
                .zip(self.bsd_history.iter().skip(1))
                .all(|(a, b)| (b - a).abs() < 2.)
            && visible - self.bsd_history[0] > 0.5;
        self.closing = false;
        let approaching = self.far_approaching;
        self.far_approaching = false;
        if ignore_bsd {
            self.last_delta = 0.;
            self.grace = 0;
            self.receded_out = false;
            self.far_hold = 0;
            self.ttc_hold = 0;
            self.ttc_history.clear();
        } else {
            if d <= 0. {
                self.grace = if self.receded_out {
                    10
                } else {
                    self.grace.saturating_sub(1)
                };
                self.receded_out = false;
                self.far_hold = self.far_hold.saturating_sub(1);
                self.last_delta = 0.;
            } else if d < FAR {
                self.last_delta = if self.last > 0. && self.last < FAR {
                    d - self.last
                } else {
                    0.
                };
                self.grace = 0;
                self.receded_out = false;
                self.far_hold = 0;
            } else {
                if self.last < FAR {
                    self.receded_out = self.last >= 18. && self.last_delta >= -0.05
                        || self.last <= 0. && self.grace > 0;
                }
                self.grace = 0;
                self.far_approaching = !self.receded_out && !far_clear;
                self.far_hold = if self.far_approaching { 20 } else { 0 };
            }
            self.update_ttc(speed, d, lateral, approaching);
        }
        self.last = d;
    }

    fn update_ttc(&mut self, speed: f64, d: f64, lateral: f64, was_far_approaching: bool) {
        if d <= 0.2 || d >= FAR {
            self.ttc_history.clear();
            self.ttc_hold = self.ttc_hold.saturating_sub(1);
            return;
        }
        if was_far_approaching && d >= 18. && self.ttc_history.is_empty() {
            self.ttc_hold = self.ttc_hold.max(10);
        }
        if self
            .ttc_history
            .back()
            .is_some_and(|v| (v - d).abs() >= 2.5)
        {
            self.ttc_history.clear();
        }
        append(&mut self.ttc_history, d);
        let n = self.ttc_history.len();
        if n >= 6 {
            let mid = (n - 1) as f64 * 0.5;
            let mean = self.ttc_history.iter().sum::<f64>() / n as f64;
            let num = self
                .ttc_history
                .iter()
                .enumerate()
                .map(|(k, v)| (k as f64 - mid) * (v - mean))
                .sum::<f64>();
            let den = (0..n).map(|k| (k as f64 - mid).powi(2)).sum::<f64>() * DT;
            let slope = num / den;
            let adjacent = !(0.5..=6.).contains(&lateral) || lateral <= 4.6;
            let limit = if speed >= 95. / 3.6 { 5.5 } else { 4.5 };
            if adjacent && -slope >= 1.5 && d / -slope < limit {
                self.closing = true;
                self.ttc_hold = 20;
                return;
            }
            if slope > 0.5 {
                self.ttc_hold = 0;
            }
        }
        self.ttc_hold = self.ttc_hold.saturating_sub(1);
    }
}

#[derive(Default)]
pub(super) struct Approach {
    samples: VecDeque<(f64, f64)>,
    pub until: f64,
}
impl Approach {
    pub fn update(&mut self, now: f64, d: f64) {
        while self.samples.front().is_some_and(|&(t, _)| now - t > 0.5) {
            self.samples.pop_front();
        }
        if !d.is_finite() || d <= 0. {
            self.samples.clear();
            return;
        }
        if self
            .samples
            .back()
            .is_some_and(|&(t, _)| now - t > 0.3 || now < t)
        {
            self.samples.clear();
        }
        if let Some(&(then, prev)) = self.samples.front() {
            let dt = now - then;
            let closure = prev - d;
            if d < FAR && dt >= 0.3 && closure >= 0.4 && d - closure / dt * 2.5 < 22. {
                self.until = now + 0.5;
            }
        }
        self.samples.push_back((now, d));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn distinguishes_approach_recession_and_a_new_track_at_saturation() {
        let mut r = Rear::default();
        r.update(30., 25., 3., false, false, false);
        assert!(r.far_blocked());
        r.update(30., 25., 3., false, false, true);
        assert!(!r.far_blocked());
        r.update(30., 25., 3., false, false, false);
        assert!(r.far_blocked());
        r.update(30., 24., 3., false, false, false);
        assert!(r.ttc_blocked());
        for i in 0..11 {
            r.update(30., 22. - 0.4 * f64::from(i), 3., false, false, false);
        }
        assert!(r.ttc_blocked());
        for i in 0..12 {
            r.update(30., 18. + 0.4 * f64::from(i), 3., false, false, false);
        }
        assert!(r.receding && !r.ttc_blocked());
        r.update(30., 25., 3., false, false, false);
        assert!(r.receded_out && !r.far_blocked());
        r.update(30., 0., 0., false, false, false);
        r.update(30., 25., 3., false, false, false);
        assert!(r.receded_out);
        for _ in 0..12 {
            r.update(30., 0., 0., false, false, false);
        }
        r.update(30., 25., 3., false, false, false);
        assert!(r.far_blocked());
    }
    #[test]
    fn masked_samples_and_near_object_jumps_cannot_release_bsd() {
        let mut r = Rear::default();
        for d in [4., 0., 12.] {
            r.update(25., d, 3., false, false, false);
        }
        for i in 0..11 {
            r.update(25., 12. + 0.16 * f64::from(i), 3., false, false, false);
        }
        assert!(!r.receding);
        for i in 0..32 {
            r.update(25., 14. + 0.16 * f64::from(i), 3., false, false, false);
        }
        assert!(r.receding);
        r.update(25., 20., 3., true, false, false);
        assert!(!r.receding);
    }
}
