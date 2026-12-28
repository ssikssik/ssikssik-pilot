//! Clock of the turn and hazard lighting. Both sides of a hazard flash share it.

#[derive(Default)]
pub struct SignalClock {
    pub sides: (bool, bool),
    start: Option<f64>,
    end: Option<f64>,
    last: Option<f64>,
}

impl SignalClock {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Seconds since the lamps came on (at most 0.46) and their brightness.
    pub fn update(&mut self, now: f64, lights: (bool, bool)) -> (f64, f64) {
        if self
            .last
            .is_some_and(|last| !(0.0..=0.4).contains(&(now - last)))
        {
            self.reset();
        }
        self.last = Some(now);
        if lights.0 || lights.1 {
            if self.sides != lights || self.end.is_some() {
                self.sides = lights;
                self.start = Some(now);
                self.end = None;
            }
        } else if self.start.is_some() && self.end.is_none() {
            self.end = Some(now);
        }
        let Some(start) = self.start else {
            return (0.0, 0.0);
        };
        let age = now - start;
        let fade = self
            .end
            .map_or(1.0, |end| (1.0 - (now - end) / 0.345).max(0.0));
        if fade == 0.0 {
            self.reset();
            return (0.0, 0.0);
        }
        let rise = 1.0 - (-((age + 0.03) / 0.097).powi(2)).exp();
        (age.min(0.46), fade * fade * (3.0 - 2.0 * fade) * rise)
    }
}
