//! HUD-only ambient light and clock policies. Sensor readings are counts, not lux.
#[derive(Debug, Default, Clone, Copy)]
pub struct Lighting {
    pub vehicle_brightness: bool,
    pub minimum: i64,
    pub maximum: i64,
    pub scale: i64,
    pub day: i64,
    pub night: i64,
}

impl Lighting {
    #[must_use]
    pub fn scheduled_light(self, minute: i64) -> bool {
        let (day, night) = if self.day == self.night {
            (450, 1010)
        } else {
            (self.day, self.night)
        };
        if day < night {
            (day..night).contains(&minute)
        } else {
            minute >= day || minute < night
        }
    }

    #[must_use]
    pub fn brightness(self, vehicle: Option<(i64, bool)>, device: Option<i32>) -> i64 {
        let target = vehicle.filter(|_| self.vehicle_brightness).map_or_else(
            || i64::from(device.unwrap_or(80)),
            |(level, _)| (level * self.scale + 50) / 100,
        );
        target.clamp(self.minimum.min(self.maximum), self.maximum)
    }
}

#[derive(Debug, Default)]
pub struct Ambient {
    last: Option<f64>,
    filtered: f64,
    percent: i64,
    dark: bool,
    pending: Option<f64>,
}

impl Ambient {
    pub fn sample(&mut self, sensor: Option<(u16, bool)>, now: f64) -> Option<(i64, bool)> {
        let Some((level, dark)) = sensor.filter(|(level, _)| (256..1023).contains(level)) else {
            self.last = None;
            return None;
        };
        let target = 30.0 + 70.0 * (f64::from((level - 256).min(244)) / 244.0).sqrt();
        let dt = self.last.replace(now).map_or(2.0, |prev| now - prev);
        let reset = !(0.0..=1.5).contains(&dt);
        if reset {
            self.filtered = target;
            self.dark = dark;
        } else {
            self.filtered += (target - self.filtered) * (1.0 - (-dt / 0.8).exp());
        }
        // The filtered percent is bounded by 30 and 100.
        #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
        if reset || (self.filtered - self.percent as f64).abs() >= 2.0 {
            self.percent = self.filtered.round_ties_even() as i64;
        }
        if dark == self.dark {
            self.pending = None;
        } else if now - *self.pending.get_or_insert(now) >= 2.0 {
            self.dark = dark;
            self.pending = None;
        }
        Some((self.percent, self.dark))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const LIGHT: Lighting = Lighting {
        vehicle_brightness: true,
        minimum: 1,
        maximum: 90,
        scale: 120,
        day: 450,
        night: 1010,
    };
    #[test]
    fn auto_bounds_fallback_and_scaling() {
        assert_eq!(LIGHT.brightness(Some((50, false)), Some(4)), 60);
        assert_eq!(LIGHT.brightness(None, Some(4)), 4);
        assert_eq!(LIGHT.brightness(None, Some(0)), 1);
        assert_eq!(LIGHT.brightness(Some((90, false)), None), 90);
        assert_eq!(
            Lighting {
                minimum: 95,
                ..LIGHT
            }
            .brightness(None, Some(8)),
            90
        );
        assert_eq!(
            Lighting {
                vehicle_brightness: false,
                ..LIGHT
            }
            .brightness(Some((90, true)), Some(27)),
            27
        );
    }
    #[test]
    fn sensor_changes_require_persistence_and_drop_stale_values() {
        let mut filter = Ambient::default();
        assert_eq!(filter.sample(Some((256, false)), 0.), Some((30, false)));
        for t in [0.1, 1.0, 2.0] {
            assert!(!filter.sample(Some((500, true)), t).unwrap().1);
        }
        assert!(filter.sample(Some((500, true)), 2.2).unwrap().1);
        assert_eq!(filter.sample(Some((1023, false)), 2.3), None);
        assert_eq!(filter.sample(Some((500, false)), 2.4), Some((100, false)));
        assert_eq!(filter.sample(None, 3.), None);
    }
    #[test]
    fn clock_wraps_midnight_and_equal_times_use_defaults() {
        assert!(!LIGHT.scheduled_light(449));
        assert!(LIGHT.scheduled_light(450));
        assert!(!LIGHT.scheduled_light(1010));
        assert!(Lighting {
            day: 1200,
            night: 450,
            ..LIGHT
        }
        .scheduled_light(0));
        assert!(!Lighting { day: 1010, ..LIGHT }.scheduled_light(1060));
    }
}
