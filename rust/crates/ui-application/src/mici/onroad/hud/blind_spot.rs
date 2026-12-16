//! Wayon/sunnypilot BSM presentation (`mici/onroad/blind_spot_indicators.py`).
//!
//! Adapted from sunnypilot, Copyright (c) 2021-, Haibin Wen, sunnypilot, and
//! a number of other contributors. See
//! docs/third_party/sunnypilot-bsm-license.md for the upstream license.
use openpilot_ui_framework::{animation::Filter, geometry::Rect};

pub(crate) const SIDE_MARGIN: f64 = 20.;
pub(crate) const COMPACT_WIDTH: f64 = 80.;
pub(crate) const COMPACT_TOP: f64 = 142.;
/// The ordinary and compact warning texture sizes.
pub(crate) const NORMAL_SIZE: (f64, f64) = (108., 128.);
pub(crate) const COMPACT_SIZE: (f64, f64) = (COMPACT_WIDTH, 90.);

/// One warning to draw: its side, top-left corner (whole pixels like the
/// source's `int()`) and opacity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Icon {
    pub left: bool,
    pub x: f64,
    pub y: f64,
    pub alpha: f64,
}

pub(crate) struct BlindSpots {
    left: Filter,
    right: Filter,
    started_frame: i64,
}

impl BlindSpots {
    pub fn new(fps: f64, started_frame: i64) -> Self {
        Self {
            left: Filter::new(0., 0.15, fps),
            right: Filter::new(0., 0.15, fps),
            started_frame,
        }
    }

    pub fn reset(&mut self, started_frame: i64) {
        self.left.x = 0.;
        self.right.x = 0.;
        self.started_frame = started_frame;
    }

    /// `update`: `sample` is `carState`'s (left, right) blind spots when it is
    /// fresh for this drive (started, valid, alive, received this drive);
    /// otherwise the warnings vanish at once.
    pub fn update(&mut self, started_frame: i64, sample: Option<(bool, bool)>) {
        if self.started_frame != started_frame {
            self.reset(started_frame);
        }
        let Some((left, right)) = sample else {
            self.reset(started_frame);
            return;
        };
        self.left.update(f64::from(u8::from(left)));
        self.right.update(f64::from(u8::from(right)));
    }

    pub fn left_visible(&self) -> bool {
        self.left.x > 0.01
    }

    pub fn right_opacity(&self) -> f64 {
        if self.right.x > 0.01 {
            self.right.x
        } else {
            0.
        }
    }

    pub fn detected(&self) -> bool {
        self.left_visible() || self.right_opacity() > 0.
    }

    /// The corner badges reverse the right warning's fade even if detection
    /// flickers, and clear before it reaches full opacity.
    pub fn corner_badge_opacity(&self) -> f64 {
        let t = (self.right_opacity() / 0.7).min(1.);
        1. - t * t * (3. - 2. * t)
    }

    /// `render`: the same layout through the entire fade, including after
    /// the detection clears.
    pub fn icons(&self, rect: Rect, compact: bool) -> Vec<Icon> {
        let (width, _) = if compact { COMPACT_SIZE } else { NORMAL_SIZE };
        let y = (f64::from(rect.y) + if compact { COMPACT_TOP } else { 100. }).trunc();
        [
            (true, self.left.x, f64::from(rect.x) + SIDE_MARGIN),
            (
                false,
                self.right_opacity(),
                f64::from(rect.x) + f64::from(rect.width) - SIDE_MARGIN - width,
            ),
        ]
        .into_iter()
        .filter(|&(_, alpha, _)| alpha > 0.01)
        .map(|(left, alpha, x)| Icon {
            left,
            x: x.trunc(),
            y,
            alpha,
        })
        .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const VIEW: Rect = Rect {
        x: 0.,
        y: 0.,
        width: 536.,
        height: 240.,
    };

    fn settled(left: bool, right: bool) -> BlindSpots {
        let mut spots = BlindSpots::new(20., 7);
        for _ in 0..200 {
            spots.update(7, Some((left, right)));
        }
        spots
    }

    #[test]
    fn warnings_fade_with_fresh_car_state_and_clear_at_once_without_it() {
        let mut spots = BlindSpots::new(20., 7);
        spots.update(7, Some((true, false)));
        // alpha = 0.05 / 0.2 of the way each frame.
        assert!((spots.left.x - 0.25).abs() < 1e-12);
        assert!(spots.left_visible() && spots.detected());
        assert_eq!(spots.right_opacity(), 0.);
        spots.update(7, None);
        assert!(!spots.detected());
        let mut spots = settled(true, true);
        assert!(spots.right_opacity() > 0.99);
        // A new drive starts from nothing.
        spots.update(8, Some((false, false)));
        assert_eq!((spots.left.x, spots.right.x), (0., 0.));
    }

    #[test]
    fn corner_badges_smoothstep_away_before_the_warning_is_opaque() {
        let mut spots = BlindSpots::new(20., 0);
        assert_eq!(spots.corner_badge_opacity(), 1.);
        spots.right.x = 0.35;
        assert!((spots.corner_badge_opacity() - 0.5).abs() < 1e-12);
        spots.right.x = 0.7;
        assert_eq!(spots.corner_badge_opacity(), 0.);
        spots.right.x = 1.;
        assert_eq!(spots.corner_badge_opacity(), 0.);
        // Below the visibility threshold the right side counts as clear.
        spots.right.x = 0.009;
        assert_eq!(spots.corner_badge_opacity(), 1.);
    }

    #[test]
    fn icons_use_the_ordinary_or_compact_layout() {
        let spots = settled(true, true);
        let icons = spots.icons(VIEW, false);
        assert_eq!(icons.len(), 2);
        assert_eq!((icons[0].left, icons[0].x, icons[0].y), (true, 20., 100.));
        assert_eq!((icons[1].left, icons[1].x, icons[1].y), (false, 408., 100.));
        let icons = spots.icons(
            Rect {
                x: 0.5,
                y: 3.7,
                ..VIEW
            },
            true,
        );
        assert_eq!((icons[0].x, icons[0].y), (20., 145.));
        assert_eq!(icons[1].x, (536.5f64 - 20. - 80.).trunc());
        assert!(settled(false, false).icons(VIEW, false).is_empty());
    }
}
