use super::{hud::Ink, ClusterUiRenderer, FrameClock, Result};
use crate::{
    models::{turn_label, ClusterUiState, StockTurn},
    renderer::{display::format_navi_distance, with_alpha, Anchor, Point, Rect, Ring},
};
use num_traits::ToPrimitive;

const CENTER: f64 = 505.;

impl ClusterUiRenderer {
    pub(super) fn draw_surround_lane_card(
        &mut self,
        state: &ClusterUiState,
        clock: FrameClock,
        ink: Ink,
    ) -> Result<()> {
        let enhanced = self.surround.enhanced;
        let lanes = state.stock_lanes.filter(|lanes| {
            (1..15).contains(&lanes.total)
                && !matches!(state.gear_text.as_deref(), Some("P" | "R" | "N"))
                && (!state.external_nav_active || enhanced)
        });
        let now = self.surround.driving.then_some(clock.monotonic);
        let mut hint = self.surround.lane.update(state, lanes, now);
        let Some(lanes) = lanes else {
            if enhanced {
                self.draw_text(
                    ink.label("차로   ---", "Lane   ---"),
                    CENTER,
                    317.,
                    23.,
                    ink.muted,
                    Anchor::Center,
                )?;
            }
            return Ok(());
        };
        if enhanced {
            let panel = if ink.dark {
                [8, 12, 18, 218]
            } else {
                [240, 244, 248, 218]
            };
            self.gfx
                .rounded(Rect::new(382., 295., 246., 115.), 0.27, 8, panel)?;
            if lanes.estimated && hint == 0 {
                hint = lanes.current;
            }
        }
        if (lanes.current > 0 && !lanes.estimated)
            || !(1..=(lanes.total + 1).min(14)).contains(&hint)
        {
            hint = 0;
        }
        let count = lanes.total.max(hint);
        let current = if hint > 0 { hint } else { lanes.current };
        let accent = if ink.dark {
            [89, 229, 204]
        } else {
            [0, 106, 94]
        };
        let position = if (1..=count).contains(&current) {
            let prefix = if hint == 0 { "" } else { "~" };
            if ink.korean {
                format!("{prefix}{current}차로")
            } else {
                format!("Lane {prefix}{current}")
            }
        } else {
            "---".into()
        };
        let total = if hint > lanes.total {
            if ink.korean {
                format!("{hint}차로 이상")
            } else {
                format!("of {hint}+")
            }
        } else if ink.korean {
            format!("총 {}차로", lanes.total)
        } else {
            format!("of {}", lanes.total)
        };
        let split = CENTER
            + (self.measure_text(&position, 23., None)?.0
                - self.measure_text(&total, 23., None)?.0)
                * 0.5;
        self.draw_text(
            &position,
            split - 11.,
            317.,
            23.,
            if hint == 0 && (1..=count).contains(&current) {
                accent
            } else {
                ink.muted
            },
            Anchor::Right,
        )?;
        self.draw_text(&total, split + 11., 317., 23., ink.text, Anchor::Left)?;
        self.gfx
            .rectangle(Rect::new(split, 308., 2., 18.), with_alpha(ink.muted, 120))?;

        self.draw_surround_lane_geometry(count, current, accent, ink)
    }

    fn draw_surround_lane_geometry(
        &mut self,
        count: i64,
        current: i64,
        accent: [u8; 3],
        ink: Ink,
    ) -> Result<()> {
        let pitch = (216. / count.to_f64().unwrap_or(1.)).min(59.);
        let point = |index: i64, depth: f64| {
            let offset =
                (index.to_f64().unwrap_or(0.) - count.to_f64().unwrap_or(0.) * 0.5) * pitch;
            Point::new(CENTER + offset * (0.78 + 0.22 * depth), 345. + 49. * depth)
        };
        for i in 1..=count {
            let [far_left, near_left, near_right, far_right] = [
                point(i - 1, 0.),
                point(i - 1, 1.),
                point(i, 1.),
                point(i, 0.),
            ];
            let fill = if i == current {
                with_alpha(accent, if ink.dark { 85 } else { 60 })
            } else if ink.dark {
                [192, 217, 237, 35]
            } else {
                [45, 71, 91, 35]
            };
            self.gfx.triangle(far_left, near_left, near_right, fill)?;
            self.gfx.triangle(far_left, near_right, far_right, fill)?;
            if i == current {
                self.gfx.line(near_left, near_right, 3., accent)?;
                let x = (point(i - 1, 0.52).x + point(i, 0.52).x) * 0.5;
                let y = point(i, 0.52).y;
                let w = (pitch * 0.55).min(17.);
                self.gfx
                    .rounded(Rect::new(x - w * 0.5, y - 16., w, 32.), 0.55, 12, accent)?;
                let glass = if ink.dark {
                    [18, 56, 62]
                } else {
                    [217, 250, 246]
                };
                for (dy, height) in [(-10., 6.), (6., 4.)] {
                    self.gfx.rounded(
                        Rect::new(x - w * 0.37, y + dy, w * 0.74, height),
                        2. / height,
                        12,
                        glass,
                    )?;
                }
            }
        }
        let line = with_alpha(ink.muted, 190);
        for i in 0..=count {
            if i == 0 || i == count {
                self.gfx.line(point(i, 0.), point(i, 1.), 2., line)?;
            } else {
                for depth in [0.04, 0.40, 0.76] {
                    self.gfx
                        .line(point(i, depth), point(i, depth + 0.20), 1.7, line)?;
                }
            }
        }
        Ok(())
    }

    pub(super) fn draw_surround_turn(&mut self, turn: StockTurn, ink: Ink) -> Result<()> {
        let accent = if ink.dark {
            [89, 229, 204]
        } else {
            [0, 89, 81]
        };
        let formatted = turn_distance(turn.distance_m, self.is_metric);
        if let Some(fork) = turn.fork {
            let muted = if ink.dark {
                [130, 150, 166]
            } else {
                [91, 109, 124]
            };
            self.draw_fork_arrow(fork.other_deg, 7., muted)?;
            self.draw_fork_arrow(fork.selected_deg, 12., accent)?;
            self.draw_text(&formatted, CENTER, 220., 47., ink.text, Anchor::Center)?;
            let label = if turn.info == 3 {
                ink.label("왼쪽 분기", "Keep left")
            } else {
                ink.label("오른쪽 분기", "Keep right")
            };
            return self.draw_text(label, CENTER, 270., 29., accent, Anchor::Center);
        }
        self.draw_surround_arrow(turn, accent)?;
        if let Some((distance, unit)) = formatted.split_once(' ') {
            let size = if distance.len() <= 3 { 53. } else { 45. };
            let width = self.measure_text(distance, size, None)?.0;
            let left = CENTER - (width + 8. + self.measure_text(unit, 26., None)?.0) * 0.5;
            self.draw_text(distance, left, 220., size, ink.text, Anchor::Left)?;
            self.draw_text(
                unit,
                left + width + 8.,
                220. + (size - 26.) * 0.37,
                26.,
                ink.text,
                Anchor::Left,
            )?;
        }
        let label = turn_label(turn.info, turn.display_type, ink.korean);
        let size = 27. * (202. / self.measure_text(label, 27., None)?.0.max(1.)).min(1.);
        self.draw_text(label, CENTER, 273., size, accent, Anchor::Center)
    }

    fn draw_fork_arrow(&mut self, angle: f64, width: f64, color: [u8; 3]) -> Result<()> {
        let dx = if angle == 0. {
            0.
        } else {
            (29. + (angle.abs() * 2.75).min(44.)).copysign(angle)
        };
        let mut previous = Point::new(CENTER, 169.);
        for step in 0..=10 {
            let t = f64::from(step) / 10.;
            let end = Point::new(CENTER + dx * t * t * (1.5 - 0.5 * t), 141. - 75. * t);
            self.draw_navi_round_line(previous, end, width, color)?;
            previous = end;
        }
        for side in [-1., 1.] {
            let heading = (dx * 1.5).atan2(75.) + side * 0.77;
            self.draw_navi_round_line(
                previous,
                Point::new(CENTER + dx - 23. * heading.sin(), 66. + 23. * heading.cos()),
                width,
                color,
            )?;
        }
        Ok(())
    }

    fn draw_surround_arrow(&mut self, turn: StockTurn, color: [u8; 3]) -> Result<()> {
        let at = |(x, y)| Point::new(CENTER + x, 130. + y);
        let mut draw = |points: &[(f64, f64)]| {
            points.windows(2).try_for_each(|pair| {
                self.draw_navi_round_line(at(pair[0]), at(pair[1]), 11., color)
            })
        };
        match turn.info {
            1..=4 => {
                let d = if matches!(turn.info, 1 | 3) { -1. } else { 1. };
                if matches!(turn.info, 3 | 4)
                    || matches!(turn.display_type, 0x47 | 0x0D | 0x51 | 0x2C)
                {
                    draw(&[
                        (-20. * d, 36.),
                        (-20. * d, 9.),
                        (26. * d, -37.),
                        (-3. * d, -37.),
                    ])?;
                    draw(&[(26. * d, -37.), (26. * d, -8.)])?;
                } else {
                    draw(&[(-28. * d, 38.), (-28. * d, 4.)])?;
                    draw(&[(-5. * d, -19.), (35. * d, -19.), (13. * d, -41.)])?;
                    draw(&[(35. * d, -19.), (13. * d, 3.)])?;
                    let start = if d > 0. { 180. } else { 270. };
                    self.gfx.ring(Ring {
                        center: at((-5. * d, 4.)),
                        inner: 17.5,
                        outer: 28.5,
                        start,
                        end: start + 90.,
                        segments: 16,
                        color: with_alpha(color, 255),
                    })?;
                }
            }
            8 => {
                draw(&[(-19., 2.), (0., 34.), (19., 2.)])?;
                self.gfx.ring(Ring {
                    center: at((0., -14.)),
                    inner: 17.,
                    outer: 27.,
                    start: 0.,
                    end: 360.,
                    segments: 32,
                    color: with_alpha(color, 255),
                })?;
            }
            9 => {
                draw(&[(0., 37.), (0., -37.), (-24., -13.)])?;
                draw(&[(0., -37.), (24., -13.)])?;
            }
            6 => self.draw_navi_turn_icon(153, CENTER, 130., 83.)?,
            7 => self.draw_navi_turn_icon(14, CENTER, 130., 83.)?,
            10 => self.draw_navi_turn_icon(131, CENTER, 130., 83.)?,
            _ => {}
        }
        Ok(())
    }
}

fn turn_distance(distance: f64, metric: bool) -> String {
    if !metric {
        return format_navi_distance(distance.max(1.), false);
    }
    let step = if distance < 30. {
        5.
    } else if distance < 500. {
        50.
    } else {
        100.
    };
    let metres = (distance / step + 0.5).floor().max(1.) * step;
    if distance >= 1000. {
        format!("{:.1} km", metres / 1000.)
    } else {
        format!("{metres:.0} m")
    }
}
