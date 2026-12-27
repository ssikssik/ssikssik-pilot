use super::super::{
    display::{display_speed, format_radar_distance, speed_unit},
    graphics::{color, rect},
    with_alpha, Anchor, ClusterUiRenderer, FrameClock, Point, Rect, Result, Ring,
};
use crate::{
    config::{AMBER, MAX_SPEED_KPH, RED, WHITE},
    models::{ClusterUiState, CruiseDisplayState},
    surround::{
        cue::{command_readout, warning_pulse, warning_side, CommandKind},
        mesh::opacity,
    },
};
use num_traits::ToPrimitive;

pub(super) const LEFT: f64 = 60.;
pub(super) const RIGHT: f64 = 1856.;

#[derive(Clone, Copy)]
pub(super) struct Ink {
    pub dark: bool,
    pub korean: bool,
    pub text: [u8; 3],
    pub muted: [u8; 3],
    accent: [u8; 3],
    track: [u8; 3],
}

impl Ink {
    pub fn label<'a>(self, korean: &'a str, english: &'a str) -> &'a str {
        if self.korean {
            korean
        } else {
            english
        }
    }
}

impl ClusterUiRenderer {
    pub(in crate::renderer) fn draw_surround_hud(
        &mut self,
        state: &ClusterUiState,
        clock: FrameClock,
        lights: (bool, bool),
    ) -> Result<()> {
        let dark = self.current_theme().is_dark;
        let colors = Ink {
            dark,
            korean: self.language == "ko",
            text: if dark { [245, 249, 252] } else { [20, 32, 44] },
            muted: if dark { [187, 202, 216] } else { [55, 60, 64] },
            accent: if dark { [111, 220, 232] } else { [0, 87, 102] },
            track: if dark { [78, 93, 108] } else { [142, 157, 166] },
        };
        let enhanced = self.surround.enhanced;
        self.draw_surround_shading(colors.dark, enhanced)?;
        let warning = if enhanced { warning_side(state) } else { 0 };
        if self.surround.driving {
            let lamps = state
                .rear_lamps
                .filter(|_| state.car_fingerprint == "KIA_K8_HEV_PE");
            let lights = lamps.map_or(lights, |value| (value.left, value.right));
            let (left, right) = self.surround.signal.update(clock.monotonic, lights);
            let (age, level) = self
                .surround
                .signal_shader
                .clock
                .update(clock.monotonic, lights);
            if warning == 0 {
                if !self.draw_surround_signal_shader(dark, age, level)? {
                    self.draw_surround_edge(false, left, dark, false)?;
                    self.draw_surround_edge(true, right, dark, false)?;
                }
            } else {
                let pulse = warning_pulse(clock.monotonic);
                self.draw_surround_edge(warning > 0, pulse, dark, true)?;
                self.gfx.rectangle(
                    Rect::new(if warning > 0 { 1914. } else { 0. }, 0., 6., 480.),
                    [255, 81, 71, opacity(245. * pulse)],
                )?;
            }
        }
        for x in [LEFT, RIGHT - 290.] {
            self.gfx
                .rectangle(Rect::new(x, 294., 290., 2.), with_alpha(colors.muted, 90))?;
        }
        self.draw_surround_speed(state, colors)?;
        self.draw_surround_assist(state, colors, enhanced)?;
        self.draw_surround_follow(state, colors)?;
        if let Some(turn) = state.stock_turn.filter(|_| !state.external_nav_active) {
            self.draw_surround_turn(turn, colors)?;
        }
        self.draw_surround_lane_card(state, clock, colors)?;
        if enhanced {
            self.draw_surround_command(state, colors)?;
        }
        if state.blindspot_data_valid {
            let label = match (state.left_blindspot, state.right_blindspot) {
                (true, true) => colors.label("양쪽 사각지대", "Blind spots: both sides"),
                (true, false) => colors.label("좌측 사각지대", "Left blind spot"),
                (false, true) => colors.label("우측 사각지대", "Right blind spot"),
                (false, false) => "",
            };
            if !label.is_empty() {
                let ink = match (warning != 0, dark) {
                    (true, true) => [255, 126, 114],
                    (true, false) => [161, 21, 20],
                    (false, true) => AMBER,
                    (false, false) => [119, 64, 0],
                };
                self.draw_text(label, RIGHT, 429., 29., ink, Anchor::Right)?;
            }
        }
        self.draw_surround_reduction(state, colors)
    }

    fn surround_gradient(&mut self, bounds: Rect, rgb: [u8; 3], alphas: [u8; 4]) -> Result<()> {
        self.gfx.backend()?.gradient(
            rect(bounds)?,
            alphas.map(|alpha| color(with_alpha(rgb, alpha))),
        );
        Ok(())
    }

    fn draw_surround_shading(&mut self, dark: bool, enhanced: bool) -> Result<()> {
        let rgb = match (dark, enhanced) {
            (true, true) => [8, 12, 18],
            (false, true) => [240, 244, 248],
            (true, false) => [12, 20, 30],
            (false, false) => [244, 248, 251],
        };
        if enhanced {
            self.surround_gradient(Rect::new(0., 58., 1920., 62.), rgb, [255, 0, 0, 255])?;
        }
        for (x, width, start, end) in [(0., 455., 220, 160), (455., 155., 160, 0)] {
            self.surround_gradient(Rect::new(x, 0., width, 480.), rgb, [start, start, end, end])?;
            self.surround_gradient(
                Rect::new(1920. - x - width, 0., width, 480.),
                rgb,
                [end, end, start, start],
            )?;
        }
        Ok(())
    }

    fn draw_surround_edge(
        &mut self,
        right: bool,
        level: f64,
        dark: bool,
        warning: bool,
    ) -> Result<()> {
        if level <= 0. {
            return Ok(());
        }
        let rgb = if warning {
            [255, 49, 43]
        } else if dark {
            [255, 208, 57]
        } else {
            [255, 190, 0]
        };
        let mut paint = |x0: f64, x1: f64, y0, y1, alpha: [f64; 4]| {
            let alpha = if right {
                [alpha[3], alpha[2], alpha[1], alpha[0]]
            } else {
                alpha
            };
            let x = if right { 1920. - x1 } else { x0 };
            self.surround_gradient(
                Rect::new(x, y0, x1 - x0, y1 - y0),
                rgb,
                alpha.map(|a| opacity(a * level)),
            )
        };
        for segment in [
            (0., 180.),
            (16., 160.),
            (34., 111.),
            (54., 59.),
            (82., 29.),
            (120., 10.),
            (192., 0.),
        ]
        .windows(2)
        {
            let [(x0, a), (x1, b)] = *segment else {
                continue;
            };
            paint(x0, x1, 0., 480., [a, a, b, b])?;
        }
        for width in [(0., 1.), (90., 0.91), (250., 0.30), (370., 0.)].windows(2) {
            let [(x0, a), (x1, b)] = *width else { continue };
            for height in [
                (0., 166.),
                (10., 142.),
                (23., 79.),
                (38., 34.),
                (62., 11.),
                (102., 0.),
            ]
            .windows(2)
            {
                let [(y0, u), (y1, v)] = *height else {
                    continue;
                };
                paint(x0, x1, y0, y1, [a * u, a * v, b * v, b * u])?;
                paint(x0, x1, 480. - y1, 480. - y0, [a * v, a * u, b * u, b * v])?;
            }
        }
        Ok(())
    }

    fn draw_surround_header(&mut self, state: &ClusterUiState, ink: Ink) -> Result<()> {
        let gear = state
            .gear_text
            .as_deref()
            .unwrap_or("")
            .trim()
            .to_ascii_uppercase();
        let mut gear: String = gear.chars().take(2).collect();
        if matches!(gear.as_str(), "1" | "2" | "3" | "4" | "5" | "6" | "7" | "8") {
            gear.insert(0, 'D');
        }
        if !gear.is_empty() {
            self.gfx
                .rounded(Rect::new(LEFT, 36., 64., 44.), 0.95, 12, ink.text)?;
            self.draw_text(
                &gear,
                LEFT + 32.,
                58.,
                27.,
                if ink.dark { [22, 31, 41] } else { WHITE },
                Anchor::Center,
            )?;
        }
        let clock = state.center_clock_text.as_deref().unwrap_or("");
        self.draw_text(clock, LEFT + 85., 58., 30., ink.text, Anchor::Left)?;
        if state.ev_mode_valid && state.ev_mode_active {
            let width = self.measure_text(clock, 30., None)?.0;
            self.draw_text(
                "EV",
                LEFT + 111. + width,
                58.,
                28.,
                if ink.dark {
                    [106, 227, 179]
                } else {
                    [0, 101, 75]
                },
                Anchor::Left,
            )?;
        }

        Ok(())
    }

    fn draw_surround_speed(&mut self, state: &ClusterUiState, ink: Ink) -> Result<()> {
        self.draw_surround_header(state, ink)?;
        let shown = state
            .display_speed_kph
            .unwrap_or(state.speed_kph)
            .clamp(0., MAX_SPEED_KPH);
        let speed = display_speed(shown, self.is_metric).round_ties_even();
        let limit = display_speed(
            state.speed_limit_kph.unwrap_or(0).to_f64().unwrap_or(0.),
            self.is_metric,
        )
        .round_ties_even();
        let text = format!("{speed:.0}");
        let size = if text.len() <= 2 { 188. } else { 147. };
        let speed_color = if limit <= 0. || speed <= limit {
            ink.text
        } else if speed >= limit + display_speed(10., self.is_metric) {
            RED
        } else if ink.dark {
            [255, 190, 79]
        } else {
            [119, 64, 0]
        };
        self.draw_text(&text, LEFT - 5., 195., size, speed_color, Anchor::Left)?;
        let width = self.measure_text(&text, size, None)?.0;
        self.draw_text(
            speed_unit(self.is_metric),
            LEFT + width + 7.,
            183. + size * 0.36,
            25.,
            ink.muted,
            Anchor::Left,
        )?;
        if limit > 0. {
            let center = Point::new(LEFT + 35., 350.);
            self.gfx.circle(center, 35., RED)?;
            self.gfx.circle(center, 29., WHITE)?;
            self.draw_text(
                &format!("{limit:.0}"),
                center.x,
                center.y,
                if limit < 100. { 34. } else { 26. },
                [29, 34, 40],
                Anchor::Center,
            )?;
        }
        if let Some(cruise) = state
            .cruise_kph
            .filter(|_| state.cruise_display_state != CruiseDisplayState::Off)
        {
            let paused = state.cruise_display_state == CruiseDisplayState::Paused;
            let label = if paused {
                ink.label("대기", "Hold")
            } else {
                ink.label("설정", "Set")
            };
            self.draw_text(label, LEFT + 98., 350., 27., ink.muted, Anchor::Left)?;
            let cruise = display_speed(cruise.to_f64().unwrap_or(0.), self.is_metric);
            self.draw_text(
                &format!("{cruise:.0}"),
                LEFT + 290.,
                348.,
                54.,
                if paused { ink.muted } else { ink.accent },
                Anchor::Right,
            )?;
        }
        Ok(())
    }

    fn draw_surround_follow(&mut self, state: &ClusterUiState, ink: Ink) -> Result<()> {
        let lead = state.detected_vehicles.iter().find(|vehicle| {
            vehicle.primary
                && vehicle.label.eq_ignore_ascii_case("L1")
                && vehicle.longitudinal_m.is_finite()
                && vehicle.longitudinal_m > 0.
        });
        self.draw_text(
            ink.label("앞차 거리", "Lead distance"),
            RIGHT,
            165.,
            26.,
            ink.muted,
            Anchor::Right,
        )?;
        if let Some(lead) = lead {
            let formatted = format_radar_distance(lead.longitudinal_m, self.is_metric);
            if let Some((distance, unit)) = formatted.split_once(' ') {
                self.draw_text(unit, RIGHT, 256., 30., ink.muted, Anchor::Right)?;
                let width = self.measure_text(unit, 30., None)?.0;
                self.draw_text(
                    distance,
                    RIGHT - width - 12.,
                    231.,
                    100.,
                    ink.text,
                    Anchor::Right,
                )?;
            }
        } else {
            self.gfx
                .rounded(Rect::new(RIGHT - 57., 230., 57., 6.), 1., 12, ink.track)?;
        }
        if let Some(gap) = state.cruise_gap.filter(|gap| {
            (1..=4).contains(gap)
                && state.cruise_kph.is_some()
                && state.cruise_display_state != CruiseDisplayState::Off
        }) {
            self.draw_text(
                ink.label("차간 단계", "Set gap"),
                RIGHT - 165.,
                350.,
                26.,
                ink.muted,
                Anchor::Right,
            )?;
            for i in 0..4 {
                self.gfx.rounded(
                    Rect::new(RIGHT - 143. + 38. * f64::from(i), 344., 29., 12.),
                    1.,
                    12,
                    if i64::from(i) < gap {
                        ink.accent
                    } else {
                        ink.track
                    },
                )?;
            }
        }
        Ok(())
    }

    fn draw_surround_assist(
        &mut self,
        state: &ClusterUiState,
        ink: Ink,
        enhanced: bool,
    ) -> Result<()> {
        let wheel = state.assist_activity.map(|activity| activity.lateral);
        let speed = state.assist_activity.map(|activity| activity.longitudinal);
        if !enhanced && wheel != Some(true) && speed != Some(true) {
            if wheel.is_some() && state.cruise_display_state == CruiseDisplayState::Paused {
                self.draw_text(
                    ink.label("보조 대기", "Assist standby"),
                    RIGHT,
                    58.,
                    26.,
                    ink.muted,
                    Anchor::Right,
                )?;
            }
            return Ok(());
        }
        let mut x = RIGHT;
        for (active, steering, label) in [
            (speed, false, ink.label("가감속", "Speed")),
            (wheel, true, ink.label("조향", "Steering")),
        ] {
            if enhanced || active == Some(true) {
                self.draw_text(
                    label,
                    x,
                    58.,
                    27.,
                    if enhanced { ink.muted } else { ink.accent },
                    Anchor::Right,
                )?;
                x -= self.measure_text(label, 27., None)?.0 + 29.;
                self.draw_surround_assist_icon(x, steering, active, ink)?;
                x -= 52.;
            }
        }
        Ok(())
    }

    fn draw_surround_assist_icon(
        &mut self,
        x: f64,
        steering: bool,
        active: Option<bool>,
        ink: Ink,
    ) -> Result<()> {
        let Some(active) = active else {
            return self
                .gfx
                .rounded(Rect::new(x - 10., 56., 20., 4.), 1., 12, ink.muted);
        };
        let rgb = if active {
            ink.accent
        } else if ink.dark {
            [108, 125, 143]
        } else {
            [119, 133, 147]
        };
        let color = with_alpha(rgb, 255);
        let center = Point::new(x, 58.);
        let (start, end, y, dx, tip, width, radius) = if steering {
            (0., 360., 55., 15., Point::new(x, 73.), 4., 5.)
        } else {
            (145., 395., 67., 13., Point::new(x + 8., 49.), 3., 4.)
        };
        self.gfx.ring(Ring {
            center,
            inner: 14.,
            outer: 17.,
            start,
            end,
            segments: 36,
            color,
        })?;
        self.gfx
            .line(Point::new(x - dx, y), Point::new(x + dx, y), 3., color)?;
        self.gfx.line(center, tip, width, color)?;
        self.gfx.circle(center, radius, color)
    }

    fn draw_surround_command(&mut self, state: &ClusterUiState, ink: Ink) -> Result<()> {
        let Some(cue) = command_readout(state, ink.dark) else {
            return Ok(());
        };
        let label = match cue.kind {
            CommandKind::Coast => ink.label("타력", "Coast"),
            CommandKind::Accelerate => ink.label("가속", "Accel"),
            CommandKind::Decelerate => ink.label("감속", "Decel"),
        };
        let (mid, y) = (RIGHT - 101., 108.);
        self.draw_text(label, RIGHT - 218., y, 25., cue.color, Anchor::Right)?;
        self.gfx.rounded(
            Rect::new(mid - 101., y - 4., 202., 8.),
            1.,
            12,
            if ink.dark {
                [70, 85, 104]
            } else {
                [177, 187, 198]
            },
        )?;
        if cue.fraction != 0. {
            let extent = 11. + 90. * cue.fraction.abs();
            let start = if cue.fraction < 0. { mid - extent } else { mid };
            self.gfx
                .rounded(Rect::new(start, y - 6., extent, 12.), 1., 12, cue.color)?;
        }
        self.gfx
            .rounded(Rect::new(mid - 2., y - 10., 4., 20.), 1., 12, cue.color)
    }
}
