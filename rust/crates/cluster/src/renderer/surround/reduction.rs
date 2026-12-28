use super::{
    hud::{Ink, LEFT},
    ClusterUiRenderer, Result,
};
use crate::{
    config::{AMBER, BLUE, GREEN, RED},
    models::{ClusterUiState, CruiseDisplayState},
    renderer::{display::display_speed, with_alpha, Anchor, Point, Rect, StrokeStyle},
};
use num_traits::ToPrimitive;

const CHIP_TOP: f64 = 409.;
const CHIP_CENTER: f64 = 429.;

impl ClusterUiRenderer {
    #[expect(
        clippy::too_many_lines,
        reason = "Keep chip selection and its measured layout together"
    )]
    pub(super) fn draw_surround_reduction(
        &mut self,
        state: &ClusterUiState,
        ink: Ink,
    ) -> Result<()> {
        let x = self.draw_surround_slowdown(state, ink)?.unwrap_or(LEFT);
        let Some(speed) = state
            .navi_live
            .as_ref()
            .and_then(|navi| navi.speed.as_ref())
        else {
            return Ok(());
        };
        let distance = speed.sdi_distance_m.and_then(|v| v.to_f64());
        let limit = speed
            .sdi_speed_limit_kph
            .and_then(|v| v.to_f64())
            .unwrap_or(0.);
        let (label, distance, average, over, progress) = if let Some(distance) =
            distance.filter(|d| (0. ..=1000.).contains(d) && *d > 0. && limit > 0.)
        {
            (
                ink.label("카메라", "CAM"),
                distance,
                None,
                Some(state.speed_kph - limit),
                1. - distance / 1000.,
            )
        } else if let Some(distance) = speed
            .section_remaining_distance_m
            .filter(|d| speed.section_active && *d > 0.)
        {
            let limit = speed
                .section_speed_limit_kph
                .and_then(|v| v.to_f64())
                .unwrap_or(0.);
            let average = speed.section_average_kph.filter(|v| *v > 0.);
            let over = average.filter(|_| limit > 0.).map(|v| v - limit);
            (
                ink.label("구간", "SECTION"),
                distance,
                average,
                over,
                speed.section_progress.unwrap_or(0.),
            )
        } else {
            return Ok(());
        };
        let edge = match over {
            Some(over) if over >= 10. => RED,
            Some(over) if over > 0. => AMBER,
            _ if label == ink.label("카메라", "CAM") => BLUE,
            _ => ink.muted,
        };
        let distance = if distance >= 10_000. {
            format!("{:.0} km", distance / 1000.)
        } else if distance >= 1000. {
            format!("{:.1} km", distance / 1000.)
        } else {
            format!("{:.0} m", (distance / 10.).round_ties_even() * 10.)
        };
        let average = average.map(|value| format!("{} {value:.0}", ink.label("평균", "avg")));
        let label_width = self.measure_text(label, 18., Some(1.))?.0;
        let distance_width = self.measure_text(&distance, 24., Some(1.))?.0;
        let average_width = match &average {
            Some(text) => self.measure_text(text, 20., Some(1.))?.0 + 22.,
            None => 0.,
        };
        let width = label_width + distance_width + average_width + 58.;
        self.draw_surround_chip(x, width, edge, ink.dark)?;
        self.draw_text(label, x + 16., CHIP_CENTER, 18., ink.muted, Anchor::Left)?;
        let stroke = StrokeStyle {
            color: if ink.dark { [0, 0, 0, 255] } else { [255; 4] },
            width: 2,
            anchor: Anchor::Left,
            cache: true,
        };
        self.draw_text_with_stroke(
            &distance,
            x + 26. + label_width,
            CHIP_CENTER,
            24.,
            ink.text,
            stroke,
        )?;
        if let Some(average) = average {
            let x = x + 36. + label_width + distance_width;
            self.gfx.line(
                Point::new(x, CHIP_TOP + 11.),
                Point::new(x, CHIP_TOP + 29.),
                1.5,
                with_alpha(ink.muted, 140),
            )?;
            self.draw_text_with_stroke(&average, x + 12., CHIP_CENTER, 20., ink.text, stroke)?;
        }
        let track = Rect::new(x + 18., CHIP_TOP + 35., width - 36., 3.);
        self.gfx.rounded(track, 1., 8, with_alpha(ink.muted, 70))?;
        if progress > 0.01 {
            self.gfx.rounded(
                Rect {
                    width: track.width * progress.min(1.),
                    ..track
                },
                1.,
                8,
                with_alpha(edge, 230),
            )?;
        }
        Ok(())
    }

    fn draw_surround_slowdown(&mut self, state: &ClusterUiState, ink: Ink) -> Result<Option<f64>> {
        let override_speed = state.cruise_override_kph.filter(|v| {
            v.is_finite()
                && state.cruise_kph.is_some()
                && state.cruise_display_state != CruiseDisplayState::Off
        });
        let (label, value, edge) = if let Some(speed) = override_speed {
            let source = state
                .cruise_override_label
                .as_deref()
                .unwrap_or_default()
                .trim()
                .to_lowercase();
            let label = if ink.korean {
                korean_source(&source).chars().take(6).collect()
            } else {
                source.chars().take(8).collect::<String>()
            };
            let speed = display_speed(speed, self.is_metric);
            let edge = match state.cruise_override_color_mode {
                1 => GREEN,
                3 => [196, 160, 255],
                _ => AMBER,
            };
            (label, format!("{speed:.0}"), edge)
        } else if state.longitudinal_plan_should_stop && state.speed_kph > 3. {
            (ink.label("정지 예정", "STOP").into(), String::new(), AMBER)
        } else {
            return Ok(None);
        };
        if label.is_empty() {
            return Ok(None);
        }
        let label_width = self.measure_text(&label, 18., Some(1.))?.0;
        let value_width = if value.is_empty() {
            0.
        } else {
            self.measure_text(&value, 26., Some(1.))?.0 + 12.
        };
        let width = (label_width + value_width + 32.).max(96.);
        self.draw_surround_chip(LEFT, width, edge, ink.dark)?;
        self.draw_text(&label, LEFT + 16., CHIP_CENTER, 18., edge, Anchor::Left)?;
        if !value.is_empty() {
            self.draw_text(
                &value,
                LEFT + width - 16.,
                CHIP_CENTER,
                26.,
                edge,
                Anchor::Right,
            )?;
        }
        Ok(Some(LEFT + width + 10.))
    }

    fn draw_surround_chip(&mut self, x: f64, width: f64, edge: [u8; 3], dark: bool) -> Result<()> {
        let rect = Rect::new(x, CHIP_TOP, width, 40.);
        self.gfx.rounded(
            rect,
            1.,
            12,
            if dark {
                [0, 0, 0, 110]
            } else {
                [255, 255, 255, 200]
            },
        )?;
        self.gfx
            .rounded_lines(rect, 1., 12, 2., with_alpha(edge, 170))
    }
}

fn korean_source(source: &str) -> &str {
    match source {
        "curve" | "hda_curve" => "커브",
        "vturn" => "비전커브",
        "ramp" | "hda_ramp" => "램프",
        "turn" | "hda_atc" => "회전",
        "atc" => "ATC",
        "atc2" => "다음 안내",
        "fork" => "분기",
        "uturn" => "유턴",
        "cam" => "카메라",
        "section" => "구간단속",
        "bump" => "방지턱",
        "school" => "어린이",
        "police" => "경찰",
        "road" => "도로제한",
        "route" => "경로",
        "model" => "모델",
        "gas" => "가속",
        "eco" => "에코",
        "apply" => "감속",
        _ => source,
    }
}
