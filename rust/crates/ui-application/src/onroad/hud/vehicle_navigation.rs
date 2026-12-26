use super::style::{self, Anchor, Text};
use crate::{context::Context, paint::color, state::messages};
use openpilot_ui_framework::{draw::Draw, geometry::Rect, text::Font, Error};

#[derive(Default)]
pub(crate) struct VehicleHud {
    power: Option<f32>,
    sampled: f64,
    started: i64,
}

impl VehicleHud {
    pub fn paint(
        &mut self,
        context: &Context,
        draw: &mut dyn Draw,
        rect: Rect,
    ) -> Result<(), Error> {
        let now = (context.now_monotonic)();
        let started = context.ui.borrow().started_frame;
        let messages = context.messages.borrow();
        let topic = messages
            .state
            .topic("carState")
            .map_err(crate::Error::from)?;
        if !topic.valid
            || topic.receive_frame < started
            || !(0.0..=0.25).contains(&(now - topic.receive_time))
        {
            self.power = None;
            return Ok(());
        }
        let cs = messages::car_state(&messages.state)?;
        let mut y = f64::from(rect.y + rect.height) - 3.;
        let mut row = |label: &str, ink| {
            let result = style::text(
                draw,
                Text {
                    value: label,
                    position: [f64::from(rect.x + rect.width) - 3., y],
                    size: 24.,
                    font: Font::Display,
                    color: ink,
                    anchor: Anchor::RightBottom,
                    border: 1.7,
                    shadow: 2.,
                    y_offset: 0.,
                },
            );
            y -= 27.;
            result
        };
        let kw = cs.get_ev_drive_power_estimate_kw();
        if cs.get_ev_drive_power_estimate_valid() && kw.is_finite() {
            if self.power.is_none() || self.started != started || now - self.sampled >= 0.5 {
                self.power = Some(kw);
                self.started = started;
                self.sampled = now;
            }
            if let Some(kw) = self.power {
                let n = (-kw).round() as i32;
                let label = if n == 0 {
                    "0 kW".to_owned()
                } else {
                    format!("{n:+} kW")
                };
                row(
                    &label,
                    if kw > 0. {
                        color(255, 218, 64, 255)
                    } else if kw < 0. {
                        color(112, 255, 200, 255)
                    } else {
                        super::common::WHITE
                    },
                )?;
            }
        } else {
            self.power = None;
        }
        let ink = color(199, 125, 255, 230);
        let (lane, count) = (
            cs.get_vehicle_navi_current_lane(),
            cs.get_vehicle_navi_lane_count(),
        );
        if lane > 0 && lane <= count && count < 15 {
            row(&format!("차로 {lane}/{count}"), ink)?;
        }
        let junction = match cs.get_vehicle_navi_junction_type() {
            1 => "분기",
            2 => "합류",
            _ => "",
        };
        if !junction.is_empty() {
            let side = match cs.get_vehicle_navi_junction_side() {
                1 => "좌측 ",
                2 => "우측 ",
                _ => "",
            };
            row(
                &format!(
                    "{side}{junction} {:.0} m",
                    cs.get_vehicle_navi_junction_distance()
                ),
                ink,
            )?;
        }
        let turn = match cs.get_vehicle_navi_turn_info() {
            1 => "좌회전",
            2 => "우회전",
            3 => "좌측 분기",
            4 => "우측 분기",
            5 | 9 => "직진",
            6 => "요금소",
            7 => "유턴",
            8 => "도착",
            10 => "회전교차로",
            12 => "4시 방향 우회전",
            _ => "",
        };
        if cs.get_vehicle_navi_turn_info() == -1
            && cs.get_vehicle_navi_turn_source() == 1
            && cs.get_vehicle_navi_turn_display_type() == 0x45
            && (0.0..1000.0).contains(&cs.get_vehicle_navi_turn_notice_distance())
        {
            row(
                &format!(
                    "10시 방향 좌회전 {:.0} m",
                    cs.get_vehicle_navi_turn_notice_distance()
                ),
                ink,
            )?;
        } else if !turn.is_empty() {
            row(
                &format!("{turn} {:.0} m", cs.get_vehicle_navi_turn_distance()),
                ink,
            )?;
        }
        Ok(())
    }
}
