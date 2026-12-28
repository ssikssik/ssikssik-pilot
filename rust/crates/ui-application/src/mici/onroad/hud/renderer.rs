//! Active compact HUD composition from mici/onroad/hud_renderer.py (MIT):
//! the Wayon HUD (`wayon_hud.py`), the signal countdown, the eGPU badge,
//! the corner wordmarks and the OBD side column.
mod traffic;
use super::{
    badges,
    blind_spot::{self, BlindSpots},
    deceleration, obd,
    turn_intent::TurnIntent,
    wayon,
};
use crate::{
    context::Context,
    mici::onroad::torque_bar::TorqueBar,
    onroad::{hud::noo::NooHud, model_renderer::math},
    paint::{self, color, Image},
    state::{messages, Status},
};
use openpilot_messaging::state::Topic;
use openpilot_startup_ui::renderer::TextureOptions;
use openpilot_ui_framework::{
    animation::Filter,
    assets::Texture,
    canvas::Canvas,
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout::{self, float},
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};

/// `SET_SPEED_NA`.
const SET_SPEED_NA: f64 = 255.0;
type TrafficInfo = (String, String);

/// A left/right warning pair from one mirrored asset.
fn warning_pair(canvas: &mut Canvas, (width, height): (f64, f64)) -> Result<[Texture; 2], Error> {
    let path = "icons_mici/onroad/blind_spot_left.png";
    let size = (math::integer(width)?, math::integer(height)?);
    Ok([
        paint::texture(canvas, path, size)?,
        canvas.texture(
            path,
            TextureOptions {
                width: Some(size.0),
                height: Some(size.1),
                flip_x: true,
                ..Default::default()
            },
        )?,
    ])
}

/// Valid, alive and received during this drive.
fn fresh_topic(topic: &Topic, started_frame: i64) -> bool {
    topic.valid && topic.alive && topic.receive_frame >= started_frame
}

use crate::onroad::hud::common::{section_label, section_uses_control};

pub struct Hud {
    state: WidgetState,
    context: Context,
    traffic: Option<TrafficInfo>,
    traffic_cache: traffic::TrafficCache,
    cruise_set: bool,
    set_speed: f64,
    changed: f64,
    engaged: bool,
    top_icons: bool,
    status_timer_visible: bool,
    critical: bool,
    lane_position_visible: bool,
    side_labels_until: f64,
    started_frame: i64,
    torque_bar: TorqueBar,
    deceleration: deceleration::Badge,
    blind_spots: BlindSpots,
    speed_alpha: Filter,
    wheel_alpha: Filter,
    wheel_y: Filter,
    turn: TurnIntent,
    noo: NooHud,
    wheel: Texture,
    wheel_critical: Texture,
    exclamation: Texture,
    warnings: [Texture; 2],
    compact_warnings: [Texture; 2],
    jetson: Texture,
    vnavi: Texture,
    navi: Texture,
}
impl Hud {
    pub fn new(context: Context, canvas: &mut Canvas, fps: f64) -> Result<Self, Error> {
        let started_frame = context.ui.borrow().started_frame;
        Ok(Self {
            state: WidgetState::default(),
            traffic: None,
            traffic_cache: traffic::TrafficCache::default(),
            cruise_set: false,
            set_speed: SET_SPEED_NA,
            changed: 0.0,
            engaged: false,
            top_icons: true,
            status_timer_visible: false,
            critical: false,
            lane_position_visible: false,
            side_labels_until: 0.0,
            started_frame,
            torque_bar: TorqueBar::new(context.clone(), fps, false),
            deceleration: deceleration::Badge::default(),
            blind_spots: BlindSpots::new(fps, started_frame),
            speed_alpha: Filter::new(0.0, 0.1, fps),
            wheel_alpha: Filter::new(0.0, 0.05, fps),
            wheel_y: Filter::new(0.0, 0.1, fps),
            turn: TurnIntent::new(context.clone(), canvas, fps)?,
            noo: NooHud::default(),
            wheel: paint::texture(canvas, "icons_mici/wheel.png", (50, 50))?,
            wheel_critical: paint::texture(canvas, "icons_mici/wheel_critical.png", (50, 50))?,
            exclamation: paint::texture(canvas, "icons_mici/exclamation_point.png", (9, 44))?,
            warnings: warning_pair(canvas, blind_spot::NORMAL_SIZE)?,
            compact_warnings: warning_pair(canvas, blind_spot::COMPACT_SIZE)?,
            jetson: canvas.texture("icons_mici/onroad/jetson_wordmark.png", Default::default())?,
            vnavi: canvas.texture("icons_mici/onroad/vnavi_wordmark.png", Default::default())?,
            navi: canvas.texture("icons_mici/onroad/navi_wordmark.png", Default::default())?,
            context,
        })
    }
    pub fn set_wheel_critical_icon(&mut self, critical: bool) {
        self.critical = critical;
    }
    pub fn set_status_timer_visible(&mut self, visible: bool) {
        self.status_timer_visible = visible;
    }
    pub fn set_can_draw_top_icons(&mut self, enabled: bool) {
        self.top_icons = enabled;
    }
    /// Guidance with `ShowLanePosition` is shown: the blind-spot warnings
    /// use their compact layout beside the lane label.
    pub fn set_lane_position_visible(&mut self, visible: bool) {
        self.lane_position_visible = visible;
    }
    pub fn drawing_top_icons(&self) -> bool {
        self.speed_alpha.x > 1e-2
    }
    /// `WayonHud.reset`.
    fn reset(&mut self, started_frame: i64) {
        self.deceleration.reset();
        self.blind_spots.reset(started_frame);
        self.speed_alpha.x = 0.0;
        self.wheel_alpha.x = 0.0;
        self.wheel_y.x = 0.0;
        self.torque_bar.clear();
        self.torque_bar.lateral_active = false;
        self.started_frame = started_frame;
    }

    /// `WayonHud.draw`.
    fn wayon(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<(), Error> {
        let rect = self.state.rect;
        let (started, started_frame, disengaged, metric) = {
            let ui = self.context.ui.borrow();
            (
                ui.started,
                ui.started_frame,
                ui.status == Status::Disengaged,
                ui.realtime.value.is_metric,
            )
        };
        if self.started_frame != started_frame {
            self.reset(started_frame);
        }
        let (fresh, lateral_active, angle, drive_mode) = {
            let messages = self.context.messages.borrow();
            let sm = &messages.state;
            let car_topic = sm.topic("carState").map_err(crate::Error::from)?;
            let fresh = started
                && fresh_topic(car_topic, started_frame)
                && fresh_topic(
                    sm.topic("selfdriveState").map_err(crate::Error::from)?,
                    started_frame,
                );
            let car = messages::car_state(sm)?;
            // ssikssik can steer with ACC disabled; preserve its
            // active-steering indication.
            let lateral_active = fresh
                && fresh_topic(
                    sm.topic("carControl").map_err(crate::Error::from)?,
                    started_frame,
                )
                && messages::car_control(sm)?.get_lat_active();
            let angle = if fresh {
                -car.get_steering_angle_deg()
            } else {
                0.0
            };
            let drive_mode = if fresh && car.get_can_valid() && car.get_vehicle_drive_mode_fresh() {
                car.get_vehicle_drive_mode().ok()
            } else {
                None
            };
            (fresh, lateral_active, angle, drive_mode)
        };
        self.update_blind_spots()?;
        self.torque_bar.lateral_active = lateral_active;
        let elapsed = frame.now - self.changed;
        let plan = wayon::plan(wayon::Inputs {
            fresh,
            lateral_active,
            status_timer: self.status_timer_visible,
            critical: self.critical,
            top_icons: self.top_icons,
            set_speed_recent: self.cruise_set
                && self.engaged
                && (0.0..wayon::SET_SPEED_SECONDS).contains(&elapsed),
            disengaged,
            left_blind_spot: self.blind_spots.left_visible(),
            blind_spot: self.blind_spots.detected(),
        });
        if plan.bottom_clear {
            self.torque_bar.set_rect(rect);
            self.torque_bar.render(frame, draw)?;
        } else {
            self.torque_bar.clear();
        }
        // Warnings/timers take this space immediately, not after a fade-out.
        match plan.set_speed {
            Some(show) => {
                self.speed_alpha.update(f64::from(u8::from(show)));
            }
            None => self.speed_alpha.x = 0.0,
        }
        if self.drawing_top_icons() {
            self.draw_set_speed(draw, metric)?;
        }
        let verdict = if plan.deceleration {
            let now = (self.context.now_monotonic)();
            deceleration::selected(&self.context.messages.borrow().state, started_frame, now)?
        } else {
            None
        };
        self.deceleration
            .draw(draw, rect, verdict.as_ref(), frame.now)?;
        if plan.drive_mode {
            if let Some(mode) = drive_mode {
                badges::draw_drive_mode(draw, rect, mode)?;
            }
        }
        if plan.blind_spots {
            let textures = if self.lane_position_visible {
                self.compact_warnings
            } else {
                self.warnings
            };
            for icon in self.blind_spots.icons(rect, self.lane_position_visible) {
                let texture = textures[usize::from(!icon.left)];
                paint::image(
                    draw,
                    Image {
                        texture,
                        rect: Rect {
                            x: float(icon.x),
                            y: float(icon.y),
                            width: texture.width,
                            height: texture.height,
                        },
                        tint: color(255, 255, 255, math::byte(255.0 * icon.alpha)?),
                        origin: Point::default(),
                        rotation: 0.0,
                    },
                )?;
            }
        }
        // The original Wayon icons replace the ordinary wheel; critical
        // warnings win.
        self.wheel_alpha.update(plan.wheel_alpha);
        self.wheel_y.update(plan.wheel_y);
        if !plan.wheel {
            return Ok(());
        }
        let wheel = if self.critical {
            self.wheel_critical
        } else {
            self.wheel
        };
        let (x, y) = wayon::wheel_center(rect, self.wheel_y.x);
        if plan.turn_intent {
            self.turn.set_rect(Rect {
                x: float(x - 50.0),
                y: float(y - 50.0),
                width: 100.0,
                height: 100.0,
            });
            self.turn.render(frame, draw)?;
        }
        let alpha = math::byte(self.wheel_alpha.x)?;
        paint::image(
            draw,
            Image {
                texture: wheel,
                rect: Rect {
                    x: float(x),
                    y: float(y),
                    width: wheel.width,
                    height: wheel.height,
                },
                tint: if plan.green {
                    color(0, 255, 0, alpha)
                } else {
                    color(255, 255, 255, alpha)
                },
                origin: Point { x: 25.0, y: 25.0 },
                rotation: angle,
            },
        )?;
        if self.critical {
            paint::image(
                draw,
                Image {
                    texture: self.exclamation,
                    rect: Rect {
                        x: float(x + 30.5),
                        y: float(y - 22.0),
                        width: self.exclamation.width,
                        height: self.exclamation.height,
                    },
                    tint: color(255, 255, 255, 255),
                    origin: Point::default(),
                    rotation: 0.0,
                },
            )?;
        }
        Ok(())
    }

    /// `WayonHud._draw_set_speed`: the MAX speed over a dark radial glow.
    fn draw_set_speed(&self, draw: &mut dyn Draw, metric: bool) -> Result<(), Error> {
        let rect = self.state.rect;
        let (x, y) = (f64::from(rect.x), f64::from(rect.y));
        let alpha = self.speed_alpha.x;
        let text = wayon::set_speed_text(self.set_speed, metric);
        let measured = text_layout::measure(draw, Font::Display, &text, 112.0, 0.0);
        let size = wayon::set_speed_size(f64::from(measured.x));
        draw.circle_gradient(
            Point {
                x: float(x + 81.0),
                y: float(y + 81.0),
            },
            81.0,
            [
                color(0, 0, 0, math::byte(127.0 * alpha)?),
                color(0, 0, 0, 0),
            ],
        )?;
        let tint = color(255, 255, 255, math::byte(230.0 * alpha)?);
        paint::text(
            draw,
            Point {
                x: float(x + 17.0),
                y: float(y - 4.0),
            },
            paint::Text {
                value: &text,
                font: Font::Display,
                size,
                color: tint,
                spacing: 0.0,
            },
        )?;
        paint::text(
            draw,
            Point {
                x: float(x + 25.0),
                y: float(y + 109.0),
            },
            paint::Text {
                value: &self.context.tr("MAX"),
                font: Font::SemiBold,
                size: 36.0,
                color: tint,
                spacing: 0.0,
            },
        )
    }

    fn parallax_status(&self, draw: &mut dyn Draw, rect: Rect) -> Result<(), Error> {
        use crate::onroad::hud::style::{self, Anchor, Text};
        let ui = self.context.ui.borrow();
        if self.critical || !ui.started { return Ok(()); }
        let messages = self.context.messages.borrow();
        let sm = &messages.state;
        if !fresh_topic(sm.topic("carState").map_err(crate::Error::from)?, ui.started_frame) {
            return Ok(());
        }
        let car = messages::car_state(sm)?;
        let section = car.get_parallax_auto_state();
        let active = section_uses_control(section)
            && fresh_topic(sm.topic("carControl").map_err(crate::Error::from)?, ui.started_frame)
            && messages::car_control(sm)?.get_actuators().map_err(crate::Error::from)?.get_parallax_active();
        let hold;
        let label = if car.get_brake_hold_active() || car.get_soft_hold_active() != 0 {
            let brake = car.get_brake_hold_active();
            hold = self.context.tr(if brake { "brake hold" } else { "soft hold" });
            Some((hold.as_str(), if brake { [255, 0, 0] } else { [255, 165, 0] }))
        } else {
            section_label(section, active, car.get_carrot_cruise() > 0)
        };
        let Some((value, [r, g, b])) = label else {
            return Ok(());
        };
        style::text(draw, Text {
            value,
            position: [f64::from(rect.x + rect.width * 0.5), f64::from(rect.y + 30.)],
            size: 21.,
            color: color(r, g, b, 230),
            font: Font::Display,
            anchor: Anchor::Center,
            border: 1.,
            shadow: 4.,
            y_offset: 0.,
        })
    }

    /// `BlindSpotIndicators.update`. BSM only needs fresh carState; loss of
    /// the model/control stream must not hide it. The HUD render calls it;
    /// views that skip the HUD but keep the corner badges (NewUi 2 clock,
    /// 3 robot) call it before `draw_corner_badges`, as
    /// `WayonHud.corner_badge_opacity` does.
    pub fn update_blind_spots(&mut self) -> Result<(), Error> {
        let (started, started_frame) = {
            let ui = self.context.ui.borrow();
            (ui.started, ui.started_frame)
        };
        let sample = {
            let messages = self.context.messages.borrow();
            let sm = &messages.state;
            let topic = sm.topic("carState").map_err(crate::Error::from)?;
            if started && topic.receive_frame > 0 && fresh_topic(topic, started_frame) {
                let car = messages::car_state(sm)?;
                Some((car.get_left_blindspot(), car.get_right_blindspot()))
            } else {
                None
            }
        };
        self.blind_spots.update(started_frame, sample);
        Ok(())
    }

    /// The fade the right blind-spot warning imposes on the corner badges.
    pub fn corner_badge_opacity(&self) -> f64 {
        self.blind_spots.corner_badge_opacity()
    }

    pub fn refresh_noo(&mut self) {
        self.noo.refresh(&self.context);
    }

    /// Stack navigation, model and NOO badges and reserve their full height for OBD.
    pub fn draw_corner_badges(
        &self,
        rect: Rect,
        alert: bool,
        draw: &mut dyn Draw,
    ) -> Result<f64, Error> {
        let ui = self.context.ui.borrow();
        if !ui.started {
            return Ok(0.0);
        }
        let opacity = self.corner_badge_opacity();
        if alert || self.status_timer_visible || opacity <= 0.0 {
            return Ok(0.0);
        }
        let navigation = badges::navigation_status(&self.context.messages.borrow().state)?
            .map(|status| match status {
                badges::Navigation::External => (self.navi, badges::NAVI_COLOR),
                badges::Navigation::Vehicle => (self.vnavi, badges::VNAVI_COLOR),
            });
        badges::draw_stack(
            draw,
            rect,
            opacity,
            navigation,
            self.jetson,
            &ui.slow,
            self.noo.colors(),
        )
    }

    /// Start the `SIDE_LABEL_SEC` labels. False when they are already up,
    /// so a tap then does its normal job.
    pub fn show_side_labels(&mut self) -> bool {
        let now = (self.context.now_monotonic)();
        if now < self.side_labels_until {
            return false;
        }
        self.side_labels_until = now + obd::SIDE_LABEL_SEC;
        true
    }

    /// `draw_obd_tires_side`: battery and tire readings along the right
    /// edge, above the corner badges.
    pub fn draw_obd_side(
        &self,
        rect: Rect,
        badge_height: f64,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        {
            let ui = self.context.ui.borrow();
            if !(ui.started && ui.slow.obd_ble_dongle) {
                return Ok(());
            }
        }
        let now = (self.context.now_monotonic)();
        let rows = {
            let messages = self.context.messages.borrow();
            obd::side_rows(&messages.state, now)?
        };
        if rows.is_empty() {
            return Ok(());
        }
        // OBD readings are drawn last. Keep them above the compact icon
        // throughout its fade.
        let mut badge_height = badge_height;
        if self.lane_position_visible && self.corner_badge_opacity() < 1.0 {
            badge_height =
                badge_height.max(f64::from(rect.height).trunc() - blind_spot::COMPACT_TOP + 4.0);
        }
        obd::draw_rows(
            draw,
            rect,
            badge_height,
            &rows,
            now < self.side_labels_until,
        )
    }
}
impl Widget for Hud {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn update(&mut self, frame: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        // Expiry/colour changes are evaluated on every UI frame.
        self.traffic = self.traffic_info()?;
        let messages = self.context.messages.borrow();
        if messages
            .state
            .topic("carState")
            .map_err(crate::Error::from)?
            .receive_frame
            < self.context.ui.borrow().started_frame
        {
            self.cruise_set = false;
            self.set_speed = SET_SPEED_NA;
            return Ok(());
        }
        let car = messages::car_state(&messages.state)?;
        let controls = messages::controls_state(&messages.state)?;
        let cruise_cluster = f64::from(car.get_v_cruise_cluster());
        let set_speed = if cruise_cluster == 0.0 {
            f64::from(controls.get_deprecated().get_v_cruise())
        } else {
            cruise_cluster
        };
        let engaged = messages::selfdrive_state(&messages.state)?.get_enabled();
        if engaged && (set_speed != self.set_speed || !self.engaged) {
            self.changed = frame.now;
        }
        self.engaged = engaged;
        self.set_speed = set_speed;
        self.cruise_set = set_speed > 0.0 && set_speed < SET_SPEED_NA;
        Ok(())
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        self.wayon(frame, draw)?;
        let rect = self.state.rect;
        if self.top_icons || self.status_timer_visible {
            self.traffic(
                draw,
                [
                    (f64::from(rect.x) + 212.0).trunc(),
                    (f64::from(rect.y) + 40.0).trunc(),
                ],
            )?;
        }
        if self.top_icons && !self.status_timer_visible {
            self.parallax_status(draw, rect)?;
        }
        Ok(RenderResult::None)
    }
}
