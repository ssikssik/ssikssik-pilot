mod bookmark;
mod border;
mod horn;
use crate::{
    context::Context,
    mici::onroad as compact,
    onroad,
    paint::{self, color},
    params::Read,
    state::{messages, Status},
};
use num_traits::ToPrimitive;
use openpilot_msgq::VisionStream;
use openpilot_ui_framework::{
    assets::Texture,
    canvas::Canvas,
    draw::{Draw, RoundedOutline},
    geometry::{MouseEvent, Point, Rect},
    text::Font,
    text_layout::{float, Horizontal, Vertical},
    unified_label::UnifiedLabel,
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};
use std::{
    cell::{Cell, RefCell},
    rc::Rc,
};
enum Model {
    Big(Box<onroad::model_renderer::ModelRenderer>),
    Compact(Box<compact::model_renderer::ModelRenderer>),
}
impl Model {
    fn overlay_state(&mut self, state: crate::overlay_state::Shared) {
        match self {
            Self::Big(widget) => widget.set_overlay_state(state),
            Self::Compact(widget) => widget.set_overlay_state(state),
        }
    }
    fn transform(&mut self, matrix: onroad::calibration::Matrix) {
        match self {
            Self::Big(widget) => widget.set_transform(matrix),
            Self::Compact(widget) => widget.set_transform(matrix),
        }
    }
    fn widget(&mut self) -> &mut dyn Widget {
        match self {
            Self::Big(widget) => widget.as_mut(),
            Self::Compact(widget) => widget.as_mut(),
        }
    }
}
enum Hud {
    Big(Box<onroad::hud::Hud>),
    Compact(Box<compact::hud::Hud>),
}
impl Hud {
    fn overlay_state(&mut self, state: crate::overlay_state::Shared) {
        match self {
            Self::Big(widget) => widget.set_overlay_state(state),
            // The Wayon HUD is redrawn every frame, without a cached layer.
            Self::Compact(_) => {}
        }
    }
    fn widget(&mut self) -> &mut dyn Widget {
        match self {
            Self::Big(widget) => widget.as_mut(),
            Self::Compact(widget) => widget.as_mut(),
        }
    }
}
enum Alerts {
    Big(Box<onroad::alert::Alerts>),
    Compact(Box<compact::alert::Alerts>),
}
impl Alerts {
    fn widget(&mut self) -> &mut dyn Widget {
        match self {
            Self::Big(widget) => widget.as_mut(),
            Self::Compact(widget) => widget.as_mut(),
        }
    }
}
enum Driver {
    Big(Box<onroad::driver_preview::DriverPreview>),
    Compact(Box<compact::wayon_driver_preview::WayonDriverPreview>),
}
impl Driver {
    fn draw_onroad(
        &mut self,
        parent: Rect,
        alert_visible: bool,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<bool, crate::Error> {
        match self {
            Self::Big(driver) => driver.draw_onroad(parent, alert_visible, now, draw),
            Self::Compact(driver) => driver.draw_onroad(parent, alert_visible, now, draw),
        }
    }
}
pub struct Road {
    overlay_state: crate::overlay_state::Shared,
    state: WidgetState,
    context: Context,
    pub camera: onroad::camera::CameraView,
    calibration: onroad::calibration::Calibration,
    model: Model,
    hud: Hud,
    alerts: Alerts,
    driver: Driver,
    navigation: Option<compact::navigation::Navigation>,
    clock: Option<compact::clock_face::ClockFace>,
    robot: Option<compact::robot_face::RobotFace>,
    mochi: Option<compact::mochi::MochiScreensaver>,
    bookmark: Option<bookmark::BookmarkIcon>,
    reality: Option<compact::reality_view::RealityView>,
    /// The Reality View is drawn in place of the camera.
    reality_shown: bool,
    /// A finger turns it: the screens must not scroll.
    reality_swiping: Rc<Cell<bool>>,
    /// Last frame was settled on this screen while onroad (the side
    /// column label trigger).
    side_shown: bool,
    fade: Option<Texture>,
    label: UnifiedLabel,
    pub suppress_camera: bool,
    recording: Rc<Cell<bool>>,
    plot_mode: i32,
    plot_next: f64,
    publisher: openpilot_messaging::runtime::PubMaster,
    border_params: crate::cache::TimedCache<border::Parameters>,
    nav_map: onroad::nav_map::NavMap,
    diagnostics: Option<crate::render_diagnostics::RenderDiagnostics>,
}
impl Road {
    pub fn new(
        context: Context,
        canvas: &mut Canvas,
        recording: Rc<Cell<bool>>,
    ) -> Result<Self, Error> {
        Self::with_camera(context, canvas, recording, "camerad")
    }
    pub fn with_camera(
        context: Context,
        canvas: &mut Canvas,
        recording: Rc<Cell<bool>>,
        name: &str,
    ) -> Result<Self, Error> {
        let big = context.big;
        let fps = context.target_fps();
        let mut camera = onroad::camera::CameraView::new(
            context.clone(),
            onroad::camera::Config {
                name: name.into(),
                stream: VisionStream::Road,
                compact: !big,
            },
            canvas,
        )?;
        camera.background = Some(if big {
            color(0x12, 0x28, 0x39, 255)
        } else {
            color(0, 0, 0, 255)
        });
        let (mut model, mut hud, alerts) = if big {
            (
                Model::Big(Box::new(onroad::model_renderer::ModelRenderer::new(
                    context.clone(),
                )?)),
                Hud::Big(Box::new(onroad::hud::Hud::new(context.clone(), canvas)?)),
                Alerts::Big(Box::new(onroad::alert::Alerts::new(context.clone()))),
            )
        } else {
            (
                Model::Compact(Box::new(compact::model_renderer::ModelRenderer::new(
                    context.clone(),
                )?)),
                Hud::Compact(Box::new(compact::hud::Hud::new(
                    context.clone(),
                    canvas,
                    fps,
                )?)),
                Alerts::Compact(Box::new(compact::alert::Alerts::new(
                    context.clone(),
                    canvas,
                    fps,
                )?)),
            )
        };
        let overlay_state = Rc::new(RefCell::new(crate::overlay_state::State::new(big)));
        model.overlay_state(overlay_state.clone());
        hud.overlay_state(overlay_state.clone());
        let mut label = UnifiedLabel::new("");
        label.size = 54.0;
        label.font = Font::Display;
        label.color = color(255, 255, 255, 229);
        label.horizontal = Horizontal::Center;
        label.vertical = Vertical::Middle;
        Ok(Self {
            overlay_state,
            state: WidgetState::default(),
            calibration: Default::default(),
            camera,
            model,
            hud,
            alerts,
            driver: if big {
                Driver::Big(Box::new(onroad::driver_preview::DriverPreview::new(
                    context.clone(),
                    canvas,
                    name,
                )?))
            } else {
                Driver::Compact(Box::new(
                    compact::wayon_driver_preview::WayonDriverPreview::new(
                        context.clone(),
                        canvas,
                        fps,
                    )?,
                ))
            },
            navigation: (!big).then(|| compact::navigation::Navigation::new(context.clone())),
            clock: if big {
                None
            } else {
                Some(compact::clock_face::ClockFace::new(canvas, fps)?)
            },
            robot: if big {
                None
            } else {
                Some(compact::robot_face::RobotFace::new(canvas)?)
            },
            mochi: (!big).then(|| compact::mochi::MochiScreensaver::new((context.now_monotonic)())),
            bookmark: if big {
                None
            } else {
                Some(bookmark::BookmarkIcon::new(canvas, fps)?)
            },
            reality: (!big).then(|| compact::reality_view::RealityView::new(fps)),
            reality_shown: false,
            reality_swiping: Rc::default(),
            side_shown: false,
            fade: if big {
                None
            } else {
                Some(canvas.texture("icons_mici/onroad/onroad_fade.png", Default::default())?)
            },
            context,
            suppress_camera: false,
            recording,
            label,
            plot_mode: 0,
            plot_next: 0.0,
            publisher: openpilot_messaging::runtime::PubMaster::for_runtime(&["uiDebug"])
                .map_err(|error| Error::Io(std::io::Error::other(error)))?,
            border_params: crate::cache::TimedCache::new(border::Parameters::default()),
            nav_map: onroad::nav_map::NavMap::new(),
            diagnostics: if big {
                Some(crate::render_diagnostics::RenderDiagnostics::new("ui")?)
            } else {
                None
            },
        })
    }
    pub fn set_cluster_hud_connected(&mut self, connected: bool, show_camera: bool) {
        self.suppress_camera = connected && !show_camera;
    }
    pub fn is_swiping_left(&self) -> bool {
        self.bookmark
            .as_ref()
            .is_some_and(bookmark::BookmarkIcon::is_swiping_left)
    }
    pub fn reality_swiping(&self) -> Rc<Cell<bool>> {
        self.reality_swiping.clone()
    }
    pub fn road_view_mode(&self) -> Result<i32, crate::Error> {
        let ui = self.context.ui.borrow();
        Ok(if ui.started {
            ui.slow.show_model_view.clamp(0, 3)
        } else {
            0
        })
    }
    fn switch(&mut self) -> Result<(), Error> {
        let sm = self.context.messages.borrow();
        let wide = self
            .camera
            .available_streams
            .contains(&VisionStream::WideRoad);
        let experimental = messages::selfdrive_state(&sm.state)?.get_experimental_mode();
        let speed = f64::from(messages::car_state(&sm.state)?.get_v_ego());
        let target = if experimental && wide {
            let (low, high) = if self.context.big {
                (10.0, 15.0)
            } else {
                (5.0, 10.0)
            };
            if speed < low {
                VisionStream::WideRoad
            } else if speed > high {
                VisionStream::Road
            } else {
                self.camera.stream()
            }
        } else {
            VisionStream::Road
        };
        self.camera.switch_stream(target)
    }
    fn render_child(
        widget: &mut dyn Widget,
        rect: Rect,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        widget.set_rect(rect);
        widget.render(frame, draw)?;
        Ok(())
    }
}
impl Widget for Road {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn update(&mut self, _: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        let ui = self.context.ui.borrow();
        let korean = !self.context.big && crate::mici::korean(&self.context);
        self.label.text = match (ui.panda_type == 0, ui.ignition && !ui.started, korean) {
            (true, _, true) => "시스템 시작 중",
            (true, _, false) => "system booting",
            (_, true, true) => "시작할 수 없습니다\n알림을 확인하세요",
            (_, true, false) if self.context.big => "openpilot can't start\ncheck alerts",
            (_, true, false) => "ssikssik pilot can't start\ncheck alerts",
            (_, _, true) => "씩씩파일럿을 사용하려면\n시동을 켜세요",
            (_, _, false) if self.context.big => "start the car to\nuse openpilot",
            (_, _, false) => "start the car to\nuse ssikssik pilot",
        }
        .to_owned()
        .into();
        Ok(())
    }
    fn mouse_press(&mut self, _: Point, _: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        if let Hud::Big(hud) = &self.hud {
            if !hud.user_interacting() {
                if let Some(callback) = self.state.click.as_mut() {
                    callback();
                }
            }
        }
        Ok(())
    }
    fn mouse_event(
        &mut self,
        event: MouseEvent,
        frame: &Frame<'_>,
        _: &mut dyn Draw,
    ) -> Result<(), Error> {
        if let Some(mochi) = &mut self.mochi {
            mochi.handle_mouse_event(&self.context, event);
        }
        if let Some(bookmark) = &mut self.bookmark {
            let started = self.context.ui.borrow().started;
            if bookmark.handle_mouse_event(started, event, frame.now) {
                self.context.actions.push(crate::context::Action::Bookmark);
            }
        }
        if let Some(reality) = &mut self.reality {
            let gestures = self
                .mochi
                .as_ref()
                .is_some_and(|mochi| mochi.gestures_enabled(&self.context));
            if self.reality_shown && !gestures {
                let time = (self.context.now_monotonic)();
                reality.mouse_event(event, self.state.rect, time);
            } else {
                reality.touched_without_view(event);
            }
            self.reality_swiping.set(reality.swiping());
        }
        Ok(())
    }
    fn mouse_release(
        &mut self,
        _: Point,
        frame: &Frame<'_>,
        _: &mut dyn Draw,
    ) -> Result<(), Error> {
        if !self.context.big {
            if self
                .mochi
                .as_ref()
                .is_some_and(|mochi| mochi.gestures_enabled(&self.context))
            {
                return Ok(());
            }
            if self
                .bookmark
                .as_mut()
                .is_some_and(bookmark::BookmarkIcon::interacting)
            {
                return Ok(());
            }
            if self.reality.as_ref().is_some_and(|view| view.swiped()) {
                return Ok(());
            }
            // With the OBD dongle connected the first tap names the side
            // numbers for 5 s and stays here; a tap while they show (or
            // without the dongle) goes home as before.
            if let Hud::Compact(hud) = &mut self.hud {
                let connected = {
                    let ui = self.context.ui.borrow();
                    let messages = self.context.messages.borrow();
                    ui.started
                        && ui.slow.obd_ble_dongle
                        && messages
                            .state
                            .topic("obdData")
                            .map_err(crate::Error::from)?
                            .alive
                        && messages::obd_data(&messages.state)?.get_connected()
                };
                if connected && hud.show_side_labels() {
                    return Ok(());
                }
            }
            self.state.release(frame.now);
        }
        Ok(())
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        let now = (self.context.now_monotonic)();
        if now >= self.plot_next {
            self.plot_next = now + 2.0;
            self.plot_mode = self
                .context
                .params
                .integer("ShowPlotMode")
                .unwrap_or(0)
                .clamp(0, 255);
        }
        let big = self.context.big;
        let started = self.context.ui.borrow().started;
        if big && !started {
            return Ok(RenderResult::None);
        }
        let elapsed = std::time::Instant::now();
        let mut timing = self.diagnostics.take();
        if let Some(timing) = &mut timing {
            timing.start();
        }
        let rect = self.state.rect;
        let content = if big {
            Rect {
                x: float(f64::from(rect.x) + 30.0),
                y: float(f64::from(rect.y) + 30.0),
                width: rect.width - 60.0,
                height: rect.height - 60.0,
            }
        } else {
            // The Wayon screen uses the whole view.
            rect
        };
        if !self.suppress_camera {
            self.switch()?;
            self.calibration.update(&self.context)?;
        }
        draw.scissor(Some(Rect {
            x: content.x.trunc(),
            y: content.y.trunc(),
            width: content.width.trunc(),
            height: content.height.trunc(),
        }))?;
        let mode = if big { 0 } else { self.road_view_mode()? };
        // The compact alert presentation reads NewUi, so it runs before the
        // camera: the clock switch and the alert layer share this frame's mode.
        let compact_alerts = match &mut self.alerts {
            Alerts::Compact(alerts) => Some((
                alerts.will_render()?,
                alerts.timer_visible(),
                alerts.new_ui_mode(),
            )),
            Alerts::Big(_) => None,
        };
        // NewUi 2/3: a clock or a robot face replaces the camera, model and HUD
        // while onroad; alerts still draw on top.
        let robot = self.robot.is_some()
            && compact_alerts
                .as_ref()
                .is_some_and(|(_, _, new_ui)| compact::robot_face::replaces_view(started, *new_ui));
        let clock = robot
            || (self.clock.is_some()
                && compact_alerts.as_ref().is_some_and(|(_, _, new_ui)| {
                    compact::clock_face::replaces_view(started, *new_ui)
                }));
        let reality_shown = match &mut self.reality {
            Some(reality) if !clock && !self.suppress_camera => {
                reality.ready(&self.context, now)?
            }
            _ => false,
        };
        self.reality_shown = reality_shown;
        let mut values = [0.0; 6];
        let mut measure =
            |index: usize, run: &mut dyn FnMut() -> Result<(), Error>| -> Result<(), Error> {
                let start = std::time::Instant::now();
                let result = match &mut timing {
                    Some(timing) => timing
                        .call(
                            ["camera", "model", "driver_state", "hud", "alert", "border"][index],
                            || run().map_err(crate::Error::from),
                        )
                        .map_err(Error::from),
                    None => run(),
                };
                values[index] += start.elapsed().as_secs_f64() * 1000.0;
                result
            };
        measure(0, &mut || {
            if clock {
                // Like the source, the face fills the whole view (its
                // content rect), not the narrower camera area.
                draw.scissor(Some(Rect {
                    x: rect.x.trunc(),
                    y: rect.y.trunc(),
                    width: rect.width.trunc(),
                    height: rect.height.trunc(),
                }))?;
                if robot {
                    if let Some(face) = &mut self.robot {
                        face.render(&self.context, rect, draw)?;
                    }
                } else if let Some(face) = &mut self.clock {
                    face.render(&self.context, rect, draw)?;
                }
            } else if let (true, Some(reality)) = (reality_shown, &mut self.reality) {
                reality.draw(content, frame.dt, draw)?;
            } else if self.suppress_camera || matches!(mode, 2 | 3) {
                draw.rounded(content, 0.0, color(0, 0, 0, 255))?;
                if !self.suppress_camera && mode == 2 {
                    let speed = f64::from(
                        messages::car_state(&self.context.messages.borrow().state)?.get_v_ego(),
                    );
                    let (_, model) =
                        self.calibration
                            .matrices(content, self.camera.stream(), speed, big)?;
                    self.model.transform(model);
                }
            } else {
                self.camera.prepare(frame, draw)?;
                if self.camera.frame().is_some() {
                    let speed = f64::from(
                        messages::car_state(&self.context.messages.borrow().state)?.get_v_ego(),
                    );
                    let (camera, model) =
                        self.calibration
                            .matrices(content, self.camera.stream(), speed, big)?;
                    self.camera.transform = onroad::camera::Transform::Matrix(camera);
                    self.model.transform(model);
                }
                Self::render_child(
                    &mut self.camera,
                    if big { rect } else { content },
                    frame,
                    draw,
                )?;
            }
            Ok(())
        })?;
        self.overlay_state.borrow_mut().update(
            &self.context.ui.borrow(),
            &self.context.messages.borrow().state,
            self.camera.overlay_camera(),
            if big {
                crate::overlay_state::Mode::Large(self.suppress_camera)
            } else {
                // The Reality View is none of the layouts.
                let layout = if reality_shown { -1 } else { mode };
                crate::overlay_state::Mode::Compact((self.suppress_camera, layout))
            },
            !frame.events.is_empty(),
        )?;
        if !clock && !self.suppress_camera && !reality_shown && (big || matches!(mode, 0 | 2)) {
            measure(1, &mut || {
                Self::render_child(self.model.widget(), content, frame, draw)
            })?;
        }
        if big {
            // Under the HUD, so speeds, signs and alerts stay on top of it.
            if !self.suppress_camera {
                self.nav_map.draw(&self.context, content, now, draw)?;
            }
            measure(3, &mut || {
                Self::render_child(self.hud.widget(), content, frame, draw)
            })?;
            let alert = match &self.alerts {
                Alerts::Big(alerts) => alerts.current()?.is_some(),
                _ => false,
            };
            if !self.suppress_camera && !alert {
                horn::draw(&self.context, content, draw)?;
            }
            measure(4, &mut || {
                Self::render_child(self.alerts.widget(), content, frame, draw)
            })?;
            measure(2, &mut || {
                self.driver
                    .draw_onroad(content, alert, frame.monotonic, draw)?;
                Ok(())
            })?;
        } else {
            if !clock && !self.suppress_camera {
                measure(5, &mut || {
                    if let Some(texture) = self.fade {
                        paint::image(
                            draw,
                            paint::Image {
                                texture,
                                rect: content,
                                origin: Point::default(),
                                rotation: 0.0,
                                tint: color(255, 255, 255, 255),
                            },
                        )?;
                    }
                    Ok(())
                })?;
            }
            let ((alert, absent), timer_visible, new_ui) =
                compact_alerts.ok_or(Error::Contract("compact alert renderer"))?;
            let show_navigation = !clock
                && started
                && !self.suppress_camera
                && (reality_shown || matches!(mode, 0 | 1))
                && alert.is_none()
                && !timer_visible
                && !matches!(new_ui, 2 | 3);
            // One read per frame for both the HUD layout and the panel.
            let lane_setting = self
                .navigation
                .as_mut()
                .is_some_and(|navigation| navigation.lane_position(now));
            let lane_position = show_navigation && lane_setting;
            if let Hud::Compact(hud) = &mut self.hud {
                hud.set_status_timer_visible(timer_visible);
                hud.set_can_draw_top_icons(alert.is_none());
                hud.set_wheel_critical_icon(
                    alert
                        .as_ref()
                        .is_some_and(|alert| !absent && alert.visual_alert == 2),
                );
                hud.set_lane_position_visible(lane_position);
                if alert.is_none() && !timer_visible {
                    hud.refresh_noo();
                }
            }
            // The clock replaces the HUD; the corner badges and OBD column
            // below still draw over it, as in the source.
            if !clock {
                measure(3, &mut || {
                    Self::render_child(self.hud.widget(), content, frame, draw)?;
                    if show_navigation {
                        if let Some(navigation) = &mut self.navigation {
                            navigation.draw(content, new_ui, lane_setting, draw)?;
                        }
                    }
                    if !self.suppress_camera
                        && (reality_shown || matches!(mode, 0 | 1))
                        && alert.is_none()
                        && !timer_visible
                    {
                        horn::draw(&self.context, content, draw)?;
                    }
                    Ok(())
                })?;
            }
            if started {
                // Over the clock the alerts use the face's full view, as in the source.
                let alert_rect = if clock { rect } else { content };
                measure(4, &mut || {
                    Self::render_child(self.alerts.widget(), alert_rect, frame, draw)
                })?;
            }
            measure(5, &mut || {
                draw.rounded_outline(
                    if clock { rect } else { content },
                    RoundedOutline {
                        roundness: 0.2 * 1.02,
                        segments: 10,
                        thickness: 50.0,
                        color: color(0, 0, 0, 255),
                    },
                )
            })?;
            draw.scissor(None)?;
            let Hud::Compact(hud) = &mut self.hud else {
                return Err(Error::Contract("compact HUD renderer"));
            };
            let mut badge_height = 0.0;
            measure(3, &mut || {
                // `corner_badge_opacity`: the clock skips the HUD draw, so
                // the blind-spot fade that dims the badges updates here.
                if clock {
                    hud.update_blind_spots()?;
                }
                badge_height = hud.draw_corner_badges(rect, alert.is_some(), draw)?;
                Ok(())
            })?;
            measure(2, &mut || {
                self.driver.draw_onroad(
                    rect,
                    clock || alert.is_some() || timer_visible || hud.drawing_top_icons(),
                    frame.monotonic,
                    draw,
                )?;
                Ok(())
            })?;
            measure(5, &mut || {
                // Driving screen scrolled in (hand-over after boot, or back
                // from home): name the side numbers once. More than half in
                // view, not "exactly settled": the scroller can rest a few
                // px off 0.
                let shown = started && f64::from(rect.x).abs() < f64::from(rect.width) / 2.0;
                if shown && !self.side_shown {
                    hud.show_side_labels();
                }
                self.side_shown = shown;
                hud.draw_obd_side(rect, badge_height, draw)?;
                if let Some(bookmark) = &mut self.bookmark {
                    bookmark.update(frame.now);
                    bookmark.draw(rect, draw)?;
                }
                if !clock {
                    if let Some(mochi) = &mut self.mochi {
                        let alert_visible = alert.is_some();
                        mochi.update_gesture(&self.context, alert_visible, frame.last_event.down);
                        if mochi.is_active(&self.context, alert_visible) {
                            mochi.render(&self.context, content, draw)?;
                        } else if !alert_visible {
                            mochi.render_press_progress(&self.context, content, draw)?;
                        }
                    }
                }
                Ok(())
            })?;
        }
        if big {
            draw.scissor(None)?;
        }
        measure(5, &mut || {
            if big {
                self.border(draw, rect)?;
            } else {
                if !started {
                    draw.rounded(
                        Rect {
                            x: rect.x.trunc(),
                            y: rect.y.trunc(),
                            width: rect.width.trunc(),
                            height: rect.height.trunc(),
                        },
                        0.0,
                        color(0, 0, 0, 175),
                    )?;
                    Self::render_child(&mut self.label, content, frame, draw)?;
                }
                if self.recording.get() {
                    draw.circle(
                        Point {
                            x: float((f64::from(content.x) + 16.0).trunc()),
                            y: float(
                                (f64::from(content.y) + f64::from(content.height) - 16.0).trunc(),
                            ),
                        },
                        6.0,
                        color(255, 0, 0, 220),
                    )?;
                }
            }
            Ok(())
        })?;
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<openpilot_cereal::log_capnp::event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time(
            (now * 1e9)
                .to_u64()
                .ok_or(Error::Contract("invalid UI diagnostic timestamp"))?,
        );
        let mut debug = event.init_ui_debug();
        debug.set_draw_time_millis(float(elapsed.elapsed().as_secs_f64() * 1000.0));
        debug.set_camera_time_millis(float(values[0]));
        debug.set_model_time_millis(float(values[1]));
        debug.set_driver_state_time_millis(float(values[2]));
        debug.set_hud_time_millis(float(values[3]));
        debug.set_alert_time_millis(float(values[4]));
        debug.set_extras_time_millis(float(values[5]));
        debug.set_plot_mode(
            u8::try_from(self.plot_mode).map_err(|_| Error::Contract("uiDebug plot mode"))?,
        );
        debug.set_recording(self.recording.get());
        self.publisher
            .send(
                "uiDebug",
                &capnp::serialize::write_message_to_words(&message),
            )
            .map_err(|error| Error::Io(std::io::Error::other(error)))?;
        if let Some(mut timing) = timing {
            timing.finish()?;
            self.diagnostics = Some(timing);
        }
        Ok(RenderResult::None)
    }
}
