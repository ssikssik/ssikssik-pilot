use super::*;
use crate::{
    mici::{
        layouts::{home::Home, offroad_alerts::OffroadAlerts, welcome::Welcome},
        onroad::debug_plot::DebugPlot,
        settings::layout::Settings,
    },
    offroad_presentation::{ScreenFade, Surface, SurfaceFade, TripSummary},
    onroad::robot_face::{replaces_main_content, RobotFace},
};
use openpilot_ui_framework::{scroller::Scroller, widget::Property};

const B1_BADGE_TOP: f64 = 52.0;
const B1_BADGE_RIGHT_MARGIN: f64 = 24.0;
pub(super) const PAGE_ALERTS: usize = 0;
pub(super) const PAGE_INFO: usize = 1;
pub(super) const PAGE_WELCOME: usize = 2;
pub(super) const PAGE_ROAD: usize = 3;
pub(super) const PAGE_PLOT: usize = 4;

pub(super) struct Compact {
    pub scroller: Scroller,
    pub settings: WidgetHandle,
    alerts: WidgetHandle,
    pub road: WidgetHandle,
    pub robot_face: RobotFace,
    children: [WidgetHandle; 5],
    previous_onroad: bool,
    previous_standstill: bool,
    previous_active_alerts: usize,
    onroad_delay: Option<f64>,
    setup: bool,
    trip: Rc<RefCell<TripSummary>>,
    surface: Rc<RefCell<SurfaceFade>>,
    shown_surface: Rc<Cell<Surface>>,
    screen_fade: ScreenFade,
    screen_alpha: f64,
    show_plot_mode: i32,
    next_onroad_param_check: f64,
    cached_show_plot_mode: i32,
    cached_cluster_hud_connected: bool,
    pub in_plot_mode: bool,
    pub settings_in_stack: bool,
    onboarding_in_stack: bool,
    timeout: Rc<Cell<bool>>,
    #[cfg(test)]
    test_alerts: Option<Rc<Cell<usize>>>,
}
impl Compact {
    pub fn new(
        context: Context,
        canvas: &mut Canvas,
        resources: Resources,
        recording: Rc<Cell<bool>>,
        camera: &str,
        rect: Rect,
    ) -> Result<Self, Error> {
        let trip = Rc::new(RefCell::new(TripSummary::default()));
        let surface = Rc::new(RefCell::new(SurfaceFade::new(Surface::Offroad)));
        let shown_surface = Rc::new(Cell::new(Surface::Offroad));

        let mut home = Home::new(context.clone(), canvas)?;
        let c = context.clone();
        home.on_settings = Some(Callback::new(move |()| {
            c.open(Page::Settings(Panel::Device))
        }));
        let c = context.clone();
        home.on_carrot_web = Some(Callback::new(move |()| c.open(Page::CarrotWeb)));

        let mut welcome = Welcome::new(trip.clone());
        let c = context.clone();
        welcome.on_settings = Some(Callback::new(move |()| {
            c.open(Page::Settings(Panel::Device))
        }));

        let alerts = WidgetHandle::new(OffroadAlerts::new(context.clone(), canvas)?);
        let settings =
            WidgetHandle::new(Settings::new(context.clone(), canvas, resources)?.navigation());
        // Like Wayon, road-view taps never navigate to the welcome surface.
        let road = WidgetHandle::new(Road::with_camera(
            context.clone(),
            canvas,
            recording,
            camera,
        )?);
        let mut robot_face = RobotFace::new_compact(context.clone(), canvas)?;
        robot_face.set_rect(rect);
        let children = [
            alerts.clone(),
            WidgetHandle::new(home),
            WidgetHandle::new(welcome),
            road.clone(),
            WidgetHandle::new(DebugPlot::new(context.clone(), rect)),
        ];
        let mut scroller = Scroller::new(true, true, !context.pc, context.target_fps());
        scroller.spacing = 0.0;
        scroller.padding = 0.0;
        scroller.edge_shadows = false;
        scroller.reset_on_show = false;
        scroller.set_rect(rect);
        for child in &children {
            child.borrow_mut()?.set_rect(rect);
            scroller.add(Box::new(shared::Shared::new(child.clone())?))?;
        }
        let swiping = road.get::<Road>()?.reality_swiping();
        Self::setup_surfaces(&mut scroller, (&surface, &shown_surface), swiping)?;
        settings.borrow_mut()?.set_rect(rect);
        let timeout = Rc::new(Cell::new(false));
        let request = timeout.clone();
        context.listen(
            crate::context::Event::InteractiveTimeout,
            Callback::new(move |()| request.set(true)),
        );
        Ok(Self {
            scroller,
            settings,
            alerts,
            road,
            robot_face,
            children,
            previous_onroad: false,
            previous_standstill: false,
            previous_active_alerts: 0,
            onroad_delay: None,
            setup: false,
            trip,
            surface,
            shown_surface,
            screen_fade: ScreenFade::default(),
            screen_alpha: 0.0,
            show_plot_mode: 0,
            next_onroad_param_check: 0.0,
            cached_show_plot_mode: 0,
            cached_cluster_hud_connected: false,
            in_plot_mode: false,
            settings_in_stack: false,
            onboarding_in_stack: false,
            timeout,
            #[cfg(test)]
            test_alerts: None,
        })
    }
    fn setup_surfaces(
        scroller: &mut Scroller,
        (surface, shown_surface): (&Rc<RefCell<SurfaceFade>>, &Rc<Cell<Surface>>),
        reality_swiping: Rc<Cell<bool>>,
    ) -> Result<(), Error> {
        let fade = surface.clone();
        scroller.scrolling_enabled = Property::Dynamic(Box::new(move || {
            !fade.borrow().is_fading() && !reality_swiping.get()
        }));
        let shown = shown_surface.clone();
        scroller
            .item_mut(PAGE_ROAD)
            .ok_or(Error::Contract("root road item missing"))?
            .state_mut()
            .visible = Property::Dynamic(Box::new(move || shown.get() != Surface::Offroad));
        let shown = shown_surface.clone();
        scroller
            .item_mut(PAGE_PLOT)
            .ok_or(Error::Contract("root plot item missing"))?
            .state_mut()
            .visible = Property::Dynamic(Box::new(move || shown.get() == Surface::Plot));
        Ok(())
    }
    pub fn is_robot_face_active(&mut self) -> bool {
        replaces_main_content(
            self.robot_face.is_face_mode(),
            self.settings_in_stack || self.onboarding_in_stack,
        )
    }
    fn active_alerts_count(&self) -> usize {
        #[cfg(test)]
        if let Some(count) = &self.test_alerts {
            return count.get();
        }
        self.alerts
            .get::<OffroadAlerts>()
            .map(|alerts| alerts.active_alerts())
            .unwrap_or(0)
    }
    fn page_offset(&self, index: usize) -> Result<f64, Error> {
        let mut visible_pos = 0usize;
        for i in 0..self.scroller.len() {
            let visible = self
                .scroller
                .item(i)
                .ok_or(Error::Contract("root scroller item missing"))?
                .state()
                .visible
                .get();
            if !visible {
                continue;
            }
            if i == index {
                return Ok(-(visible_pos as f64) * f64::from(self.scroller.state.rect.width));
            }
            visible_pos += 1;
        }
        Err(Error::Contract("root scroller target page not visible"))
    }
    fn offroad_target_page(&self, now: f64) -> usize {
        if self.active_alerts_count() > 0 {
            PAGE_ALERTS
        } else if self.trip.borrow().visible(now) {
            PAGE_WELCOME
        } else {
            PAGE_INFO
        }
    }
    fn sync_offroad_scroll(&mut self, frame: &Frame<'_>, smooth: bool) -> Result<(), Error> {
        let now = frame.monotonic;
        if smooth {
            let target = self.offroad_target_page(now);
            let target_offset = self.page_offset(target)?;
            let delta = self.scroller.panel.offset() - target_offset;
            return self.scroller.scroll_to(delta, true, false, false);
        }
        // Reset ongoing swipe/filter state and invoke child `show()` callbacks
        // (`OffroadAlerts::show()` -> `refresh()`, `Home::show()` -> `refresh_params()`)
        // before selecting the offroad target page, matching `mici/layouts/main.py`.
        self.scroller.show(frame);
        self.scroller.reset_motion();
        let target = self.offroad_target_page(now);
        let target_offset = self.page_offset(target)?;
        self.scroller.panel.set_offset(target_offset);
        self.previous_active_alerts = self.active_alerts_count();
        Ok(())
    }
    fn align_pages(&mut self, surface: Surface, frame: &Frame<'_>) -> Result<(), Error> {
        self.scroller.panel.reset();
        if surface == Surface::Offroad {
            return self.sync_offroad_scroll(frame, false);
        }
        self.scroller.show(frame);
        self.scroller.reset_motion();
        let target = if surface == Surface::Plot {
            PAGE_PLOT
        } else {
            PAGE_ROAD
        };
        let offset = self.page_offset(target)?;
        self.scroller.panel.set_offset(offset);
        Ok(())
    }
    fn sample_trip(&mut self, context: &Context, now: f64) -> Result<(), Error> {
        let started_frame = context.ui.borrow().started_frame;
        let sm = context.messages.borrow();
        let topic = sm.state.topic("carState").map_err(crate::Error::from)?;
        let cs = messages::car_state(&sm.state)?;
        let recv_age = now - topic.receive_time;
        let log_age = now - (topic.log_mono_time as f64) / 1e9;
        let fresh = topic.valid
            && topic.alive
            && topic.receive_frame >= started_frame
            && (0.0..0.5).contains(&recv_age)
            && (0.0..0.5).contains(&log_age)
            && cs.get_can_valid()
            && !cs.get_can_timeout();
        let speed = if fresh {
            let cluster = f64::from(cs.get_v_ego_cluster());
            Some(if cluster != 0.0 {
                cluster
            } else {
                f64::from(cs.get_v_ego())
            })
        } else {
            None
        };
        self.trip.borrow_mut().sample(now, speed);
        Ok(())
    }
    pub(super) fn scroll(
        &mut self,
        context: &Context,
        mut index: usize,
        now: f64,
    ) -> Result<(), Error> {
        if index == PAGE_ROAD && self.in_plot_mode {
            // Going back to the road while the plot is on means the plot page.
            index = PAGE_PLOT;
        }
        let target_is_plot = index == PAGE_PLOT;
        if !target_is_plot && self.in_plot_mode {
            return Ok(());
        }
        self.in_plot_mode = target_is_plot;
        let surface = if target_is_plot {
            Surface::Plot
        } else if index == PAGE_ROAD {
            Surface::Onroad
        } else {
            Surface::Offroad
        };
        let engaged = context.ui.borrow().engaged;
        let standstill = messages::car_state(&context.messages.borrow().state)?.get_standstill();
        let immediate =
            matches!(surface, Surface::Onroad | Surface::Plot) && (engaged || !standstill);
        self.surface.borrow_mut().change(surface, now, immediate);
        if surface == Surface::Offroad {
            let target_offset = self.page_offset(index)?;
            let delta = self.scroller.panel.offset() - target_offset;
            self.scroller.scroll_to(delta, true, false, false)?;
        } else if !self.surface.borrow().is_fading() && self.shown_surface.get() == surface {
            let target_offset = self.page_offset(index)?;
            let delta = self.scroller.panel.offset() - target_offset;
            self.scroller.scroll_to(delta, true, false, false)?;
        }
        Ok(())
    }
    fn pop_to(&self, root: &WidgetHandle, frame: &Frame<'_>, index: usize, instant: bool) {
        let weak = root.downgrade();
        frame.navigation.push(NavigationRequest::PopTo {
            target: root.clone(),
            instant,
            callback: Some(Box::new(move || {
                if let Some(root) = weak.upgrade() {
                    if let Ok(mut main) = root.get_mut::<Main>() {
                        let context = main.context.clone();
                        let now = (context.now_monotonic)();
                        if let Layout::Compact(compact) = &mut main.layout {
                            if let Err(error) = compact.scroll(&context, index, now) {
                                main.context
                                    .actions
                                    .push(Action::Failure(crate::Error::Ui(error)));
                            }
                        }
                    }
                }
            })),
        });
    }
    fn reset_offroad_state(&mut self) {
        self.in_plot_mode = false;
        self.show_plot_mode = 0;
        self.onroad_delay = None;
    }
    pub fn tick(
        &mut self,
        context: &Context,
        root: &WidgetHandle,
        onboarding: &WidgetHandle,
        stack: &openpilot_ui_framework::stack::NavigationStack,
        frame: &Frame<'_>,
    ) -> Result<(), Error> {
        self.tick_with_road_sync(
            context,
            root,
            onboarding,
            stack,
            frame,
            |road, connected, show_camera_with_cluster| {
                road.get_mut::<Road>()?
                    .set_cluster_hud_connected(connected, show_camera_with_cluster);
                Ok(())
            },
        )
    }
    fn tick_with_road_sync(
        &mut self,
        context: &Context,
        root: &WidgetHandle,
        onboarding: &WidgetHandle,
        stack: &openpilot_ui_framework::stack::NavigationStack,
        frame: &Frame<'_>,
        sync_road: impl FnOnce(&WidgetHandle, bool, bool) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let now = frame.monotonic;
        let (started, ignition, engaged) = {
            let ui = context.ui.borrow();
            (ui.started, ui.ignition, ui.engaged)
        };
        let (awake, sleep_at) = {
            let dev = context.device.borrow();
            (dev.awake, dev.interaction_time)
        };
        // The timeout callback arms the wake fade before rendering is suspended.
        self.screen_alpha = self.screen_fade.alpha(
            now,
            awake,
            !started && !ignition,
            sleep_at,
            !context.pc,
        );
        self.onboarding_in_stack = stack.contains(onboarding);
        self.settings_in_stack = stack.contains(&self.settings);
        if !self.setup || self.onboarding_in_stack {
            return Ok(());
        }
        if started != self.previous_onroad {
            self.previous_onroad = started;
            self.next_onroad_param_check = 0.0;
            if started {
                self.trip.borrow_mut().start(now);
                self.onroad_delay = Some(frame.now);
            } else {
                self.trip.borrow_mut().finish(now);
                self.reset_offroad_state();
                self.surface.borrow_mut().change(Surface::Offroad, now, false);
                // While the road view is still shown, the home is lined up at the fade midpoint instead (align_pages).
                if self.shown_surface.get() == Surface::Offroad {
                    self.sync_offroad_scroll(frame, false)?;
                }
            }
        }
        if started {
            self.sample_trip(context, now)?;
        } else {
            let active_alerts = self.active_alerts_count();
            if active_alerts != self.previous_active_alerts {
                self.previous_active_alerts = active_alerts;
                self.sync_offroad_scroll(frame, true)?;
            }
        }
        if self
            .onroad_delay
            .is_some_and(|time| frame.now - time >= 2.5)
        {
            self.pop_to(root, frame, PAGE_ROAD, false);
            self.onroad_delay = None;
        }
        if started {
            if now >= self.next_onroad_param_check {
                self.cached_show_plot_mode = context.params.integer("ShowPlotMode")?;
                self.cached_cluster_hud_connected =
                    context.params.boolean("ClusterHudConnected")?;
                self.next_onroad_param_check = now + 0.5;
            }
            let plot = self.cached_show_plot_mode;
            let connected = self.cached_cluster_hud_connected;
            sync_road(
                &self.road,
                connected,
                context.ui.borrow().slow.show_camera_with_cluster,
            )?;
            let effective = if connected { 0 } else { plot };
            if effective != self.show_plot_mode {
                self.show_plot_mode = effective;
                if effective > 0 {
                    self.scroll(context, PAGE_PLOT, now)?;
                } else {
                    self.in_plot_mode = false;
                    self.scroll(context, PAGE_ROAD, now)?;
                }
            }
        } else {
            self.next_onroad_param_check = 0.0;
        }
        let standstill = messages::car_state(&context.messages.borrow().state)?.get_standstill();
        if started {
            let target = self.surface.borrow().target;
            if matches!(target, Surface::Onroad | Surface::Plot) && (engaged || !standstill) {
                self.surface.borrow_mut().change(target, now, true);
            }
        }
        if started && !standstill && self.previous_standstill {
            self.pop_to(root, frame, PAGE_ROAD, false);
        }
        self.previous_standstill = standstill;
        self.timeout(context, root, onboarding, stack, frame)?;
        Ok(())
    }
    pub fn timeout(
        &mut self,
        context: &Context,
        root: &WidgetHandle,
        onboarding: &WidgetHandle,
        stack: &openpilot_ui_framework::stack::NavigationStack,
        frame: &Frame<'_>,
    ) -> Result<(), Error> {
        if !self.timeout.replace(false) || stack.contains(onboarding) {
            return Ok(());
        }
        if context.ui.borrow().started {
            if !messages::car_state(&context.messages.borrow().state)?.get_standstill() {
                self.pop_to(root, frame, PAGE_ROAD, false);
            }
        } else {
            self.screen_fade.was_awake = false;
            frame.navigation.push(NavigationRequest::PopTo {
                target: root.clone(),
                instant: true,
                callback: None,
            });
            self.reset_offroad_state();
            self.sync_offroad_scroll(frame, false)?;
            self.surface
                .borrow_mut()
                .change(Surface::Offroad, frame.monotonic, true);
        }
        Ok(())
    }
    pub fn layout(&mut self, rect: Rect) -> Result<(), Error> {
        for index in 0..self.children.len() {
            let widget = self
                .scroller
                .item_mut(index)
                .ok_or(Error::Contract("root scroller item missing"))?;
            widget.set_rect(Rect {
                width: rect.width,
                height: rect.height,
                ..widget.state().rect
            });
        }
        self.scroller.set_rect(rect);
        self.robot_face.set_rect(rect);
        Ok(())
    }
    pub fn paint(
        &mut self,
        context: &Context,
        state: &WidgetState,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
    ) -> Result<RenderResult, Error> {
        self.paint_with_b1_status(context, state, frame, draw, || {
            crate::indicator_display::b1_current_status((context.now_monotonic)())
        })
    }
    fn paint_with_b1_status(
        &mut self,
        context: &Context,
        state: &WidgetState,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
        b1_status: impl FnOnce() -> Option<&'static str>,
    ) -> Result<RenderResult, Error> {
        let now = frame.monotonic;
        if !self.setup {
            self.sync_offroad_scroll(frame, false)?;
            self.previous_active_alerts = self.active_alerts_count();
            let started = context.ui.borrow().started;
            self.previous_onroad = started;
            if started {
                self.trip.borrow_mut().start(now);
                self.surface.borrow_mut().change(Surface::Onroad, now, true);
            }
            self.setup = true;
        }
        let (surface, fade_alpha) = self.surface.borrow_mut().state(now);
        if surface != self.shown_surface.get() {
            self.shown_surface.set(surface);
            self.align_pages(surface, frame)?;
        }
        let result = if self.is_robot_face_active() {
            self.robot_face.set_rect(state.rect);
            self.robot_face.state_mut().enabled = state.enabled.get().into();
            self.robot_face.render(frame, draw)?
        } else {
            self.scroller.state.enabled =
                (state.enabled.get() && !self.surface.borrow().is_fading()).into();
            self.scroller.render(frame, draw)?
        };
        crate::indicator_display::draw_b1_badge_state(
            draw,
            b1_status(),
            state.rect,
            Some(B1_BADGE_TOP),
            Some(B1_BADGE_RIGHT_MARGIN),
        )?;
        let alpha = fade_alpha.max(self.screen_alpha);
        if alpha > 0.0 {
            let byte = (255.0 * alpha).trunc().clamp(0.0, 255.0) as u8;
            draw.rounded(state.rect, 0.0, crate::paint::color(0, 0, 0, byte))?;
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        context::{Actions, Event, PrimeStatus, Translations},
        device::{Config as DeviceConfig, Device},
        mici::onroad::robot_face as new_ui_robot_face,
        onroad::robot_face::FaceState,
        paint::color,
        params::store::Store,
        state::{ModelStatus, UiState},
    };
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::runtime::SubMaster;
    use openpilot_ui_framework::{
        draw::TextDraw,
        geometry::{MouseEvent, Point},
        keys::KeyboardInput,
        multilang::Multilang,
        stack::NavigationStack,
        text::{Font, Measure},
        widget::NavigationQueue,
    };
    use std::{path::PathBuf, sync::Arc};
    use tempfile::tempdir;

    const COMPACT_RECT: Rect = Rect {
        x: 0.0,
        y: 0.0,
        width: 536.0,
        height: 240.0,
    };
    const SCROLLER_MARKER: u32 = color(12, 34, 56, 255);
    const ALERT_MARKER: u32 = color(200, 40, 40, 255);

    #[derive(Clone, Debug, PartialEq)]
    enum DrawOp {
        Rounded {
            rect: (f32, f32, f32, f32),
            roundness: f32,
            color: u32,
        },
        RoundedSegments,
        Circle {
            center: (f32, f32),
            radius: f32,
            color: u32,
        },
        Line,
        TriangleStrip,
        Text {
            text: String,
            position: (f32, f32),
            size: f32,
            color: u32,
            font: Font,
        },
        Scissor(bool),
    }

    #[derive(Default)]
    struct Recorder {
        ops: Vec<DrawOp>,
    }

    impl Measure for Recorder {
        fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
            Point {
                x: 0.5 * size * text.chars().count() as f32,
                y: size,
            }
        }
    }

    impl Draw for Recorder {
        fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
            self.ops.push(DrawOp::Text {
                text: text.text.into(),
                position: (text.position.x, text.position.y),
                size: text.size,
                color: text.color,
                font: text.font,
            });
            Ok(())
        }
        fn rounded(&mut self, rect: Rect, roundness: f32, color: u32) -> Result<(), Error> {
            self.ops.push(DrawOp::Rounded {
                rect: (rect.x, rect.y, rect.width, rect.height),
                roundness,
                color,
            });
            Ok(())
        }
        fn rounded_segments(
            &mut self,
            _: Rect,
            _: f32,
            _: i32,
            _: u32,
            _: bool,
        ) -> Result<(), Error> {
            self.ops.push(DrawOp::RoundedSegments);
            Ok(())
        }
        fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
            Ok(())
        }
        fn scissor(&mut self, rect: Option<Rect>) -> Result<(), Error> {
            self.ops.push(DrawOp::Scissor(rect.is_some()));
            Ok(())
        }
        fn circle(&mut self, center: Point, radius: f32, color: u32) -> Result<(), Error> {
            self.ops.push(DrawOp::Circle {
                center: (center.x, center.y),
                radius,
                color,
            });
            Ok(())
        }
        fn line(&mut self, _: Point, _: Point, _: f32, _: u32) -> Result<(), Error> {
            self.ops.push(DrawOp::Line);
            Ok(())
        }
        fn triangle_strip(&mut self, _: &[Point], _: u32) -> Result<(), Error> {
            self.ops.push(DrawOp::TriangleStrip);
            Ok(())
        }
        fn image(&mut self, _: openpilot_ui_framework::draw::ImageDraw) -> Result<(), Error> {
            Ok(())
        }
        fn gradient(&mut self, _: Rect, _: [u32; 4]) -> Result<(), Error> {
            Ok(())
        }
    }

    #[derive(Default)]
    struct StubWidget {
        state: WidgetState,
        paints: Rc<Cell<u32>>,
        shows: Rc<Cell<u32>>,
        last_rect: Rc<Cell<Rect>>,
        marker: Option<u32>,
    }
    impl StubWidget {
        fn tracked(
            paints: Rc<Cell<u32>>,
            last_rect: Rc<Cell<Rect>>,
            marker: Option<u32>,
        ) -> Self {
            Self {
                state: WidgetState::default(),
                paints,
                shows: Rc::new(Cell::new(0)),
                last_rect,
                marker,
            }
        }
    }
    impl Widget for StubWidget {
        fn state(&self) -> &WidgetState {
            &self.state
        }
        fn state_mut(&mut self) -> &mut WidgetState {
            &mut self.state
        }
        fn show(&mut self, _: &Frame<'_>) {
            self.shows.set(self.shows.get() + 1);
        }
        fn paint(&mut self, _: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
            self.paints.set(self.paints.get() + 1);
            self.last_rect.set(self.state.rect);
            if let Some(tint) = self.marker {
                draw.rounded(self.state.rect, 0.0, tint)?;
            }
            Ok(RenderResult::None)
        }
    }

    fn test_context(tmp: &tempfile::TempDir) -> Context {
        test_context_with_clock(tmp, Rc::new(Cell::new(10.0)))
    }

    fn test_context_with_clock(tmp: &tempfile::TempDir, clock: Rc<Cell<f64>>) -> Context {
        let params = Rc::new(Store::new(
            openpilot_params::Params::open(tmp.path(), "params").unwrap(),
        ));
        let memory = Rc::new(Store::new(
            openpilot_params::Params::open(tmp.path(), "memory").unwrap(),
        ));
        let translations_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../../openpilot/selfdrive/ui/translations");
        Context {
            ui: Rc::new(RefCell::new(
                UiState::new(params.as_ref(), 0.0, ModelStatus::default()).unwrap(),
            )),
            messages: Rc::new(RefCell::new(
                SubMaster::detached(&messages::services(false), Default::default()).unwrap(),
            )),
            device: Rc::new(RefCell::new(Device::new(DeviceConfig {
                big: false,
                pc: false,
                mici: true,
                target_fps: 60,
            }))),
            params,
            memory,
            translations: Translations::new(
                Multilang::new(&translations_root, Some("en")).unwrap(),
            ),
            prime: Arc::new(PrimeStatus::default()),
            api: crate::services::Api::new(
                "http://127.0.0.1:1".into(),
                tmp.path().into(),
                tmp.path().into(),
            ),
            poll_gate: Arc::default(),
            actions: Actions::default(),
            big: false,
            pc: false,
            device_type: "mici".into(),
            now_monotonic: Rc::new(move || clock.get()),
            model_status: Rc::new(|| Ok(ModelStatus::default())),
            now_wall: Rc::new(chrono::Local::now),
            source_root: tmp.path().into(),
            persist_root: tmp.path().into(),
            callbacks: Rc::default(),
        }
    }

    struct TestCompact {
        compact: Compact,
        child_paints: [Rc<Cell<u32>>; 5],
        alert_paints: Rc<Cell<u32>>,
        alert_rect: Rc<Cell<Rect>>,
        test_alerts: Rc<Cell<usize>>,
    }

    fn test_compact_harness(context: &Context) -> TestCompact {
        let child_paints: [Rc<Cell<u32>>; 5] = std::array::from_fn(|_| Rc::new(Cell::new(0)));
        let children: [WidgetHandle; 5] = std::array::from_fn(|index| {
            let widget = StubWidget::tracked(
                child_paints[index].clone(),
                Rc::new(Cell::new(Rect::default())),
                Some(SCROLLER_MARKER),
            );
            let handle = WidgetHandle::new(widget);
            handle.borrow_mut().unwrap().set_rect(Rect {
                x: (index as f32) * 536.0,
                y: 0.0,
                width: 536.0,
                height: 240.0,
            });
            handle
        });
        let trip = Rc::new(RefCell::new(TripSummary::default()));
        let surface = Rc::new(RefCell::new(SurfaceFade::new(Surface::Offroad)));
        let shown_surface = Rc::new(Cell::new(Surface::Offroad));
        let mut scroller = Scroller::new(true, true, true, context.target_fps());
        scroller.spacing = 0.0;
        scroller.padding = 0.0;
        scroller.edge_shadows = false;
        scroller.reset_on_show = false;
        scroller.set_rect(COMPACT_RECT);
        for child in &children {
            scroller
                .add(Box::new(shared::Shared::new(child.clone()).unwrap()))
                .unwrap();
        }
        Compact::setup_surfaces(&mut scroller, (&surface, &shown_surface), Rc::default()).unwrap();
        let alert_paints = Rc::new(Cell::new(0));
        let alert_rect = Rc::new(Cell::new(Rect::default()));
        let mut robot_face = RobotFace::with_custom_alerts(
            context.clone(),
            Box::new(StubWidget::tracked(
                alert_paints.clone(),
                alert_rect.clone(),
                Some(ALERT_MARKER),
            )),
        );
        robot_face.set_rect(COMPACT_RECT);
        let timeout = Rc::new(Cell::new(false));
        let request = timeout.clone();
        context.listen(
            Event::InteractiveTimeout,
            Callback::new(move |()| request.set(true)),
        );
        let test_alerts = Rc::new(Cell::new(0));
        TestCompact {
            compact: Compact {
                scroller,
                settings: WidgetHandle::new(StubWidget::default()),
                alerts: children[PAGE_ALERTS].clone(),
                road: children[PAGE_ROAD].clone(),
                robot_face,
                children,
                previous_onroad: false,
                previous_standstill: false,
                previous_active_alerts: 0,
                onroad_delay: None,
                setup: true,
                trip,
                surface,
                shown_surface,
                screen_fade: ScreenFade::default(),
                screen_alpha: 0.0,
                show_plot_mode: 0,
                next_onroad_param_check: 0.0,
                cached_show_plot_mode: 0,
                cached_cluster_hud_connected: false,
                in_plot_mode: false,
                settings_in_stack: false,
                onboarding_in_stack: false,
                timeout,
                test_alerts: Some(test_alerts.clone()),
            },
            child_paints,
            alert_paints,
            alert_rect,
            test_alerts,
        }
    }

    fn test_compact(context: &Context) -> Compact {
        test_compact_harness(context).compact
    }

    fn root_state() -> WidgetState {
        let mut state = WidgetState::default();
        state.rect = COMPACT_RECT;
        state.enabled = true.into();
        state
    }

    fn frame<'a>(
        now: f64,
        keyboard: &'a KeyboardInput,
        navigation: &'a NavigationQueue,
    ) -> Frame<'a> {
        frame_with_events(now, keyboard, navigation, &[])
    }

    fn frame_with_events<'a>(
        now: f64,
        keyboard: &'a KeyboardInput,
        navigation: &'a NavigationQueue,
        events: &'a [MouseEvent],
    ) -> Frame<'a> {
        Frame {
            index: 0,
            now,
            monotonic: now,
            keyboard,
            navigation,
            dt: 1.0 / 60.0,
            target_fps: 60.0,
            awake: true,
            events,
            last_event: events.last().copied().unwrap_or_default(),
            cursor: Point::default(),
            wheel: 0.0,
            show_touches: false,
        }
    }

    fn push_car_state(context: &Context, now: f64, standstill: bool) {
        let mut message = capnp::message::Builder::new_default();
        let mut ev = message.init_root::<event::Builder<'_>>();
        ev.set_valid(true);
        ev.init_car_state().set_standstill(standstill);
        let bytes = capnp::serialize::write_message_to_words(&message);
        context
            .messages
            .borrow_mut()
            .state
            .update(now, &[bytes])
            .unwrap();
    }

    #[test]
    fn offroad_transition_clears_plot_mode_and_delay_before_scrolling_home() {
        let tmp = tempdir().unwrap();
        let context = test_context(&tmp);
        let mut compact = test_compact(&context);
        let root = WidgetHandle::new(StubWidget::default());
        let onboarding = WidgetHandle::new(StubWidget::default());
        let stack = NavigationStack::default();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        // Enter onroad in plot mode with a pending onroad_delay.
        compact.previous_onroad = true;
        compact.in_plot_mode = true;
        compact.show_plot_mode = 2;
        compact.onroad_delay = Some(10.0);
        compact.trip.borrow_mut().start(5.0);
        compact.shown_surface.set(Surface::Plot);
        compact.surface.borrow_mut().change(Surface::Plot, 10.0, true);
        assert!(!compact.scroller.auto_scrolling());

        // Transition offroad: resets plot/delay, finishes trip, starts SurfaceFade to Offroad.
        context.ui.borrow_mut().started = false;
        let f = frame(11.0, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(!compact.in_plot_mode);
        assert_eq!(compact.show_plot_mode, 0);
        assert_eq!(compact.onroad_delay, None);
        assert!(compact.surface.borrow().is_fading());
        assert_eq!(compact.surface.borrow().target, Surface::Offroad);
        assert!(compact.trip.borrow().visible(11.0));
        assert!(navigation.pop().is_none());

        // At fade midpoint (11.0 + 0.275s), paint aligns offroad pages to Welcome (trip summary).
        let state = root_state();
        let mut draw = Recorder::default();
        let mid = frame(11.3, &keyboard, &navigation);
        compact
            .paint_with_b1_status(&context, &state, &mid, &mut draw, || None)
            .unwrap();
        assert_eq!(compact.shown_surface.get(), Surface::Offroad);
        assert_eq!(compact.scroller.panel.offset(), -2.0 * 536.0);

        // Later offroad tick after 2.5s must not fire a stale onroad_delay PopTo.
        let f = frame(15.0, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(navigation.pop().is_none());

        // Returning onroad with ShowPlotMode=2 re-enters plot mode because show_plot_mode reset to 0.
        context.params.put_int("ShowPlotMode", 2).unwrap();
        context.ui.borrow_mut().started = true;
        let f = frame(16.0, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(compact.in_plot_mode);
        assert_eq!(compact.show_plot_mode, 2);
        assert_eq!(compact.onroad_delay, Some(16.0));
    }

    #[test]
    fn offroad_interactive_timeout_clears_plot_mode_and_delay_before_scrolling_home() {
        let tmp = tempdir().unwrap();
        let context = test_context(&tmp);
        let mut compact = test_compact(&context);
        let root = WidgetHandle::new(StubWidget::default());
        let onboarding = WidgetHandle::new(StubWidget::default());
        let stack = NavigationStack::default();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        context.ui.borrow_mut().started = false;
        compact.in_plot_mode = true;
        compact.show_plot_mode = 1;
        compact.onroad_delay = Some(10.0);
        context.event(Event::InteractiveTimeout);

        let f = frame(20.0, &keyboard, &navigation);
        compact
            .timeout(&context, &root, &onboarding, &stack, &f)
            .unwrap();
        assert!(!compact.in_plot_mode);
        assert_eq!(compact.show_plot_mode, 0);
        assert_eq!(compact.onroad_delay, None);
        assert!(!compact.screen_fade.was_awake);
        assert_eq!(compact.surface.borrow().target, Surface::Offroad);
        assert!(!compact.surface.borrow().is_fading());
        assert_eq!(compact.scroller.panel.offset(), -536.0);
        assert!(matches!(
            navigation.pop(),
            Some(NavigationRequest::PopTo {
                target,
                instant: true,
                callback: None,
            }) if target.same(&root)
        ));
    }

    #[test]
    fn standstill_exit_only_pops_to_road_while_onroad() {
        let tmp = tempdir().unwrap();
        let context = test_context(&tmp);
        let mut compact = test_compact(&context);
        let root = WidgetHandle::new(StubWidget::default());
        let onboarding = WidgetHandle::new(StubWidget::default());
        let stack = NavigationStack::default();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        // Offroad: standstill true -> false must NOT pop_to road.
        context.ui.borrow_mut().started = false;
        compact.previous_onroad = false;
        push_car_state(&context, 10.0, true);
        let f = frame(10.0, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(compact.previous_standstill);
        assert!(navigation.pop().is_none());

        push_car_state(&context, 10.1, false);
        let f = frame(10.1, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(!compact.previous_standstill);
        assert!(navigation.pop().is_none());

        // Onroad: standstill true -> false MUST pop_to road.
        context.ui.borrow_mut().started = true;
        compact.previous_onroad = true;
        push_car_state(&context, 11.0, true);
        let f = frame(11.0, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(compact.previous_standstill);
        assert!(navigation.pop().is_none());

        push_car_state(&context, 11.1, false);
        let f = frame(11.1, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(!compact.previous_standstill);
        assert!(matches!(
            navigation.pop(),
            Some(NavigationRequest::PopTo {
                target,
                instant: false,
                callback: Some(_),
            }) if target.same(&root)
        ));
    }

    #[test]
    fn robot_face_replaces_scroller_when_enabled_or_in_test_mode_and_restores_when_off() {
        let tmp = tempdir().unwrap();
        let clock = Rc::new(Cell::new(10.0));
        let context = test_context_with_clock(&tmp, clock.clone());
        let mut harness = test_compact_harness(&context);
        let state = root_state();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        // Default off: scroller paints, robot face and alerts do not.
        let mut draw = Recorder::default();
        let f = frame(10.0, &keyboard, &navigation);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert!(!harness.compact.is_robot_face_active());
        assert_eq!(harness.child_paints[0].get(), 1);
        assert_eq!(harness.alert_paints.get(), 0);
        assert!(draw.ops.iter().any(|op| matches!(
            op,
            DrawOp::Rounded { color: tint, .. } if *tint == SCROLLER_MARKER
        )));

        // Enable RobotFaceUI offroad: replaces scroller, draws Idle face, suppresses onroad alerts.
        context.params.put_bool("RobotFaceUI", true).unwrap();
        clock.set(11.0);
        let mut draw = Recorder::default();
        let f = frame(11.0, &keyboard, &navigation);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert!(harness.compact.is_robot_face_active());
        assert_eq!(harness.child_paints[0].get(), 1);
        assert_eq!(harness.alert_paints.get(), 0);
        assert_eq!(harness.compact.robot_face.engine.face_state, FaceState::Idle);
        let face_rect = harness.compact.robot_face.state().rect;
        assert_eq!(
            (face_rect.x, face_rect.y, face_rect.width, face_rect.height),
            (
                COMPACT_RECT.x,
                COMPACT_RECT.y,
                COMPACT_RECT.width,
                COMPACT_RECT.height
            )
        );
        assert_eq!(
            draw.ops[0],
            DrawOp::Rounded {
                rect: (0.0, 0.0, 536.0, 240.0),
                roundness: 0.0,
                color: color(0, 0, 0, 255),
            }
        );
        assert!(draw.ops.iter().any(|op| *op == DrawOp::RoundedSegments));

        // Onroad with RobotFaceUI: draws Engaged face AND alerts on top; taps do not trigger scroll_home.
        {
            let mut ui = context.ui.borrow_mut();
            ui.started = true;
            ui.engaged = true;
        }
        clock.set(11.5);
        let tap = [
            MouseEvent {
                pos: Point { x: 200.0, y: 120.0 },
                slot: 0,
                pressed: true,
                released: false,
                down: true,
                time: 11.5,
            },
            MouseEvent {
                pos: Point { x: 200.0, y: 120.0 },
                slot: 0,
                pressed: false,
                released: true,
                down: false,
                time: 11.55,
            },
        ];
        let mut draw = Recorder::default();
        let f = frame_with_events(11.55, &keyboard, &navigation, &tap);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert_eq!(harness.child_paints[0].get(), 1);
        assert_eq!(harness.alert_paints.get(), 1);
        let alert_rect = harness.alert_rect.get();
        assert_eq!(
            (
                alert_rect.x,
                alert_rect.y,
                alert_rect.width,
                alert_rect.height
            ),
            (
                COMPACT_RECT.x,
                COMPACT_RECT.y,
                COMPACT_RECT.width,
                COMPACT_RECT.height
            )
        );
        assert_eq!(
            harness.compact.robot_face.engine.face_state,
            FaceState::Engaged
        );
        assert!(!harness.compact.scroller.auto_scrolling());
        let alert_idx = draw
            .ops
            .iter()
            .position(|op| matches!(op, DrawOp::Rounded { color: tint, .. } if *tint == ALERT_MARKER))
            .expect("alert marker drawn over robot face");
        assert!(alert_idx > 0);

        // Toggle OFF + RobotFaceTest != 0: stays active in test preview mode even offroad.
        context.ui.borrow_mut().started = false;
        context.ui.borrow_mut().engaged = false;
        context.params.put_bool("RobotFaceUI", false).unwrap();
        context
            .params
            .put_int("RobotFaceTest", FaceState::HardBrake as i32)
            .unwrap();
        clock.set(12.2);
        let mut draw = Recorder::default();
        let f = frame(12.2, &keyboard, &navigation);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert!(harness.compact.is_robot_face_active());
        assert_eq!(harness.child_paints[0].get(), 1);
        assert_eq!(harness.alert_paints.get(), 1);
        assert_eq!(
            harness.compact.robot_face.engine.face_state,
            FaceState::HardBrake
        );
        assert!(draw.ops.iter().any(|op| matches!(
            op,
            DrawOp::Text { text, .. } if text == "표정 테스트: 급제동 (10초 후 자동 복귀)"
        )));

        // Clearing RobotFaceTest returns control cleanly to the scroller.
        context.params.put_int("RobotFaceTest", 0).unwrap();
        clock.set(12.8);
        let mut draw = Recorder::default();
        let f = frame(12.8, &keyboard, &navigation);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert!(!harness.compact.is_robot_face_active());
        assert_eq!(harness.child_paints[0].get(), 2);
    }

    #[test]
    fn robot_face_yields_to_settings_and_onboarding_on_navigation_stack() {
        let tmp = tempdir().unwrap();
        let context = test_context(&tmp);
        let mut harness = test_compact_harness(&context);
        let root = WidgetHandle::new(StubWidget::default());
        let onboarding = WidgetHandle::new(StubWidget::default());
        let mut stack = NavigationStack::default();
        let state = root_state();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        context.params.put_bool("RobotFaceUI", true).unwrap();
        let f = frame(10.0, &keyboard, &navigation);
        stack.push(root.clone(), &f).unwrap();
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(harness.compact.is_robot_face_active());

        // Settings on the nav stack suppresses robot face so the user sees the scroller behind it.
        stack
            .push(harness.compact.settings.clone(), &f)
            .unwrap();
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(!harness.compact.is_robot_face_active());
        let mut draw = Recorder::default();
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert_eq!(harness.child_paints[0].get(), 1);

        // Popping Settings restores RobotFace immediately.
        stack.pop(None, &f).unwrap();
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(harness.compact.is_robot_face_active());
        let mut draw = Recorder::default();
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert_eq!(harness.child_paints[0].get(), 1);

        // Onboarding on the nav stack also suppresses RobotFace even though tick returns early.
        stack.push(onboarding.clone(), &f).unwrap();
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(!harness.compact.is_robot_face_active());
        let mut draw = Recorder::default();
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert_eq!(harness.child_paints[0].get(), 2);

        // Popping Onboarding restores RobotFace.
        stack.pop(None, &f).unwrap();
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(harness.compact.is_robot_face_active());
    }

    #[test]
    fn new_ui_mode_stays_separate_from_robot_face_ui_and_plot_mode_transitions_stay_synced() {
        let tmp = tempdir().unwrap();
        let clock = Rc::new(Cell::new(10.0));
        let context = test_context_with_clock(&tmp, clock.clone());
        let mut harness = test_compact_harness(&context);
        let root = WidgetHandle::new(StubWidget::default());
        let onboarding = WidgetHandle::new(StubWidget::default());
        let stack = NavigationStack::default();
        let state = root_state();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        // NewUi == 3 is the onroad-only compact robot face (Road), independent of RobotFaceUI.
        assert!(new_ui_robot_face::replaces_view(true, 3));
        assert!(!new_ui_robot_face::replaces_view(false, 3));
        assert!(!new_ui_robot_face::replaces_view(true, 1));
        assert!(!new_ui_robot_face::replaces_view(true, 2));

        context.params.put_int("NewUi", 3).unwrap();
        context.ui.borrow_mut().started = true;
        assert!(!harness.compact.is_robot_face_active());
        context.ui.borrow_mut().started = false;
        assert!(!harness.compact.is_robot_face_active());

        // While RobotFaceUI is active, ShowPlotMode and offroad reset still stay synchronized.
        context.params.put_bool("RobotFaceUI", true).unwrap();
        context.params.put_int("ShowPlotMode", 2).unwrap();
        context.ui.borrow_mut().started = true;
        clock.set(11.0);
        let f = frame(11.0, &keyboard, &navigation);
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(harness.compact.in_plot_mode);
        assert_eq!(harness.compact.show_plot_mode, 2);
        assert!(harness.compact.is_robot_face_active());
        let mut draw = Recorder::default();
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert_eq!(harness.child_paints[0].get(), 0);

        context.ui.borrow_mut().started = false;
        let f = frame(11.5, &keyboard, &navigation);
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(!harness.compact.in_plot_mode);
        assert_eq!(harness.compact.show_plot_mode, 0);
    }

    #[test]
    fn compact_paint_draws_b1_badge_on_top_with_c4_margins_or_omits_when_unenrolled() {
        let tmp = tempdir().unwrap();
        let clock = Rc::new(Cell::new(10.0));
        let context = test_context_with_clock(&tmp, clock.clone());
        let mut harness = test_compact_harness(&context);
        let state = root_state();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        // Unenrolled (None) or unknown status draws no B1 badge.
        let mut draw = Recorder::default();
        let f = frame(10.0, &keyboard, &navigation);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert!(!draw
            .ops
            .iter()
            .any(|op| matches!(op, DrawOp::Text { text, .. } if text.starts_with("S3 ·"))));

        // Enrolled ready state in scroller mode draws badge AFTER scroller at top=52, right_margin=24.
        let mut draw = Recorder::default();
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || Some("ready"))
            .unwrap();
        let scroller_idx = draw
            .ops
            .iter()
            .position(|op| matches!(op, DrawOp::Rounded { color: tint, .. } if *tint == SCROLLER_MARKER))
            .expect("scroller painted");
        let pill_idx = draw
            .ops
            .iter()
            .position(|op| {
                *op == DrawOp::Rounded {
                    rect: (384.0, 52.0, 128.0, float(16.0 * 1.55)),
                    roundness: 0.7,
                    color: color(10, 18, 25, 220),
                }
            })
            .expect("B1 badge pill at C4 top=52 right_margin=24");
        assert!(pill_idx > scroller_idx);
        assert_eq!(
            draw.ops[pill_idx + 1],
            DrawOp::Circle {
                center: (float(384.0 + 16.0 * 0.62), float(52.0 + 16.0 * 0.77)),
                radius: float(16.0 * 0.19),
                color: color(96, 232, 162, 255),
            }
        );
        assert_eq!(
            draw.ops[pill_idx + 2],
            DrawOp::Text {
                text: "S3 · CAN 연결".into(),
                position: (float(384.0 + 16.0 * 1.05), float(52.0 + 16.0 * 0.24)),
                size: 16.0,
                color: color(255, 255, 255, 255),
                font: Font::Display,
            }
        );

        // In RobotFaceUI mode onroad, B1 badge still draws ON TOP of robot face and alerts.
        context.params.put_bool("RobotFaceUI", true).unwrap();
        context.ui.borrow_mut().started = true;
        clock.set(11.0);
        let mut draw = Recorder::default();
        let f = frame(11.0, &keyboard, &navigation);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || Some("driver_override"))
            .unwrap();
        assert!(!draw
            .ops
            .iter()
            .any(|op| matches!(op, DrawOp::Rounded { color: tint, .. } if *tint == SCROLLER_MARKER)));
        let alert_idx = draw
            .ops
            .iter()
            .position(|op| matches!(op, DrawOp::Rounded { color: tint, .. } if *tint == ALERT_MARKER))
            .expect("onroad alert painted over robot face");
        let pill_idx = draw
            .ops
            .iter()
            .position(|op| {
                *op == DrawOp::Rounded {
                    rect: (384.0, 52.0, 128.0, float(16.0 * 1.55)),
                    roundness: 0.7,
                    color: color(10, 18, 25, 220),
                }
            })
            .expect("B1 badge pill over robot face");
        assert!(pill_idx > alert_idx);
        assert_eq!(
            draw.ops[pill_idx + 1],
            DrawOp::Circle {
                center: (float(384.0 + 16.0 * 0.62), float(52.0 + 16.0 * 0.77)),
                radius: float(16.0 * 0.19),
                color: color(255, 197, 89, 255),
            }
        );
        assert_eq!(
            draw.ops[pill_idx + 2],
            DrawOp::Text {
                text: "S3 · 레버 우선".into(),
                position: (float(384.0 + 16.0 * 1.05), float(52.0 + 16.0 * 0.24)),
                size: 16.0,
                color: color(255, 255, 255, 255),
                font: Font::Display,
            }
        );
    }

    #[test]
    fn road_tap_never_navigates_to_home_and_plot_scroll_redirects_road_to_plot() {
        let tmp = tempdir().unwrap();
        let context = test_context(&tmp);
        let mut compact = test_compact(&context);
        let state = root_state();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        // Scroll to road page (index 3); tapping road never auto-scrolls back to home.
        compact.shown_surface.set(Surface::Onroad);
        compact.surface.borrow_mut().change(Surface::Onroad, 10.0, true);
        compact.scroller.panel.set_offset(-3.0 * 536.0);
        assert!(!compact.scroller.auto_scrolling());
        let tap = [
            MouseEvent {
                pos: Point { x: 200.0, y: 120.0 },
                slot: 0,
                pressed: true,
                released: false,
                down: true,
                time: 10.0,
            },
            MouseEvent {
                pos: Point { x: 200.0, y: 120.0 },
                slot: 0,
                pressed: false,
                released: true,
                down: false,
                time: 10.05,
            },
        ];
        let mut draw = Recorder::default();
        let f = frame_with_events(10.05, &keyboard, &navigation, &tap);
        compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert!(!compact.scroller.auto_scrolling());

        // While in plot mode, scrolling to road (PAGE_ROAD) redirects to plot (PAGE_PLOT)
        // instead of returning early, while scrolling to home (PAGE_INFO) stays blocked.
        compact.in_plot_mode = true;
        compact.shown_surface.set(Surface::Plot);
        compact.surface.borrow_mut().change(Surface::Plot, 10.0, true);
        compact.scroller.panel.set_offset(-1.0 * 536.0);
        compact.scroll(&context, PAGE_INFO, 10.1).unwrap();
        assert!(!compact.scroller.auto_scrolling());
        assert!(compact.in_plot_mode);
        compact.scroll(&context, PAGE_ROAD, 10.1).unwrap();
        assert!(compact.scroller.auto_scrolling());
        assert!(compact.in_plot_mode);
    }

    #[test]
    fn onroad_plot_and_cluster_params_are_throttled_to_half_second() {
        let tmp = tempdir().unwrap();
        let context = test_context(&tmp);
        let mut compact = test_compact(&context);
        let root = WidgetHandle::new(StubWidget::default());
        let onboarding = WidgetHandle::new(StubWidget::default());
        let stack = NavigationStack::default();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        context.ui.borrow_mut().started = true;
        compact.previous_onroad = true;
        context.params.put_int("ShowPlotMode", 0).unwrap();
        let f1 = frame(10.0, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f1, |_, _, _| Ok(()))
            .unwrap();
        assert_eq!(compact.show_plot_mode, 0);

        // Within 0.5s window, cached values remain active without re-reading params.
        context.params.put_int("ShowPlotMode", 2).unwrap();
        let f2 = frame(10.4, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f2, |_, _, _| Ok(()))
            .unwrap();
        assert_eq!(compact.show_plot_mode, 0);

        // Once 0.5s elapses, ShowPlotMode refresh takes effect and enters plot mode.
        let f3 = frame(10.5, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f3, |_, _, _| Ok(()))
            .unwrap();
        assert_eq!(compact.show_plot_mode, 2);
        assert!(compact.in_plot_mode);
    }

    #[test]
    fn five_page_offroad_scroll_sync_and_alert_auto_scroll() {
        let tmp = tempdir().unwrap();
        let context = test_context(&tmp);
        let mut harness = test_compact_harness(&context);
        let root = WidgetHandle::new(StubWidget::default());
        let onboarding = WidgetHandle::new(StubWidget::default());
        let stack = NavigationStack::default();
        let state = root_state();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        // Offroad hides road and plot pages.
        assert!(!harness.compact.scroller.item(PAGE_ROAD).unwrap().state().visible.get());
        assert!(!harness.compact.scroller.item(PAGE_PLOT).unwrap().state().visible.get());

        // Initial offroad sync with no alerts and no trip lands on PAGE_INFO (-536).
        harness.compact.setup = false;
        let mut draw = Recorder::default();
        let f = frame(10.0, &keyboard, &navigation);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert_eq!(harness.compact.scroller.panel.offset(), -536.0);

        // Active alerts appearing offroad triggers smooth auto-scroll to PAGE_ALERTS.
        harness.test_alerts.set(1);
        let f = frame(11.0, &keyboard, &navigation);
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert_eq!(harness.compact.previous_active_alerts, 1);
        assert!(harness.compact.scroller.auto_scrolling());

        // Clearing alerts while trip is visible targets PAGE_WELCOME.
        harness.compact.trip.borrow_mut().start(1.0);
        harness.compact.trip.borrow_mut().finish(10.0);
        harness.test_alerts.set(0);
        assert_eq!(harness.compact.offroad_target_page(12.0), PAGE_WELCOME);
        let f = frame(12.0, &keyboard, &navigation);
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert_eq!(harness.compact.previous_active_alerts, 0);
        assert!(harness.compact.scroller.auto_scrolling());
    }

    #[test]
    fn surface_fade_locks_touches_and_screen_fade_renders_black_overlay() {
        let tmp = tempdir().unwrap();
        let context = test_context(&tmp);
        let mut harness = test_compact_harness(&context);
        let root = WidgetHandle::new(StubWidget::default());
        let onboarding = WidgetHandle::new(StubWidget::default());
        let stack = NavigationStack::default();
        let state = root_state();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        // Start a non-instant fade from Offroad -> Onroad: scrolling & scroller enabled are locked.
        harness.compact.surface.borrow_mut().change(Surface::Onroad, 10.0, false);
        assert!(!harness.compact.scroller.scrolling_enabled.get());
        let mut draw = Recorder::default();
        let f = frame(10.0 + 0.55 * 0.25, &keyboard, &navigation);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert!(!harness.compact.scroller.state.enabled.get());
        assert!(draw.ops.iter().any(|op| matches!(
            op,
            DrawOp::Rounded { color: tint, .. } if *tint == color(0, 0, 0, 127)
        )));

        // After fade completes, touch lock releases and road page is visible.
        let mut draw = Recorder::default();
        let f = frame(10.6, &keyboard, &navigation);
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert!(harness.compact.scroller.scrolling_enabled.get());
        assert!(harness.compact.scroller.state.enabled.get());
        assert_eq!(harness.compact.shown_surface.get(), Surface::Onroad);
        assert!(harness.compact.scroller.item(PAGE_ROAD).unwrap().state().visible.get());

        // Offroad ScreenFade approaching sleep_at draws translucent black overlay.
        harness.compact.shown_surface.set(Surface::Offroad);
        harness.compact.surface.borrow_mut().change(Surface::Offroad, 29.0, true);
        context.device.borrow_mut().interaction_time = 30.0;
        let f = frame(29.0, &keyboard, &navigation);
        harness
            .compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!((harness.compact.screen_alpha - 0.5).abs() < 1e-6);
        let mut draw = Recorder::default();
        harness
            .compact
            .paint_with_b1_status(&context, &state, &f, &mut draw, || None)
            .unwrap();
        assert!(draw.ops.iter().any(|op| matches!(
            op,
            DrawOp::Rounded { color: tint, .. } if *tint == color(0, 0, 0, 127)
        )));
    }

    #[test]
    fn offroad_transition_refreshes_offroad_alerts_and_home_and_scrolls_to_alerts() {
        let tmp = tempdir().unwrap();
        let alerts_dir = tmp.path().join("openpilot/selfdrive/selfdrived");
        std::fs::create_dir_all(&alerts_dir).unwrap();
        std::fs::write(
            alerts_dir.join("alerts_offroad.json"),
            r#"{"Offroad_TemperatureTooHigh": {"text": "Device temperature too high.", "severity": 1}}"#,
        )
        .unwrap();

        let clock = Rc::new(Cell::new(10.0));
        let context = test_context_with_clock(&tmp, clock.clone());
        let alerts_handle = WidgetHandle::new(OffroadAlerts::new_for_test(context.clone()).unwrap());
        alerts_handle.borrow_mut().unwrap().set_rect(COMPACT_RECT);

        let info_shows = Rc::new(Cell::new(0));
        let mut info_stub = StubWidget::default();
        info_stub.shows = info_shows.clone();
        let info_handle = WidgetHandle::new(info_stub);
        info_handle.borrow_mut().unwrap().set_rect(COMPACT_RECT);

        let make_stub = |index: usize| {
            let handle = WidgetHandle::new(StubWidget::default());
            handle.borrow_mut().unwrap().set_rect(Rect {
                x: (index as f32) * 536.0,
                y: 0.0,
                width: 536.0,
                height: 240.0,
            });
            handle
        };
        let children = [
            alerts_handle.clone(),
            info_handle,
            make_stub(PAGE_WELCOME),
            make_stub(PAGE_ROAD),
            make_stub(PAGE_PLOT),
        ];
        let trip = Rc::new(RefCell::new(TripSummary::default()));
        let surface = Rc::new(RefCell::new(SurfaceFade::new(Surface::Onroad)));
        let shown_surface = Rc::new(Cell::new(Surface::Onroad));
        let mut scroller = Scroller::new(true, true, true, context.target_fps());
        scroller.spacing = 0.0;
        scroller.padding = 0.0;
        scroller.edge_shadows = false;
        scroller.reset_on_show = false;
        scroller.set_rect(COMPACT_RECT);
        for child in &children {
            scroller
                .add(Box::new(shared::Shared::new(child.clone()).unwrap()))
                .unwrap();
        }
        Compact::setup_surfaces(&mut scroller, (&surface, &shown_surface), Rc::default()).unwrap();
        scroller.panel.set_offset(-3.0 * 536.0);

        let mut robot_face =
            RobotFace::with_custom_alerts(context.clone(), Box::new(StubWidget::default()));
        robot_face.set_rect(COMPACT_RECT);
        let mut compact = Compact {
            scroller,
            settings: WidgetHandle::new(StubWidget::default()),
            alerts: alerts_handle,
            road: children[PAGE_ROAD].clone(),
            robot_face,
            children,
            previous_onroad: true,
            previous_standstill: false,
            previous_active_alerts: 0,
            onroad_delay: None,
            setup: true,
            trip,
            surface,
            shown_surface,
            screen_fade: ScreenFade::default(),
            screen_alpha: 0.0,
            show_plot_mode: 0,
            next_onroad_param_check: 0.0,
            cached_show_plot_mode: 0,
            cached_cluster_hud_connected: false,
            in_plot_mode: false,
            settings_in_stack: false,
            onboarding_in_stack: false,
            timeout: Rc::new(Cell::new(false)),
            test_alerts: None,
        };
        compact.trip.borrow_mut().start(5.0);
        assert_eq!(compact.active_alerts_count(), 0);
        assert_eq!(info_shows.get(), 0);

        // An offroad alert becomes active in Params while onroad (OffroadAlerts has not refreshed yet).
        context
            .params
            .put(
                "Offroad_TemperatureTooHigh",
                br#"{"text":"Device temperature too high.","extra":""}"#,
            )
            .unwrap();
        assert_eq!(compact.active_alerts_count(), 0);

        let root = WidgetHandle::new(StubWidget::default());
        let onboarding = WidgetHandle::new(StubWidget::default());
        let stack = NavigationStack::default();
        let state = root_state();
        let keyboard = KeyboardInput::default();
        let navigation = NavigationQueue::default();

        // Transition Onroad -> Offroad starts surface fade to Offroad with trip visible.
        context.ui.borrow_mut().started = false;
        clock.set(11.0);
        let f = frame(11.0, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f, |_, _, _| Ok(()))
            .unwrap();
        assert!(compact.surface.borrow().is_fading());
        assert_eq!(compact.surface.borrow().target, Surface::Offroad);

        // At fade midpoint, align_pages invokes scroller.show(frame), refreshing OffroadAlerts
        // and Home before choosing offroad_target_page, landing on PAGE_ALERTS (0.0) instead of Welcome.
        clock.set(11.3);
        let mut draw = Recorder::default();
        let mid = frame(11.3, &keyboard, &navigation);
        compact
            .paint_with_b1_status(&context, &state, &mid, &mut draw, || None)
            .unwrap();
        assert_eq!(compact.shown_surface.get(), Surface::Offroad);
        assert_eq!(compact.active_alerts_count(), 1);
        assert_eq!(compact.previous_active_alerts, 1);
        assert_eq!(info_shows.get(), 1);
        assert_eq!(compact.scroller.panel.offset(), 0.0);
        assert!(context.actions.pop().is_none());

        // When shown_surface is already Offroad on an Onroad -> Offroad transition, sync_offroad_scroll
        // immediately invokes child show(), refreshes new alerts, and lands on PAGE_ALERTS.
        context.params.put_bool("UpdateAvailable", true).unwrap();
        compact.previous_onroad = true;
        compact.scroller.panel.set_offset(-536.0);
        clock.set(12.0);
        let f2 = frame(12.0, &keyboard, &navigation);
        compact
            .tick_with_road_sync(&context, &root, &onboarding, &stack, &f2, |_, _, _| Ok(()))
            .unwrap();
        assert_eq!(compact.active_alerts_count(), 2);
        assert_eq!(compact.previous_active_alerts, 2);
        assert_eq!(info_shows.get(), 2);
        assert_eq!(compact.scroller.panel.offset(), 0.0);
        assert!(context.actions.pop().is_none());
    }
}
