mod icons;
mod paint;
mod status_timers;
use crate::{
    cache::TimedCache,
    context::Context,
    onroad::alert::{policy::Selection, Alert, Input, Policy},
    state::messages,
};
use icons::Side;
use openpilot_cereal::car_capnp::{
    car_control::actuators::LongControlState, car_state::GearShifter,
};
use openpilot_messaging::state::State;
use openpilot_ui_framework::{
    animation::{Bounce, Filter},
    assets::Texture,
    canvas::Canvas,
    draw::Draw,
    text::Font,
    unified_label::UnifiedLabel,
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};
use status_timers::{Display, Stop, Timers};

// Read only the UI's existing subscriptions. An unusable sample must never
// prevent the alert renderer from showing a warning or communication fault.
fn stopped(state: &State, now: f64, session: i64) -> Option<(Stop, bool)> {
    let fresh = |name: &str, age| {
        state
            .topic(name)
            .is_ok_and(|topic| topic.receive_frame >= session && topic.fresh(now, age))
    };
    if !fresh("carState", 1.) || !fresh("selfdriveState", 1.) {
        return None;
    }
    let cs = messages::car_state(state).ok()?;
    let gear = cs.get_gear_shifter().ok();
    // Some cars clear cruiseState.standstill during a commanded stop.
    let commanded = cs.get_standstill()
        && f64::from(cs.get_v_ego()).abs() <= 0.1
        && !cs.get_gas_pressed()
        && !cs.get_brake_pressed()
        && matches!(
            gear,
            Some(
                GearShifter::Drive
                    | GearShifter::Sport
                    | GearShifter::Low
                    | GearShifter::Eco
                    | GearShifter::Manumatic
            )
        )
        && ["carState", "selfdriveState", "carControl"]
            .iter()
            .all(|name| fresh(name, 0.25))
        && messages::selfdrive_state(state).is_ok_and(|ss| ss.get_enabled() && ss.get_active())
        && messages::car_control(state).is_ok_and(|cc| {
            cc.get_enabled()
                && cc.get_long_active()
                && cc.get_actuators().is_ok_and(|a| {
                    a.get_long_control_state() == Ok(LongControlState::Stopping)
                        && a.get_accel().is_finite()
                        && a.get_accel() < 0.
                })
        });
    let stop = Stop {
        standstill: cs.get_standstill(),
        parking_brake: cs.get_parking_brake(),
        hold: cs.get_brake_hold_active() || cs.get_soft_hold_active() == 2 || commanded,
        cruise_standstill: cs
            .get_cruise_state()
            .is_ok_and(|cruise| cruise.get_standstill()),
    };
    Some((stop, gear == Some(GearShifter::Park)))
}

#[derive(Default)]
struct Presentation {
    alert: Option<Alert>,
    timer: Option<Display>,
}

impl Presentation {
    fn select(alert: Option<Alert>, timer: Option<Display>, mode: i32, parked: bool) -> Self {
        // Clock and robot faces hide the timer and the notice it would cover.
        if timer.is_some() && matches!(mode, 2 | 3) {
            return Self::default();
        }
        // Wayon keeps the camera visible in Park, retaining vehicle alerts.
        Self {
            alert,
            timer: timer.filter(|_| !parked),
        }
    }
}

/// `ui_state.new_ui_mode` on an int()-normalized value: clock 2 and robot 3,
/// everything else (old 0, bools, unknown, unparsable) Wayon 1.
fn new_ui_mode(value: Option<&str>) -> i32 {
    match value {
        Some("2") => 2,
        Some("3") => 3,
        _ => 1,
    }
}

pub struct Alerts {
    state: WidgetState,
    context: Context,
    policy: Policy,
    previous: Option<Alert>,
    pending: Option<Presentation>,
    session: Option<i64>,
    mode: TimedCache<i32>,
    status: Timers,
    timer_renderer: paint::TimerRenderer,
    title: UnifiedLabel,
    subtitle: UnifiedLabel,
    y: Bounce,
    alpha: Filter,
    timer: f64,
    signal_alpha: Filter,
    last_side: Option<Side>,
    icons: [Texture; 4],
}
impl Alerts {
    pub fn new(context: Context, canvas: &mut Canvas, fps: f64) -> Result<Self, Error> {
        let mut title = UnifiedLabel::new("");
        title.size = 48.0;
        title.font = Font::Display;
        title.line_height = 0.86;
        title.letter_spacing = -0.02;
        let mut subtitle = UnifiedLabel::new("");
        subtitle.size = 16.0;
        subtitle.font = Font::Regular;
        subtitle.line_height = 0.86;
        subtitle.letter_spacing = 0.025;
        let icons = icons::load(canvas)?;
        let status_icons = [
            crate::paint::texture(canvas, "icons/parking.png", (74, 74))?,
            crate::paint::texture(canvas, "icons/autohold.png", (74, 74))?,
        ];
        Ok(Self {
            state: WidgetState::default(),
            policy: Policy::new(true, |text| {
                context.tr(text).replace("openpilot", "ssikssik pilot")
            }),
            context,
            previous: None,
            pending: None,
            session: None,
            mode: TimedCache::new(1),
            status: Timers::default(),
            timer_renderer: paint::TimerRenderer::new(status_icons),
            title,
            subtitle,
            y: Bounce::new(0.0, 0.1, fps, 2.0),
            alpha: Filter::new(0.0, 0.05, fps),
            timer: 0.0,
            signal_alpha: Filter::new(0.0, 0.3, fps),
            last_side: None,
            icons,
        })
    }
    pub fn current(&mut self) -> Result<Option<Alert>, Error> {
        let input = Input::read(&self.context)?;
        Ok(match self.policy.select(&input) {
            Selection::Current(alert) => {
                self.previous = Some(alert.clone());
                Some(alert)
            }
            Selection::Fallback(alert) => Some(alert),
            Selection::None => None,
        })
    }

    fn presentation(&mut self) -> Result<Presentation, Error> {
        let session = {
            let ui = self.context.ui.borrow();
            ui.started.then_some(ui.started_frame)
        };
        if session.is_none() || self.session != session {
            self.session = session;
            self.status = Timers::default();
            self.previous = None;
            self.alpha.x = 0.;
        }
        let Some(session) = session else {
            return Ok(Presentation::default());
        };
        let alert = self.current()?;
        let now = (self.context.now_monotonic)();
        let sample = stopped(&self.context.messages.borrow().state, now, session);
        let timer = self.status.update(
            now,
            sample.map(|(stop, _)| stop),
            alert.as_ref().map(|a| a.alert_type.as_str()),
            alert.as_ref().is_some_and(|a| a.status == 2),
        );
        let mode = *self.mode.refresh(now, || {
            // ui_state.new_ui_mode(params.get("NewUi", return_default=True)):
            // Python int() rules; only 2 (clock) and 3 (robot) leave Wayon.
            crate::params::typed::integer_value(self.context.params.as_ref(), "NewUi", true)
                .map(|value| new_ui_mode(value.as_deref()))
        });
        let view =
            Presentation::select(alert, timer, mode, sample.is_some_and(|(_, parked)| parked));
        if timer.is_some() && (view.timer.is_some() || view.alert.is_none()) {
            self.previous = None;
        }
        Ok(view)
    }

    /// The `NewUi` mode this frame's presentation used, shared with the
    /// guidance panel so both switch on the same frame.
    pub fn new_ui_mode(&self) -> i32 {
        self.mode.value
    }

    pub fn will_render(&mut self) -> Result<(Option<Alert>, bool), Error> {
        let presentation = self.presentation()?;
        let absent = presentation.alert.is_none();
        let alert = presentation.alert.clone().or_else(|| self.previous.clone());
        self.pending = Some(presentation);
        Ok((alert, absent))
    }

    pub fn timer_visible(&self) -> bool {
        self.pending.as_ref().is_some_and(|p| p.timer.is_some())
    }
}
impl Widget for Alerts {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        // The HUD and alert layers must consume the same frame.
        let presentation = match self.pending.take() {
            Some(presentation) => presentation,
            None => self.presentation()?,
        };
        let visible = presentation.alert.is_some() || presentation.timer.is_some();
        self.y
            .update(f64::from(self.state.rect.y) - if visible { 0.0 } else { 50.0 });
        self.alpha.update(f64::from(visible));
        if let Some(timer) = presentation.timer {
            self.timer_renderer.draw(
                frame,
                draw,
                timer,
                self.state.rect,
                self.y.position.x,
                self.alpha.x,
            )?;
            return Ok(RenderResult::Bool(true));
        }
        let alert = if let Some(alert) = presentation.alert {
            alert
        } else if self.alpha.x > 0.01 {
            let Some(alert) = &self.previous else {
                self.previous = None;
                return Ok(RenderResult::Bool(false));
            };
            alert.clone()
        } else {
            self.previous = None;
            return Ok(RenderResult::Bool(false));
        };
        self.background(draw, &alert)?;
        let layout = self.layout_alert(&alert)?;
        self.text(frame, draw, &alert, &layout)?;
        self.icon(draw, &layout)?;
        Ok(RenderResult::Bool(true))
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn new_ui_mode_follows_python_int() {
        use crate::params::typed::integer_bytes;
        let mode = |raw: &[u8]| new_ui_mode(integer_bytes(raw).as_deref());
        assert_eq!(mode(b"2"), 2);
        assert_eq!(mode(b"3"), 3);
        assert_eq!(mode(b" +3\n"), 3);
        assert_eq!(mode(b"0"), 1);
        assert_eq!(mode(b"1"), 1);
        assert_eq!(mode(b"4"), 1);
        assert_eq!(mode(b"2.0"), 1);
        assert_eq!(mode(b"3abc"), 1);
        assert_eq!(new_ui_mode(None), 1);
    }

    use super::*;
    use openpilot_cereal::log_capnp::event;

    fn event(fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder<'_>>();
        event.set_valid(true);
        fill(event);
        capnp::serialize::write_message_to_words(&message)
    }

    #[test]
    fn only_fresh_active_stopping_commands_in_drive_can_fill_a_missing_hold_signal() {
        let mut state = State::new(
            &["carState", "selfdriveState", "carControl"],
            Default::default(),
        )
        .unwrap();
        let car = |gear, pedal, soft_hold| {
            event(|e| {
                let mut cs = e.init_car_state();
                cs.set_standstill(true);
                cs.set_gear_shifter(gear);
                cs.set_brake_pressed(pedal);
                cs.set_soft_hold_active(soft_hold);
            })
        };
        let control = |accel, active| {
            event(|e| {
                let mut cc = e.init_car_control();
                cc.set_enabled(true);
                cc.set_long_active(active);
                let mut a = cc.init_actuators();
                a.set_long_control_state(LongControlState::Stopping);
                a.set_accel(accel);
            })
        };
        let ss = event(|e| {
            let mut ss = e.init_selfdrive_state();
            ss.set_enabled(true);
            ss.set_active(true);
        });
        state
            .update(
                10.,
                &[ss, car(GearShifter::Drive, false, 0), control(-0.507, true)],
            )
            .unwrap();
        assert!(stopped(&state, 10.25, 0).unwrap().0.hold);
        assert!(!stopped(&state, 10.26, 0).unwrap().0.hold);
        assert!(stopped(&state, 10., 1).is_none());
        assert!(stopped(&state, 9.99, 0).is_none());
        assert!(stopped(&state, 11.01, 0).is_none());
        let mut now = 10.;
        for cs in [
            car(GearShifter::Park, false, 0),
            car(GearShifter::Drive, true, 0),
        ] {
            now += 0.01;
            state.update(now, &[cs]).unwrap();
            assert!(!stopped(&state, now, 0).unwrap().0.hold);
        }
        for cc in [
            control(-0.5, false),
            control(0., true),
            control(f32::NEG_INFINITY, true),
            control(f32::NAN, true),
        ] {
            now += 0.01;
            state
                .update(now, &[car(GearShifter::Drive, false, 1), cc])
                .unwrap();
            assert!(!stopped(&state, now, 0).unwrap().0.hold);
        }
        now += 0.01;
        state
            .update(now, &[car(GearShifter::Drive, false, 2)])
            .unwrap();
        assert!(stopped(&state, now, 0).unwrap().0.hold);
        now += 0.01;
        state
            .update(
                now,
                &[event(|mut e| {
                    e.set_valid(false);
                    e.init_car_state();
                })],
            )
            .unwrap();
        assert!(stopped(&state, now, 0).is_none());
    }

    #[test]
    fn park_keeps_vehicle_notices_and_faces_only_hide_replaced_notices() {
        let notice = Some(Alert {
            alert_type: "parkBrake/noEntry".into(),
            ..Default::default()
        });
        let timer = Some(Display {
            kind: status_timers::Kind::Parking,
            seconds: 10,
        });
        let parked = Presentation::select(notice.clone(), timer, 1, true);
        assert_eq!(parked.alert, notice);
        assert!(parked.timer.is_none());
        assert_eq!(Presentation::select(None, timer, 1, false).timer, timer);
        for mode in [2, 3] {
            let covered = Presentation::select(notice.clone(), timer, mode, false);
            assert!(covered.alert.is_none() && covered.timer.is_none());
            let critical = Some(Alert {
                status: 2,
                ..Default::default()
            });
            assert_eq!(
                Presentation::select(critical.clone(), None, mode, false).alert,
                critical
            );
        }
    }
}
