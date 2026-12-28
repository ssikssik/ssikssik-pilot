//! The Wayon presentation rules of `mici/onroad/wayon_hud.py`; all vehicle
//! and alert decisions stay in their owners.
use openpilot_ui_framework::geometry::Rect;

/// How long the set speed shows after it changes or control engages.
pub(crate) const SET_SPEED_SECONDS: f64 = 2.5;

/// One frame's inputs, after the blind-spot filters were updated.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Inputs {
    /// `carState` and `selfdriveState` valid, alive and received this drive.
    pub fresh: bool,
    /// `carControl.latActive` from a fresh `carControl` (with `fresh`):
    /// ssikssik can steer with ACC disabled.
    pub lateral_active: bool,
    pub status_timer: bool,
    pub critical: bool,
    /// No alert this frame (`set_can_draw_top_icons`).
    pub top_icons: bool,
    /// Cruise set, engaged and within `SET_SPEED_SECONDS` of the change.
    pub set_speed_recent: bool,
    pub disengaged: bool,
    pub left_blind_spot: bool,
    pub blind_spot: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Plan {
    /// Draw the torque bar; otherwise its filters reset.
    pub bottom_clear: bool,
    /// The set speed's fade target, or none to hide it at once: warnings and
    /// timers take this space immediately, not after a fade-out.
    pub set_speed: Option<bool>,
    pub deceleration: bool,
    pub drive_mode: bool,
    pub blind_spots: bool,
    pub wheel_alpha: f64,
    pub wheel_y: f64,
    pub wheel: bool,
    pub turn_intent: bool,
    /// The wheel is green (active steering) rather than white.
    pub green: bool,
}

pub(crate) fn plan(input: Inputs) -> Plan {
    let Inputs {
        fresh,
        lateral_active,
        status_timer,
        critical,
        top_icons,
        set_speed_recent,
        disengaged,
        left_blind_spot,
        blind_spot,
    } = input;
    let bottom_clear = fresh && !status_timer && !critical;
    let clear = top_icons && !status_timer;
    // The original Wayon icons replace the ordinary wheel; critical warnings win.
    let show_wheel = !blind_spot && (lateral_active || (fresh && !disengaged));
    let wheel = fresh || critical;
    Plan {
        bottom_clear,
        set_speed: (fresh && clear && !left_blind_spot).then_some(set_speed_recent),
        deceleration: fresh && clear && !critical,
        drive_mode: bottom_clear && clear && !left_blind_spot,
        blind_spots: !critical && !status_timer,
        wheel_alpha: if critical {
            255.
        } else if show_wheel {
            230.
        } else {
            0.
        },
        wheel_y: if critical || show_wheel { 0. } else { 25. },
        wheel,
        turn_intent: wheel && bottom_clear && !blind_spot,
        green: lateral_active && !critical,
    }
}

/// The wheel's centre: bottom-left, lowered by the hide animation.
pub(crate) fn wheel_center(rect: Rect, offset: f64) -> (f64, f64) {
    (
        f64::from(rect.x) + 46.,
        f64::from(rect.y) + f64::from(rect.height) - 39. + offset,
    )
}

/// The set speed text in the display unit (`str(round(speed))`).
pub(crate) fn set_speed_text(set_speed_kph: f64, metric: bool) -> String {
    super::py_round(set_speed_kph * if metric { 1. } else { 0.621371 })
}

/// The set speed's font size: 112 px, shrunk to fit 190 px.
pub(crate) fn set_speed_size(measured_width: f64) -> f64 {
    112. * (190. / measured_width.max(1.)).min(1.)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn engaged() -> Inputs {
        Inputs {
            fresh: true,
            top_icons: true,
            set_speed_recent: true,
            ..Default::default()
        }
    }

    #[test]
    fn drive_mode_yields_to_alerts_and_left_blind_spot() {
        let mut input = engaged();
        assert!(plan(input).drive_mode);
        input.blind_spot = true;
        assert!(plan(input).drive_mode);
        input.left_blind_spot = true;
        assert!(!plan(input).drive_mode);
        for blocked in [
            Inputs {
                fresh: false,
                ..engaged()
            },
            Inputs {
                top_icons: false,
                ..engaged()
            },
            Inputs {
                critical: true,
                ..engaged()
            },
            Inputs {
                status_timer: true,
                ..engaged()
            },
        ] {
            assert!(!plan(blocked).drive_mode);
        }
    }

    #[test]
    fn fresh_engaged_frame_shows_everything() {
        let plan = plan(engaged());
        assert!(plan.bottom_clear && plan.deceleration && plan.blind_spots);
        assert_eq!(plan.set_speed, Some(true));
        assert_eq!((plan.wheel_alpha, plan.wheel_y), (230., 0.));
        assert!(plan.wheel && plan.turn_intent && !plan.green);
        let plan = super::plan(Inputs {
            set_speed_recent: false,
            ..engaged()
        });
        // Still allowed: it fades out instead of vanishing.
        assert_eq!(plan.set_speed, Some(false));
    }

    #[test]
    fn stale_inputs_hide_the_wheel_unless_critical() {
        let stale = plan(Inputs {
            fresh: false,
            ..engaged()
        });
        assert!(!stale.bottom_clear && !stale.deceleration && !stale.wheel && !stale.turn_intent);
        assert_eq!(stale.set_speed, None);
        assert_eq!((stale.wheel_alpha, stale.wheel_y), (0., 25.));
        // Blind spots need only fresh carState, checked by their owner.
        assert!(stale.blind_spots);
        let critical = plan(Inputs {
            fresh: false,
            critical: true,
            lateral_active: true,
            ..engaged()
        });
        assert!(critical.wheel && !critical.turn_intent && !critical.green);
        assert_eq!((critical.wheel_alpha, critical.wheel_y), (255., 0.));
        assert!(!critical.blind_spots);
    }

    #[test]
    fn warnings_and_timers_take_the_space_immediately() {
        let alert = plan(Inputs {
            top_icons: false,
            ..engaged()
        });
        assert_eq!(alert.set_speed, None);
        assert!(!alert.deceleration && alert.bottom_clear);
        let timer = plan(Inputs {
            status_timer: true,
            ..engaged()
        });
        assert_eq!(timer.set_speed, None);
        assert!(!timer.bottom_clear && !timer.blind_spots && !timer.turn_intent);
        // A left blind spot owns the top-left corner.
        let left = plan(Inputs {
            left_blind_spot: true,
            blind_spot: true,
            ..engaged()
        });
        assert_eq!(left.set_speed, None);
        assert_eq!((left.wheel_alpha, left.wheel_y), (0., 25.));
        assert!(!left.turn_intent && left.wheel);
    }

    #[test]
    fn lateral_only_steering_keeps_a_green_wheel() {
        let plan = plan(Inputs {
            disengaged: true,
            lateral_active: true,
            ..engaged()
        });
        assert!(plan.green);
        assert_eq!(plan.wheel_alpha, 230.);
        let idle = super::plan(Inputs {
            disengaged: true,
            ..engaged()
        });
        assert_eq!((idle.wheel_alpha, idle.wheel_y), (0., 25.));
    }

    #[test]
    fn positions_and_text() {
        let view = Rect {
            x: 0.,
            y: 0.,
            width: 536.,
            height: 240.,
        };
        assert_eq!(wheel_center(view, 0.), (46., 201.));
        assert_eq!(wheel_center(view, 25.), (46., 226.));
        assert_eq!(set_speed_text(100., true), "100");
        // 120 * 0.621371 = 74.56
        assert_eq!(set_speed_text(120., false), "75");
        // Python round(): ties to even.
        assert_eq!(set_speed_text(82.5, true), "82");
        assert_eq!(set_speed_size(150.), 112.);
        assert_eq!(set_speed_size(380.), 56.);
    }
}
