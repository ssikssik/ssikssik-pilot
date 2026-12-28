use super::Error;
use openpilot_control_policy::math::{clip, interp};

/// Authority kept while the driver turns the wheel toward the commanded angle.
const ASSIST_TORQUE: f64 = 120.;
/// Degrees left to the command before driver input counts as helping.
const ASSIST_START_ERROR: f64 = 1.;
const ASSIST_MAX_Y_STD: f64 = 0.3;
const HELPED_RELEASE_FRAMES: u32 = 10;
/// Quiet time after helping during which a light lean against the command still
/// yields, as an ordinary override's recovery does.
const HELPED_WATCH_FRAMES: u32 = 70;
/// Longer than the 0.15 s press that arms the handover's release recovery.
const ORDINARY_OVERRIDE_FRAMES: u32 = 20;

/// Select the handover mode and same-direction request together. A zero
/// request disables partial assistance, and mode 2 waits for driver release.
pub fn handover_policy(release_only: bool, target: f64, command: f64) -> (i32, f64) {
    if release_only {
        (2, 0.)
    } else {
        (3, request_error(target, command))
    }
}

/// Signed angle still missing toward the request, or zero when the model target
/// and the rate-limited command disagree on the direction.
pub fn request_error(target: f64, command: f64) -> f64 {
    if target.is_finite() && command.is_finite() && target * command > 0. {
        target.signum() * target.abs().min(command.abs())
    } else {
        0.
    }
}

#[derive(Default, Debug, serde::Serialize)]
pub struct AngleAuthority {
    pub max_torque: f64,
    pub steering_pressed_prev: bool,
    pub recovering: bool,
    pub recovery_frames: u32,
    pub override_count: u32,
    pub override_latched: bool,
    pub release_frames: u32,
    pub filtered: f64,
    pub filtered_prev: f64,
    pub pre_override_frames: u32,
    /// Frames the wheel has been held while lateral is active.
    pub pressed_frames: u32,
    /// The driver is turning toward the command, so both push the same way.
    pub assisting: bool,
    /// Set from the first helping press until full recovery, or until the press
    /// becomes an ordinary override.
    pub helping: bool,
}

#[derive(Clone, Copy, serde::Deserialize)]
pub struct AuthorityInput {
    pub active: bool,
    pub pressed: bool,
    pub torque: f64,
    pub threshold: f64,
    pub y_std: Option<f64>,
    /// See [`request_error`]; zero disables same-direction assistance.
    #[serde(default)]
    pub request: f64,
}

impl AngleAuthority {
    /// The handover stays out while helping, but keeps watching a press that
    /// may become an ordinary override.
    pub fn bypasses_handover(&self) -> bool {
        self.helping && self.pressed_frames == 0
    }

    pub fn update(&mut self, i: AuthorityInput) -> Result<f64, Error> {
        if i.pressed && !self.steering_pressed_prev {
            self.recovering = true;
        }
        let toward = i.torque.signum() * i.request;
        let aligned = i.active
            && toward > 0.
            && i.y_std
                .is_some_and(|v| v.is_finite() && (0. ..=ASSIST_MAX_Y_STD).contains(&v));
        self.assisting = aligned
            && i.pressed
            && i.torque * self.filtered > 0.
            && i.torque.abs() >= 0.6 * i.threshold.max(1.)
            && (self.helping || toward >= ASSIST_START_ERROR);
        self.helping |= self.assisting;
        // carrot PR580: a hand-resting torque blip shorter than 0.3 s must not
        // count as a repeated override or restart the full-recovery timer.
        self.pressed_frames = if i.pressed && i.active && !(self.helping && aligned) {
            self.pressed_frames.saturating_add(1)
        } else {
            0
        };
        if self.pressed_frames == ORDINARY_OVERRIDE_FRAMES {
            self.helping = false;
        }
        if self.pressed_frames == 30 {
            if self.recovery_frames > 0 && self.recovery_frames < 500 {
                self.override_count = (self.override_count + 1).min(3);
            }
            self.recovery_frames = 0;
        }
        let threshold = i.threshold.max(1.);
        if !i.active {
            self.filtered = i.torque;
            self.filtered_prev = i.torque;
            self.pre_override_frames = 0;
        } else {
            self.filtered_prev = self.filtered;
            self.filtered += (0.01 / (0.12 + 0.01)) * (i.torque - self.filtered);
        }
        let filtered_abs = self.filtered.abs();
        let rate = ((filtered_abs - self.filtered_prev.abs()) / 0.01).max(0.);
        let ratio = filtered_abs / threshold;
        let raw_ratio = i.torque.abs() / threshold;
        let predicted = (filtered_abs + rate * 0.15) / threshold;
        let candidate = i.active
            && !i.pressed
            && raw_ratio > 0.7
            && ratio > 0.65
            && predicted > 0.9
            && rate > threshold * 0.5;
        self.pre_override_frames = if candidate {
            self.pre_override_frames + 1
        } else {
            0
        };
        let yield_ratio = if self.pre_override_frames >= 2 {
            interp(predicted, &[0.9, 1.05], &[0., 1.])?
        } else {
            0.
        };
        let mut delta = 0.;
        let mut recovery = false;
        if self.assisting {
            // Same direction: keep part of the authority.
            self.override_latched = true;
            self.release_frames = 0;
            delta = (ASSIST_TORQUE - self.max_torque).clamp(-10., 1.5);
        } else if self.helping {
            // Hold while the hand relaxes, then recover. Force past the command,
            // against it or toward an uncertain one yields at once.
            let needed = if self.max_torque >= ASSIST_TORQUE {
                HELPED_RELEASE_FRAMES
            } else {
                20
            };
            if raw_ratio >= 0.6 {
                delta = if aligned {
                    (ASSIST_TORQUE - self.max_torque).clamp(-10., 0.)
                } else {
                    -20.
                };
            }
            let quiet = !i.pressed && ratio < 0.6 && raw_ratio < 0.6;
            self.release_frames = if quiet { self.release_frames + 1 } else { 0 };
            recovery = self.release_frames >= needed;
        } else if i.pressed {
            self.override_latched = true;
            self.release_frames = 0;
            delta = -20.;
        } else if yield_ratio > 0. {
            delta = -10. * yield_ratio;
        } else if self.max_torque >= 250. {
            delta = 0.;
        } else if self.override_latched {
            self.release_frames = if ratio < 0.6 {
                self.release_frames + 1
            } else {
                0
            };
            if self.release_frames >= 20 {
                self.override_latched = false;
                self.release_frames = 0;
                recovery = true;
            }
        } else {
            recovery = true;
        }
        if recovery {
            let y_std = i.y_std.filter(|v| v.is_finite() && *v >= 0.).unwrap_or(0.2);
            let time = interp(y_std, &[0.1, 0.2, 0.3, 0.4], &[0.5, 0.8, 1.5, 3.])?.max(interp(
                f64::from(self.override_count),
                &[0., 1., 2., 3.],
                &[0.1, 1., 2., 3.],
            )?);
            delta = (250. - 25.) * 0.01 / time * interp(ratio, &[0.6, 0.8], &[1., 0.])?;
        }
        self.max_torque = clip(self.max_torque + delta, 25., 250.);
        if self.helping && self.release_frames >= HELPED_WATCH_FRAMES && self.max_torque >= 250. {
            self.helping = false;
            self.override_latched = false;
            self.release_frames = 0;
        }
        if !i.pressed && self.recovering && self.max_torque >= 250. {
            self.recovering = false;
            self.recovery_frames = 1;
        } else if !i.pressed && self.recovery_frames > 0 {
            self.recovery_frames += 1;
            if self.recovery_frames >= 500 {
                self.recovery_frames = 0;
                self.override_count = 0;
            }
        }
        if !i.active {
            *self = Self::default();
        }
        self.steering_pressed_prev = i.pressed && i.active;
        Ok(self.max_torque)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(torque: f64, request: f64) -> AuthorityInput {
        AuthorityInput {
            active: true,
            pressed: torque.abs() > 250.,
            torque,
            threshold: 250.,
            y_std: Some(0.1),
            request,
        }
    }

    fn full() -> AngleAuthority {
        let mut a = AngleAuthority::default();
        for _ in 0..200 {
            a.update(input(0., 0.)).unwrap();
        }
        assert_eq!(a.max_torque, 250.);
        a
    }

    fn hold(a: &mut AngleAuthority, i: AuthorityInput, frames: usize) -> f64 {
        for _ in 0..frames {
            a.update(i).unwrap();
        }
        a.max_torque
    }

    #[test]
    fn ev4_yields_in_both_directions_until_release() {
        use super::super::steering_handover::{Input, SteeringHandover};
        let release_only =
            openpilot_drive_profiles::drive_profile("KIA_EV4").hyundai_steering_release_only;
        assert_eq!(handover_policy(false, 8., 3.), (3, 3.));
        for driver in [350., -350.] {
            for error in [6., -6., 0.5, -0.5] {
                let mut a = full();
                let mut handover = SteeringHandover::default();
                let mut previous = 250.;
                for frame in 0..440 {
                    let torque = match frame {
                        0..120 | 195..235 => driver,
                        120..160 => -driver,
                        _ => 0.,
                    };
                    let (mode, request) = handover_policy(release_only, error, error);
                    let i = input(torque, request);
                    let baseline = a.update(i).unwrap();
                    let cap = handover.update(Input {
                        mode,
                        now: f64::from(frame) / 100.,
                        baseline,
                        minimum: 25.,
                        maximum: 250.,
                        driver: torque,
                        threshold: i.threshold,
                        pressed: i.pressed,
                        assisting: a.bypasses_handover(),
                        target_error: error,
                        command_error: error,
                        speed: 15.,
                        wheelbase: 3.,
                        steer_ratio: 14.26,
                        active: true,
                        valid: true,
                    });
                    assert!(!a.bypasses_handover());
                    match frame {
                        0..160 => assert_eq!(cap, (250. - 20. * f64::from(frame + 1)).max(25.)),
                        194 => assert!(cap > 25. && cap < 250.),
                        195..206 => assert!(cap <= previous),
                        206..235 => assert_eq!(cap, 25.),
                        439 => assert_eq!(cap, 250.),
                        _ => {}
                    }
                    previous = cap;
                }
            }
        }
    }

    #[test]
    fn request_needs_target_and_command_on_the_same_side() {
        assert_eq!(request_error(8., 3.), 3.);
        assert_eq!(request_error(-2., -9.), -2.);
        for (t, c) in [(5., -1.), (-5., 1.), (0., 4.), (4., 0.), (f64::NAN, 1.)] {
            assert_eq!(request_error(t, c), 0.);
        }
    }

    #[test]
    fn helping_driver_keeps_partial_authority_and_recovers_sooner() {
        for side in [1., -1.] {
            let mut a = full();
            assert_eq!(
                hold(&mut a, input(side * 500., side * 6.), 100),
                ASSIST_TORQUE
            );
            assert_eq!(a.override_count, 0);
            assert_eq!(hold(&mut a, input(0., side * 2.), 60), 250.);
        }
    }

    #[test]
    fn opposing_passing_or_uncertain_input_still_yields_at_once() {
        for i in [
            input(500., -6.),
            input(500., 0.),
            input(500., 0.5),
            AuthorityInput {
                y_std: Some(0.31),
                ..input(500., 6.)
            },
            AuthorityInput {
                y_std: None,
                ..input(500., 6.)
            },
        ] {
            assert_eq!(hold(&mut full(), i, 12), 25.);
        }
        // Passing the command ends assistance on that frame.
        let mut a = full();
        hold(&mut a, input(500., 6.), 100);
        a.update(input(500., 0.2)).unwrap();
        assert!(a.assisting);
        a.update(input(500., -0.1)).unwrap();
        assert!(!a.assisting && a.max_torque == ASSIST_TORQUE - 20.);
        assert_eq!(hold(&mut a, input(500., -2.), 5), 25.);
        // Turning back does too, even before the filtered torque follows.
        let mut a = full();
        hold(&mut a, input(500., 6.), 100);
        assert_eq!(hold(&mut a, input(-500., 6.), 5), 25.);
    }

    #[test]
    fn turning_back_after_helping_never_raises_authority() {
        let mut a = full();
        hold(&mut a, input(300., 6.), 100);
        // The press is confirmed five frames late in both directions.
        for (torque, pressed, frames) in [(0., true, 4), (0., false, 3), (-500., false, 5)] {
            let i = AuthorityInput {
                pressed,
                ..input(torque, 6.)
            };
            for _ in 0..frames {
                let before = a.max_torque;
                assert!(a.update(i).unwrap() <= before);
            }
        }
        assert_eq!(hold(&mut a, input(-500., 6.), 6), 25.);
        // Letting go keeps the authority through the late confirmation.
        let mut a = full();
        hold(&mut a, input(300., 6.), 100);
        let i = AuthorityInput {
            pressed: true,
            ..input(-10., 6.)
        };
        assert_eq!(hold(&mut a, i, 5), ASSIST_TORQUE);
    }

    #[test]
    fn force_that_no_longer_helps_yields_without_a_confirmed_press() {
        let passed = input(180., -0.2);
        let uncertain = AuthorityInput {
            y_std: Some(0.45),
            ..input(180., 2.)
        };
        for i in [passed, uncertain, input(-180., 2.)] {
            let mut a = full();
            hold(&mut a, input(300., 2.), 100);
            assert_eq!(hold(&mut a, input(180., 2.), 100), ASSIST_TORQUE);
            assert_eq!(hold(&mut a, i, 5), 25.);
            assert_eq!(hold(&mut a, i, 100), 25.);
        }
        // One confirmed frame against the command does not end the episode.
        let mut a = full();
        hold(&mut a, input(300., 2.), 100);
        hold(&mut a, input(-300., 2.), 1);
        assert_eq!(hold(&mut a, input(-180., 2.), 100), 25.);
        // Opposing force restarts the release timer.
        let mut a = AngleAuthority::default();
        hold(&mut a, input(300., 2.), 6);
        hold(&mut a, input(0., 2.), 9);
        hold(&mut a, input(-180., 2.), 4);
        hold(&mut a, input(0., 2.), 1);
        assert_eq!(
            hold(
                &mut a,
                AuthorityInput {
                    pressed: false,
                    ..input(-500., 2.)
                },
                5
            ),
            25.
        );
    }

    #[test]
    fn a_brief_gap_does_not_pin_the_authority_high() {
        let mut a = full();
        assert!(hold(&mut a, input(300., 1.2), 5) > ASSIST_TORQUE);
        hold(&mut a, input(240., 0.9), 1);
        assert_eq!(hold(&mut a, input(300., 0.9), 15), ASSIST_TORQUE);
        let mut a = full();
        hold(&mut a, input(300., 1.2), 5);
        assert_eq!(hold(&mut a, input(240., 0.9), 15), ASSIST_TORQUE);
    }

    #[test]
    fn opposing_force_stops_the_recovery_after_helping() {
        let mut a = full();
        hold(&mut a, input(300., 2.), 100);
        assert!(hold(&mut a, input(0., 2.), 20) > ASSIST_TORQUE);
        assert_eq!(hold(&mut a, input(-210., 2.), 8), 25.);
        assert_eq!(hold(&mut a, input(-210., 2.), 120), 25.);
    }

    #[test]
    fn a_growing_lean_against_the_command_never_reaches_full_authority() {
        for quiet in 30..75 {
            let mut a = full();
            hold(&mut a, input(300., 2.), 60);
            hold(&mut a, input(0., 2.), quiet);
            for step in 1..=10 {
                hold(&mut a, input(-20. * f64::from(step), 2.), 1);
            }
            if a.helping {
                assert_eq!(hold(&mut a, input(-210., 2.), 110), 25.);
            } else {
                assert_eq!(a.max_torque, 250.); // recovered before the lean
            }
        }
        let mut a = full();
        hold(&mut a, input(300., 2.), 60);
        hold(&mut a, input(120., -0.6), 27);
        hold(&mut a, input(180., -0.6), 50);
        assert_eq!(hold(&mut a, input(210., -0.6), 60), 25.);
    }

    #[test]
    fn recovered_authority_ignores_the_earlier_helping_side() {
        let mut a = full();
        hold(&mut a, input(500., 6.), 100);
        assert_eq!(hold(&mut a, input(0., 2.), 100), 250.);
        assert_eq!(hold(&mut a, input(-160., 2.), 100), 250.);
    }

    #[test]
    fn assistance_after_an_override_rises_gradually() {
        let mut a = full();
        assert_eq!(hold(&mut a, input(500., -6.), 20), 25.);
        a.update(input(500., 6.)).unwrap();
        assert_eq!(a.max_torque, 26.5);
        assert_eq!(hold(&mut a, input(500., 6.), 100), ASSIST_TORQUE);
    }
}
