//! AlwaysLateral after modeld was restarted in Park for another internal model.

/// modelV2 publishes at 20 Hz. modeld needs longer than this to load a model.
const OUTAGE_S: f64 = 0.3;
/// One full model history.
const SETTLE_S: f64 = 5.0;
/// The manager gives the old modeld this long to stop. Its last frames can still
/// arrive after the shift to D.
const STOP_S: f64 = 5.0;

/// The driver can leave Park before the new model is up. selfdrived already
/// refuses engagement then, but AlwaysLateral would follow the last curvature.
/// Only an outage that began in Park counts, so a model failure while driving
/// keeps its existing handling.
#[derive(Clone, Copy, Debug, Default)]
pub struct ModelRestart {
    hold: bool,
    since: Option<f64>,
    /// Last time in Park.
    park: Option<f64>,
    /// Last model message, and whether it came in Park or soon after leaving it.
    last: f64,
    parked: bool,
}

impl ModelRestart {
    /// `ready`: controlsd saw its first complete inputs. `healthy`: modelV2 is
    /// alive and valid. Returns whether to hold.
    pub fn update(
        &mut self,
        ready: bool,
        park: bool,
        now: f64,
        model: f64,
        healthy: bool,
    ) -> bool {
        if park {
            self.park = Some(now);
        }
        if model != self.last {
            self.last = model;
            self.parked = self.park.is_some_and(|at| now - at <= STOP_S);
        }
        if ready && now - model > OUTAGE_S {
            self.hold |= self.parked;
            self.since = None;
        } else if !healthy {
            self.since = None;
        } else if self.hold && model - *self.since.get_or_insert(model) >= SETTLE_S {
            // In message time: only a new frame can end the wait.
            self.hold = false;
            self.since = None;
        }
        self.hold
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn holds_from_an_outage_in_park_until_the_new_model_has_settled() {
        let mut restart = ModelRestart::default();
        assert!(
            !restart.update(false, true, 9., 0., false),
            "startup is not a restart"
        );
        assert!(!restart.update(true, true, 10., 9.9, true));
        // Shifted to D right after modeld stopped.
        assert!(!restart.update(true, false, 10.1, 9.9, true));
        assert!(restart.update(true, false, 10.3, 9.9, true));
        // Back, but not valid yet.
        assert!(restart.update(true, false, 20., 19.95, false));
        assert!(restart.update(true, false, 26., 25.95, false));
        assert!(restart.update(true, false, 27., 26.95, true));
        assert!(restart.update(true, false, 31.9, 31.85, true));
        // A second gap starts the wait over.
        assert!(restart.update(true, false, 32.5, 31.9, true));
        assert!(restart.update(true, false, 33., 32.95, true));
        assert!(restart.update(true, false, 37.9, 37.85, true));
        // Stopped again just before the end: the last frame does not run out the wait.
        assert!(restart.update(true, false, 38.1, 37.85, true));
        assert!(restart.update(true, false, 38.2, 37.85, true));
        assert!(restart.update(true, false, 40., 39.95, true));
        assert!(restart.update(true, false, 44.9, 44.85, true));
        assert!(!restart.update(true, false, 45.1, 45.05, true));
    }

    #[test]
    fn a_last_frame_after_the_shift_to_drive_still_counts_as_park() {
        let mut restart = ModelRestart::default();
        assert!(!restart.update(true, true, 10., 9.95, true));
        assert!(!restart.update(true, false, 10.1, 10.05, true));
        assert!(restart.update(true, false, 10.4, 10.05, true));
    }

    #[test]
    fn a_model_failure_while_driving_keeps_its_existing_handling() {
        let mut restart = ModelRestart::default();
        assert!(!restart.update(true, false, 5., 5., true));
        assert!(!restart.update(true, false, 10., 5., false));
        // Park during the outage does not make it one that began there.
        assert!(!restart.update(true, true, 10.1, 5., false));
        assert!(!restart.update(true, false, 10.2, 5., false));
        assert!(!restart.update(true, false, 20., 19.95, true));
    }
}
