//! Warning and drive cues shared by the surround floor and its readouts.
use crate::models::ClusterUiState;
use std::f64::consts::{PI, TAU};

/// -1 left, 1 right, 0 clear. Ignores hazards, conflicting and stale inputs.
#[must_use]
pub fn warning_side(state: &ClusterUiState) -> i32 {
    if !state.blindspot_data_valid {
        return 0;
    }
    let lamps = state.rear_lamps.unwrap_or_default();
    match (
        state.left_signal || lamps.left,
        state.right_signal || lamps.right,
    ) {
        (true, false) if state.left_blindspot => -1,
        (false, true) if state.right_blindspot => 1,
        _ => 0,
    }
}

#[must_use]
pub fn warning_pulse(now: f64) -> f64 {
    0.72 + 0.28 * (now * TAU / 1.3).sin()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandKind {
    Coast,
    Accelerate,
    Decelerate,
}
/// Signed bar for the acceleration sent to the car.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    pub kind: CommandKind,
    pub fraction: f64,
    pub color: [u8; 3],
}

/// A dark brake lamp does not prove regeneration, so its colour differs from an unknown one.
#[must_use]
pub fn command_readout(state: &ClusterUiState, dark: bool) -> Option<Command> {
    let accel = state.sent_accel_mps2.filter(|accel| {
        accel.is_finite() && state.assist_activity.is_some_and(|on| on.longitudinal)
    })?;
    let pick = |night: [u8; 3], day: [u8; 3]| if dark { night } else { day };
    Some(if accel.abs() <= 0.05 {
        Command {
            kind: CommandKind::Coast,
            fraction: 0.0,
            color: pick([189, 204, 221], [67, 80, 94]),
        }
    } else if accel > 0.0 {
        Command {
            kind: CommandKind::Accelerate,
            fraction: (accel / 2.0).min(1.0),
            color: pick([78, 235, 182], [0, 115, 80]),
        }
    } else {
        Command {
            kind: CommandKind::Decelerate,
            fraction: (accel / 2.0).max(-1.0),
            color: match state.rear_lamps.map(|lamps| lamps.brake) {
                None => pick([182, 206, 238], [60, 80, 110]),
                Some(true) => pick([255, 111, 102], [180, 30, 31]),
                Some(false) => pick([255, 187, 82], [150, 80, 0]),
            },
        }
    })
}

/// Eases the turn-lamp glow at the panel edges.
#[derive(Default)]
pub struct TurnEdgePulse {
    last: Option<f64>,
    levels: [f64; 2],
}
impl TurnEdgePulse {
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn update(&mut self, now: f64, lights: (bool, bool)) -> (f64, f64) {
        if self
            .last
            .is_some_and(|last| !(0.0..=0.4).contains(&(now - last)))
        {
            self.reset();
        }
        let elapsed = self.last.map_or(0.0, |last| now - last);
        self.last = Some(now);
        for (level, lit, other) in [(0, lights.0, lights.1), (1, lights.1, lights.0)] {
            let level = &mut self.levels[level];
            *level = if lit {
                (*level + elapsed / 0.30).min(1.0)
            } else if other {
                // Don't suggest hazards when changing sides.
                0.0
            } else {
                (*level - elapsed / 0.34).max(0.0)
            };
        }
        let ease = |level: f64| 0.5 - 0.5 * (PI * level).cos();
        (ease(self.levels[0]), ease(self.levels[1]))
    }
}
