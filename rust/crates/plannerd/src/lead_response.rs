use crate::{Error, preview::acceleration_signal, types::MpcSource};
use openpilot_control_policy::math::{maximum, minimum};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy)]
struct Tuning {
    horizon: f64,
    closing_floor: f64,
    accel_cost: f64,
    jerk_cost: f64,
    rise_time: f64,
    gap_fade: f64,
    accel_fade: f64,
}

fn tuning(level: i32) -> Option<Tuning> {
    let [
        horizon,
        closing_floor,
        accel_cost,
        jerk_cost,
        rise_time,
        gap_fade,
        accel_fade,
    ] = match level {
        1 => [0.00, 0.00, 0.70, 0.75, 0.80, 2.00, 0.50],
        2 => [0.10, -0.05, 0.50, 0.60, 0.60, 1.50, 0.40],
        3 => [0.25, -0.10, 0.35, 0.48, 0.40, 1.00, 0.30],
        4 => [0.40, -0.15, 0.18, 0.35, 0.15, 0.50, 0.15],
        5 => [0.50, -0.20, 0.05, 0.15, 0.00, 0.00, 0.00],
        _ => return None,
    };
    Some(Tuning {
        horizon,
        closing_floor,
        accel_cost,
        jerk_cost,
        rise_time,
        gap_fade,
        accel_fade,
    })
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ResponseInput {
    pub level: i32,
    pub enabled: bool,
    pub source: MpcSource,
    pub lead_status: bool,
    pub lead_acceleration: f64,
    pub ego_acceleration: f64,
    pub relative_speed: f64,
    pub gap_margin: f64,
    pub speed_error: f64,
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct LeadRequest {
    pub active: bool,
    pub level: i32,
    pub lead_accel_signal: f64,
    pub a_change_cost_factor: f64,
    pub jerk_cost_factor: f64,
    pub strength: f64,
}

impl Default for LeadRequest {
    fn default() -> Self {
        Self {
            active: false,
            level: 0,
            lead_accel_signal: 0.,
            a_change_cost_factor: 1.,
            jerk_cost_factor: 1.,
            strength: 0.,
        }
    }
}

pub fn request(input: ResponseInput) -> LeadRequest {
    let level = input.level.clamp(0, 5);
    let (allowed, cruise) = match input.source {
        MpcSource::Lead0 | MpcSource::Lead1 => (true, false),
        // Between the target gap and the set speed the source is usually cruise.
        MpcSource::Cruise => (level > 0, true),
        MpcSource::E2e => (false, false),
    };
    if !input.enabled
        || !input.lead_status
        || !allowed
        || ![
            input.lead_acceleration,
            input.ego_acceleration,
            input.relative_speed,
            input.gap_margin,
        ]
        .iter()
        .all(|value| value.is_finite())
    {
        return LeadRequest::default();
    }
    let signal = acceleration_signal(input.lead_acceleration, input.ego_acceleration);
    let inactive = LeadRequest {
        level,
        lead_accel_signal: signal,
        ..LeadRequest::default()
    };
    if cruise && (!input.speed_error.is_finite() || input.speed_error <= 1. / 3.6) {
        return inactive;
    }
    let Some(tuning) = tuning(level) else {
        return inactive;
    };
    // A gentle level must not stay active where a stronger one already stops.
    let horizon = if level <= 2 && signal < 0. {
        self::tuning(5).map_or(tuning.horizon, |strongest| strongest.horizon)
    } else {
        tuning.horizon
    };
    if input.gap_margin <= 0.
        || input.relative_speed < tuning.closing_floor
        || input.lead_acceleration <= 0.10
        || (level < 5 && !cruise && signal <= 0.)
        || input.relative_speed + signal * horizon < 0.
    {
        return inactive;
    }
    let strength = if tuning.gap_fade > 0. {
        let signal = if cruise {
            input.lead_acceleration - 0.10
        } else {
            minimum(input.lead_acceleration - 0.10, signal)
        };
        minimum(
            minimum(1., input.gap_margin / tuning.gap_fade),
            signal / tuning.accel_fade,
        )
    } else {
        1.
    };
    LeadRequest {
        active: true,
        level,
        lead_accel_signal: signal,
        strength,
        a_change_cost_factor: if strength == 1. {
            tuning.accel_cost
        } else {
            1. - strength * (1. - tuning.accel_cost)
        },
        jerk_cost_factor: if strength == 1. {
            tuning.jerk_cost
        } else {
            1. - strength * (1. - tuning.jerk_cost)
        },
    }
}

/// Release a brake sooner once the lead is clearly faster. Only smoothing costs
/// change: the MPC still decides whether the gap itself needs more braking.
const RELEASE_ACCEL_COST: f64 = 0.15;
const RELEASE_JERK_COST: f64 = 0.35;
const RELEASE_VREL: [f64; 2] = [0.3, 1.0];
const RELEASE_EGO_DECEL: [f64; 2] = [0.1, 0.4];
/// Metres below the target gap.
const RELEASE_GAP_FADE: f64 = 2.;

/// How strongly (0..1) to ease the smoothing that keeps braking after the lead has become faster.
pub fn release_strength(input: ResponseInput) -> f64 {
    // A lead that is braking again, a set speed below the current one or braking
    // for a stop keeps the normal release.
    if !input.enabled
        || input.source == MpcSource::E2e
        || !input.lead_status
        || ![
            input.lead_acceleration,
            input.ego_acceleration,
            input.relative_speed,
            input.speed_error,
            input.gap_margin,
        ]
        .iter()
        .all(|value| value.is_finite())
        || input.lead_acceleration < -0.10
        || input.speed_error <= 1. / 3.6
    {
        return 0.;
    }
    let opening = (input.relative_speed - RELEASE_VREL[0]) / (RELEASE_VREL[1] - RELEASE_VREL[0]);
    let braking = (-input.ego_acceleration - RELEASE_EGO_DECEL[0])
        / (RELEASE_EGO_DECEL[1] - RELEASE_EGO_DECEL[0]);
    // A clearly short gap still needs its braking.
    let reserve = 1. + input.gap_margin / RELEASE_GAP_FADE;
    maximum(0., minimum(1., minimum(reserve, minimum(opening, braking))))
}

pub fn apply_release(strength: f64, a_change_factor: f64, jerk_factor: f64) -> (f64, f64) {
    if strength <= 0. {
        return (a_change_factor, jerk_factor);
    }
    (
        minimum(a_change_factor, 1. - strength * (1. - RELEASE_ACCEL_COST)),
        minimum(jerk_factor, 1. - strength * (1. - RELEASE_JERK_COST)),
    )
}

#[derive(Debug, Default)]
pub struct LeadResponseState {
    strength: f64,
    key: Option<(i32, i32)>,
}

impl LeadResponseState {
    pub fn update(
        &mut self,
        request: LeadRequest,
        dt: f64,
        track_id: i32,
    ) -> Result<LeadRequest, Error> {
        let key = (request.level, track_id);
        if !request.active || track_id < 0 || !dt.is_finite() || dt <= 0. {
            self.strength = 0.;
            self.key = None;
            return Ok(LeadRequest::default());
        }
        if self.key != Some(key) {
            self.strength = 0.;
        }
        self.key = Some(key);
        let tuning = tuning(request.level).ok_or(Error::Contract("active lead response level"))?;
        if request.level == 5 {
            self.strength = request.strength;
            return Ok(request);
        }
        self.strength = if tuning.rise_time > 0. {
            minimum(request.strength, self.strength + dt / tuning.rise_time)
        } else {
            request.strength
        };
        Ok(LeadRequest {
            strength: self.strength,
            a_change_cost_factor: 1. - self.strength * (1. - tuning.accel_cost),
            jerk_cost_factor: 1. - self.strength * (1. - tuning.jerk_cost),
            ..request
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input() -> ResponseInput {
        ResponseInput {
            level: 2,
            enabled: true,
            source: MpcSource::Cruise,
            lead_status: true,
            lead_acceleration: 1.1,
            ego_acceleration: 0.,
            relative_speed: 0.4,
            gap_margin: 3.,
            speed_error: 5.,
        }
    }

    #[test]
    fn every_enabled_level_responds_with_a_cruise_source() {
        let factors = [
            (1, 0.70, 0.75),
            (2, 0.50, 0.60),
            (3, 0.35, 0.48),
            (4, 0.18, 0.35),
            (5, 0.05, 0.15),
        ];
        for (level, a_change, jerk) in factors {
            for source in [MpcSource::Cruise, MpcSource::Lead0] {
                let result = request(ResponseInput {
                    level,
                    source,
                    ..input()
                });
                assert!(result.active);
                assert_eq!(
                    (result.a_change_cost_factor, result.jerk_cost_factor),
                    (a_change, jerk)
                );
            }
        }
        assert!(
            !request(ResponseInput {
                level: 0,
                ..input()
            })
            .active
        );
        assert!(
            !request(ResponseInput {
                source: MpcSource::E2e,
                ..input()
            })
            .active
        );
    }

    #[test]
    fn brake_release_keeps_the_braking_for_a_short_gap_or_a_stop() {
        let strength = |source, gap_margin| {
            release_strength(ResponseInput {
                level: 1,
                enabled: true,
                source,
                lead_status: true,
                lead_acceleration: 0.2,
                ego_acceleration: -1.,
                relative_speed: 1.5,
                gap_margin,
                speed_error: 5.,
            })
        };
        assert_eq!(strength(MpcSource::Lead0, 0.), 1.);
        assert_eq!(strength(MpcSource::Cruise, 5.), 1.);
        assert_eq!(strength(MpcSource::Lead1, -1.), 0.5);
        assert_eq!(strength(MpcSource::E2e, 5.), 0.);
        for margin in [-2., -11.5, f64::INFINITY, f64::NAN] {
            assert_eq!(strength(MpcSource::Lead0, margin), 0.);
        }
    }

    #[test]
    fn a_gentle_level_is_never_active_where_the_strongest_is_not() {
        for source in [MpcSource::Cruise, MpcSource::Lead0] {
            for relative_speed in [0., 0.06, 0.2, 0.5, 1.] {
                for ego_acceleration in [-0.5, 0., 0.8, 1.7] {
                    let [one, two, five] = [1, 2, 5].map(|level| {
                        request(ResponseInput {
                            level,
                            enabled: true,
                            source,
                            lead_status: true,
                            lead_acceleration: 0.6,
                            ego_acceleration,
                            relative_speed,
                            gap_margin: 4.,
                            speed_error: 4.,
                        })
                        .active
                    });
                    assert!(one <= two && two <= five);
                }
            }
        }
    }

    #[test]
    fn brake_release_eases_only_while_braking_behind_a_faster_lead() {
        let base = ResponseInput {
            lead_acceleration: 0.2,
            ego_acceleration: -1.,
            relative_speed: 1.5,
            ..input()
        };
        assert_eq!(release_strength(base), 1.);
        assert!(
            (release_strength(ResponseInput {
                relative_speed: 0.65,
                ..base
            }) - 0.5)
                .abs()
                < 1e-9
        );
        assert!(
            (release_strength(ResponseInput {
                ego_acceleration: -0.25,
                ..base
            }) - 0.5)
                .abs()
                < 1e-9
        );
        for blocked in [
            ResponseInput {
                enabled: false,
                ..base
            },
            ResponseInput {
                lead_status: false,
                ..base
            },
            ResponseInput {
                relative_speed: 0.3,
                ..base
            },
            ResponseInput {
                relative_speed: -2.,
                ..base
            },
            ResponseInput {
                ego_acceleration: 0.,
                ..base
            },
            ResponseInput {
                lead_acceleration: -0.2,
                ..base
            },
            ResponseInput {
                speed_error: 0.,
                ..base
            },
            ResponseInput {
                relative_speed: f64::NAN,
                ..base
            },
            ResponseInput {
                ego_acceleration: f64::NAN,
                ..base
            },
        ] {
            assert_eq!(release_strength(blocked), 0.);
        }
        assert_eq!(apply_release(0., 0.5, 0.6), (0.5, 0.6));
        let (a_change, jerk) = apply_release(1., 0.5, 0.6);
        assert!((a_change - 0.15).abs() < 1e-9 && (jerk - 0.35).abs() < 1e-9);
        assert_eq!(apply_release(1., 0.05, 0.15), (0.05, 0.15));
    }
}
