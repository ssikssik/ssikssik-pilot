use super::{check_time, GapLead, Plan};
use crate::{lead::Lead, Error};
use openpilot_control_policy::math::{clip, maximum, minimum};

#[derive(Clone, Copy, Debug, serde::Deserialize)]
pub struct CreditInput {
    pub speed: f64,
    pub max_accel: f64,
    pub follow: f64,
    pub stop_distance: f64,
    pub ratio: f64,
}

impl Plan {
    pub fn credit(
        &self,
        primary: Option<&Lead>,
        horizons: &[f64],
        input: CreditInput,
    ) -> Result<Vec<f64>, Error> {
        let mut output = vec![0.; horizons.len()];
        self.fill_credit(primary, horizons, input, &mut output)?;
        Ok(output)
    }

    pub(crate) fn fill_credit(
        &self,
        primary: Option<&Lead>,
        horizons: &[f64],
        input: CreditInput,
        output: &mut [f64],
    ) -> Result<(), Error> {
        if output.len() != horizons.len() {
            return Err(Error::Contract("lane-change credit dimensions"));
        }
        output.fill(0.);
        let Some(lead) = GapLead::read(primary) else {
            return Ok(());
        };
        let CreditInput {
            speed,
            max_accel,
            follow,
            stop_distance,
            ratio,
        } = input;
        let enabled = if self.fast {
            self.active
                && 0. < self.confidence
                && self.confidence <= 1.
                && 0. <= self.clearance
                && self.clearance <= 2.5
                && lead.id == self.primary_id
                && lead.speed >= 4.
                && lead.acceleration >= -1.
                && [speed, max_accel, follow, stop_distance]
                    .iter()
                    .all(|v| v.is_finite())
                && (5. ..=35.).contains(&speed)
                && 0. < follow
                && follow <= 3.
                && stop_distance >= 0.
        } else {
            self.active
                && 0. < self.confidence
                && self.confidence <= 1.
                && 0. < self.clearance
                && self.clearance <= 2.5
                && !self.targets.is_empty()
                && lead.id == self.primary_id
                && lead.speed >= 4.
                && lead.acceleration >= -1.
                && [speed, max_accel, follow, stop_distance, ratio]
                    .iter()
                    .all(|v| v.is_finite())
                && (5. ..=35.).contains(&speed)
                && follow >= 0.8
                && 0. < ratio
                && ratio < 1.
        };
        if !enabled {
            return Ok(());
        }
        let accel = maximum(0., max_accel);
        let clearance_end = self.clearance + 0.35;
        for (index, obstacle) in std::iter::once(&lead)
            .chain(self.targets.iter())
            .enumerate()
        {
            let brake = minimum(-1., obstacle.acceleration);
            let own = minimum(0., obstacle.acceleration);
            for sample in 0..61 {
                let time = check_time(sample);
                let ego_x = speed * time + 0.5 * accel * time.powi(2);
                let ego_speed = speed + accel * time;
                let blocked = if index == 0 {
                    let moving = minimum(time, maximum(0., obstacle.speed) / -brake);
                    let obstacle_x = obstacle.distance
                        + obstacle.speed * moving
                        + 0.5 * brake * moving.powi(2);
                    let obstacle_speed = maximum(0., obstacle.speed + brake * time);
                    let gap = obstacle_x - ego_x;
                    let minimum = maximum(8., stop_distance + 2.)
                        + maximum(0., ego_speed - obstacle_speed).powi(2) / 5.;
                    let before_clearance = if self.clearance > 0. {
                        time <= clearance_end
                    } else {
                        true
                    };
                    before_clearance && gap <= minimum
                } else if self.fast {
                    let own_t = if own < 0. {
                        minimum(time, maximum(0., obstacle.speed) / -own)
                    } else {
                        time
                    };
                    let own_x =
                        obstacle.distance + obstacle.speed * own_t + 0.5 * own * own_t.powi(2);
                    let own_v = maximum(0., obstacle.speed + own * time);
                    // Keep the stricter of the previous and normal MPC gaps at every sample.
                    // Ego can catch up with an initially faster target during the manoeuvre.
                    let brake = if own_v > ego_speed {
                        super::FAST_OPENING_COMFORT_BRAKE
                    } else {
                        super::FAST_COMFORT_BRAKE
                    };
                    let follow_gap =
                        own_x - ego_x + (own_v.powi(2) - ego_speed.powi(2)) / (2. * brake);
                    follow_gap <= stop_distance + follow * ego_speed
                        || own_x - ego_x <= stop_distance
                } else {
                    let moving = minimum(time, maximum(0., obstacle.speed) / -brake);
                    let obstacle_x = obstacle.distance
                        + obstacle.speed * moving
                        + 0.5 * brake * moving.powi(2);
                    let obstacle_speed = maximum(0., obstacle.speed + brake * time);
                    let gap = obstacle_x - ego_x;
                    let minimum = stop_distance
                        + follow * ego_speed
                        + maximum(0., ego_speed.powi(2) - obstacle_speed.powi(2)) / 5.;
                    gap <= minimum
                };
                if blocked {
                    return Ok(());
                }
            }
        }
        let (amount, start) = if self.fast {
            (follow * speed * self.confidence, 0.15)
        } else {
            let amount = minimum(
                minimum(4., 0.25 * speed),
                (1. - maximum(0.8, ratio)) * follow * speed,
            ) * self.confidence;
            (amount, clearance_end)
        };
        for (value, time) in output.iter_mut().zip(horizons) {
            *value = amount * clip((time - start) / 0.5, 0., 1.);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reused_mpc_output_is_cleared_on_rejection() -> Result<(), Error> {
        let primary = Lead {
            status: true,
            radar: true,
            radar_track_id: 4,
            d_rel: 25.,
            v_lead: 20.,
            ..Lead::default()
        };
        let target = Lead {
            radar_track_id: 5,
            d_rel: 80.,
            ..primary
        };
        let plan = Plan {
            active: true,
            primary_id: 4,
            targets: vec![GapLead::read(Some(&target)).unwrap()],
            confidence: 1.,
            clearance: 1.,
            ..Plan::default()
        };
        let input = CreditInput {
            speed: 10.,
            max_accel: 0.,
            follow: 1.5,
            stop_distance: 5.,
            ratio: 0.9,
        };
        let times = [0., 1., 2.];
        let mut output = [0.; 3];
        plan.fill_credit(Some(&primary), &times, input, &mut output)?;
        assert_eq!(output[0], 0.);
        assert_eq!(output[1], 0.);
        assert!((output[2] - 1.5).abs() < 1e-12);
        assert_eq!(plan.credit(Some(&primary), &times, input)?, output);
        plan.fill_credit(None, &times, input, &mut output)?;
        assert_eq!(output, [0.; 3]);
        assert!(plan.fill_credit(None, &times, input, &mut []).is_err());
        Ok(())
    }

    #[test]
    fn normal_credit_waits_for_clearance_but_fast_ramp_starts_at_0_15s() -> Result<(), Error> {
        let primary = Lead {
            status: true,
            radar: true,
            radar_track_id: 1,
            d_rel: 35.,
            v_lead: 15.,
            ..Lead::default()
        };
        let target = Lead {
            radar_track_id: 2,
            d_rel: 120.,
            ..primary
        };
        let input = CreditInput {
            speed: 15.,
            max_accel: 1.,
            follow: 1.3,
            stop_distance: 6.,
            ratio: 0.5,
        };
        for clearance in [0.5, 1.5] {
            let times = [
                0.15,
                0.40,
                0.65,
                clearance + 0.35,
                clearance + 0.60,
                clearance + 0.85,
            ];
            let normal = Plan {
                active: true,
                primary_id: 1,
                targets: vec![GapLead::read(Some(&target)).unwrap()],
                clearance,
                confidence: 1.,
                fast: false,
                ..Plan::default()
            };
            let fast = Plan {
                fast: true,
                ..normal.clone()
            };
            let normal_out = normal.credit(Some(&primary), &times, input)?;
            let fast_out = fast.credit(Some(&primary), &times, input)?;
            for (got, want) in normal_out
                .iter()
                .zip([0., 0., 0., 0., 1.875, 3.75])
            {
                assert!((got - want).abs() < 1e-12, "got {got} want {want}");
            }
            for (got, want) in fast_out
                .iter()
                .zip([0., 9.75, 19.5, 19.5, 19.5, 19.5])
            {
                assert!((got - want).abs() < 1e-12, "got {got} want {want}");
            }
        }
        Ok(())
    }

    #[test]
    fn fast_credit_keeps_the_stricter_gap_at_each_predicted_speed() -> Result<(), Error> {
        let primary = Lead {
            status: true,
            radar: true,
            radar_track_id: 1,
            d_rel: 50.,
            v_lead: 21.,
            ..Lead::default()
        };
        let input = CreditInput {
            speed: 25.,
            max_accel: 0.8,
            follow: 0.7,
            stop_distance: 5.,
            ratio: 1.,
        };
        // At 3 s ego reaches 27.4 m/s. A target initially pulling away can become slower.
        for (speed, blocked, clear) in [(28., 12., 12.2), (26., 40., 40.4), (23., 79., 80.)] {
            for (distance, expected) in [(blocked, 0.), (clear, 17.5)] {
                let plan = Plan {
                    active: true,
                    primary_id: 1,
                    targets: vec![GapLead {
                        id: 2,
                        distance,
                        lateral: 3.5,
                        relative_speed: speed - input.speed,
                        speed,
                        acceleration: 0.,
                    }],
                    confidence: 1.,
                    fast: true,
                    ..Plan::default()
                };
                let out = plan.credit(Some(&primary), &[0., 0.65], input)?;
                assert_eq!(out, [0., expected], "speed={speed} distance={distance}");
            }
        }
        Ok(())
    }

    #[test]
    fn fast_credit_allows_empty_targets_and_checks_zero_clearance_full_horizon() -> Result<(), Error>
    {
        let primary = Lead {
            status: true,
            radar: true,
            radar_track_id: 1,
            d_rel: 50.,
            v_lead: 25.,
            ..Lead::default()
        };
        let plan = Plan {
            active: true,
            primary_id: 1,
            targets: vec![],
            clearance: 0.0,
            confidence: 1.0,
            fast: true,
            ..Plan::default()
        };
        let input = CreditInput {
            speed: 25.,
            max_accel: 0.8,
            follow: 0.7,
            stop_distance: 5.,
            ratio: 1.0,
        };
        // Far enough that full 3.0s horizon stays clear -> credit granted
        let out = plan.credit(Some(&primary), &[0.0, 0.15, 0.65], input)?;
        assert_eq!(out[0], 0.0);
        assert_eq!(out[1], 0.0);
        assert!((out[2] - 0.7 * 25.).abs() < 1e-12);

        // Close lead checked over full 3.0s horizon when clearance == 0.0 -> blocked
        let close = Lead {
            d_rel: 14.6,
            v_lead: 24.6,
            v_rel: -0.4,
            ..primary
        };
        let blocked = plan.credit(Some(&close), &[0.0, 0.15, 0.65], input)?;
        assert_eq!(blocked, vec![0.0; 3]);
        Ok(())
    }
}
