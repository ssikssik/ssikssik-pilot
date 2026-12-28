//! Offline numerical diagnostic for a recording starting in an EV4 recovery ramp.
//! Feed only the stamped rows from rust/tools/ssikssik_ev4_recovery.py.
use openpilot_card::brands::hyundai::{
    authority::{handover_policy, AngleAuthority, AuthorityInput},
    flags,
    limits::{angle_limit, AngleInput, TorqueLimits},
    steering_handover::{Input, ModelFreshness, SteeringHandover},
};
use serde::{Deserialize, Serialize};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const PREFIX: usize = 50; // half a second at 100 Hz, fixed before evaluating the rest

#[derive(Deserialize)]
struct Clip {
    initial: f32,
    angle: f64,
    ratio: f64,
    wheelbase: f64,
    rows: Vec<Row>,
}

#[derive(Deserialize)]
struct Row {
    now: u64,
    frame: u32,
    std: f64,
    speed: f64,
    measured: f64,
    pressed: bool,
    driver: f64,
    valid: bool,
    target: f64,
    cap: f32,
    wire: u8,
}

#[derive(Serialize)]
struct Estimate {
    lower: f64,
    upper: f64,
    repeats: u32,
    single: f64,
    single_len: usize,
}

// This inverse applies only to unpressed recovery at constant full rate followed
// by a taper. Validate the entire hypothesis with the production forward path.
fn estimate(initial: f32, prefix: &[Row], threshold: f64) -> Result<Estimate> {
    if prefix.len() != PREFIX || !(25.0..250.0).contains(&initial) {
        return Err("expected a partial recovery ramp".into());
    }
    // For yStd <= 0.1 the four repeat histories have distinct full rates.
    let mut modes = Vec::new();
    for repeats in 0..=3 {
        let mut a = AngleAuthority {
            max_torque: initial.into(),
            override_count: repeats,
            ..Default::default()
        };
        let cap = a.update(AuthorityInput {
            active: true,
            pressed: false,
            torque: 0.,
            threshold,
            y_std: Some(0.),
            request: 0.,
        })?;
        if cap as f32 == prefix[0].cap {
            modes.push((repeats, cap - f64::from(initial)));
        }
    }
    let [(repeats, rate)] = modes[..] else {
        return Err("ambiguous recovery rate".into());
    };
    let (mut lower, mut upper) = (-threshold, threshold);
    let (mut filtered, mut weight) = (0., 1.);
    let (mut cap, mut slope) = (f64::from(initial), 0.);
    let mut previous = initial;
    let mut single = None;
    for (i, r) in prefix.iter().enumerate() {
        if r.pressed
            || !r.valid
            || !(0.0..=0.1).contains(&r.std)
            || !(previous < r.cap && r.cap < 250.)
        {
            return Err("interrupted or saturated recovery ramp".into());
        }
        // filtered + weight * unknown_initial is the low-pass state.
        let gain = 0.01 / (0.12 + 0.01);
        filtered += gain * (r.driver - filtered);
        weight *= 1. - gain;
        let delta = f64::from(r.cap) - f64::from(previous);
        let center = f64::from(r.cap);
        let lo = (center + f64::from(r.cap.next_down())) / 2.;
        let hi = (center + f64::from(r.cap.next_up())) / 2.;
        if (previous + rate as f32) == r.cap {
            cap += rate;
            lower = lower.max((-0.6 * threshold - filtered) / weight);
            upper = upper.min((0.6 * threshold - filtered) / weight);
        } else {
            // The sign must be determined by earlier constraints alone.
            if (filtered + weight * lower) * (filtered + weight * upper) <= 0. {
                return Err("ambiguous filtered torque sign".into());
            }
            let sign = (filtered + weight * lower).signum();
            let scale = rate / (0.2 * threshold);
            cap += scale * (0.8 * threshold - sign * filtered);
            slope -= scale * sign * weight;
            single.get_or_insert((
                (sign * (0.8 * threshold - delta / scale) - filtered) / weight,
                i + 1,
            ));
        }
        if slope != 0. {
            let (a, b) = ((lo - cap) / slope, (hi - cap) / slope);
            lower = lower.max(a.min(b));
            upper = upper.min(a.max(b));
        }
        if lower >= upper {
            return Err("inconsistent Float32 recovery history".into());
        }
        previous = r.cap;
    }
    let (single, single_len) = single.ok_or("no usable recovery taper")?;
    Ok(Estimate {
        lower,
        upper,
        repeats,
        single,
        single_len,
    })
}

#[derive(Default, Serialize)]
struct Counts {
    samples: usize,
    cap_diff: usize,
    wire_diff: usize,
    peak: f64,
}
impl Counts {
    fn add(&mut self, row: &Row, value: f64) {
        self.samples += 1;
        let delta = (f64::from(value as f32) - f64::from(row.cap)).abs();
        self.cap_diff += usize::from((value as f32).to_bits() != row.cap.to_bits());
        self.wire_diff += usize::from((value + 0.5).floor() != f64::from(row.wire));
        self.peak = self.peak.max(delta);
    }
}

#[derive(Default, Serialize)]
struct Report {
    prefix: Counts,
    holdout: Counts,
    original_window: Counts,
}

fn replay(c: &Clip, threshold: f64, e: &Estimate, seed: f64) -> Result<Report> {
    let mut a = AngleAuthority {
        max_torque: c.initial.into(),
        filtered: seed,
        override_count: e.repeats,
        ..Default::default()
    };
    let mut angle = c.angle;
    let mut handover = SteeringHandover::default();
    let mut clock = ModelFreshness::default();
    let mut out = Report::default();
    let release_only =
        openpilot_drive_profiles::drive_profile("KIA_EV4").hyundai_steering_release_only;
    for (i, r) in c.rows.iter().enumerate() {
        let y_std = Some(r.std);
        angle = angle_limit(AngleInput {
            ev4: true,
            desired: r.target,
            previous: angle,
            speed: r.speed,
            measured: r.measured,
            active: true,
            wheelbase: c.wheelbase,
            ratio: c.ratio,
            max_angle: 175.,
            y_std,
        })?;
        let healthy = clock.update(Some(r.frame), y_std, r.now) && r.valid;
        let target_error = r.target - r.measured;
        let command_error = angle - r.measured;
        let (mode, request) = handover_policy(release_only, target_error, command_error);
        let baseline = a.update(AuthorityInput {
            active: true,
            pressed: r.pressed,
            torque: r.driver,
            threshold,
            y_std,
            request: if healthy { request } else { 0. },
        })?;
        let value = handover.update(Input {
            mode,
            now: r.now as f64 * 1e-9,
            baseline,
            minimum: 25.,
            maximum: 250.,
            driver: r.driver,
            threshold,
            pressed: r.pressed,
            assisting: a.bypasses_handover(),
            target_error,
            command_error,
            speed: r.speed,
            wheelbase: c.wheelbase,
            steer_ratio: c.ratio,
            active: true,
            valid: healthy,
        });
        if a.bypasses_handover() {
            a.max_torque = value;
        }
        if i >= e.single_len {
            out.original_window.add(r, value);
        }
        if i < PREFIX {
            out.prefix.add(r, value);
        } else {
            out.holdout.add(r, value);
        }
    }
    Ok(out)
}

fn main() -> Result<()> {
    let clip: Clip = serde_json::from_reader(std::io::stdin().lock())?;
    if clip.rows.len() <= PREFIX
        || clip
            .rows
            .windows(2)
            .any(|r| r[1].now <= r[0].now || r[1].now - r[0].now > 30_000_000)
    {
        return Err("missing contiguous recovery history or holdout".into());
    }
    let threshold = TorqueLimits::new("KIA_EV4", flags::CANFD).threshold;
    let estimate = estimate(clip.initial, &clip.rows[..PREFIX], threshold)?;
    let seed = (estimate.lower + estimate.upper) / 2.;
    let before = replay(&clip, threshold, &estimate, estimate.single)?;
    let after = replay(&clip, threshold, &estimate, seed)?;
    println!(
        "{}",
        serde_json::json!({"estimate":estimate,"seed":seed,"single_sample":before,"restored":after,"diagnostic_only":true})
    );
    if [&after.prefix, &after.holdout]
        .iter()
        .any(|v| v.cap_diff != 0 || v.wire_diff != 0)
    {
        return Err("recovery mismatch".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ramp(sign: f64) -> Clip {
        let mut a = AngleAuthority {
            max_torque: 80.,
            filtered: 7. * sign,
            override_count: 3,
            ..Default::default()
        };
        let rows = (0..80)
            .map(|i| {
                let driver = sign * 165.;
                let cap = a
                    .update(AuthorityInput {
                        active: true,
                        pressed: false,
                        torque: driver,
                        threshold: 250.,
                        y_std: Some(0.05),
                        request: 0.,
                    })
                    .unwrap();
                Row {
                    now: (i + 1) * 10_000_000,
                    frame: i as u32,
                    std: 0.05,
                    speed: 15.,
                    measured: 0.,
                    pressed: false,
                    driver,
                    valid: true,
                    target: 0.,
                    cap: cap as f32,
                    wire: (cap + 0.5).floor() as u8,
                }
            })
            .collect();
        Clip {
            initial: 80.,
            angle: 0.,
            ratio: 14.5,
            wheelbase: 2.83,
            rows,
        }
    }

    #[test]
    fn recover_both_signs_without_using_later_caps() {
        for sign in [-1., 1.] {
            let mut c = ramp(sign);
            let e = estimate(c.initial, &c.rows[..PREFIX], 250.).unwrap();
            assert!(e.lower < 7. * sign && 7. * sign < e.upper);
            assert_eq!(e.repeats, 3);
            let seed = (e.lower + e.upper) / 2.;
            let initial = replay(&c, 250., &e, seed).unwrap();
            assert_eq!(initial.prefix.cap_diff, 0);
            assert_eq!(initial.holdout.cap_diff, 0);
            c.rows[PREFIX + 1].cap = c.rows[PREFIX + 1].cap.next_up();
            c.rows[PREFIX + 2].wire += 1;
            let after = replay(&c, 250., &e, seed).unwrap();
            assert_eq!(after.holdout.cap_diff, 1);
            assert_eq!(after.holdout.wire_diff, 1);
        }
    }

    #[test]
    fn reject_interruption_missing_evidence_or_contradiction() {
        let mut c = ramp(1.);
        assert!(estimate(c.initial, &c.rows[..PREFIX - 1], 250.).is_err());
        let prefix = &mut c.rows[..PREFIX];
        prefix[27].pressed = true;
        assert!(estimate(c.initial, prefix, 250.).is_err());
        prefix[27].pressed = false;
        prefix[43].cap += 0.1;
        assert!(estimate(c.initial, prefix, 250.).is_err());
        for (i, r) in prefix.iter_mut().enumerate() {
            r.driver = 0.;
            r.cap = c.initial + (i + 1) as f32 * 0.75;
        }
        assert!(estimate(c.initial, prefix, 250.).is_err());
    }
}
