//! Re-check the same model frame, driver inputs, live setting and toll cue.
//! Like the Python controller, only reduce the selected request before limits.
use crate::{
    inputs::{HiPassGuide, Inputs},
    parameters::Parameters,
};
use openpilot_cereal::log_capnp::model_data_v2;

pub(crate) fn decode(model: model_data_v2::Reader<'_>) -> Option<HiPassGuide> {
    if !model.has_hi_pass_guide() || model.get_turn_guide().ok()?.get_mode() == 2 {
        return None;
    }
    let g = model.get_hi_pass_guide().ok()?;
    let support = g.get_support();
    let center_y = f64::from(g.get_center_y());
    let error = f64::from(g.get_path_error());
    let distance = g.get_distance();
    let probs = model.get_lane_line_probs().ok()?;
    (g.get_mode() == 2
        && g.get_diagnostic() == 5
        && g.get_anchored()
        && (4..=26).contains(&support)
        && g.get_matches() >= 5 + support
        && (20..=180).contains(&distance)
        && center_y.abs() <= 0.48
        && (0.10..=0.35).contains(&error.abs())
        && probs.len() == 4
        && (1..=2).all(|i| (0.0..0.45).contains(&f64::from(probs.get(i)))))
    .then_some(HiPassGuide {
        center_y,
        error,
        distance,
        support,
    })
}

pub(crate) fn target(s: &Inputs, raw: f64, params: &mut impl Parameters) -> f64 {
    let Some(g) = s.model.hipass else { return raw };
    let car = &s.car;
    let now = (s.now * 1e9).round() as u64;
    let recent =
        |stamp: u64, age: u64| stamp > 0 && now.checked_sub(stamp).is_some_and(|n| n < age);
    if !s.startup.services.boundary.checks
        || !s.model_checks
        || !recent(s.model.eof_ns, 150_000_000)
        || !recent(s.times.car, 150_000_000)
        || !recent(s.times.nav, 350_000_000)
        || s.model.maneuver
        || s.model.lane_change
        || !car.can_valid
        || car.can_timeout
        || !car.drive
        || !car.hipass_clear
        || car.steering_pressed
        || car.blinker
        || car.gas
        || car.brake
        || car.standstill
        || !(15. / 3.6..=70. / 3.6).contains(&car.speed)
        || s.carrot.turn_info != 6
        || !(20.0..=f64::from(g.distance)).contains(&s.carrot.turn_distance)
        || f64::from(g.distance) - s.carrot.turn_distance > 5.
        || !raw.is_finite()
        || raw.abs() <= 0.0005
        || raw.abs() > 0.025
        || raw * g.error <= 0.
        || params.integer("HiPassGuide").ok() != Some(2)
    {
        return raw;
    }
    let stripe = 2. * g.center_y / (64. + g.center_y * g.center_y);
    if raw * stripe < 0. || stripe.abs() >= raw.abs() {
        return raw;
    }
    let delta = (0.08 * raw.abs())
        .min(0.0006)
        .min(0.08 / (car.speed * car.speed))
        .min(0.25 * (raw.abs() - stripe.abs()));
    raw - (delta * ((f64::from(g.support) - 3.) / 6.).min(1.)).copysign(raw)
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::Builder;

    #[test]
    fn require_complete_valid_wire_evidence() {
        for case in [
            "valid",
            "monitor",
            "no_anchor",
            "short",
            "strong",
            "bad",
            "conflict",
            "far",
            "diagnostic",
            "no_prob",
        ] {
            let mut msg = Builder::new_default();
            let mut m = msg.init_root::<model_data_v2::Builder>();
            if case != "no_prob" {
                m.set_lane_line_probs(&[0., 0.1, if case == "strong" { 0.8 } else { 0.1 }, 0.][..])
                    .unwrap();
            }
            if case == "conflict" {
                m.reborrow().init_turn_guide().set_mode(2);
            }
            let mut g = m.reborrow().init_hi_pass_guide();
            g.set_mode(if case == "monitor" { 1 } else { 2 });
            g.set_matches(if case == "short" { 8 } else { 11 });
            g.set_support(6);
            g.set_diagnostic(if case == "diagnostic" { 3 } else { 5 });
            g.set_anchored(case != "no_anchor");
            g.set_distance(if case == "far" { 221 } else { 110 });
            g.set_path_error(if case == "bad" { f32::NAN } else { -0.2 });
            assert_eq!(decode(m.into_reader()).is_some(), case == "valid", "{case}");
        }
    }
}
