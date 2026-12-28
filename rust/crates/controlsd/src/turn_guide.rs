//! A same-frame, one-sided reduction of the selected left turn request.
//! Mirrors openpilot/selfdrive/controls/lib/turn_guide.py. Existing downstream
//! smoothing, lateral acceleration, rate and vehicle limits still apply.
use crate::{
    inputs::{Inputs, TurnGuide},
    parameters::Parameters,
};
use openpilot_cereal::log_capnp::model_data_v2;

/// Keep this independent of the optional lane-centering arrays. In particular
/// Parallax can be selected with those arrays disabled.
pub(crate) fn decode(model: model_data_v2::Reader<'_>) -> Option<TurnGuide> {
    if !model.has_turn_guide() {
        return None;
    }
    let g = model.get_turn_guide().ok()?;
    let (lane, count) = (g.get_entry_lane(), g.get_entry_count());
    let y = f64::from(g.get_center_y());
    let curvature = f64::from(g.get_curvature());
    let support = g.get_support();
    if g.get_mode() != 2
        || g.get_phase() != 2
        || support < 4
        || support > g.get_matches()
        || g.get_exit_pair() != 0
        || lane < 2
        || lane > count
        || count > 12
        || !matches!(g.get_color(), 1 | 2)
        || !(0.45..=1.8).contains(&f64::from(g.get_path_error()))
        || !(-3.0..=-0.35).contains(&y)
        || !(-0.08..0.0).contains(&curvature)
        || (curvature - 2. * y / (64. + y * y)).abs() > 1e-6
    {
        return None;
    }
    let probs = model.get_lane_line_probs().ok()?;
    if probs.len() < 3 || !(1..=2).all(|i| (0.0..0.35).contains(&f64::from(probs.get(i)))) {
        return None;
    }
    Some(TurnGuide { curvature, support })
}

pub(crate) fn target(input: &Inputs, raw: f64, params: &mut impl Parameters) -> f64 {
    let Some(guide) = input.model.turn_guide else {
        return crate::hipass_guide::target(input, raw, params);
    };
    let car = &input.car;
    let now = (input.now * 1e9).round() as u64;
    let recent = |stamp| stamp != 0 && now.checked_sub(stamp).is_some_and(|age| age < 150_000_000);
    if !raw.is_finite()
        || raw >= -0.01
        || guide.support < 4
        || !(-0.08..0.0).contains(&guide.curvature)
        || !input.startup.services.boundary.checks
        || !recent(input.times.car)
        || !recent(input.model.eof_ns)
        || input.model.turn_sign != -1
        || input.model.lane_change
        || !car.can_valid
        || car.can_timeout
        || !car.drive
        || !car.turn_guide_clear
        || car.steering_pressed
        || car.gas
        || car.brake
        || car.standstill
        || !(2.5..=8.33).contains(&car.speed)
        || !(10.0..=175.).contains(&car.steer_angle)
        || car.navi_motorway
        || car.navi_controlled_access
        || params.integer("WideTurnGuide").ok() != Some(2)
    {
        return raw;
    }
    let delta = (-0.10 * raw)
        .min(0.004)
        .min(0.12 / (car.speed * car.speed))
        .min(0.30 * (guide.curvature - raw - 0.003).max(0.));
    raw + ((f64::from(guide.support) - 3.) / 6.).min(1.) * delta
}
