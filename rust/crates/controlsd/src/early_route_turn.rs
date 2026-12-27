//! EV4 early rightward departure limiter on a city-turn approach
//! (openpilot/selfdrive/controls/lib/early_route_turn.py).
use crate::inputs::{Inputs, Lead, Model};

fn lane_y(x: &[f64], y: &[f64], distance: f64) -> f64 {
    if x.len() < 2 || y.len() != x.len() {
        return f64::NAN;
    }
    let i = x.partition_point(|&v| v < distance);
    if i == 0 || i >= x.len() {
        return f64::NAN;
    }
    let (x0, x1) = (x[i - 1], x[i]);
    if !(x0 <= distance && distance <= x1) || x1 <= x0 {
        return f64::NAN;
    }
    y[i - 1] + (y[i] - y[i - 1]) * (distance - x0) / (x1 - x0)
}

/// Limit an early rightward departure from a continuing lane on an EV4 city-turn approach.
pub struct EarlyRouteTurn {
    last_frame: f64,
    until: f64,
    recovery_until: f64,
    limit: f64,
}

impl Default for EarlyRouteTurn {
    fn default() -> Self {
        Self {
            last_frame: -1.,
            until: 0.,
            recovery_until: 0.,
            limit: f64::INFINITY,
        }
    }
}

impl EarlyRouteTurn {
    fn observe(
        &mut self,
        model: &Model,
        lead: &Lead,
        distance: f64,
        preparing: bool,
        speed: f64,
        stamp: f64,
    ) {
        if model.lane_lines_len < 3 || model.lane_probs_len < 3 {
            return;
        }
        if !((0.35..=1.).contains(&model.left_prob)
            && (0.35..=1.).contains(&model.right_prob)
            && model.left_prob.max(model.right_prob) >= 0.8)
        {
            return;
        }
        if model.left_y.is_empty() || model.right_y.is_empty() {
            return;
        }
        let ly = lane_y(&model.lane_x, &model.left_y, 20.);
        let ry = lane_y(&model.right_x, &model.right_y, 20.);
        let dl = ly - model.left_y[0];
        let dr = ry - model.right_y[0];
        if !(dl.abs() <= 0.75
            && dr.abs() <= 0.75
            && model.left_y[0] < 0.
            && 0. < model.right_y[0]
            && (2.7..=4.8).contains(&(ry - ly)))
        {
            self.until = 0.;
            return;
        }

        if model
            .path_x
            .len()
            .min(model.path_y.len())
            .min(model.path_t.len())
            <= 16
            || !(2.0..=3.0).contains(&model.path_t[16])
            || !(10.0..=24.0).contains(&model.path_x[16])
        {
            return;
        }
        // The near-term path crosses the right line at least 20 m before the route point,
        // while a moving lead is still in the lane and the boundaries continue ahead.
        if preparing
            && distance >= 45.
            && lead.y_rel.abs() < 1.
            && model.path_y[16] > lane_y(&model.right_x, &model.right_y, model.path_x[16]) + 0.5
        {
            self.limit = 2. * (0.5 + ((dl + dr) * 0.5).max(0.)) / 400.;
            self.until = stamp + (20. / speed).min(2.5);
            self.recovery_until = self.until + 0.6;
        } else if stamp < self.until && model.path_y[16].abs() < 0.5 * ry {
            // The path can straighten a few frames before the action. Avoid a second
            // pulse during that recovery, bounded by the last confirmed departure.
            self.until = self.until.max(self.recovery_until.min(stamp + 0.3));
        }
    }

    pub fn update(&mut self, input: &Inputs, active: bool, stamp: f64) -> f64 {
        let cs = &input.car;
        let nav = &input.carrot;
        let model = &input.model;
        let radar = &input.radar;
        let raw = model.desired_curvature;
        // Match Python min(cs.vehicleNaviTurnDistance, nav.xDistToTurn),
        // preserving NaN if vehicleNaviTurnDistance is NaN.
        let distance = if !nav.vehicle_navi_atc_active || nav.turn_distance < cs.navi_turn_distance {
            nav.turn_distance
        } else {
            cs.navi_turn_distance
        };
        let stock = nav.vehicle_navi_atc_active
            && cs.navi_turn_info == 2
            && (cs.navi_turn_display_type == 0x43
                || (cs.navi_turn_display_type == 0 && cs.navi_turn_source == 2))
            && !cs.navi_turn_distance_unconfirmed;
        let external = !nav.vehicle_navi_atc_active && nav.external_route_active && nav.turn_distance > 0.;
        let city_right = (stock || external)
            && nav.turn_info == 2
            && matches!(
                nav.turn_type.as_str(),
                "turn right prepare" | "atc right" | "turn right"
            )
            && !(cs.navi_motorway || cs.navi_controlled_access || cs.navi_mainline);
        let manual = cs.blinker
            || (cs.steering_pressed && cs.steer_torque < 0.)
            || cs.driver_signal;
        let lead = &radar.lead;
        let steady_lead = !radar.radar_fault
            && lead.status
            && (8.0..=35.0).contains(&lead.distance)
            && lead.speed > 3.
            && lead.relative_speed > -lead.distance / 5.
            && lead.y_rel.abs() < 1.8;
        if !active
            || !cs.can_valid
            || !city_right
            || manual
            || !steady_lead
            || !(4.0..=17.0).contains(&cs.speed)
            || !(distance > (24.0_f64).max(2.5 * cs.speed) && distance <= 160.0)
            || model.maneuver
            || model.lane_change_active
        {
            self.until = 0.;
            return raw;
        }

        if stamp != self.last_frame {
            self.last_frame = stamp;
            if raw > 0. {
                self.observe(
                    model,
                    lead,
                    distance,
                    nav.turn_type != "turn right",
                    cs.speed,
                    stamp,
                );
            }
        }
        if stamp < self.until && self.limit < raw {
            self.limit
        } else {
            raw
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approach() -> Inputs {
        let mut s = Inputs::default();
        s.early_route_fresh = true;
        s.car.can_valid = true;
        s.car.speed = 9.;
        s.car.navi_turn_info = 2;
        s.car.navi_turn_distance = 54.;
        s.car.navi_turn_display_type = 0x43;
        s.carrot.vehicle_navi_atc_active = true;
        s.carrot.turn_info = 2;
        s.carrot.turn_distance = 54.;
        s.carrot.turn_type = "atc right".into();
        s.radar.lead.status = true;
        s.radar.lead.distance = 14.;
        s.radar.lead.speed = 9.;
        s.radar.lead.relative_speed = 0.;
        s.radar.lead.y_rel = 0.;
        s.model.desired_curvature = 0.025;
        s.model.lane_lines_len = 4;
        s.model.lane_probs_len = 4;
        s.model.lane_x = vec![0., 10., 20., 30.];
        s.model.left_y = vec![-1.8; 4];
        s.model.right_x = vec![0., 10., 20., 30.];
        s.model.right_y = vec![1.8; 4];
        s.model.left_prob = 0.94;
        s.model.right_prob = 0.51;
        s.model.path_x = (0..17).map(f64::from).collect();
        s.model.path_y = vec![0.; 16];
        s.model.path_y.push(3.);
        s.model.path_t = (0..17).map(|i| 2.5 * f64::from(i) / 16.).collect();
        s
    }

    #[test]
    fn require_active_guidance_and_reject_mainline() {
        let mut s = approach();
        let apply = |s: &Inputs| EarlyRouteTurn::default().update(s, true, 10.);
        s.car.navi_turn_display_type = 0;
        s.car.navi_turn_source = 2;
        assert!((apply(&s) - 0.0025).abs() < 1e-12);
        s.car.navi_turn_source = 1;
        assert_eq!(apply(&s), 0.025);
        s.carrot.vehicle_navi_atc_active = false;
        s.car.navi_turn_distance = 0.;
        assert_eq!(apply(&s), 0.025);
        s.carrot.external_route_active = true;
        assert!((apply(&s) - 0.0025).abs() < 1e-12);
        s.car.navi_mainline = true;
        assert_eq!(apply(&s), 0.025);
    }

    #[test]
    fn lane_y_handles_interpolation_bounds_and_invalid_support() {
        let x = [0., 10., 20., 30.];
        let y = [1., 2., 4., 7.];
        assert!((lane_y(&x, &y, 15.) - 3.).abs() < 1e-12);
        assert!((lane_y(&x, &y, 30.) - 7.).abs() < 1e-12);
        assert!(lane_y(&x, &y, 0.).is_nan());
        assert!(lane_y(&x, &y, -1.).is_nan());
        assert!(lane_y(&x, &y, 30.1).is_nan());
        assert!(lane_y(&x, &y, f64::NAN).is_nan());
        assert!(lane_y(&[0.], &[1.], 0.5).is_nan());
        assert!(lane_y(&[0., 10.], &[1.], 5.).is_nan());
        assert!((lane_y(&[0., 10., 10., 20.], &[0., 1., 2., 3.], 10.) - 1.).abs() < 1e-12);
        assert!(lane_y(&[10., 10., 20.], &[0., 1., 2.], 10.).is_nan());
        assert!(lane_y(&[0., 10., f64::NAN, 30.], &[0., 1., 2., 3.], 15.).is_nan());
    }

    #[test]
    fn normal_trigger_limit_duration_and_repeated_frame_stability() {
        let mut s = approach();
        let mut ert = EarlyRouteTurn::default();
        // Straight continuing lane: dl = dr = 0 => limit = 2 * 0.5 / 400 = 0.0025.
        let stamp = 9.95;
        let out = ert.update(&s, true, stamp);
        assert!((out - 0.0025).abs() < 1e-12);
        assert!((ert.until - (stamp + 20. / 9.)).abs() < 1e-12);
        assert!((ert.recovery_until - (ert.until + 0.6)).abs() < 1e-12);

        // Repeated control ticks on the same model frame keep the limit without re-observing.
        s.model.path_y[16] = 0.;
        assert!((ert.update(&s, true, stamp) - 0.0025).abs() < 1e-12);

        // Slight rightward lane drift increases the limit proportionally.
        let mut drifted = approach();
        drifted.car.speed = 5.; // 20 / 5 = 4.0 > 2.5 => capped at 2.5 s
        drifted.carrot.turn_type = "turn right prepare".into();
        drifted.model.left_y = vec![-1.8, -1.6, -1.4, -1.2];
        drifted.model.right_y = vec![1.8, 2.0, 2.2, 2.4]; // dl = dr = 0.4
        let mut ert2 = EarlyRouteTurn::default();
        let out2 = ert2.update(&drifted, true, 10.);
        let expected = 2. * (0.5 + 0.4) / 400.;
        assert!((out2 - expected).abs() < 1e-12);
        assert!((ert2.until - 12.5).abs() < 1e-12);

        // Once raw <= limit (without re-triggering departure), raw passes through unchanged.
        drifted.model.path_y[16] = 1.5; // neither crossing (+0.5) nor straightened (< 0.5*ry)
        drifted.model.desired_curvature = 0.001;
        assert_eq!(ert2.update(&drifted, true, 10.05), 0.001);
        assert!((ert2.until - 12.5).abs() < 1e-12);
        // Once past until, full raw curvature returns.
        drifted.model.desired_curvature = 0.025;
        assert_eq!(ert2.update(&drifted, true, 12.51), 0.025);
    }

    #[test]
    fn recovery_hold_extends_bounded_by_last_confirmed_departure() {
        let mut s = approach();
        let mut ert = EarlyRouteTurn::default();
        let start = 10.0;
        assert!((ert.update(&s, true, start) - 0.0025).abs() < 1e-12);
        let initial_until = start + 20. / 9.;
        let max_recovery = initial_until + 0.6;
        assert!((ert.until - initial_until).abs() < 1e-12);

        // Straightened path near expiry extends hold by +0.3 s per frame up to recovery_until.
        s.model.path_y[16] = 0.1; // |0.1| < 0.5 * 1.8 = 0.9
        let t1 = initial_until - 0.05;
        assert!((ert.update(&s, true, t1) - 0.0025).abs() < 1e-12);
        assert!((ert.until - (t1 + 0.3)).abs() < 1e-12);

        // Further extensions cannot exceed recovery_until.
        let t2 = initial_until + 0.2;
        assert!((ert.update(&s, true, t2) - 0.0025).abs() < 1e-12);
        assert!((ert.until - (t2 + 0.3)).abs() < 1e-12);

        let t3 = initial_until + 0.45;
        assert!((ert.update(&s, true, t3) - 0.0025).abs() < 1e-12);
        assert!((ert.until - max_recovery).abs() < 1e-12);

        // After recovery_until, clamp releases even if path is still straight.
        assert_eq!(ert.update(&s, true, max_recovery + 0.01), 0.025);
    }

    #[test]
    fn turn_right_preserves_existing_hold_without_triggering_fresh_clamp() {
        let mut s = approach();
        s.carrot.turn_type = "turn right".into();
        let mut fresh = EarlyRouteTurn::default();
        assert_eq!(fresh.update(&s, true, 10.), 0.025);

        // Existing hold from "atc right" survives transition into "turn right".
        let mut active = EarlyRouteTurn::default();
        s.carrot.turn_type = "atc right".into();
        assert!((active.update(&s, true, 10.) - 0.0025).abs() < 1e-12);
        s.carrot.turn_type = "turn right".into();
        assert!((active.update(&s, true, 10.05) - 0.0025).abs() < 1e-12);
    }

    #[test]
    fn invalid_or_stale_gate_clears_hold_and_returns_raw() {
        let cases: &[(&str, fn(&mut Inputs, &mut bool))] = &[
            ("inactive", |_, active| *active = false),
            ("can_invalid", |s, _| s.car.can_valid = false),
            ("too_slow", |s, _| s.car.speed = 3.9),
            ("too_fast", |s, _| s.car.speed = 17.1),
            ("route_close_nav", |s, _| s.carrot.turn_distance = 24.),
            ("route_close_car", |s, _| s.car.navi_turn_distance = 22.),
            ("route_too_far", |s, _| {
                s.car.navi_turn_distance = 161.;
                s.carrot.turn_distance = 161.;
            }),
            ("route_nan", |s, _| s.car.navi_turn_distance = f64::NAN),
            ("desire", |s, _| s.model.maneuver = true),
            ("lane_change_starting", |s, _| {
                s.model.lane_change_active = true
            }),
        ];
        for (name, mutate) in cases {
            let mut s = approach();
            let mut ert = EarlyRouteTurn::default();
            assert!((ert.update(&s, true, 10.) - 0.0025).abs() < 1e-12, "{name}");
            let mut active = true;
            mutate(&mut s, &mut active);
            assert_eq!(ert.update(&s, active, 10.05), 0.025, "{name}");
            assert_eq!(ert.until, 0., "{name}");
        }

        // preLaneChange (lane_change = true, lane_change_active = false) is still allowed.
        let mut s = approach();
        s.model.lane_change = true;
        s.model.lane_change_active = false;
        let mut ert = EarlyRouteTurn::default();
        assert!((ert.update(&s, true, 10.) - 0.0025).abs() < 1e-12);
    }

    #[test]
    fn lane_width_heading_and_nan_rejection_matches_python() {
        // Geometry checks that must clear an existing hold.
        let clear_cases: &[(&str, fn(&mut Inputs))] = &[
            ("curving_lanes", |s| {
                s.model.left_y = vec![-1.8, -1.3, 0.2, 2.7];
                s.model.right_y = vec![1.8, 2.3, 3.8, 6.3];
            }),
            ("narrow_lane", |s| {
                s.model.left_y = vec![-1.2; 4];
                s.model.right_y = vec![1.2; 4];
            }),
            ("wide_lane", |s| {
                s.model.left_y = vec![-2.5; 4];
                s.model.right_y = vec![2.5; 4];
            }),
            ("crossed_left", |s| {
                s.model.left_y = vec![0.1; 4];
            }),
            ("crossed_right", |s| {
                s.model.right_y = vec![-0.1; 4];
            }),
            ("nan_lane_y", |s| {
                s.model.right_y[2] = f64::NAN;
            }),
        ];
        for (name, mutate) in clear_cases {
            let mut s = approach();
            let mut ert = EarlyRouteTurn::default();
            assert!((ert.update(&s, true, 10.) - 0.0025).abs() < 1e-12, "{name}");
            mutate(&mut s);
            assert_eq!(ert.update(&s, true, 10.05), 0.025, "{name}");
            assert_eq!(ert.until, 0., "{name}");
        }

        // Observation dropouts (low probs, short arrays, path bounds) do not trigger
        // fresh clamps AND do not clear an already-active hold.
        let skip_cases: &[(&str, fn(&mut Inputs))] = &[
            ("short_lines", |s| s.model.lane_lines_len = 2),
            ("short_probs", |s| s.model.lane_probs_len = 2),
            ("low_max_prob", |s| {
                s.model.left_prob = 0.75;
                s.model.right_prob = 0.75;
            }),
            ("low_min_prob", |s| {
                s.model.left_prob = 0.95;
                s.model.right_prob = 0.30;
            }),
            ("short_path_t", |s| s.model.path_t.truncate(16)),
            ("path_t_out_of_range", |s| s.model.path_t[16] = 1.9),
            ("path_x_out_of_range", |s| s.model.path_x[16] = 25.),
        ];
        for (name, mutate) in skip_cases {
            let mut s = approach();
            mutate(&mut s);
            let mut fresh = EarlyRouteTurn::default();
            assert_eq!(fresh.update(&s, true, 10.), 0.025, "fresh {name}");

            let mut held = EarlyRouteTurn::default();
            let base = approach();
            assert!((held.update(&base, true, 10.) - 0.0025).abs() < 1e-12);
            assert!((held.update(&s, true, 10.05) - 0.0025).abs() < 1e-12, "held {name}");
        }
    }

    #[test]
    fn non_city_manual_and_lead_vetoes_clear_hold() {
        let vetoes: &[(&str, fn(&mut Inputs))] = &[
            ("no_stock_atc", |s| s.carrot.vehicle_navi_atc_active = false),
            ("wrong_nav_turn_info", |s| s.carrot.turn_info = 1),
            ("wrong_car_turn_info", |s| s.car.navi_turn_info = 4),
            ("wrong_display_type", |s| s.car.navi_turn_display_type = 0x93),
            ("distance_unconfirmed", |s| {
                s.car.navi_turn_distance_unconfirmed = true
            }),
            ("wrong_atc_type", |s| s.carrot.turn_type = "fork right".into()),
            ("motorway", |s| s.car.navi_motorway = true),
            ("controlled_access", |s| s.car.navi_controlled_access = true),
            ("blinker", |s| s.car.blinker = true),
            ("right_driver_torque", |s| {
                s.car.steering_pressed = true;
                s.car.steer_torque = -1.5;
            }),
            ("driver_stalk", |s| s.car.driver_signal = true),
            ("radar_fault", |s| s.radar.radar_fault = true),
            ("no_lead", |s| s.radar.lead.status = false),
            ("lead_too_close", |s| s.radar.lead.distance = 7.5),
            ("lead_too_far", |s| s.radar.lead.distance = 36.),
            ("lead_slow", |s| s.radar.lead.speed = 2.5),
            ("lead_closing_fast", |s| s.radar.lead.relative_speed = -6.),
            ("lead_off_lane", |s| s.radar.lead.y_rel = 1.9),
        ];
        for (name, mutate) in vetoes {
            let mut s = approach();
            let mut ert = EarlyRouteTurn::default();
            assert!((ert.update(&s, true, 10.) - 0.0025).abs() < 1e-12, "{name}");
            mutate(&mut s);
            assert_eq!(ert.update(&s, true, 10.05), 0.025, "{name}");
            assert_eq!(ert.until, 0., "{name}");
        }

        // Leftward driver torque (positive) does not veto early rightward departure limiting.
        let mut s = approach();
        s.car.steering_pressed = true;
        s.car.steer_torque = 1.5;
        let mut ert = EarlyRouteTurn::default();
        assert!((ert.update(&s, true, 10.) - 0.0025).abs() < 1e-12);
    }
}
