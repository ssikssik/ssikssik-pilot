use super::{Boundary, END, FRESH_NS};
use crate::{lead::Lead, radar::Radar};

const STEP: u64 = 50_000_000;
const START: u64 = 1_000_000_000;

fn sensor() -> Radar {
    Radar {
        lead_one: Lead {
            status: true,
            radar: true,
            radar_track_id: 4,
            model_prob: 0.97,
            d_rel: 22.,
            v_rel: -2.,
            v_lead: 18.,
            v_lead_k: 18.,
            a_lead_tau: 1.5,
            ..Lead::default()
        },
        ..Radar::default()
    }
}

fn frame(b: &mut Boundary, radar: &Radar, stamps: [u64; 3], count: u64, gap: f64, rate: f64) {
    let [now, model, sensor] = stamps;
    timed_frame(
        b,
        radar,
        [now, model, sensor, sensor, now],
        count,
        gap,
        rate,
    );
}

fn timed_frame(b: &mut Boundary, radar: &Radar, stamps: [u64; 5], count: u64, gap: f64, rate: f64) {
    let mut lead = [[0.; 2]; 13];
    lead[END - 1][0] = gap + 4.;
    lead[END][0] = gap;
    lead[END + 1][0] = gap - 4.;
    let mut ego = [[0.; 3]; 13];
    ego[END][1] = rate;
    b.receive(
        stamps[0],
        [stamps[1], stamps[2]],
        [stamps[1], stamps[3]],
        radar,
        20.,
        true,
    );
    b.prepare(&lead, &ego);
    b.observe(stamps[4], stamps[1], stamps[2], radar, 20., count);
}

fn sequence(gaps: [f64; 3], step: u64) -> Boundary {
    let mut b = Boundary::default();
    let mut r = sensor();
    for (n, gap) in gaps.into_iter().enumerate() {
        let t = START + step * n as u64;
        r.lead_one.d_rel -= 2. * step as f64 * 1e-9;
        frame(&mut b, &r, [t; 3], n as u64, gap, 3.);
        if n < 2 {
            assert!(!b.warning(t, t, t));
        }
    }
    b
}

#[test]
fn same_approaching_lead_needs_two_strict_strikes_and_a_prior_crossing() {
    let t = START + STEP * 2;
    let b = sequence([0.35, 0.1, -0.2], STEP);
    assert!(b.warning(t, t, t));
    for gaps in [
        [0.70, 0.1, -0.2],
        [0.35, 0.25, -0.2],
        [0.35, 0.1, 0.01],
        [0.35, -0.3, -0.2],
    ] {
        assert!(!sequence(gaps, STEP).warning(t, t, t));
    }
    // The observed interval bounds the extension. A late update cannot buy more than one frame.
    for (step, first) in [(STEP / 2, 0.35), (STEP * 2, 0.45), (FRESH_NS + 1, 0.3)] {
        let t = START + step * 2;
        assert!(!sequence([first, 0.1, -0.2], step).warning(t, t, t));
    }
}

#[test]
fn fused_vehicle_sample_must_advance_and_stay_fresh_until_publication() {
    for (first_age, last_age, solve, publish, expected) in [
        (0, STEP, 0, 0, false),
        (0, STEP + 1, 0, 0, false),
        (STEP + 1, 0, 0, 0, false),
        (0, 10, FRESH_NS - 10, FRESH_NS - 10, true),
        (0, 10, FRESH_NS - 9, FRESH_NS - 9, false),
        (0, 10, 0, FRESH_NS - 9, false),
    ] {
        let mut b = Boundary::default();
        let mut r = sensor();
        let mut stamps = [START; 5];
        stamps[3] -= first_age;
        timed_frame(&mut b, &r, stamps, 0, 0.35, 3.);
        r.lead_one.d_rel -= 0.1;
        frame(&mut b, &r, [START + STEP; 3], 1, 0.1, 3.);
        let t = START + 2 * STEP;
        r.lead_one.d_rel -= 0.1;
        timed_frame(&mut b, &r, [t, t, t, t - last_age, t + solve], 2, -0.2, 3.);
        if solve + last_age > FRESH_NS {
            assert!(b.previous.is_none());
        }
        assert_eq!(b.warning(t + publish, t, t), expected);
    }
}

#[test]
fn closing_speed_estimates_must_agree_within_sample_skew() {
    for (v_rel, expected) in [
        (-3.001, false),
        (-3., true),
        (-1., true),
        (-0.999, false),
        (-0.21, false),
    ] {
        let mut b = Boundary::default();
        let mut r = sensor();
        frame(&mut b, &r, [START; 3], 0, 0.35, 3.);
        r.lead_one.d_rel -= 0.1;
        frame(&mut b, &r, [START + STEP; 3], 1, 0.1, 3.);
        r.lead_one.d_rel -= 0.1;
        r.lead_one.v_rel = v_rel;
        let t = START + 2 * STEP;
        frame(&mut b, &r, [t; 3], 2, -0.2, 3.);
        assert_eq!(b.warning(t, t, t), expected);
    }
}

#[test]
fn invalid_or_different_middle_observation_breaks_the_chain() {
    for reason in [
        "radar",
        "model",
        "clock",
        "reset",
        "fault",
        "new",
        "missing",
        "vision",
        "prob",
        "cutout",
        "side",
        "depart",
        "frozen",
        "jump",
        "recede",
        "invalid",
        "second",
        "merge",
        "stale",
        "repeat",
        "velocity",
        "tau",
        "lead_k",
        "velocity_k",
        "acceleration",
        "acceleration_k",
        "relative",
        "jerk",
        "score",
        "departing",
        "cutout_nan",
    ] {
        let mut b = Boundary::default();
        let mut r = sensor();
        frame(&mut b, &r, [START; 3], 0, 0.35, 3.);
        let mut m = r.clone();
        m.lead_one.d_rel -= 0.1;
        let mut stamps = [START + STEP; 3];
        let mut rate = 3.;
        match reason {
            "radar" => stamps[2] = START,
            "model" => stamps[1] = START,
            "clock" => stamps[0] -= 1,
            "reset" => b = Boundary::default(),
            "fault" => m.radar_fault = true,
            "new" => m.lead_one.radar_track_id += 1,
            "missing" => m.lead_one.status = false,
            "vision" => m.lead_one.radar = false,
            "prob" => m.lead_one.model_prob = 0.9,
            "cutout" => m.lead_one.cut_out_confidence = 0.1,
            "side" => m.lead_one.d_path = 1.,
            "depart" => {
                m.lead_one.y_rel = 0.95;
                m.lead_one.v_lat = 2.;
            }
            "frozen" => m.lead_one.d_rel = r.lead_one.d_rel,
            "jump" => m.lead_one.d_rel -= 2.,
            "recede" => m.lead_one.v_rel = 0.1,
            "invalid" => m.lead_one.a_lead_k = f64::NAN,
            "tau" => m.lead_one.a_lead_tau = 1.51,
            "lead_k" => m.lead_one.v_lead_k = f64::NAN,
            "velocity_k" => m.lead_one.v_lead_k = 19.,
            "acceleration" => m.lead_one.a_lead = f64::NAN,
            "acceleration_k" => m.lead_one.a_lead = -0.1,
            "relative" => m.lead_one.a_rel = f64::NAN,
            "jerk" => m.lead_one.j_lead = f64::NAN,
            "score" => m.lead_one.score = f64::NAN,
            "departing" => m.lead_one.cut_out_time = 1.5,
            "cutout_nan" => m.lead_one.cut_out_time = f64::NAN,
            "second" => m.lead_two.status = true,
            "merge" => m.closing_merge = true,
            "stale" => stamps[0] += FRESH_NS + 1,
            "repeat" => stamps[1] = START - 1,
            "velocity" => rate = f64::INFINITY,
            _ => unreachable!(),
        }
        frame(&mut b, &m, stamps, 1, 0.1, rate);
        let end = START + 2 * STEP;
        r.lead_one.d_rel -= 0.2;
        frame(&mut b, &r, [end; 3], 2, -0.2, 3.);
        assert!(!b.warning(end, end, end), "{reason}");
    }
}

#[test]
fn supplemental_warning_is_bound_to_a_single_fresh_plan() {
    let mut b = sequence([0.35, 0.1, -0.2], STEP);
    let t = START + STEP * 2;
    assert!(!b.warning(t - 1, t, t));
    assert!(!b.warning(t + 1, t + 1, t));
    assert!(!b.warning(t + 1, t, t + 1));
    assert!(!b.warning(t + FRESH_NS + 1, t, t));
    b.observe(t, t, t, &sensor(), 20., 2);
    assert!(!b.warning(t, t, t));
}

#[test]
fn only_a_continuous_physical_track_qualifies() {
    for case in ["baseline", "scc", "y_jump", "path_jump", "lateral"] {
        let mut b = Boundary::default();
        let mut r = sensor();
        for (i, gap) in [0.35, 0.1, -0.2].into_iter().enumerate() {
            let t = START + i as u64 * STEP;
            let lead = &mut r.lead_one;
            lead.d_rel = 22. - i as f64 * 0.1;
            let side = if i == 1 { 0.95 } else { -0.95 };
            match case {
                "scc" => lead.radar_track_id = 0,
                "y_jump" => lead.y_rel = side,
                "path_jump" => lead.d_path = side,
                "lateral" => {
                    lead.y_rel = i as f64 * 0.29;
                    lead.d_path = -lead.y_rel;
                    lead.v_lat = 1.;
                }
                _ => {}
            }
            frame(&mut b, &r, [t; 3], i as u64, gap, 3.);
        }
        let t = START + 2 * STEP;
        assert_eq!(
            b.warning(t, t, t),
            matches!(case, "baseline" | "lateral"),
            "{case}"
        );
    }
}

#[test]
fn poll_without_a_solve_can_break_but_not_build_history() {
    for case in [
        "ten_hz",
        "healthy",
        "invalid",
        "fault",
        "new_id",
        "missing",
        "scc",
        "side",
        "cut_in",
        "away",
        "frozen",
        "wrong_model",
        "future_model",
        "zero_model",
        "old_car",
        "future_car",
        "zero_car",
        "old_radar",
    ] {
        let mut b = Boundary::default();
        let mut r = sensor();
        frame(&mut b, &r, [START; 3], 0, 0.35, 3.);
        let middle = START + 2 * STEP;
        r.lead_one.d_rel = 21.8;
        frame(&mut b, &r, [middle; 3], 1, 0.1, 3.);
        let t = middle + STEP;
        let mut radar = r.clone();
        radar.lead_one.d_rel = 21.7;
        let mut sources = [t; 2];
        let mut model = t;
        let mut now = t;
        match case {
            "fault" => radar.radar_fault = true,
            "new_id" => radar.lead_one.radar_track_id += 1,
            "missing" => radar.lead_one.status = false,
            "scc" => radar.lead_one.radar_track_id = 0,
            "side" => radar.lead_one.y_rel = 0.9,
            "cut_in" => radar.cut_in = true,
            "away" => radar.lead_one.v_rel = 0.1,
            "frozen" => radar.lead_one.d_rel = 21.8,
            "wrong_model" => sources[0] -= 1,
            "future_model" => {
                model = t + 1;
                sources[0] = model;
            }
            "zero_model" => {
                model = 0;
                sources[0] = 0;
            }
            "old_car" => sources[1] -= FRESH_NS + 1,
            "future_car" => sources[1] += 1,
            "zero_car" => sources[1] = 0,
            "old_radar" => now += FRESH_NS + 1,
            _ => {}
        }
        if case != "ten_hz" {
            b.receive(now, [model, t], sources, &radar, 20., case != "invalid");
            assert!(!b.warning(t, t, t));
        }
        let end = t + STEP;
        r.lead_one.d_rel = 21.6;
        frame(&mut b, &r, [end; 3], 2, -0.2, 3.);
        assert_eq!(
            b.warning(end, end, end),
            matches!(case, "ten_hz" | "healthy"),
            "{case}"
        );
    }
}

#[test]
fn solve_must_use_the_latest_matching_sources() {
    for case in [
        "valid",
        "no_poll",
        "other_model",
        "other_radar",
        "other_track",
        "bad_overlay",
    ] {
        let mut b = Boundary::default();
        let mut r = sensor();
        frame(&mut b, &r, [START; 3], 0, 0.35, 3.);
        r.lead_one.d_rel = 21.9;
        frame(&mut b, &r, [START + STEP; 3], 1, 0.1, 3.);
        let t = START + 2 * STEP;
        r.lead_one.d_rel = 21.8;
        if case != "no_poll" {
            b.receive(t, [t; 2], [t; 2], &r, 20., true);
        }
        if case == "other_track" {
            r.lead_one.radar_track_id += 1;
        }
        if case == "bad_overlay" {
            r.lead_one.v_rel = 0.;
        }
        let mut lead = [[0.; 2]; 13];
        lead[END - 1][0] = 3.8;
        lead[END][0] = -0.2;
        lead[END + 1][0] = -4.2;
        let mut ego = [[0.; 3]; 13];
        ego[END][1] = 3.;
        let model = t - u64::from(case == "other_model");
        let radar = t - u64::from(case == "other_radar");
        b.prepare(&lead, &ego);
        b.observe(t, model, radar, &r, 20., 2);
        assert_eq!(b.warning(t, model, radar), case == "valid", "{case}");
    }
}
