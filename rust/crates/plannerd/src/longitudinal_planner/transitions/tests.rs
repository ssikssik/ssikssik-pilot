use super::*;

const TURN: Option<(f64, f64)> = Some((25.5, 130.));

fn tick(frame: u64, requested: f64, goal: Option<(f64, f64)>) -> Tick {
    let stamp = 1_000_000_000 + frame * 50_000_000;
    Tick {
        stamp,
        requested,
        speed: 8.,
        acceleration: -0.9,
        target_speed: 8.25,
        rise: 0.9,
        cap: 0.8,
        fcw: false,
        margin: None,
        takeover: false,
        release_rate: None,
        approach: Some(Approach {
            stamp,
            bump: false,
            want: 56.,
            goal,
        }),
    }
}

fn approaching() -> Transitions {
    let mut state = Transitions::default();
    for frame in 0..8 {
        let mut t = tick(frame, -1.2, Some((25., 6.)));
        let n = t.approach.as_mut().unwrap();
        n.bump = true;
        n.want = 25.;
        assert_eq!(state.step(t), (-1.2, 8.25));
    }
    state
}

#[test]
fn nearby_turn_limits_release_and_feedback_but_never_delays_new_braking() {
    let mut state = approaching();
    let (a, v) = state.step(tick(8, -0.9, TURN));
    assert!((a + 1.125).abs() < 1e-8 && (v - 7.955).abs() < 1e-8);
    for i in 1..26 {
        let t = tick(8 + i, (-0.9 + 0.115 * (i as f64)).min(1.), TURN);
        let (a, v) = state.step(t);
        assert!(a <= 0.35 && v <= 8.);
    }
    assert!((state.previous - 0.35).abs() < 1e-8);
    assert_eq!(state.step(tick(34, -2., TURN)).0, -2.);
    assert_eq!(state.step(tick(35, -1.5, TURN)).0, -1.5);
}

#[test]
fn nearer_goals_reserve_more_distance_and_the_next_bump_can_arrive_later() {
    let near = approaching().step(tick(8, 0.8, Some((25., 40.)))).0;
    let far = approaching().step(tick(8, 0.8, TURN)).0;
    assert!(0. <= near && near < far && far <= 0.35);
    let mut state = approaching();
    for i in 8..29 {
        assert_eq!(state.step(tick(i, -0.05, None)), (-0.05, 8.25));
    }
    let mut t = tick(29, 1., Some((25., 85.)));
    t.approach.as_mut().unwrap().bump = true;
    let a = state.step(t).0;
    assert!(0. < a && a < 0.35);

    for goal in [None, Some((25., 146.)), Some((29., 110.)), Some((25., 4.))] {
        assert_eq!(approaching().step(tick(8, 0.8, goal)), (0.8, 8.25));
    }
}

#[test]
fn late_stale_or_repeated_observations_do_not_arm() {
    let mut stale = tick(8, 1., TURN);
    stale.approach.as_mut().unwrap().stamp = 1_000_000_000;
    assert_eq!(approaching().step(stale), (1., 8.25));
    assert_eq!(approaching().step(tick(12, 1., TURN)), (1., 8.25));
    let mut state = Transitions::default();
    for i in 0..5 {
        let mut t = tick(i, -0.7, Some((25., 5.)));
        t.approach = Some(Approach {
            stamp: 1_000_000_000,
            bump: true,
            want: 25.,
            goal: Some((25., 5.)),
        });
        state.step(t);
    }
    assert_eq!(state.step(tick(5, 1., TURN)), (1., 8.25));
    let mut late = approaching();
    for i in 8..35 {
        late.step(tick(i, -0.25, None));
    }
    assert_eq!(late.step(tick(35, 1., TURN)), (1., 8.25));
}

#[test]
fn taper_boost_before_the_follow_boundary_then_pass_braking_through() {
    let mut state = Transitions::default();
    assert_eq!(state.step(tick(1, 0.8, None)), (0.8, 8.25));
    let (a, v) = state.step(Tick {
        margin: Some(1.05),
        ..tick(2, 0.8, None)
    });
    assert!((a - 0.725).abs() < 1e-8 && (v - 8.20).abs() < 1e-8);
    let alert = Tick {
        fcw: true,
        margin: Some(0.65),
        ..tick(3, 0.96, None)
    };
    assert_eq!(state.step(alert).0, a);
    assert_eq!(
        state.step(Tick {
            fcw: true,
            ..tick(4, -0.8, None)
        }),
        (-0.8, 8.25)
    );
    assert_eq!(
        state.step(Tick {
            margin: Some(10.),
            ..tick(5, 0.9, None)
        }),
        (0.9, 8.25)
    );
    assert_eq!(
        state.step(Tick {
            margin: Some(0.2),
            ..tick(6, -1.3, None)
        }),
        (-1.3, 8.25)
    );
}

#[test]
fn lost_source_releases_both_limits_gradually() {
    let mut state = approaching();
    for i in 8..24 {
        state.step(tick(i, 1., TURN));
    }
    let (mut last_a, mut last_v) = state.step(tick(24, 1., TURN));
    for i in 25..70 {
        let (a, v) = state.step(tick(i, 1., None));
        assert!((last_a..=last_a + 0.025001).contains(&a));
        assert!((last_v..=last_v + 0.017501).contains(&v));
        (last_a, last_v) = (a, v);
    }
    assert_eq!((last_a, last_v), (1., 8.25));
}

#[test]
fn corroboration_requires_one_matching_live_stock_goal() {
    let mut msg = capnp::message::Builder::new_default();
    let mut c = msg.init_root::<carrot_man::Builder<'_>>();
    c.set_desired_source("hda_atc");
    c.set_desired_speed(56);
    c.set_vehicle_navi_atc_active(true);
    c.set_x_turn_info(2);
    c.set_x_dist_to_turn(130);
    assert_eq!(selected_goal(c.reborrow_as_reader(), 0.), None);
    for count in [1, 2] {
        let mut candidates = c.reborrow().init_deceleration_candidates(count);
        for i in 0..count {
            let mut e = candidates.reborrow().get(i);
            e.set_source("hda_atc");
            e.set_speed_kph(56.8);
            e.set_target_kph(25.);
            e.set_distance_m(130.);
        }
        assert_eq!(
            selected_goal(c.reborrow_as_reader(), 0.),
            (count == 1).then_some((25., 130.))
        );
        c.set_external_route_active(true);
        assert_eq!(selected_goal(c.reborrow_as_reader(), 0.), None);
        c.set_external_route_active(false);
        c.set_x_dist_to_turn(120);
        assert_eq!(selected_goal(c.reborrow_as_reader(), 0.), None);
        c.set_x_dist_to_turn(130);
    }
}

#[test]
fn clear_pass_never_creates_a_dip_before_boost_release() {
    let mut state = Transitions::default();
    for (index, margin) in [
        Some(4.),
        Some(3.),
        Some(2.2),
        Some(1.9),
        Some(1.61),
        Some(1.5),
        None,
        None,
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(
            state.step(Tick {
                margin,
                ..tick(index as u64, 0.8, None)
            }),
            (0.8, 8.25)
        );
    }
}

#[test]
fn faster_or_replaced_goals_release_the_old_bump_without_a_surge() {
    for goal in [(35., 59.), (25., 140.), (35., 140.)] {
        let mut state = approaching();
        for i in 8..26 {
            state.step(tick(i, 1., Some((25., 60.))));
        }
        let mut last = state.previous;
        for i in 26..86 {
            let (a, _) = state.step(tick(i, 1., Some(goal)));
            assert!(!state.bump.active && state.bump.release == 0);
            assert!((last..=last + 0.025001).contains(&a));
            last = a;
        }
        assert_eq!(last, 1.);
    }
    let mut state = approaching();
    state.step(tick(8, -0.1, Some((25., 60.))));
    for (i, d) in [(9, 62.84), (10, 66.), (11, 66.01)] {
        state.step(tick(i, 0.8, Some((25.49, d))));
        assert_eq!(state.bump.active, d <= 66.);
    }
}

#[test]
fn cached_navigation_does_not_mask_a_gap_between_publications() {
    for gap in [200_000_000, 200_000_001, 250_000_000] {
        let mut state = Transitions::default();
        for i in 0..9 {
            let mut t = tick(i, -0.9, Some((25., 6.)));
            t.approach = Some(Approach {
                stamp: t.stamp.min(1_200_000_000),
                want: 25.,
                bump: true,
                goal: Some((25., 6.)),
            });
            state.step(t);
        }
        let mut t = tick(9, 0., Some((25., 60.)));
        t.approach.as_mut().unwrap().stamp = 1_200_000_000 + gap;
        let (a, _) = state.step(t);
        assert_eq!(state.bump.active, gap <= 200_000_000);
        assert_eq!(a, if state.bump.active { -0.5 } else { 0. });
    }
}

#[test]
fn a_handoff_limits_propulsion_and_pid_recovery_without_touching_braking() {
    for (rate, expected) in [
        (Some(1.5), 0.275),
        (Some(0.25), 0.3375),
        (Some(0.75), 0.3125),
        (Some(0.), 0.35),
        (None, 0.375),
    ] {
        let mut state = approaching();
        for i in 8..34 {
            state.step(tick(i, 1., TURN));
        }
        let (mut last_a, mut last_v) = state.step(Tick {
            takeover: true,
            release_rate: rate,
            target_speed: 8.01,
            ..tick(34, 1., None)
        });
        assert!((last_a - expected).abs() < 1e-8 && (8. ..=8.017501).contains(&last_v));
        for i in 35..94 {
            let (a, v) = state.step(tick(i, 1., None));
            assert!((last_a..=last_a + 0.025001).contains(&a));
            assert!((last_v..=last_v + 0.017501).contains(&v));
            (last_a, last_v) = (a, v);
        }
        assert_eq!((last_a, last_v), (1., 8.25));
    }
    let mut state = approaching();
    state.step(tick(8, 1., TURN));
    assert_eq!(
        state.step(Tick {
            takeover: true,
            release_rate: Some(1.5),
            target_speed: 7.875,
            ..tick(9, -2.5, TURN)
        }),
        (-2.5, 7.875)
    );
}

#[test]
fn a_short_light_does_not_discard_a_continuously_confirmed_turn() {
    let mut state = approaching();
    for i in 8..34 {
        state.step(tick(i, 1., TURN));
    }
    let (a, v) = state.step(Tick {
        takeover: true,
        release_rate: Some(0.25),
        target_speed: 8.04,
        ..tick(34, 1., TURN)
    });
    assert!(state.bump.active && (a - 0.3375).abs() < 1e-8 && v <= 8.);
    for i in 35..45 {
        let (a, v) = state.step(tick(i, 1., TURN));
        assert!(state.bump.active && a <= 0.35 && v <= 8.);
    }
    let mut gap = tick(48, 1., TURN);
    gap.takeover = true;
    assert_eq!(state.step(gap), (1., 8.25));
    assert!(!state.handoff && !state.bump.active);
}

#[test]
fn a_brief_zero_or_forced_brake_neither_releases_a_turn_nor_creates_another_brake() {
    for prior in [-1.25, 0.9] {
        for demand in [0., -1.7] {
            let mut state = approaching();
            state.step(tick(8, prior, TURN));
            assert!(state.bump.active);
            let speed = 8. + demand * 0.05;
            let request = Tick {
                takeover: true,
                release_rate: Some(0.),
                target_speed: speed,
                ..tick(9, demand, TURN)
            };
            assert_eq!(state.step(request), (demand, speed));
            assert!(state.bump.active);
            let (a, v) = state.step(tick(10, 0.1, TURN));
            assert!((a - 0.045).abs() < 1e-8 && v <= 8.);
            for i in 11..35 {
                let (a, v) = state.step(tick(i, 1., TURN));
                assert!(a <= 0.35 && v <= 8.);
            }
        }
    }
}
