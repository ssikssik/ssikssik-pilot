use super::*;
use crate::parameters::Parameters;

struct Settings;
impl Parameters for Settings {
    fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
        Ok(if key == "MyDrivingMode" { 3 } else { 0 })
    }

    fn float(&mut self, _: &'static str) -> Result<f64, Error> {
        Ok(0.)
    }
}

fn input<'a>(carrot: &'a mut CarrotPlanner, radar: &'a Radar) -> Input<'a> {
    carrot.mode = PlannerMode::Acc;
    carrot.cruise_speed = 13.5;
    carrot.stop_distance = 38.;
    carrot.config.navigation_decel = 1.5;
    Input {
        carrot,
        radar,
        reset: false,
        cruise: 10.,
        force_deceleration: false,
        navi_boundary_allowed: true,
        reference: Reference {
            x: [0.; 13],
            speed: [0.; 13],
            acceleration: [0.; 13],
            jerk: [0.; 13],
        },
        personality: Personality::Standard,
        previous_accel_constraint: false,
        change_cost_starting: 0.,
        response_enabled: false,
        gap_enabled: false,
        track_frames: [0; 2],
        measured_acceleration: 0.,
        cutout_enabled: false,
        tesla_stop_distance: None,
        t_follow_offset: 0.,
        rolling_relief: 0.,
    }
}

#[test]
fn forced_acc_zero_has_priority_for_one_cycle_without_mutating_the_route() -> Result<(), Error> {
    let mut carrot = CarrotPlanner::new(&mut Settings)?;
    let radar = Radar::default();
    let mut x = input(&mut carrot, &radar);
    let acc = PlannerMode::Acc;
    let blended = PlannerMode::Blended;
    assert_eq!(x.targets(acc, false), (acc, 13.5, 38.));
    assert_eq!(x.targets(blended, false), (blended, 10., 1000.));
    x.force_deceleration = true;
    assert_eq!(x.targets(acc, false), (acc, 0., 38.));
    assert_eq!(x.targets(blended, false), (blended, 0., 1000.));
    x.carrot.mode = blended;
    assert_eq!(x.targets(acc, true), (acc, 0., 38.));
    x.force_deceleration = false;
    x.cruise = 10.;
    assert_eq!(x.targets(acc, true), (acc, 13.5, 38.));
    Ok(())
}

#[test]
fn only_an_ordinary_cruise_stop_may_apply_the_navigation_brake_limit() -> Result<(), Error> {
    let mut carrot = CarrotPlanner::new(&mut Settings)?;
    let radar = Radar::default();
    let mut x = input(&mut carrot, &radar);
    assert_eq!(x.navigation_brake_limit(13.5, MpcSource::Cruise), None);
    x.carrot.cruise_speed = 0.;
    for forced in [false, true] {
        x.force_deceleration = forced;
        let (_, cruise, _) = x.targets(PlannerMode::Acc, false);
        assert_eq!(cruise, 0.);
        for source in [
            MpcSource::Lead0,
            MpcSource::Lead1,
            MpcSource::E2e,
            MpcSource::Cruise,
        ] {
            let expected = (!forced && source == MpcSource::Cruise).then_some(-1.5);
            assert_eq!(x.navigation_brake_limit(cruise, source), expected);
        }
    }
    Ok(())
}

#[test]
fn navigation_cost_uses_only_the_shifted_single_lead_boundary() -> Result<(), Error> {
    let mut carrot = CarrotPlanner::new(&mut Settings)?;
    let mut radar = Radar::default();
    radar.lead_one = crate::lead::Lead {
        status: true,
        radar: true,
        radar_track_id: 50,
        d_rel: 43.35,
        v_lead: 12.,
        v_rel: -3.,
        a_lead_tau: 1.5,
        ..Default::default()
    };
    let mut x = input(&mut carrot, &radar);
    x.carrot.stop_distance = 1000.;
    x.cutout_enabled = true;
    x.track_frames[0] = 3;
    let cruise = safe_distance(15., 1.45, 2.5, 6.);
    let row = [43.35 + stopped_equivalence(12.), 175., cruise, 1000.];
    assert_eq!(cruise, 72.75);
    assert_eq!(trajectory::argmin(&row), 0);
    let first = [43.35, 12.];
    assert!(x.navi_cruise_boundary(&row, first));
    // 12^2 / (2 * 2.4) = 30. An exact tie still favours the lead.
    assert!(!x.navi_cruise_boundary(&row, [42.75, 12.]));
    assert!(x.navi_cruise_boundary(&row, [42.7501, 12.]));
    for other in [
        [72., cruise, cruise, 1000.],
        [72., 175., cruise, 70.],
        [72., f64::NAN, cruise, 1000.],
    ] {
        assert!(!x.navi_cruise_boundary(&other, first));
    }
    let mut bad = radar.clone();
    for change in [
        (|r: &mut Radar| r.lead_one.status = false) as fn(&mut Radar),
        |r| r.lead_one.radar = false,
        |r| r.lead_one.radar_track_id = -1,
        |r| r.lead_one.v_rel = f64::NAN,
        |r| r.lead_one.cut_out_confidence = 0.5,
        |r| r.lead_two.status = true,
        |r| r.radar_fault = true,
        |r| r.closing_merge = true,
        |r| r.cut_in = true,
        |r| r.lead_cut_in_risk.status = true,
    ] {
        bad.clone_from(&radar);
        change(&mut bad);
        let mut plan = CarrotPlanner::new(&mut Settings)?;
        let mut guard = input(&mut plan, &bad);
        guard.carrot.stop_distance = 1000.;
        guard.cutout_enabled = true;
        guard.track_frames[0] = 3;
        assert!(!guard.navi_cruise_boundary(&row, first));
    }
    for change in [
        (|i: &mut Input<'_>| i.cutout_enabled = false) as fn(&mut Input<'_>),
        |i| i.force_deceleration = true,
        |i| i.navi_boundary_allowed = false,
        |i| i.track_frames[0] = 2,
        |i| i.tesla_stop_distance = Some(100.),
        |i| i.carrot.stop_distance = 90.,
        |i| i.carrot.cruise_speed = 0.,
        |i| i.carrot.prepare_control_active = true,
        |i| i.carrot.signal_observation_color = 1,
        |i| i.carrot.lane_change_active = true,
        |i| i.carrot.lane_change_gap.active = true,
        |i| i.carrot.lane_change_ignore_lead_active = true,
        |i| i.carrot.lane_change_restore_follow = true,
        |i| i.carrot.lane_change_accel_boost = true,
    ] {
        let mut plan = CarrotPlanner::new(&mut Settings)?;
        let mut guard = input(&mut plan, &radar);
        guard.carrot.stop_distance = 1000.;
        guard.cutout_enabled = true;
        guard.track_frames[0] = 3;
        change(&mut guard);
        assert!(!guard.navi_cruise_boundary(&row, first));
    }
    Ok(())
}
