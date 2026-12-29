//! Validate a new fusion after a deferred model poll. A Hyundai slot ID can
//! be reassigned, so the ID alone does not establish lead continuity.
use super::valid_stamp;
use crate::{lane_change_gap::GapLead, radar::Radar, Error};

#[derive(Clone, Copy)]
pub(super) struct DeferredLead {
    stamp: u64,
    gap: GapLead,
    v_lat: f64,
}

impl DeferredLead {
    pub(super) fn read(radar: &Radar, stamp: u64) -> Option<Self> {
        let lead = &radar.lead_one;
        let gap = GapLead::read(Some(lead))?;
        if stamp == 0
            || gap.id <= 0
            || gap.distance <= 0.2
            || ![lead.a_rel, lead.j_lead, lead.d_path, lead.v_lat, lead.score]
                .iter()
                .all(|v| v.is_finite())
            || !(0. ..=1.).contains(&lead.model_prob)
            || !(0. ..=1.5).contains(&lead.a_lead_tau)
            || lead.v_lead_k != lead.v_lead
            || lead.a_lead_k != lead.a_lead
            || lead.fcw
            || radar.radar_fault
            || radar.lead_two.status
            || radar.lead_cut_in_risk.status
            || radar.cut_in
            || radar.closing_merge
            || lead.cut_out_time != 0.
            || lead.cut_out_confidence != 0.
        {
            return None;
        }
        Some(Self {
            stamp,
            gap,
            v_lat: lead.v_lat,
        })
    }

    fn continues(&self, before: &Self) -> Result<bool, Error> {
        if self.stamp <= before.stamp
            || !crate::fast_radar::selection_fresh(before.stamp, self.stamp)
            || self.gap.id != before.gap.id
        {
            return Ok(false);
        }
        let dt = crate::number::age_seconds(self.stamp, before.stamp)?;
        let old = before.gap;
        let new = self.gap;
        // Same longitudinal continuity bounds as fast_radar::refresh.
        let gate = 1.5 + 0.2 * old.relative_speed.abs().max(new.relative_speed.abs());
        Ok(
            (new.distance - (old.distance + old.relative_speed * dt)).abs() <= gate
                && (new.relative_speed - old.relative_speed).abs() <= 5.
                && (new.lateral - (old.lateral + before.v_lat * dt)).abs() <= 1.,
        )
    }
}

// radarState carries the model stamp but no scan stamp. Require a unique
// physical lead and exact wire agreement with radard's Point::aligned at
// exposure time. This checks the fusion and never overlays the older scan.
pub(super) fn same_fused_lead(
    previous: Option<DeferredLead>,
    radar: &Radar,
    tracks: openpilot_cereal::car_capnp::radar_data::Reader<'_>,
    [model, eof, live, stamp]: [u64; 4],
    [car, fused_car]: [u64; 2],
    delay: f64,
    ego: f64,
) -> Result<bool, Error> {
    use crate::number::{timestamp_seconds, wire_float};
    use openpilot_cereal::car_capnp::radar_data::radar_point::RadarSource;

    let (Some(before), Some(current)) = (previous, DeferredLead::read(radar, stamp)) else {
        return Ok(false);
    };
    let lead = &radar.lead_one;
    if car != fused_car
        || !valid_stamp(car, live)
        || !valid_stamp(eof, model)
        || !crate::fast_radar::selection_fresh(eof, live)
        || !current.continues(&before)?
    {
        return Ok(false);
    }
    let [Some(p), _] =
        crate::fast_radar::select_points(radar, tracks.get_points()?.iter(), |p| p.get_track_id())
    else {
        return Ok(false);
    };
    if !p.get_measured()
        || p.get_radar_source() != Ok(RadarSource::FrontRadar)
        || !matches!(p.get_track_state(), 2 | 3)
        || ![delay, ego].iter().all(|v| v.is_finite())
        || p.get_d_rel() <= 0.2
        || delay < 0.
    {
        return Ok(false);
    }
    let dt = timestamp_seconds(eof)? - timestamp_seconds(live)? + delay;
    Ok(lead.v_rel == f64::from(p.get_v_rel())
        && lead.a_rel == f64::from(p.get_a_rel())
        && lead.v_lead == f64::from(p.get_v_lead())
        && lead.v_lat == f64::from(p.get_yv_rel())
        && lead.v_lead == wire_float(ego + lead.v_rel)?
        && lead.a_lead == f64::from(p.get_a_lead())
        && lead.j_lead == f64::from(p.get_j_lead())
        && lead.d_rel == wire_float(f64::from(p.get_d_rel()) + lead.v_rel * dt)?
        && lead.y_rel == wire_float(f64::from(p.get_y_rel()) + f64::from(p.get_yv_rel()) * dt)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lead::Lead;
    use openpilot_cereal::car_capnp::radar_data::{self, radar_point::RadarSource};

    fn front() -> Radar {
        Radar {
            lead_one: Lead {
                status: true,
                radar: true,
                radar_track_id: 37,
                d_rel: f64::from(20.1_f32),
                y_rel: f64::from(0.1_f32),
                v_rel: -2.,
                v_lat: 0.5,
                v_lead: 10.,
                v_lead_k: 10.,
                a_lead_tau: 1.5,
                score: 2.,
                ..Default::default()
            },
            ..Default::default()
        }
    }

    #[test]
    fn unstable_or_reserved_previous_selection_cannot_authorize_a_new_solve() {
        let mut radar = front();
        assert!(DeferredLead::read(&radar, 0).is_none());
        radar.lead_one.radar_track_id = 0;
        assert!(DeferredLead::read(&radar, 1).is_none());
        radar = front();
        radar.lead_one.v_lead = -1e-8;
        radar.lead_one.v_lead_k = -1e-8;
        assert!(DeferredLead::read(&radar, 1).is_none());
        radar = front();
        radar.lead_one.fcw = true;
        assert!(DeferredLead::read(&radar, 1).is_none());
    }

    #[test]
    fn slot_reuse_or_unexplained_motion_breaks_lead_continuity() -> Result<(), Error> {
        let original = DeferredLead::read(&front(), 950_000_000).unwrap();
        let mut next = original;
        next.stamp += 50_000_000;
        assert!(next.continues(&original)?);
        assert!(!original.continues(&original)?);
        for change in [
            (1, 20.1, -2., 0.1),
            (0, 2.1, -2., 0.1),
            (0, 36.1, -2., 0.1),
            (0, 20.0, 3.1, 0.1),
            (0, 20.0, -2., -1.2),
        ] {
            let mut changed = next;
            changed.gap.id += change.0;
            changed.gap.distance = change.1;
            changed.gap.relative_speed = change.2;
            changed.gap.lateral = change.3;
            assert!(!changed.continues(&original)?);
        }
        next.stamp = original.stamp + 150_000_001;
        assert!(!next.continues(&original)?);
        Ok(())
    }

    #[test]
    fn exact_measured_track_is_required_for_fusion_after_the_scan() -> Result<(), Error> {
        let radar = front();
        let model = 998_000_000;
        let live = 1_000_000_000;
        let eof = 950_000_000;
        let prior = DeferredLead::read(&radar, 950_000_000);
        let check = |r: &Radar,
                     n: u32,
                     source: RadarSource,
                     measured: bool,
                     exposure: u64,
                     delay: f64,
                     ego: f64,
                     car,
                     track_state| {
            let mut msg = capnp::message::Builder::new_default();
            let mut tracks = msg.init_root::<radar_data::Builder>();
            let mut points = tracks.reborrow().init_points(n);
            for i in 0..n {
                let mut p = points.reborrow().get(i);
                p.set_track_id(37);
                p.set_track_state(track_state);
                p.set_measured(measured);
                p.set_radar_source(source);
                p.set_d_rel(20.);
                p.set_y_rel(0.125);
                p.set_v_rel(-2.);
                p.set_yv_rel(0.5);
                p.set_v_lead(10.);
            }
            same_fused_lead(
                prior,
                r,
                tracks.into_reader(),
                [model, exposure, live, live + 500_000],
                car,
                delay,
                ego,
            )
        };
        let front = RadarSource::FrontRadar;
        let car = [model, model];
        let matches = |r: &Radar, n, source, measured, exposure, delay| {
            check(r, n, source, measured, exposure, delay, 12., car, 2)
        };
        for state in [0, 1, 2, 3, 4] {
            assert_eq!(
                check(&radar, 1, front, true, eof, 0., 12., car, state)?,
                matches!(state, 2 | 3)
            );
        }
        for stale in [[model, model - 1], [0, 0], [live + 1, live + 1]] {
            assert!(!check(&radar, 1, front, true, eof, 0., 12., stale, 2)?);
        }
        assert!(!check(&radar, 1, front, true, eof, 0., f64::NAN, car, 2)?);
        assert!(!check(&radar, 1, front, true, eof, 0., 12.1, car, 2)?);
        assert!(matches(&radar, 1, front, true, eof, 0.)?);
        assert!(matches(&radar, 1, front, true, eof - 50_000_000, 0.05)?);
        assert!(!matches(&radar, 0, front, true, eof, 0.)?);
        assert!(!matches(&radar, 2, front, true, eof, 0.)?);
        assert!(!matches(&radar, 1, front, false, eof, 0.)?);
        assert!(!matches(&radar, 1, RadarSource::Scc, true, eof, 0.)?);
        assert!(!matches(&radar, 1, RadarSource::Corner235, true, eof, 0.)?);
        assert!(!matches(
            &radar,
            1,
            front,
            true,
            live - 150_000_001,
            0.100000001
        )?);
        assert!(!matches(&radar, 1, front, true, model + 1, 0.)?);
        assert!(!matches(&radar, 1, front, true, eof, f64::NAN)?);
        let changes: &[fn(&mut Radar)] = &[
            |r| r.lead_one.status = false,
            |r| r.lead_one.radar = false,
            |r| r.lead_one.radar_track_id += 1,
            |r| r.lead_one.radar_track_id = -1,
            |r| r.lead_one.radar_track_id = 0,
            |r| r.lead_one.v_lat = -1.,
            |r| r.lead_one.v_lat = f64::NAN,
            |r| r.lead_one.d_path = f64::NAN,
            |r| r.lead_one.model_prob = 1.5,
            |r| r.lead_one.model_prob = f64::NAN,
            |r| r.lead_one.score = f64::INFINITY,
            |r| r.lead_one.v_lead = -0.01,
            |r| r.lead_one.a_lead_tau = f64::NAN,
            |r| r.lead_one.a_lead_tau = 10.,
            |r| r.lead_one.v_rel = f64::INFINITY,
            |r| r.lead_one.a_rel = f64::NAN,
            |r| r.lead_one.a_lead_k = f64::NAN,
            |r| r.lead_one.d_rel = f64::NAN,
            |r| r.lead_one.d_rel += 0.01,
            |r| r.lead_one.y_rel += 0.01,
            |r| r.lead_one.v_rel += 0.01,
            |r| r.lead_one.a_lead_k = -1.,
            |r| r.lead_one.v_lead_k = f64::NAN,
            |r| r.lead_one.j_lead = f64::INFINITY,
            |r| r.lead_one.fcw = true,
            |r| r.lead_two.status = true,
            |r| r.lead_one.cut_out_confidence = 0.5,
            |r| r.cut_in = true,
            |r| r.lead_cut_in_risk.status = true,
            |r| r.closing_merge = true,
            |r| r.radar_fault = true,
        ];
        for change in changes {
            let mut r = radar.clone();
            change(&mut r);
            assert!(!matches(&r, 1, front, true, eof, 0.)?);
        }
        Ok(())
    }
}
