use super::{
    flags as f,
    parameters::setting_int,
    parser_inputs::{Channel, Inputs},
    state::State,
    state_fields::float32,
    wire::{get, Values},
    Error,
};
use openpilot_cereal::car_capnp::car_state;

const REAR_INPUT_MAX_AGE_NS: u64 = 150_000_000;

fn maximum(infos: &[&Values], signal: &str) -> Result<f64, Error> {
    let mut result = None;
    for data in infos {
        let value = get(data, signal)?;
        result = Some(match result {
            Some(previous) => value.max(previous),
            None => value,
        });
    }
    result.ok_or(Error::Numeric)
}

fn valid_rear_state(state: f64, max_state: u8) -> bool {
    state.is_finite() && state.fract() == 0.0 && state >= 1.0 && state <= f64::from(max_state)
}

fn ev4_rear_display_active(
    inputs: &Inputs,
    now: u64,
    lfahda: Option<&Values>,
    adrv: Option<&Values>,
) -> Result<bool, Error> {
    let (Some(lfahda), Some(_)) = (lfahda, adrv) else {
        return Ok(false);
    };
    if !inputs.message_fresh(Channel::Cam, "LFAHDA_CLUSTER", 16, now, REAR_INPUT_MAX_AGE_NS)
        || !inputs.message_fresh(Channel::Cam, "ADRV_0x1ea", 32, now, REAR_INPUT_MAX_AGE_NS)
    {
        return Ok(false);
    }
    let status = get(lfahda, "HDA_CntrlModSta")?;
    Ok(status.is_finite() && status > 0.0)
}

/// Port of `rear_gap.py:ev4_rear_targets`: pair range and lateral position from
/// the same nearest valid display slot; stale/missing captured sources fail closed.
fn ev4_rear_targets(
    inputs: &Inputs,
    now: u64,
    adrv: Option<&Values>,
    ccnc: Option<&Values>,
    mut ret: car_state::Builder<'_>,
) -> Result<[f64; 2], Error> {
    let mut sources: Vec<(&Values, u8)> = Vec::with_capacity(2);
    for (name, values, max_state) in [("ADRV_0x1ea", adrv, 3u8), ("CCNC_0x162", ccnc, 14u8)] {
        let Some(values) = values else {
            continue;
        };
        if inputs.message_fresh(Channel::Cam, name, 32, now, REAR_INPUT_MAX_AGE_NS) {
            sources.push((values, max_state));
        } else {
            // A lost channel must not clear either side or feed a frozen TTC history.
            ret.set_left_blindspot(true);
            ret.set_right_blindspot(true);
        }
    }

    let mut rear = [0.0; 2];
    for (index, (detect_sig, dist_sig, lat_sig)) in [
        ("LR_DETECT", "LR_DETECT_DISTANCE", "LR_DETECT_LATERAL"),
        ("RR_DETECT", "RR_DETECT_DISTANCE", "RR_DETECT_LATERAL"),
    ]
    .into_iter()
    .enumerate()
    {
        let mut distance = 0.0;
        let mut lateral = 0.0;
        let mut blocked = false;
        for &(values, max_state) in &sources {
            let state = get(values, detect_sig)?;
            let d = get(values, dist_sig)?;
            if state == 0.0 && d == 0.0 {
                continue;
            }
            if !valid_rear_state(state, max_state) || !(d > 0.0 && d <= 25.0) {
                blocked = true;
            } else if distance == 0.0 || d < distance {
                distance = d;
                lateral = get(values, lat_sig)?;
            }
        }
        rear[index] = distance;
        if index == 0 {
            ret.set_left_rear_long_dist(float32(distance)?);
            ret.set_left_rear_lat_dist(float32(lateral)?);
            if blocked {
                ret.set_left_blindspot(true);
            }
        } else {
            ret.set_right_rear_long_dist(float32(distance)?);
            ret.set_right_rear_lat_dist(float32(lateral)?);
            if blocked {
                ret.set_right_blindspot(true);
            }
        }
    }
    Ok(rear)
}

pub fn update(state: &State, mut ret: car_state::Builder<'_>) -> Result<(), Error> {
    let adrv = state.inputs.captured("adrv_0x1ea")?;
    let ccnc = state.inputs.captured("ccnc_0x162")?;
    let infos: Vec<&Values> = [adrv.as_ref(), ccnc.as_ref()]
        .into_iter()
        .flatten()
        .collect();
    if infos.is_empty() {
        return Ok(());
    }
    let front = [
        maximum(&infos, "LF_DETECT_DISTANCE")?,
        maximum(&infos, "RF_DETECT_DISTANCE")?,
    ];
    ret.set_left_long_dist(float32(front[0])?);
    ret.set_right_long_dist(float32(front[1])?);
    ret.set_left_lat_dist(float32(maximum(&infos, "LF_DETECT_LATERAL")?)?);
    ret.set_right_lat_dist(float32(maximum(&infos, "RF_DETECT_LATERAL")?)?);
    let paired_targets = state.config.candidate == "KIA_EV4";
    if paired_targets || (state.gv80_radar.is_some()
        && openpilot_drive_profiles::drive_profile(&state.config.candidate).lane_clear_s > 0.)
    {
        let latest = state
            .inputs
            .pt
            .last_update
            .max(state.inputs.cam.last_update);
        let lfahda = state.inputs.captured("lfahda_cluster")?;
        let display_active = ev4_rear_display_active(
            &state.inputs,
            latest,
            lfahda.as_ref(),
            adrv.as_ref(),
        )?;
        ret.set_ev4_rear_display_active(display_active);
        let corner_objects_enabled = (!paired_targets || state.config.ext_flags & f::ext::CORNER_235 != 0)
            && setting_int(&state.settings, "EnableCornerRadar")? > 0;
        let required = lfahda.as_ref().and_then(|v| v.get("HDA_CntrlModSta")) == Some(&0.)
            && corner_objects_enabled;
        ret.set_rear_gap_check_required(required);
        if paired_targets && corner_objects_enabled && (required || display_active) && adrv.is_some()
            && state.inputs.message_fresh(Channel::Cam, "LFAHDA_CLUSTER", 16, latest, REAR_INPUT_MAX_AGE_NS)
            && state.inputs.message_fresh(Channel::Cam, "ADRV_0x1ea", 32, latest, REAR_INPUT_MAX_AGE_NS)
            && state.inputs.message_fresh(Channel::Cam, "BLINDSPOTS_REAR_CORNERS", 24, latest, REAR_INPUT_MAX_AGE_NS)
        {
            if required {
                ret.set_ev4_rear_object_clear(state.rear_objects.mask(latest));
                ret.set_ev4_rear_diagnostic(state.rear_objects.left_diagnostic(latest));
            } else {
                ret.set_ev4_rear_object_clear(state.rear_objects.far_safe_mask(latest));
            }
            ret.set_ev4_rear_observation_mono_time(state.rear_objects.observation_time(latest));
        }
    }
    let rear = if paired_targets {
        ev4_rear_targets(
            &state.inputs,
            state.inputs.pt.last_update.max(state.inputs.cam.last_update),
            adrv.as_ref(),
            ccnc.as_ref(),
            ret.reborrow(),
        )?
    } else {
        let rear = [
            maximum(&infos, "LR_DETECT_DISTANCE")?,
            maximum(&infos, "RR_DETECT_DISTANCE")?,
        ];
        ret.set_left_rear_long_dist(float32(rear[0])?);
        ret.set_right_rear_long_dist(float32(rear[1])?);
        ret.set_left_rear_lat_dist(float32(maximum(&infos, "LR_DETECT_LATERAL")?)?);
        ret.set_right_rear_lat_dist(float32(maximum(&infos, "RR_DETECT_LATERAL")?)?);
        rear
    };
    let raw = setting_int(&state.settings, "EnableCornerRadar")? > 0
        && state.config.ext_flags & (f::ext::CORNER_235 | f::ext::CORNER_180) != 0;
    let front = [
        f64::from(ret.reborrow_as_reader().get_left_long_dist()),
        f64::from(ret.reborrow_as_reader().get_right_long_dist()),
    ];
    let rear_limit = if raw { 5. } else { 7. };
    if (!raw && front[0] > 0. && front[0] < 7.) || (rear[0] > 0. && rear[0] < rear_limit) {
        ret.set_left_blindspot(true);
    }
    if (!raw && front[1] > 0. && front[1] < 7.) || (rear[1] > 0. && rear[1] < rear_limit) {
        ret.set_right_blindspot(true);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::wire::values;
    use capnp::message::Builder;
    use openpilot_can::{dbc::Dbc, parser::Parser};
    use std::{collections::BTreeMap, path::Path, sync::Arc};

    fn rear_inputs(adrv_ts: u64, ccnc_ts: u64, adrv_len: usize, timeout: bool) -> Inputs {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let dbc = Arc::new(Dbc::load(&path).unwrap());
        let mut cam = Parser::new(Arc::clone(&dbc), 2, 0);
        cam.add("ADRV_0x1ea", Some(f64::NAN), true, 0).unwrap();
        cam.add("CCNC_0x162", Some(f64::NAN), true, 0).unwrap();
        cam.last_update = 500_000_000;
        cam.last_nonempty = if timeout { 0 } else { 500_000_000 };
        if timeout {
            cam.states.get_mut(&0x1ea).unwrap().ignore_alive = false;
            cam.states.get_mut(&0x1ea).unwrap().timeout_threshold = 100_000_000.;
        }
        cam.states
            .get_mut(&0x1ea)
            .unwrap()
            .timestamps
            .push_back(adrv_ts);
        cam.states
            .get_mut(&0x162)
            .unwrap()
            .timestamps
            .push_back(ccnc_ts);
        cam.raw.insert(0x1ea, vec![0; adrv_len]);
        cam.raw.insert(0x162, vec![0; 32]);
        Inputs {
            diagnostics: Default::default(),
            pt: Parser::new(dbc, 0, 0),
            cam,
            alt: None,
            navi_tbt: None,
            pedal: None,
            captures: BTreeMap::new(),
            values_cache: Default::default(),
        }
    }

    fn slot(state: f64, distance: f64, lateral: f64) -> Values {
        values(&[
            ("LR_DETECT", state),
            ("LR_DETECT_DISTANCE", distance),
            ("LR_DETECT_LATERAL", lateral),
            ("RR_DETECT", 0.),
            ("RR_DETECT_DISTANCE", 0.),
            ("RR_DETECT_LATERAL", 3.),
        ])
    }

    #[test]
    fn ev4_nearest_rear_target_pairs_its_own_lateral_and_keeps_oem_veto() {
        let inputs = rear_inputs(500_000_000, 500_000_000, 32, false);
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_right_blindspot(true);
        let adrv = slot(1., 22., 4.);
        let ccnc = slot(1., 3., 1.);
        let rear = ev4_rear_targets(
            &inputs,
            500_000_000,
            Some(&adrv),
            Some(&ccnc),
            ret.reborrow(),
        )
        .unwrap();
        assert_eq!(rear, [3., 0.]);
        let r = ret.into_reader();
        assert_eq!(r.get_left_rear_long_dist(), 3.);
        assert_eq!(r.get_left_rear_lat_dist(), 1.);
        assert_eq!(r.get_right_rear_long_dist(), 0.);
        assert_eq!(r.get_right_rear_lat_dist(), 0.);
        assert!(!r.get_left_blindspot());
        assert!(r.get_right_blindspot());
    }

    #[test]
    fn ev4_stale_short_future_or_timeout_channel_fails_closed() {
        for (adrv_ts, adrv_len, timeout, expected_left) in [
            (500_000_000, 32, true, 0.),
            (500_000_000, 24, false, 9.),
            (349_999_999, 32, false, 9.),
            (500_000_001, 32, false, 9.),
        ] {
            let inputs = rear_inputs(adrv_ts, 500_000_000, adrv_len, timeout);
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            let adrv = slot(1., 2., 1.);
            let ccnc = slot(1., 9., 3.);
            ev4_rear_targets(
                &inputs,
                500_000_000,
                Some(&adrv),
                Some(&ccnc),
                ret.reborrow(),
            )
            .unwrap();
            let r = ret.into_reader();
            assert_eq!(r.get_left_rear_long_dist(), expected_left);
            assert!(r.get_left_blindspot() && r.get_right_blindspot());
        }
    }

    #[test]
    fn ev4_invalid_rear_state_or_range_vetoes_only_affected_side() {
        let inputs = rear_inputs(500_000_000, 500_000_000, 32, false);
        for (state, distance) in [(0., 3.), (4., 9.), (1., 0.), (1., 25.5)] {
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            let adrv = slot(state, distance, 2.);
            ev4_rear_targets(&inputs, 500_000_000, Some(&adrv), None, ret.reborrow()).unwrap();
            let r = ret.into_reader();
            assert_eq!(r.get_left_rear_long_dist(), 0.);
            assert_eq!(r.get_left_rear_lat_dist(), 0.);
            assert!(r.get_left_blindspot());
            assert!(!r.get_right_blindspot());
        }
    }

    #[test]
    fn ev4_rear_display_active_requires_fresh_hda_and_adrv() {
        let adrv = slot(0., 0., 0.);
        for (hda, hda_ts, adrv_ts, hda_len, adrv_len, expected) in [
            (0., 500_000_000, 500_000_000, 16, 32, false),
            (1., 500_000_000, 500_000_000, 16, 32, true),
            (2., 500_000_000, 500_000_000, 16, 32, true),
            (2., 349_999_999, 500_000_000, 16, 32, false),
            (2., 500_000_000, 349_999_999, 16, 32, false),
            (2., 500_000_001, 500_000_000, 16, 32, false),
            (2., 500_000_000, 500_000_000, 8, 32, false),
            (2., 500_000_000, 500_000_000, 16, 24, false),
        ] {
            let mut inputs = rear_inputs(adrv_ts, 500_000_000, adrv_len, false);
            inputs.cam.add("LFAHDA_CLUSTER", Some(f64::NAN), true, 0).unwrap();
            inputs
                .cam
                .states
                .get_mut(&0x1e0)
                .unwrap()
                .timestamps
                .push_back(hda_ts);
            inputs.cam.raw.insert(0x1e0, vec![0; hda_len]);
            let lfahda = values(&[("HDA_CntrlModSta", hda)]);
            assert_eq!(
                ev4_rear_display_active(&inputs, 500_000_000, Some(&lfahda), Some(&adrv)).unwrap(),
                expected
            );
            assert!(!ev4_rear_display_active(&inputs, 500_000_000, None, Some(&adrv)).unwrap());
            assert!(!ev4_rear_display_active(&inputs, 500_000_000, Some(&lfahda), None).unwrap());
        }
    }
}
