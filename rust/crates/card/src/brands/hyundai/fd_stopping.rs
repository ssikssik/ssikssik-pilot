use super::{
    canfd_acc::{AccInput, SccState},
    stopping::{CanfdStopping, StopInput, EV4_BRAKE_HANDOVER_SPEED, MOVING_SPEED, STOP_LOWER_BAND},
    wire::{get, set, Values},
    Error,
};
use num_traits::ToPrimitive;
use openpilot_control_policy::math::clip;

pub fn apply_stopping(
    data: &mut Values,
    state: &SccState<'_>,
    context: (Option<&mut CanfdStopping>, &AccInput, f64, bool, bool),
) -> Result<(), Error> {
    let (controller, input, jerk_u, numpy_value, allow_ev4_release) = context;
    let Some(controller) = controller else {
        return Ok(());
    };
    let mut speeds = [state.v_ego, state.v_ego_raw, 0., 0., 0., 0.];
    speeds[2..].copy_from_slice(&state.wheels);
    let finite = speeds
        .iter()
        .chain(
            [
                state.a_ego,
                input.accel,
                get(data, "aReqValue")?,
                input.value_last,
                jerk_u,
                input.jerk_l,
            ]
            .iter(),
        )
        .all(|v| v.is_finite());
    let speed = if finite {
        speeds.iter().map(|v| v.abs()).fold(0., f64::max)
    } else {
        0.
    };
    let soft_hold = state.soft_hold && state.available;
    let brake_blocked = state.brake && !(soft_hold && speed <= MOVING_SPEED);
    let blocked = !finite
        || !state.can_valid
        || brake_blocked
        || state.gas
        || !state.drive
        || state.brake_hold
        || state.parking_brake;
    let mode = get(data, "ACCMode")?;
    let previous_phase = controller.phase;
    let smooth_lead_stop = controller.smooth_lead && !soft_hold;
    // Do not carry rolling-entry permission across a timeout or a paddle
    // intervention. The existing near-stop and rollback paths are separate.
    let interrupted = state.can_timeout || state.regen_braking || state.paddle != 0;
    let ev4_motion = if soft_hold || (speed > EV4_BRAKE_HANDOVER_SPEED && interrupted) {
        None
    } else {
        controller.ev4_motion
    };
    // A single high wheel or a filter tail does not prove continued motion.
    let allow_feedback = input.ev4_alt2
        && allow_ev4_release
        && ev4_motion.is_some()
        && !interrupted
        && speeds.iter().all(|&v| v > 0. && speed - v <= MOVING_SPEED);
    let command = controller.update_with_feedback(
        StopInput {
            active: mode == 1. && !blocked,
            requested: get(data, "StopReq")? != 0.,
            speed,
            held: state.scc_hold,
            accel: input.accel,
            previous_value: input.value_last,
            jerk_u: clip(jerk_u, 0., 5.),
            jerk_l: clip(input.jerk_l, 1., 5.),
        },
        Some(state.a_ego),
        smooth_lead_stop,
        ev4_motion,
        allow_ev4_release,
        allow_feedback,
    );
    if blocked || mode != 1. {
        set(
            data,
            &[
                ("StopReq", 0.),
                ("aReqRaw", 0.),
                ("aReqValue", 0.),
                ("AccelLimitBandLower", 0.),
            ],
        );
        if !finite {
            set(
                data,
                &[
                    ("ACCMode", 0.),
                    ("JerkUpperLimit", 1.),
                    ("JerkLowerLimit", 1.),
                ],
            );
        }
    } else if let Some(command) = command {
        set(
            data,
            &[
                ("StopReq", f64::from(command.stop_req)),
                ("aReqRaw", command.raw),
                ("aReqValue", command.value),
                ("AccelLimitBandUpper", 0.),
                ("AccelLimitBandLower", command.lower),
            ],
        );
        if let Some(jerk_upper) = command.jerk_upper {
            data.insert("JerkUpperLimit".into(), jerk_upper);
        }
    } else {
        data.insert("AccelLimitBandLower".into(), STOP_LOWER_BAND);
    }
    let stop_req = get(data, "StopReq")?.to_u8().ok_or(Error::Numeric)?;
    let jerk = controller.limit_scc_jerk_upper(stop_req, get(data, "JerkUpperLimit")?);
    data.insert("JerkUpperLimit".into(), jerk);
    let value_text = source_float(get(data, "aReqValue")?);
    // The non-camera source builder retains its NumPy scalar only when the
    // stopping policy leaves the ordinary active packet unchanged.
    let value_text = if numpy_value && !blocked && mode == 1. && command.is_none() {
        format!("np.float64({value_text})")
    } else {
        value_text
    };
    if controller.phase != previous_phase {
        controller.warnings.push(format!(
            "{{'event': 'carrot_stopping', 'from': '{}', 'phase': '{}', 'reason': '{}', 'speed': {}, 'aEgo': {}, 'held': {}, 'soft_hold': {}, 'StopReq': {}, 'aReqRaw': {}, 'aReqValue': {}}}",
            previous_phase.as_str(),controller.phase.as_str(),controller.reason,
            source_float(speed),source_float(state.a_ego),source_bool(state.scc_hold),source_bool(soft_hold),
            stop_req,source_float(get(data,"aReqRaw")?),value_text,
        ));
    }
    Ok(())
}
fn source_bool(value: bool) -> &'static str {
    if value {
        "True"
    } else {
        "False"
    }
}
fn source_float(value: f64) -> String {
    if value.is_nan() {
        return "nan".into();
    }
    if value.is_infinite() {
        return if value.is_sign_negative() {
            "-inf".into()
        } else {
            "inf".into()
        };
    }
    let mut text = String::new();
    openpilot_runtime_core::python_float::write_float(value, &mut text).expect("String formatting");
    text
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::{
        canfd_signals::Ev4StopMotion,
        stopping::SCC_STOP_JERK_UPPER,
        wire::values,
    };

    fn ev4_stop_inputs() -> (CanfdStopping, SccState<'static>, Values, AccInput) {
        let controller = CanfdStopping {
            final_taper: true,
            ev4_motion: Some(Ev4StopMotion {
                wheel_stamp: 1_000_000_000,
                reversing: false,
                stationary: true,
                forward: false,
            }),
            ..Default::default()
        };
        let state = SccState {
            original: None,
            alt2_buttons: None,
            cruise_cancelled: false,
            wheels: [0.03; 4],
            v_ego: 0.03,
            v_ego_raw: 0.03,
            a_ego: 0.0,
            brake: false,
            gas: false,
            regen_braking: false,
            brake_hold: false,
            parking_brake: false,
            can_valid: true,
            can_timeout: false,
            drive: true,
            available: true,
            standstill: true,
            paddle: 0,
            soft_hold: false,
            scc_hold: false,
        };
        let data = values(&[
            ("ACCMode", 1.),
            ("StopReq", 1.),
            ("aReqRaw", -0.5),
            ("aReqValue", -0.15),
            ("JerkUpperLimit", 2.),
            ("JerkLowerLimit", 1.),
        ]);
        let stop_input = AccInput {
            bus: 0,
            enabled: true,
            accel_last: -0.15,
            value_last: -0.15,
            accel: -0.5,
            stopping: true,
            gas_override: false,
            set_speed: 30.,
            gap: 2.,
            jerk_u: 1.,
            jerk_l: 1.,
            carrot_cruise: 0,
            carrot_accel: 0.,
            lead: [0.; 4],
            signal_stop_object: false,
            has_lead: false,
            ev4_alt2: false,
            ev4_keep_on_gas: true,
        };
        (controller, state, data, stop_input)
    }

    #[test]
    fn rolling_brake_needs_clean_inputs() {
        for guard in ["timeout", "regen", "paddle", "none"] {
            let (mut controller, mut state, mut data, mut input) = ev4_stop_inputs();
            state.can_timeout = guard == "timeout";
            state.regen_braking = guard == "regen";
            state.paddle = u8::from(guard == "paddle");
            state.standstill = false;
            state.v_ego = 0.42;
            state.v_ego_raw = 0.42;
            state.wheels = [0.42; 4];
            input.value_last = 0.;
            input.accel_last = 0.;
            let motion = controller.ev4_motion.as_mut().unwrap();
            motion.stationary = false;
            motion.forward = true;
            apply_stopping(
                &mut data,
                &state,
                (Some(&mut controller), &input, 2., false, true),
            )
            .unwrap();
            assert_eq!(data["StopReq"], 0.);
            assert_eq!(data["aReqValue"], if guard == "none" { -0.02 } else { 0. });
        }
    }

    #[test]
    fn ev4_extra_brake_release_sets_scc_stop_jerk_upper() {
        let (mut controller, state, mut data, stop_input) = ev4_stop_inputs();
        apply_stopping(
            &mut data,
            &state,
            (Some(&mut controller), &stop_input, 2., false, true),
        )
        .unwrap();
        assert_eq!(data["StopReq"], 1.);
        assert!((data["aReqValue"] - (-0.15)).abs() < 1e-9);

        controller.ev4_motion = Some(Ev4StopMotion {
            wheel_stamp: 1_020_000_000,
            reversing: false,
            stationary: true,
            forward: false,
        });
        let mut depart = values(&[
            ("ACCMode", 1.),
            ("StopReq", 0.),
            ("aReqRaw", 0.3),
            ("aReqValue", -0.13),
            ("JerkUpperLimit", 1.),
            ("JerkLowerLimit", 1.),
        ]);
        let depart_input = AccInput {
            stopping: false,
            accel: 0.3,
            value_last: -0.15,
            ..stop_input
        };
        apply_stopping(
            &mut depart,
            &state,
            (Some(&mut controller), &depart_input, 1., false, true),
        )
        .unwrap();
        assert_eq!(depart["StopReq"], 0.);
        assert!((depart["aReqValue"] - (-0.11)).abs() < 1e-6);
        assert_eq!(depart["JerkUpperLimit"], SCC_STOP_JERK_UPPER);
    }

    #[test]
    fn creep_feedback_needs_fresh_forward_wheels_and_weak_response() {
        for guard in [
            "clear",
            "other",
            "stale",
            "braking",
            "inconsistent",
            "tiny",
            "timeout",
            "regen",
            "paddle",
        ] {
            let (mut ctrl, mut state, mut data, mut input) = ev4_stop_inputs();
            input.ev4_alt2 = guard != "other";
            state.standstill = guard == "tiny";
            state.v_ego = if guard == "tiny" { 0.08 } else { 0.2 };
            state.v_ego_raw = state.v_ego;
            state.wheels = [state.v_ego; 4];
            if guard == "inconsistent" {
                state.wheels[0] = 0.;
            }
            if guard == "braking" {
                state.a_ego = -0.18;
            }
            state.can_timeout = guard == "timeout";
            state.regen_braking = guard == "regen";
            state.paddle = u8::from(guard == "paddle");
            let motion = ctrl.ev4_motion.as_mut().unwrap();
            motion.forward = true;
            motion.stationary = false;
            for i in 0..64 {
                if guard != "stale" {
                    ctrl.ev4_motion.as_mut().unwrap().wheel_stamp += 20_000_000;
                }
                data.insert("StopReq".into(), 1.);
                apply_stopping(
                    &mut data,
                    &state,
                    (Some(&mut ctrl), &input, 2., false, true),
                )
                .unwrap();
                let value = data["aReqValue"];
                assert_eq!(data["StopReq"], if guard == "tiny" { 1. } else { 0. });
                assert!((input.value_last - 0.002001..=input.value_last + 1e-9).contains(&value));
                if i < 20 || guard != "clear" {
                    assert_eq!(value, -0.15);
                }
                input.value_last = value;
            }
            if guard == "clear" {
                assert!((-0.35..-0.2).contains(&input.value_last));
            }
        }
    }
}
