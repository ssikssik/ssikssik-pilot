//! Ported from carrot-wip `opendbc/car/hyundai/tests/test_stopping.py`
//! (`test_stop_trial_preserves_real_lead...`, `test_receding_lead_stop_state...`).
use super::*;
use std::path::Path;

fn writer() -> CanWriter {
    CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap()
}
/// A stock camera SCC frame with every signal at zero.
fn stock(writer: &CanWriter) -> Values {
    let message = writer.packer.dbc.message("SCC_CONTROL").unwrap();
    message
        .signals
        .iter()
        .map(|signal| (std::sync::Arc::<str>::from(signal.name.as_str()), 0.))
        .collect()
}
/// Stopped in drive, cruise available, nothing pressed.
fn state(original: &Values) -> SccState<'_> {
    SccState {
        original: Some(original),
        alt2_buttons: None,
        cruise_cancelled: false,
        wheels: [0.; 4],
        v_ego: 0.,
        v_ego_raw: 0.,
        a_ego: 0.,
        brake: false,
        gas: false,
        regen_braking: false,
        brake_hold: false,
        parking_brake: false,
        can_valid: true,
        can_timeout: false,
        drive: true,
        available: true,
        standstill: false,
        paddle: 0,
        soft_hold: false,
        scc_hold: false,
    }
}
/// A stop request with a real lead 5.1 m ahead moving at `v_rel`.
fn input(v_rel: f64) -> AccInput {
    AccInput {
        bus: 0,
        enabled: true,
        accel_last: 0.,
        value_last: 0.,
        accel: -0.5,
        stopping: true,
        gas_override: false,
        set_speed: 30.,
        gap: 2.,
        jerk_u: 1.,
        jerk_l: 1.,
        carrot_cruise: 0,
        carrot_accel: 0.,
        lead: [5.1, -0.1, v_rel, if v_rel > 0.3 { 1. } else { 2. }],
        signal_stop_object: false,
        has_lead: true,
        ev4_alt2: false,
        ev4_keep_on_gas: true,
    }
}
fn signal(writer: &CanWriter, frame: &Frame, name: &str) -> f64 {
    let message = writer.packer.dbc.message("SCC_CONTROL").unwrap();
    let signal = message.signals.iter().find(|s| s.name == name).unwrap();
    signal.physical(&signal.raw(&frame.data).unwrap()).unwrap()
}
fn send(
    writer: &mut CanWriter,
    state: &SccState<'_>,
    controller: Option<&mut CanfdStopping>,
    input: &AccInput,
) -> Frame {
    camera_acc(writer, state, controller, input, &mut Default::default())
        .unwrap()
        .0
        .unwrap()
}

#[test]
fn final_stop_promotes_a_real_lead_and_release_restores_its_own_state() {
    for v_rel in [-0.4, 0., 0.3, 0.31, 0.6] {
        let mut writer = writer();
        let original = stock(&writer);
        let state = state(&original);
        let mut controller = CanfdStopping::default();
        let frame = send(&mut writer, &state, Some(&mut controller), &input(v_rel));
        assert_eq!(signal(&writer, &frame, "StopReq"), 1., "{v_rel}");
        assert_eq!(signal(&writer, &frame, "HUD_LEAD_INFO"), 2., "{v_rel}");
        assert!((signal(&writer, &frame, "ACC_ObjDist") - 5.1).abs() < 0.051);
        assert!((signal(&writer, &frame, "ACC_ObjRelSpd") - v_rel).abs() <= 0.051);
        let released = AccInput {
            stopping: false,
            ..input(v_rel)
        };
        let frame = send(&mut writer, &state, Some(&mut controller), &released);
        assert_eq!(signal(&writer, &frame, "StopReq"), 0., "{v_rel}");
        assert_eq!(
            signal(&writer, &frame, "HUD_LEAD_INFO"),
            if v_rel > 0.3 { 1. } else { 2. },
            "{v_rel}"
        );
    }
}

#[test]
fn receding_lead_stop_state_follows_final_admission() {
    for scenario in [
        "approach",
        "disabled",
        "override",
        "brake",
        "gas",
        "can_invalid",
        "reverse",
        "legacy",
        "soft_hold",
    ] {
        let mut writer = writer();
        let original = stock(&writer);
        let mut state = state(&original);
        let mut input = input(0.6);
        let mut controller = Some(CanfdStopping::default());
        match scenario {
            "approach" => {
                state.v_ego = 1.;
                state.v_ego_raw = 1.;
                state.wheels = [1.; 4];
            }
            "disabled" => input.enabled = false,
            "override" => input.gas_override = true,
            "brake" => state.brake = true,
            "gas" => state.gas = true,
            "can_invalid" => state.can_valid = false,
            "reverse" => state.drive = false,
            "legacy" => controller = None,
            _ => {
                state.soft_hold = true;
                input.enabled = false;
                input.stopping = false;
            }
        }
        let frame = send(&mut writer, &state, controller.as_mut(), &input);
        assert_eq!(
            signal(&writer, &frame, "HUD_LEAD_INFO"),
            if scenario == "soft_hold" { 2. } else { 1. },
            "{scenario}"
        );
        assert!((signal(&writer, &frame, "ACC_ObjDist") - 5.1).abs() < 0.051);
        assert!((signal(&writer, &frame, "ACC_ObjRelSpd") - 0.6).abs() <= 0.051);
    }
}

#[test]
fn physical_main_cancel_preempt_stale_requests_including_soft_hold() {
    let mut writer = writer();
    let original = stock(&writer);
    for button in [4., 8.] {
        let buttons = values(&[("CRUISE_BUTTONS", button), ("LFA_BTN", 1.)]);
        for (hold, gas) in [(false, false), (true, false), (false, true)] {
            let mut st = state(&original);
            st.alt2_buttons = Some(&buttons);
            st.soft_hold = hold;
            st.gas = gas;
            st.standstill = hold;
            let mut i = input(0.);
            i.enabled = !hold;
            i.ev4_alt2 = true;
            let mut controller = CanfdStopping::default();
            let frame = send(&mut writer, &st, Some(&mut controller), &i);
            for key in ["ACCMode", "StopReq", "aReqRaw", "aReqValue"] {
                assert_eq!(signal(&writer, &frame, key), 0.);
            }
        }
    }
}

#[test]
fn cancel_latch_blocks_stale_acceleration_but_preserves_a_separately_armed_hold() {
    let mut writer = writer();
    let original = stock(&writer);
    let mut st = state(&original);
    let mut i = AccInput {
        ev4_alt2: true,
        accel: 0.4,
        stopping: false,
        ..input(0.)
    };
    let mut ctrl = CanfdStopping::default();
    st.cruise_cancelled = true;
    for _ in 0..3 {
        let frame = send(&mut writer, &st, Some(&mut ctrl), &i);
        for key in ["ACCMode", "StopReq", "aReqRaw", "aReqValue"] {
            assert_eq!(signal(&writer, &frame, key), 0.);
        }
    }
    for (alt2, cancelled) in [(false, true), (true, false)] {
        i.ev4_alt2 = alt2;
        st.cruise_cancelled = cancelled;
        let frame = send(&mut writer, &st, Some(&mut ctrl), &i);
        assert_eq!(signal(&writer, &frame, "ACCMode"), 1.);
        assert!(signal(&writer, &frame, "aReqRaw") > 0.);
    }
    st.cruise_cancelled = true;
    st.soft_hold = true;
    st.standstill = true;
    st.v_ego = 0.;
    st.v_ego_raw = 0.;
    st.wheels = [0.; 4];
    i.enabled = false;
    let frame = send(&mut writer, &st, Some(&mut ctrl), &i);
    assert_eq!(signal(&writer, &frame, "ACCMode"), 1.);
    assert_eq!(signal(&writer, &frame, "StopReq"), 1.);
    assert_eq!(signal(&writer, &frame, "aReqValue"), 0.);
    assert_eq!(signal(&writer, &frame, "aReqRaw"), 0.);
}

#[test]
fn ev4_scc_boundary_hardening_matches_panda_rules() {
    let mut writer = writer();
    let original = stock(&writer);
    let mut controller = CanfdStopping::default();

    // 1) gasPressed with keep_on_gas=True, even with gas_override=False
    //    (1-frame lag from controlsd): must emit idle ACCMode=2.
    let mut st = state(&original);
    st.v_ego = 10.;
    st.v_ego_raw = 10.;
    st.wheels = [10.; 4];
    st.gas = true;
    let mut inp = input(0.0);
    inp.stopping = false;
    inp.accel = 0.4;
    inp.ev4_alt2 = true;
    inp.ev4_keep_on_gas = true;
    let frame = send(&mut writer, &st, Some(&mut controller), &inp);
    assert_eq!(signal(&writer, &frame, "ACCMode"), 2.);
    assert_eq!(signal(&writer, &frame, "StopReq"), 0.);
    assert_eq!(signal(&writer, &frame, "aReqRaw"), 0.);
    assert_eq!(signal(&writer, &frame, "aReqValue"), 0.);

    // 2) gasPressed with DisengageOnAccelerator (ev4_keep_on_gas=False): must emit idle ACCMode=0.
    inp.ev4_keep_on_gas = false;
    let frame = send(&mut writer, &st, Some(&mut controller), &inp);
    assert_eq!(signal(&writer, &frame, "ACCMode"), 0.);
    assert_eq!(signal(&writer, &frame, "StopReq"), 0.);
    assert_eq!(signal(&writer, &frame, "aReqRaw"), 0.);
    assert_eq!(signal(&writer, &frame, "aReqValue"), 0.);

    // 3) Engaging sends the active command right away; that command is what makes Panda allow it.
    st.gas = false;
    inp.ev4_keep_on_gas = true;
    let frame = send(&mut writer, &st, Some(&mut controller), &inp);
    assert_eq!(signal(&writer, &frame, "ACCMode"), 1.);
    assert!((signal(&writer, &frame, "aReqRaw") - 0.4).abs() <= 0.011);

    // 4) EV4 soft-hold while stopped, !brake preserves StopReq=1,
    //    and drops cleanly to idle mode 0 on gas or brake press.
    let mut stop_st = state(&original);
    stop_st.standstill = true;
    stop_st.soft_hold = true;
    let mut stop_inp = input(0.0);
    stop_inp.enabled = false;
    stop_inp.stopping = false;
    stop_inp.accel = 0.0;
    stop_inp.ev4_alt2 = true;
    let frame = send(&mut writer, &stop_st, Some(&mut controller), &stop_inp);
    assert_eq!(signal(&writer, &frame, "ACCMode"), 1.);
    assert_eq!(signal(&writer, &frame, "StopReq"), 1.);
    assert_eq!(signal(&writer, &frame, "aReqRaw"), 0.);
    assert_eq!(signal(&writer, &frame, "aReqValue"), 0.);

    stop_st.brake = true;
    let frame = send(&mut writer, &stop_st, Some(&mut controller), &stop_inp);
    assert_eq!(signal(&writer, &frame, "ACCMode"), 0.);
    assert_eq!(signal(&writer, &frame, "StopReq"), 0.);
}

#[test]
fn ev4_pedal_transition_packets() {
    let mut writer = writer();
    let original = stock(&writer);
    let mut s = state(&original);
    s.v_ego = 8.;
    s.v_ego_raw = 8.;
    s.wheels = [8.; 4];
    let mut i = AccInput {
        ev4_alt2: true,
        stopping: false,
        accel: 0.69,
        ..input(0.)
    };
    let mut pedals = super::super::ev4_pedals::Ev4Pedals::default();
    let mut controller = CanfdStopping::default();
    pedals.observe(8., true, true, false);
    pedals.observe(8., true, false, false);
    for (brake, target, mode, raw, value) in [
        (false, 0.69, 1., 0.02, 0.02),
        (false, -0.29, 1., -0.29, 0.),
        (true, 0.4, 0., 0., 0.),
        (false, 0.4, 1., 0.4, 0.02),
    ] {
        pedals.observe(8., true, false, brake);
        pedals.observe(8., true, false, false);
        i.accel = target;
        let (packet, next) =
            camera_acc(&mut writer, &s, Some(&mut controller), &i, &mut pedals).unwrap();
        let packet = packet.unwrap();
        assert_eq!(signal(&writer, &packet, "ACCMode"), mode);
        assert_eq!(signal(&writer, &packet, "StopReq"), 0.);
        assert!((signal(&writer, &packet, "aReqRaw") - raw).abs() < 1e-6);
        assert!((signal(&writer, &packet, "aReqValue") - value).abs() < 1e-6);
        i.value_last = next;
    }
}

#[test]
fn ev4_gas_tok_while_accelerating_restores_pre_tap_demand() {
    let mut writer = writer();
    let original = stock(&writer);
    let mut s = state(&original);
    s.v_ego = 15.5;
    s.v_ego_raw = 15.5;
    s.wheels = [15.5; 4];
    let mut i = AccInput {
        ev4_alt2: true,
        stopping: false,
        accel: 1.16,
        value_last: 1.16,
        jerk_u: 1.,
        jerk_l: 1.,
        carrot_cruise: 0,
        ..input(1.16)
    };
    let mut pedals = super::super::ev4_pedals::Ev4Pedals::default();
    let mut controller = CanfdStopping::default();

    // Active acceleration records pre-tap value (1.16).
    let (pkt, next) = camera_acc(&mut writer, &s, Some(&mut controller), &i, &mut pedals).unwrap();
    let pkt = pkt.unwrap();
    assert_eq!(signal(&writer, &pkt, "ACCMode"), 1.);
    assert!((signal(&writer, &pkt, "aReqValue") - 1.16).abs() < 1e-6);
    i.value_last = next;

    // 60 ms gas tap keeps ACCMode=2 and zero demand untouched.
    s.gas = true;
    i.gas_override = true;
    for _ in 0..6 {
        pedals.observe(15.5, true, true, false);
    }
    let (pkt, next) = camera_acc(&mut writer, &s, Some(&mut controller), &i, &mut pedals).unwrap();
    let pkt = pkt.unwrap();
    assert_eq!(signal(&writer, &pkt, "ACCMode"), 2.);
    assert_eq!(signal(&writer, &pkt, "aReqRaw"), 0.);
    assert_eq!(signal(&writer, &pkt, "aReqValue"), 0.);
    i.value_last = next;

    // Release with 1-frame delayed gas_override, then resume at min(1.16, 1.04).
    s.gas = false;
    i.accel = 1.04;
    pedals.observe(15.5, true, false, false);
    let (pkt, next) = camera_acc(&mut writer, &s, Some(&mut controller), &i, &mut pedals).unwrap();
    assert_eq!(signal(&writer, &pkt.unwrap(), "ACCMode"), 2.);
    i.value_last = next;

    i.gas_override = false;
    pedals.observe(15.5, true, false, false);
    let (pkt, _) = camera_acc(&mut writer, &s, Some(&mut controller), &i, &mut pedals).unwrap();
    let pkt = pkt.unwrap();
    assert_eq!(signal(&writer, &pkt, "ACCMode"), 1.);
    assert!((signal(&writer, &pkt, "aReqValue") - 1.04).abs() < 1e-6);
    assert!((signal(&writer, &pkt, "aReqRaw") - 1.04).abs() < 1e-6);
    assert!((signal(&writer, &pkt, "JerkUpperLimit") - 5.).abs() < 1e-6);
}
