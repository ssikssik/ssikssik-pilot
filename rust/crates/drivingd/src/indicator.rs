//! Inputs of the lamp-only physical-indicator observers, gathered the way
//! carrot's `modeld.py` passes them to `DesireHelper.update`.
use crate::{parameters, Error};
use openpilot_cereal::{
    car_capnp::{car_control, car_params},
    log_capnp::event,
};
use openpilot_desire::{
    helper::DesireHelper,
    types::{Indicator, IndicatorConfig},
};
use openpilot_messaging::state::{State, Topic};
use openpilot_params::Params;
use serde_json::Value;
use std::path::Path;

const RUNTIME: &str = "/dev/shm/carrot-bluetooth";

fn read(name: &str) -> Value {
    std::fs::read(Path::new(RUNTIME).join(name))
        .ok()
        .and_then(|bytes| serde_json::from_slice(&bytes).ok())
        .unwrap_or(Value::Null)
}

/// Rust CAN-FD Kick bit. On classic ssikssik this bit means PALISADE_CGW_TEST.
const CANFD_BLINKER_KICK: u16 = 32768;
const HYUNDAI_CANFD: u32 = 1 << 13;
/// Hyundai ext flag `KICK_NO_LEVER` (card flags.rs ext): the Kick runs on a
/// car with no 0x3C1 lever message (CanfdBlinkerKickNoLever).
const HYUNDAI_EXT_KICK_NO_LEVER: u32 = 1 << 23;

/// Which observer paths this car runs (carrot modeld.py, 6af3073e3): the
/// external receivers on any non-passive car, the Kick on a Hyundai whose
/// safety config carries the Kick flag. Selected by protocol, not by model.
#[derive(Clone, Copy, Debug, Default)]
pub struct Support {
    pub external: bool,
    /// A Kick car with a verified 0x3C1 lever.
    pub kick: bool,
    /// A Kick car without a lever message: its lamp is isolated through the
    /// ownership journal like an external output, never as a verified lever.
    pub kick_no_lever: bool,
}

impl Support {
    pub fn read(cp: car_params::Reader<'_>) -> Result<Self, Error> {
        let passive = cp.get_passive();
        let any_kick = !passive
            && cp.get_brand()?.to_str()? == "hyundai"
            && cp.get_flags() & HYUNDAI_CANFD != 0
            && cp.get_safety_configs()?.iter().any(|config| {
                matches!(
                    config.get_safety_model(),
                    Ok(car_params::SafetyModel::HyundaiCanfd)
                ) && config.get_safety_param() & CANFD_BLINKER_KICK != 0
            });
        let no_lever = any_kick && cp.get_ext_flags() & HYUNDAI_EXT_KICK_NO_LEVER != 0;
        Ok(Self {
            external: !passive,
            kick: any_kick && !no_lever,
            kick_no_lever: no_lever,
        })
    }

    /// carrot `boundary_indicator_supported`.
    pub fn any(self) -> bool {
        self.external || self.kick
    }
}

/// `boundary-indicator.json` as `(time, direction, mask)` for a restart.
pub fn startup_journal() -> Option<(f64, i64, Option<i64>)> {
    let journal = read("boundary-indicator.json");
    Some((
        journal.get("time")?.as_f64()?,
        journal.get("direction")?.as_i64()?,
        journal.get("mask").and_then(Value::as_i64),
    ))
}

/// `boundary-indicator.json` as `(time, mask)`, and whether the lamp was lit
/// without moving the lever (the card's SPAS on a car with no stock SPAS).
/// carrot `tbt_signal`: the short native lamp permissions of a fresh journal
/// (`(tbt lane request, bluetooth lane side)`).
fn lane_permissions(journal: &Value, now: f64) -> (bool, u8) {
    let Some(stamp) = journal.get("time").and_then(Value::as_f64) else {
        return (false, 0);
    };
    if !stamp.is_finite() || !(0. ..0.2).contains(&(now - stamp)) {
        return (false, 0);
    }
    let direction = journal.get("direction").and_then(Value::as_i64);
    let mask = journal.get("mask").map_or(Some(0), Value::as_i64);
    let request = |key: &str| {
        journal
            .get(key)
            .and_then(Value::as_str)
            .is_some_and(|r| !r.is_empty() && r.len() <= 100)
    };
    let tbt = direction == Some(2) && matches!(mask, Some(2 | 3)) && request("tbt_lane_request");
    let bluetooth = match (direction, mask) {
        (Some(d @ (1 | 2)), Some(m @ 1..=3)) if m & d != 0 && request("bluetooth_lane_request") => {
            d as u8
        }
        _ => 0,
    };
    (tbt, bluetooth)
}

fn periodic_journal() -> (Option<(f64, i64)>, bool) {
    let journal = read("boundary-indicator.json");
    let solo = journal.get("source").and_then(Value::as_str) == Some("spas_solo");
    let record = || {
        let mask = journal.get("mask").or_else(|| journal.get("direction"))?;
        Some((journal.get("time")?.as_f64()?, mask.as_i64()?))
    };
    (record(), solo)
}

fn flag(params: &Params, key: &str) -> Result<bool, Error> {
    Ok(params.get(key)?.is_some_and(|value| value == b"1"))
}

fn config(params: &Params, support: Support, native_city_signal: bool) -> Result<IndicatorConfig, Error> {
    let mode = parameters::integer(params, "AutoBlinkerControl")?;
    let kick = flag(params, "CanfdBlinkerKick")?;
    let legacy_control = flag(params, "CanfdBlinkerControl")?;
    let model_mode_ok = parameters::integer(params, "CanfdBlinkerKickModelMode")? != 1;
    // carrot `lamp_mode`: the lamp-only observers drive the external receivers
    // and stay off while the Panda/SPAS Kick output is selected.
    let lamp = support.any() && matches!(mode, 1 | 2) && !legacy_control && !kick;
    let city_signal =
        (support.kick || (native_city_signal && model_mode_ok)) && kick && mode == 2 && !legacy_control;
    Ok(IndicatorConfig {
        kick,
        auto_blinker_mode2: mode == 2,
        external_lane_signal: support.external && mode == 2 && !kick && !legacy_control,
        city_signal: Some(city_signal),
        manual_minimum: if (support.kick || support.kick_no_lever) && kick {
            2.
        } else {
            0.
        },
        boundary: lamp && flag(params, "ManualLaneChangeIndicator")?,
        manual_turn: lamp && flag(params, "ManualTurnIndicator")?,
        model_desire: lamp && flag(params, "ModelDesireIndicator")?,
        model_path: lamp && flag(params, "ModelPathIndicator")?,
    })
}

fn fresh(state: &State, name: &str, now: f64, limit: f64) -> Result<bool, Error> {
    let topic = state.topic(name)?;
    Ok(topic.valid && topic.alive && (0. ..limit).contains(&(now - topic.receive_time)))
}

fn boottime_ns() -> u64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
    (now.tv_sec as u64)
        .saturating_mul(1_000_000_000)
        .saturating_add(now.tv_nsec as u64)
}

// Both livePose and the carState event header use CLOCK_MONOTONIC.
// CLOCK_BOOTTIME is for the embedded vehicle-side signal timestamps.
fn publication_age_ns(now: f64, stamp: u64) -> Option<u64> {
    if stamp == 0 || !now.is_finite() || now < 0. {
        return None;
    }
    ((now * 1e9).round() as u64).checked_sub(stamp)
}

fn current_car_state(topic: &Topic, now: f64) -> bool {
    topic.updated
        && topic.valid
        && topic.alive
        && publication_age_ns(now, topic.log_mono_time).is_some_and(|age| age < 200_000_000)
}

pub(crate) fn yaw_rate(state: &State, now: f64) -> Result<Option<f64>, Error> {
    if !fresh(state, "livePose", now, 0.2)? {
        return Ok(None);
    }
    let reader = state.topic("livePose")?.event()?;
    let event::LivePose(pose) = reader.which()? else {
        return Ok(None);
    };
    let pose = pose?;
    let angular = pose.get_angular_velocity_device()?;
    let stamp = reader.get_log_mono_time();
    let rate = f64::from(angular.get_z());
    Ok(
        (publication_age_ns(now, stamp).is_some_and(|age| age < 200_000_000)
            && pose.get_inputs_o_k()
            && pose.get_sensors_o_k()
            && pose.get_posenet_o_k()
            && angular.get_valid()
            && rate.is_finite())
        .then_some(rate),
    )
}

/// carrot `turn_signal_context` (Tesla only): whether a stopped turn may
/// keep its lamp, and the fresh heading `(logMonoTime ns, NED z)`.
fn turn_signal_context(
    state: &State,
    car: openpilot_cereal::car_capnp::car_state::Reader<'_>,
    now: f64,
    always_lateral: bool,
) -> Result<(bool, Option<(u64, f64)>), Error> {
    let heading = if fresh(state, "livePose", now, 0.35)? {
        let reader = state.topic("livePose")?.event()?;
        let stamp = reader.get_log_mono_time();
        match reader.which()? {
            event::LivePose(pose) => {
                let pose = pose?;
                let o = pose.get_orientation_n_e_d()?;
                let z = f64::from(o.get_z());
                (publication_age_ns(now, stamp).is_some_and(|age| age <= 350_000_000)
                    && pose.get_inputs_o_k()
                    && pose.get_sensors_o_k()
                    && pose.get_posenet_o_k()
                    && o.get_valid()
                    && z.is_finite())
                .then_some((stamp, z))
            }
            _ => None,
        }
    } else {
        None
    };
    let active = match state.topic("selfdriveState")?.event()?.which()? {
        event::SelfdriveState(s) => s?.get_active(),
        _ => false,
    };
    let allowed = heading.is_some()
        && fresh(state, "selfdriveState", now, 0.35)?
        && fresh(state, "carControl", now, 0.35)?
        && car.get_lat_enabled()
        && (active || always_lateral)
        && !car.get_steer_fault_temporary()
        && !car.get_steer_fault_permanent();
    Ok((allowed, heading))
}

/// Observer inputs for the next model frame. `valid` here covers carState
/// and carControl freshness; the caller joins it with modelV2 validity.
pub fn inputs(
    state: &State,
    control: car_control::Reader<'_>,
    params: &Params,
    helper: &DesireHelper,
    kick_no_lever: bool,
    now: f64,
) -> Result<Indicator, Error> {
    let valid = fresh(state, "carState", now, 0.35)? && fresh(state, "carControl", now, 0.35)?;
    let boot = boottime_ns();
    let (turn_hold_allowed, turn_pose) = if helper.tesla.enabled {
        let car = match state.topic("carState")?.event()?.which()? {
            event::CarState(car) => Some(car?),
            _ => None,
        };
        match car {
            Some(car) => {
                let always = !control.get_lat_active()
                    && parameters::bool_or_default(params, "AlwaysLateral", true)?;
                let (allowed, pose) = turn_signal_context(state, car, now, always)?;
                (allowed && valid, pose)
            }
            None => (false, None),
        }
    } else if helper.config.ev4.kick_model
        && helper.auto_turn_signal != 0
        && !helper.auto_turn_signal_lane_change
        && valid
        && !control.get_lat_active()
        && fresh(state, "carrotMan", now, 0.35)?
        && fresh(state, "selfdriveState", now, 0.35)?
    {
        // Wheel standstill and latActive can change on different frames.
        // TurnSignal checks the owned side and speed, independently of radar.
        let allowed = match (
            state.topic("carState")?.event()?.which()?,
            state.topic("selfdriveState")?.event()?.which()?,
        ) {
            (event::CarState(car), event::SelfdriveState(sd)) => {
                !car?.get_standstill()
                    && (sd?.get_active()
                        || parameters::bool_or_default(params, "AlwaysLateral", true)?)
            }
            _ => false,
        };
        (allowed, None)
    } else {
        (false, None)
    };
    // The helper increments its frame before reading these.
    let frame = helper.frame.wrapping_add(1);
    let periodic = helper.indicator_supported && (frame == 1 || frame.is_multiple_of(20));
    let (journal, journal_solo) = if helper.indicator_supported {
        periodic_journal()
    } else {
        (None, false)
    };
    let car_state_stale = !current_car_state(state.topic("carState")?, now);
    let (tbt_lane_request, bluetooth_lane) = if helper.kick_supported && valid && !car_state_stale {
        lane_permissions(&read("boundary-indicator.json"), now)
    } else {
        (false, 0)
    };
    let assistant_valid = valid && fresh(state, "radarState", now, 0.35)?;
    let navigation_valid = assistant_valid && fresh(state, "carrotMan", now, 0.35)?;
    let need_feedback = helper.model_indicator.active.is_some()
        || (helper.city_lane_signal_request_ns != 0 && helper.kick_supported);
    let commanded_lamps =
        u8::from(control.get_left_blinker()) | (u8::from(control.get_right_blinker()) << 1);
    Ok(Indicator {
        car_state_stale,
        navigation_valid,
        long_active: control.get_long_active(),
        now,
        valid,
        curvature: Some(f64::from(control.get_actuators()?.get_curvature())),
        yaw_rate: yaw_rate(state, now)?,
        feedback: need_feedback.then(|| read("physical-hold.json")),
        lane_feedback: (helper.indicator_config.external_lane_signal
            && !helper.tesla.enabled
            && helper.auto_turn_signal != 0
            && helper.auto_turn_signal_lane_change)
            .then(|| read("/dev/shm/carrot-b1-link.json")),
        // Every frame: the comma's own lamp (SPAS solo) lights ~40 ms after
        // the card records it, well inside one 20-frame config period.
        journal,
        journal_solo,
        config: if periodic {
            // A Kick car is never passive, so `external` equals "any".
            Some(config(
                params,
                Support {
                    external: helper.indicator_supported,
                    kick: helper.kick_supported,
                    kick_no_lever,
                },
                helper.native_city_signal,
            )?)
        } else {
            None
        },
        assistant_valid,
        turn_hold_allowed,
        turn_pose,
        boot: boot as f64 / 1e9,
        tbt_lane_request,
        bluetooth_lane,
        commanded_lamps,
    })
}

#[cfg(test)]
mod kick_support_tests {
    use super::*;
    use openpilot_cereal::car_capnp::car_params::SafetyModel;

    fn support(param: u16, ext: u32) -> Support {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_flags(HYUNDAI_CANFD);
        cp.set_ext_flags(ext);
        let mut configs = cp.reborrow().init_safety_configs(1);
        let mut config = configs.reborrow().get(0);
        config.set_safety_model(SafetyModel::HyundaiCanfd);
        config.set_safety_param(param);
        Support::read(cp.into_reader()).unwrap()
    }

    #[test]
    fn classic_test_bit_does_not_admit_a_canfd_lever() {
        for model in [
            SafetyModel::Hyundai,
            SafetyModel::HyundaiLegacy,
            SafetyModel::NoOutput,
        ] {
            let mut message = capnp::message::Builder::new_default();
            let mut cp = message.init_root::<car_params::Builder<'_>>();
            cp.set_brand("hyundai");
            cp.set_flags(HYUNDAI_CANFD);
            let mut configs = cp.reborrow().init_safety_configs(2);
            configs.reborrow().get(0).set_safety_model(model);
            configs.reborrow().get(0).set_safety_param(0x8000);
            configs
                .reborrow()
                .get(1)
                .set_safety_model(SafetyModel::HyundaiCanfd);
            configs.reborrow().get(1).set_safety_param(189);
            let support = Support::read(cp.into_reader()).unwrap();
            assert!(!support.kick && !support.kick_no_lever);
        }
    }

    #[test]
    fn a_no_lever_kick_is_not_a_verified_lever_car() {
        let lever = support(CANFD_BLINKER_KICK, 0);
        assert!(lever.kick && !lever.kick_no_lever);
        let no_lever = support(CANFD_BLINKER_KICK, HYUNDAI_EXT_KICK_NO_LEVER);
        assert!(!no_lever.kick && no_lever.kick_no_lever && no_lever.external);
        let none = support(0, HYUNDAI_EXT_KICK_NO_LEVER);
        assert!(
            !none.kick && !none.kick_no_lever,
            "the ext flag alone means nothing"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lane_admission_needs_a_valid_new_car_state_under_200_ms() -> Result<(), Error> {
        let (mut state, _) = build_state(&[("carState", 2., true)])?;
        let car = state.topic("carState")?;
        assert!(current_car_state(car, 2.));
        assert!(current_car_state(car, 2.199_999_999));
        assert!(!current_car_state(car, 2.2));
        assert!(!current_car_state(car, 1.999_999_999));
        state.update(2.01, &[])?;
        assert!(!current_car_state(state.topic("carState")?, 2.01));
        let (invalid, _) = build_state(&[("carState", 2., false)])?;
        assert!(!current_car_state(invalid.topic("carState")?, 2.));
        Ok(())
    }

    #[test]
    fn pose_age_uses_the_monotonic_publication_clock() {
        assert_eq!(publication_age_ns(2.1, 2_000_000_000), Some(100_000_000));
        assert_eq!(publication_age_ns(2., 2_000_000_001), None);
        assert_eq!(publication_age_ns(0.01, 0), None);
        assert_eq!(publication_age_ns(f64::NAN, 1), None);
    }

    #[test]
    fn yaw_requires_both_a_current_sample_and_a_finite_measurement() -> Result<(), Error> {
        for (stamp, rate, expected) in [
            (1_000_000_000, 0.125, Some(0.125)),
            (800_000_001, 0.125, Some(0.125)),
            (800_000_000, 0.125, None),
            (1_000_000_001, 0.125, None),
            (1_000_000_000, f32::NAN, None),
        ] {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_log_mono_time(stamp);
            root.set_valid(true);
            let mut pose = root.init_live_pose();
            pose.set_inputs_o_k(true);
            pose.set_sensors_o_k(true);
            pose.set_posenet_o_k(true);
            let mut angular = pose.init_angular_velocity_device();
            angular.set_valid(true);
            angular.set_z(rate);
            let mut state = State::new(&["livePose"], Default::default())?;
            state.update(1., &[capnp::serialize::write_message_to_words(&message)])?;
            assert_eq!(yaw_rate(&state, 1.)?, expected);
        }
        Ok(())
    }

    fn build_state(
        topics: &[(&str, f64, bool)],
    ) -> Result<(State, capnp::message::Builder<capnp::message::HeapAllocator>), Error> {
        let names = [
            "carState",
            "carControl",
            "radarState",
            "carrotMan",
            "livePose",
            "selfdriveState",
        ];
        let mut state = State::new(&names, Default::default())?;
        let mut ordered = topics.to_vec();
        ordered.sort_by(|a, b| a.1.total_cmp(&b.1));
        for (name, recv_time, valid) in ordered {
            let mut msg = capnp::message::Builder::new_default();
            let mut ev = msg.init_root::<event::Builder<'_>>();
            ev.set_valid(valid);
            ev.set_log_mono_time((recv_time * 1e9) as u64);
            match name {
                "carState" => {
                    let mut cs = ev.init_car_state();
                    cs.set_lat_enabled(true);
                }
                "carControl" => {
                    let mut cc = ev.init_car_control();
                    cc.set_lat_active(false);
                    cc.set_right_blinker(true);
                }
                "radarState" => {
                    let _ = ev.init_radar_state();
                }
                "carrotMan" => {
                    let _ = ev.init_carrot_man();
                }
                "livePose" => {
                    let mut pose = ev.init_live_pose();
                    pose.set_inputs_o_k(true);
                    pose.set_sensors_o_k(true);
                    pose.set_posenet_o_k(true);
                    let mut orient = pose.reborrow().init_orientation_n_e_d();
                    orient.set_valid(true);
                    orient.set_z(0.5);
                }
                "selfdriveState" => {
                    let mut sd = ev.init_selfdrive_state();
                    sd.set_active(false);
                }
                _ => {}
            }
            state.update(recv_time, &[capnp::serialize::write_message_to_words(&msg)])?;
        }
        let mut cc_msg = capnp::message::Builder::new_default();
        {
            let mut cc = cc_msg.init_root::<car_control::Builder<'_>>();
            cc.set_lat_active(false);
            cc.set_left_blinker(false);
            cc.set_right_blinker(true);
        }
        Ok((state, cc_msg))
    }

    #[test]
    fn kick_keeps_the_same_turn_through_stop_and_restart() -> Result<(), Error> {
        use openpilot_desire::{
            ev4::Road,
            types::{Config, Input, State as LaneState},
        };
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "ind").unwrap();
        for (kind, side) in [
            ("turn left", 1),
            ("turn right", 2),
            ("atc left", 1),
            ("atc right", 2),
        ] {
            let mut helper = DesireHelper::new(true, None).with_kick(true).with_ev4(true);
            helper.frame = 99;
            let mut cfg = Config::default();
            cfg.ev4.kick_model = true;
            let mut i = Input::default();
            i.ev4 = Some(Road {
                lat_enabled: true,
                ..Road::default()
            });
            i.navigation.atc_type = kind.into();
            i.navigation.x_turn_info = side.into();
            i.navigation.x_dist_to_turn = 39.;
            let mut now = 10.;
            for (speed, stopped, active) in [
                (1., false, true),
                (0.288, false, false),
                (0., true, false),
                (0.145, false, false),
                (0.408, false, false),
                (1., false, true),
            ] {
                now += 0.05;
                let (mut state, mut cc) = build_state(&[
                    ("carControl", now, true),
                    ("selfdriveState", now, true),
                    ("carrotMan", now, true),
                ])?;
                let mut msg = capnp::message::Builder::new_default();
                let mut ev = msg.init_root::<event::Builder<'_>>();
                ev.set_valid(true);
                ev.init_car_state().set_standstill(stopped);
                state.update(now, &[capnp::serialize::write_message_to_words(&msg)])?;
                cc.get_root::<car_control::Builder<'_>>()?
                    .set_lat_active(active);
                i.indicator = inputs(
                    &state,
                    cc.get_root_as_reader()?,
                    &params,
                    &helper,
                    false,
                    now,
                )?;
                i.lateral_active = active;
                i.car.standstill = stopped;
                i.car.v_ego = speed;
                helper.update(&i, || cfg.clone(), |_| None).unwrap();
                assert_eq!(helper.auto_turn_signal, side, "{kind} at {speed}");
                assert!(!helper.auto_turn_signal_lane_change);
                assert_eq!(helper.lane_change_state, LaneState::Off);
                if !active {
                    assert_eq!(helper.desire, 0, "{kind} at {speed}");
                }
            }
        }
        Ok(())
    }

    #[test]
    fn kick_hold_needs_fresh_navigation_and_control_permission() -> Result<(), Error> {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "ind").unwrap();
        let mut helper = DesireHelper::new(false, None).with_kick(true);
        helper.config.ev4.kick_model = true;
        let topics = [
            ("carState", 9.95, true),
            ("carControl", 9.95, true),
            ("carrotMan", 9.95, true),
            ("selfdriveState", 9.95, true),
        ];
        let (mut state, cc) = build_state(&topics)?;
        let read = |state: &State, helper: &DesireHelper| {
            inputs(state, cc.get_root_as_reader()?, &params, helper, false, 10.)
        };
        assert!(!read(&state, &helper)?.turn_hold_allowed);
        helper.auto_turn_signal = 1;
        let out = read(&state, &helper)?;
        assert!(out.turn_hold_allowed);
        assert!(out.turn_pose.is_none());
        for n in 0..topics.len() {
            for stamp in [(9.5, true), (10.1, true), (9.95, false)] {
                let mut bad = topics;
                bad[n] = (topics[n].0, stamp.0, stamp.1);
                assert!(!read(&build_state(&bad)?.0, &helper)?.turn_hold_allowed);
            }
        }
        params.put("AlwaysLateral", b"0").unwrap();
        assert!(!read(&state, &helper)?.turn_hold_allowed);
        let mut msg = capnp::message::Builder::new_default();
        let mut ev = msg.init_root::<event::Builder<'_>>();
        ev.set_valid(true);
        ev.init_selfdrive_state().set_active(true);
        state.update(10., &[capnp::serialize::write_message_to_words(&msg)])?;
        assert!(read(&state, &helper)?.turn_hold_allowed);
        helper.auto_turn_signal_lane_change = true;
        assert!(!read(&state, &helper)?.turn_hold_allowed);
        Ok(())
    }

    #[test]
    fn navigation_valid_and_commanded_lamps_and_always_lateral_match_modeld() -> Result<(), Error> {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "ind").unwrap();
        let helper = DesireHelper::new(false, None).with_tesla(true, 1);
        let now = 10.0;

        // All fresh -> valid, assistant_valid, navigation_valid, commanded_lamps=2,
        // and absent AlwaysLateral defaults true so turn_hold_allowed is true even when active=false.
        let all_fresh = [
            ("carState", 9.9, true),
            ("carControl", 9.9, true),
            ("radarState", 9.9, true),
            ("carrotMan", 9.9, true),
            ("livePose", 9.9, true),
            ("selfdriveState", 9.9, true),
        ];
        let (state, cc) = build_state(&all_fresh)?;
        let out = inputs(&state, cc.get_root_as_reader()?, &params, &helper, false, now)?;
        assert!(out.valid);
        assert!(out.assistant_valid);
        assert!(out.navigation_valid);
        assert_eq!(out.commanded_lamps, 2);
        assert!(out.turn_hold_allowed);
        assert!(out.boot > 0.0);

        // Explicit AlwaysLateral=0 disables turn_hold_allowed when selfdriveState.active is false.
        params.put("AlwaysLateral", b"0").unwrap();
        let out_no_al = inputs(&state, cc.get_root_as_reader()?, &params, &helper, false, now)?;
        assert!(!out_no_al.turn_hold_allowed);

        // Stale radarState must invalidate BOTH assistant_valid AND navigation_valid even when carrotMan is fresh.
        let stale_radar = [
            ("carState", 9.9, true),
            ("carControl", 9.9, true),
            ("radarState", 9.0, true),
            ("carrotMan", 9.9, true),
            ("livePose", 9.9, true),
            ("selfdriveState", 9.9, true),
        ];
        let (state_sr, cc_sr) = build_state(&stale_radar)?;
        let out_sr = inputs(
            &state_sr,
            cc_sr.get_root_as_reader()?,
            &params,
            &helper,
            false,
            now,
        )?;
        assert!(out_sr.valid);
        assert!(!out_sr.assistant_valid);
        assert!(!out_sr.navigation_valid);

        // Stale carState must invalidate valid, assistant_valid, AND navigation_valid.
        let stale_car = [
            ("carState", 9.0, true),
            ("carControl", 9.9, true),
            ("radarState", 9.9, true),
            ("carrotMan", 9.9, true),
        ];
        let (state_sc, cc_sc) = build_state(&stale_car)?;
        let out_sc = inputs(
            &state_sc,
            cc_sc.get_root_as_reader()?,
            &params,
            &helper,
            false,
            now,
        )?;
        assert!(!out_sc.valid);
        assert!(!out_sc.assistant_valid);
        assert!(!out_sc.navigation_valid);

        // Indicator config sets city_signal for non-EV4 kick cars.
        params.put("CanfdBlinkerKick", b"1").unwrap();
        params.put("AutoBlinkerControl", b"2").unwrap();
        let non_ev4_cfg = config(
            &params,
            Support {
                external: true,
                kick: true,
                kick_no_lever: false,
            },
            false,
        )?;
        assert_eq!(non_ev4_cfg.city_signal, Some(true));
        Ok(())
    }

    #[test]
    fn lamp_observers_follow_lamp_mode_and_stay_off_with_the_kick() -> Result<(), Error> {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "ind").unwrap();
        for key in [
            "ManualLaneChangeIndicator",
            "ManualTurnIndicator",
            "ModelDesireIndicator",
            "ModelPathIndicator",
        ] {
            params.put(key, b"1").unwrap();
        }
        let observers = |cfg: &IndicatorConfig| {
            [
                cfg.boundary,
                cfg.manual_turn,
                cfg.model_desire,
                cfg.model_path,
            ]
        };
        let external = Support {
            external: true,
            kick: false,
            kick_no_lever: false,
        };
        let lever = Support {
            kick: true,
            ..external
        };
        let no_lever = Support {
            kick_no_lever: true,
            ..external
        };

        // An external receiver with AutoBlinkerControl 1/2 runs every observer.
        for mode in [b"1", b"2"] {
            params.put("AutoBlinkerControl", mode).unwrap();
            assert_eq!(observers(&config(&params, external, false)?), [true; 4]);
        }
        // AutoBlinkerControl 0, the legacy control output, or a passive car stays off.
        params.put("AutoBlinkerControl", b"0").unwrap();
        assert_eq!(observers(&config(&params, external, false)?), [false; 4]);
        params.put("AutoBlinkerControl", b"2").unwrap();
        params.put("CanfdBlinkerControl", b"1").unwrap();
        assert_eq!(observers(&config(&params, external, false)?), [false; 4]);
        params.put("CanfdBlinkerControl", b"0").unwrap();
        assert_eq!(
            observers(&config(&params, Support::default(), false)?),
            [false; 4]
        );

        // carrot `not kick`: the Panda/SPAS Kick output disables them on every
        // Kick car, with or without a lever message and on EV4.
        params.put("CanfdBlinkerKick", b"1").unwrap();
        for (support, ev4) in [
            (lever, false),
            (no_lever, false),
            (external, false),
            (lever, true),
        ] {
            let cfg = config(&params, support, ev4)?;
            assert_eq!(observers(&cfg), [false; 4]);
            assert!(cfg.kick);
        }
        // The Kick's own lane signals keep working.
        assert_eq!(config(&params, lever, false)?.city_signal, Some(true));
        Ok(())
    }
}
