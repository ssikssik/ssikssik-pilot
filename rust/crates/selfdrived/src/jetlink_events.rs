//! Map a confirmed JetLink model handback separately from loss of inference.

use crate::controller::{views::Views, Error};
use openpilot_cereal::log_capnp::{jetlink_frame_status, onroad_event::EventName};
use openpilot_messaging::state::State;

/// Flags produced by [`SwapEvents::update`] on each 100 Hz control tick.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SwapFlags {
    pub offer: bool,
    pub link_lost: bool,
    pub no_entry: bool,
    pub chime: bool,
    pub settling: bool,
}

/// 100 Hz tick state machine matching `jetlink.openpilot.events.SwapEvents`
/// with `jetlink.openpilot.hooks.SwapTracker.update` empty-state normalization.
#[derive(Clone, Debug)]
pub struct SwapEvents {
    pub offered: bool,
    pub running: bool,
    state: String,
    offer: u32,
    handback: u32,
    switching: u32,
    settle: u32,
}

impl Default for SwapEvents {
    fn default() -> Self {
        Self::new()
    }
}

impl SwapEvents {
    pub const OFFER_TICKS: u32 = 300;
    pub const HANDBACK_TICKS: u32 = 500;
    pub const SWITCHING_TICKS: u32 = 100;

    pub fn new() -> Self {
        Self {
            offered: false,
            running: false,
            state: "none".to_owned(),
            offer: 0,
            handback: 0,
            switching: 0,
            settle: 0,
        }
    }

    pub fn settling(&self) -> bool {
        self.settle > 0
    }

    pub fn update(
        &mut self,
        fresh: bool,
        big: bool,
        in_control: bool,
        state: &str,
    ) -> SwapFlags {
        let state = if state.is_empty() { "none" } else { state };
        if fresh {
            self.state.clear();
            self.state.push_str(state);
            if self.state != "ready" || big {
                self.offered = false;
                self.offer = 0;
            } else if in_control && !self.offered && self.handback == 0 {
                self.offered = true;
                self.offer = Self::OFFER_TICKS;
            }
        }

        let running = big && self.state != "none";
        if running != self.running {
            self.settle = Self::SWITCHING_TICKS + 1;
            self.switching = if running { Self::SWITCHING_TICKS + 1 } else { 0 };
            if !running && in_control {
                self.handback = Self::HANDBACK_TICKS;
            }
        }
        self.running = running;
        self.settle = self.settle.saturating_sub(1);
        if !in_control {
            self.handback = 0;
        }

        let offer = tick(&mut self.offer);
        let link_lost = tick(&mut self.handback);
        let switching = tick(&mut self.switching);
        SwapFlags {
            offer,
            link_lost,
            no_entry: switching && self.switching > 0,
            chime: switching && self.switching == 0,
            settling: self.settling(),
        }
    }
}

fn tick(left: &mut u32) -> bool {
    let active = *left > 0;
    *left = left.saturating_sub(1);
    active
}

pub fn jetlink_event(
    swaps: &mut SwapEvents,
    state: &State,
    enabled: bool,
    now_ns: u64,
    fingerprint: &str,
) -> Result<Option<EventName>, Error> {
    let views = Views { state };
    let model_topic = state.topic("modelV2")?;
    let model = views.model()?;
    let cc = views.control()?;
    let valid = model_topic.alive && model_topic.valid;
    let jetlink_big = model.get_jetlink_big();
    let jetlink_state = model.get_jetlink_state()?.to_str()?;
    let in_control =
        enabled || cc.get_enabled() || cc.get_lat_active() || cc.get_long_active();
    let flags = swaps.update(valid, valid && jetlink_big, in_control, jetlink_state);
    if !(flags.link_lost || flags.no_entry) {
        return Ok(None);
    }

    // A working model reports its own current frame during handback or warm join.
    // Check both message age and camera age so republishing a stuck frame
    // cannot masquerade as a successful switch. All service checks still run.
    let eof = model.get_timestamp_eof();
    let mono = model_topic.log_mono_time;
    let drop_perc = f64::from(model.get_frame_drop_perc());
    if !(valid
        && model_topic.frequency_ok
        && eof > 0
        && eof <= mono
        && mono <= now_ns
        && now_ns - mono <= 150_000_000
        && now_ns - eof <= 200_000_000
        && (0.0..=20.0).contains(&drop_perc))
    {
        return Ok(Some(EventName::CommIssue));
    }

    // A validated warm join (`JetlinkJoinDriving`) preserves 100 frames of shadowed
    // history without resetting the model, so allow seamless activation while in control.
    let jetlink = model.get_jetlink()?;
    let execution_ms = jetlink.get_execution_ms();
    let warm_active = jetlink.get_source() == Ok(jetlink_frame_status::Source::Jetlink)
        && jetlink.get_phase()?.to_str()? == "ACTIVE"
        && jetlink.get_validated()
        && !jetlink.get_loss_latched()
        && !jetlink.get_generation()?.to_str()?.is_empty()
        && execution_ms.is_finite()
        && execution_ms > 0.0
        && execution_ms <= 150.0;
    if flags.no_entry
        && !flags.link_lost
        && in_control
        && jetlink_big
        && jetlink_state == "running"
        && warm_active
    {
        return Ok(None);
    }

    if !openpilot_drive_profiles::drive_profile(fingerprint).jetlink_handback {
        return Ok(Some(EventName::CommIssue));
    }

    if flags.link_lost
        && !flags.no_entry
        && !jetlink_big
        && matches!(
            jetlink_state,
            "retrying" | "joining" | "ready" | "unavailable"
        )
    {
        return Ok(Some(EventName::JetlinkFallback));
    }
    if flags.no_entry && !in_control && jetlink_big && jetlink_state == "running" {
        return Ok(Some(EventName::JetlinkSwitching));
    }
    Ok(Some(EventName::CommIssue))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        events::{Catalog, Events},
        state::{EventType, State as DriveState, StateMachine},
    };
    use openpilot_cereal::log_capnp;
    use openpilot_messaging::state::{Mirror, Options};

    struct ModelSpec<'a> {
        state: &'a str,
        big: bool,
        alive: bool,
        valid: bool,
        freq_ok: bool,
        log_mono_time: u64,
        timestamp_eof: u64,
        frame_drop_perc: f32,
        cc_enabled: bool,
        cc_lat_active: bool,
        cc_long_active: bool,
    }

    impl<'a> Default for ModelSpec<'a> {
        fn default() -> Self {
            Self {
                state: "retrying",
                big: false,
                alive: true,
                valid: true,
                freq_ok: true,
                log_mono_time: 950_000_000,
                timestamp_eof: 900_000_000,
                frame_drop_perc: 0.0,
                cc_enabled: false,
                cc_lat_active: false,
                cc_long_active: false,
            }
        }
    }

    fn build_state(spec: &ModelSpec<'_>) -> State {
        let mut model_msg = capnp::message::Builder::new_default();
        {
            let mut root = model_msg.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(spec.valid);
            root.set_log_mono_time(spec.log_mono_time);
            let mut model = root.init_model_v2();
            model.set_jetlink_state(spec.state);
            model.set_jetlink_big(spec.big);
            model.set_timestamp_eof(spec.timestamp_eof);
            model.set_frame_drop_perc(spec.frame_drop_perc);
        }
        let model_bytes = capnp::serialize::write_message_to_words(&model_msg);

        let mut cc_msg = capnp::message::Builder::new_default();
        {
            let mut root = cc_msg.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(true);
            root.set_log_mono_time(spec.log_mono_time);
            let mut cc = root.init_car_control();
            cc.set_enabled(spec.cc_enabled);
            cc.set_lat_active(spec.cc_lat_active);
            cc.set_long_active(spec.cc_long_active);
        }
        let cc_bytes = capnp::serialize::write_message_to_words(&cc_msg);

        let mut state = State::new(&["modelV2", "carControl"], Options::default()).unwrap();
        if spec.freq_ok {
            state
                .mirror(&[
                    Mirror {
                        name: "modelV2",
                        event: Some(&model_bytes),
                        valid: spec.valid,
                        alive: spec.alive,
                        receive_time: 0.95,
                        log_mono_time: spec.log_mono_time,
                    },
                    Mirror {
                        name: "carControl",
                        event: Some(&cc_bytes),
                        valid: true,
                        alive: true,
                        receive_time: 0.95,
                        log_mono_time: spec.log_mono_time,
                    },
                ])
                .unwrap();
        } else {
            // A single update leaves modelV2 alive & valid with frequency_ok == false.
            state.update(0.95, &[model_bytes, cc_bytes]).unwrap();
            assert!(state.topic("modelV2").unwrap().alive);
            assert!(state.topic("modelV2").unwrap().valid);
            assert!(!state.topic("modelV2").unwrap().frequency_ok);
        }
        state
    }

    fn handback(spec: &ModelSpec<'_>) -> Option<EventName> {
        let state = build_state(spec);
        let mut swaps = SwapEvents::new();
        swaps.running = true;
        jetlink_event(&mut swaps, &state, true, 1_000_000_000, "KIA_EV4").unwrap()
    }

    #[test]
    fn healthy_local_model_warns_throughout_handback() {
        for jetlink_state in ["retrying", "joining", "ready", "unavailable"] {
            let state = build_state(&ModelSpec {
                state: jetlink_state,
                ..ModelSpec::default()
            });
            let mut swaps = SwapEvents::new();
            swaps.running = true;
            let mut machine = StateMachine {
                state: DriveState::Enabled,
                ..Default::default()
            };
            let mut events = Events::new(Catalog::load(true).unwrap());
            for tick in 0..500 {
                events.clear();
                let event =
                    jetlink_event(&mut swaps, &state, true, 1_000_000_000, "KIA_EV4").unwrap();
                assert_eq!(
                    event,
                    Some(EventName::JetlinkFallback),
                    "state={jetlink_state} tick={tick}"
                );
                events.add(event.unwrap(), false);
                assert!(events.contains(EventType::Warning));
                assert!(!events.contains(EventType::NoEntry));
                let cats: Vec<_> = events
                    .names()
                    .iter()
                    .flat_map(|e| events.categories(*e).map(|c| c.category))
                    .collect();
                machine.update(&cats);
                assert_eq!(machine.state, DriveState::Enabled);
            }
            assert_eq!(
                jetlink_event(&mut swaps, &state, true, 1_000_000_000, "KIA_EV4").unwrap(),
                None,
                "state={jetlink_state} tick=500 must clear"
            );
        }
    }

    #[test]
    fn unconfirmed_handback_keeps_comm_issue_for_all_fault_cases() {
        let cases: &[(&str, ModelSpec<'_>)] = &[
            (
                "alive",
                ModelSpec {
                    alive: false,
                    ..ModelSpec::default()
                },
            ),
            (
                "valid",
                ModelSpec {
                    valid: false,
                    ..ModelSpec::default()
                },
            ),
            (
                "freq_ok",
                ModelSpec {
                    freq_ok: false,
                    ..ModelSpec::default()
                },
            ),
            (
                "logMonoTime_stale",
                ModelSpec {
                    log_mono_time: 0,
                    ..ModelSpec::default()
                },
            ),
            (
                "logMonoTime_too_old",
                ModelSpec {
                    log_mono_time: 849_999_999,
                    timestamp_eof: 849_000_000,
                    ..ModelSpec::default()
                },
            ),
            (
                "logMonoTime_future",
                ModelSpec {
                    log_mono_time: 1_000_000_001,
                    ..ModelSpec::default()
                },
            ),
            (
                "timestampEof_stale",
                ModelSpec {
                    timestamp_eof: 700_000_000,
                    ..ModelSpec::default()
                },
            ),
            (
                "timestampEof_zero",
                ModelSpec {
                    timestamp_eof: 0,
                    ..ModelSpec::default()
                },
            ),
            (
                "timestampEof_after_mono",
                ModelSpec {
                    timestamp_eof: 950_000_001,
                    ..ModelSpec::default()
                },
            ),
            (
                "frameDropPerc_over_20",
                ModelSpec {
                    frame_drop_perc: 21.0,
                    ..ModelSpec::default()
                },
            ),
            (
                "frameDropPerc_negative",
                ModelSpec {
                    frame_drop_perc: -0.1,
                    ..ModelSpec::default()
                },
            ),
            (
                "frameDropPerc_nan",
                ModelSpec {
                    frame_drop_perc: f32::NAN,
                    ..ModelSpec::default()
                },
            ),
            (
                "jetlinkState_running",
                ModelSpec {
                    state: "running",
                    ..ModelSpec::default()
                },
            ),
            (
                "jetlinkState_empty",
                ModelSpec {
                    state: "",
                    ..ModelSpec::default()
                },
            ),
        ];
        for (name, spec) in cases {
            assert_eq!(
                handback(spec),
                Some(EventName::CommIssue),
                "fault case {name} must return CommIssue"
            );
        }
    }

    #[test]
    fn fallback_cannot_hide_other_disables() {
        for (fault, expected) in [
            (EventName::CommIssue, DriveState::SoftDisabling),
            (EventName::CanError, DriveState::Disabled),
            (EventName::PedalPressed, DriveState::Disabled),
        ] {
            let mut machine = StateMachine {
                state: DriveState::Enabled,
                ..Default::default()
            };
            let mut events = Events::new(Catalog::load(true).unwrap());
            events.add(handback(&ModelSpec::default()).unwrap(), false);
            events.add(fault, false);
            let cats: Vec<_> = events
                .names()
                .iter()
                .flat_map(|e| events.categories(*e).map(|c| c.category))
                .collect();
            machine.update(&cats);
            assert_eq!(machine.state, expected, "fault={fault:?}");
        }
    }

    #[test]
    fn rejoin_blocks_engagement_for_full_second_and_rejects_in_control_swap() {
        let state = build_state(&ModelSpec {
            state: "running",
            big: true,
            ..ModelSpec::default()
        });
        let mut swaps = SwapEvents::new();
        let mut machine = StateMachine::default();
        for tick in 0..100 {
            let mut events = Events::new(Catalog::load(true).unwrap());
            let event =
                jetlink_event(&mut swaps, &state, false, 1_000_000_000, "KIA_EV4").unwrap();
            assert_eq!(event, Some(EventName::JetlinkSwitching), "tick={tick}");
            events.add(event.unwrap(), false);
            events.add(EventName::ButtonEnable, false);
            assert!(events.contains(EventType::NoEntry));
            assert!(!events.contains(EventType::SoftDisable));
            let cats: Vec<_> = events
                .names()
                .iter()
                .flat_map(|e| events.categories(*e).map(|c| c.category))
                .collect();
            machine.update(&cats);
            assert_eq!(machine.state, DriveState::Disabled);
        }
        // Tick 101: 1-tick chime with no_entry cleared -> jetlink_event returns None.
        assert_eq!(
            jetlink_event(&mut swaps, &state, false, 1_000_000_000, "KIA_EV4").unwrap(),
            None
        );

        // Swapping in while in_control (longActive, latActive, cc.enabled, or enabled) -> CommIssue.
        for (enabled, cc_enabled, lat, long) in [
            (false, false, false, true),
            (false, false, true, false),
            (false, true, false, false),
            (true, false, false, false),
        ] {
            let active_state = build_state(&ModelSpec {
                state: "running",
                big: true,
                cc_enabled,
                cc_lat_active: lat,
                cc_long_active: long,
                ..ModelSpec::default()
            });
            let mut fresh_swaps = SwapEvents::new();
            assert_eq!(
                jetlink_event(&mut fresh_swaps, &active_state, enabled, 1_000_000_000, "KIA_EV4")
                    .unwrap(),
                Some(EventName::CommIssue)
            );
        }
    }

    #[test]
    fn other_cars_retain_comm_issue_for_both_handback_and_rejoin() {
        for big in [true, false] {
            let state = build_state(&ModelSpec {
                state: if big { "running" } else { "retrying" },
                big,
                ..ModelSpec::default()
            });
            let mut swaps = SwapEvents::new();
            swaps.running = !big;
            assert_eq!(
                jetlink_event(&mut swaps, &state, !big, 1_000_000_000, "OTHER").unwrap(),
                Some(EventName::CommIssue),
                "big={big}"
            );
        }
    }

    #[test]
    fn swap_events_normalizes_empty_state_and_emits_exact_rejoin_chime_and_offer() {
        let mut swaps = SwapEvents::new();
        // Empty state is normalized to "none", so big=true does not start running.
        let flags = swaps.update(true, true, false, "");
        assert_eq!(flags, SwapFlags::default());
        assert!(!swaps.running);

        // Rejoin: 100 ticks of no_entry + settling, 1 tick of chime (settling false), then clear.
        for tick in 0..100 {
            let flags = swaps.update(true, true, false, "running");
            assert!(flags.no_entry, "tick={tick}");
            assert!(!flags.chime, "tick={tick}");
            assert!(flags.settling, "tick={tick}");
        }
        let chime_flags = swaps.update(true, true, false, "running");
        assert!(!chime_flags.no_entry);
        assert!(chime_flags.chime);
        assert!(!chime_flags.settling);
        assert_eq!(
            swaps.update(true, true, false, "running"),
            SwapFlags::default()
        );

        // Offer fires for 300 ticks when ready & in_control & not big & handback == 0.
        let mut offer_swaps = SwapEvents::new();
        for tick in 0..SwapEvents::OFFER_TICKS {
            let flags = offer_swaps.update(true, false, true, "ready");
            assert!(flags.offer, "offer tick={tick}");
        }
        assert!(!offer_swaps.update(true, false, true, "ready").offer);
    }

    fn build_warm_state(
        spec: &ModelSpec<'_>,
        source: jetlink_frame_status::Source,
        phase: &str,
        validated: bool,
        loss_latched: bool,
        generation: &str,
        execution_ms: f32,
    ) -> State {
        let mut model_msg = capnp::message::Builder::new_default();
        {
            let mut root = model_msg.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(spec.valid);
            root.set_log_mono_time(spec.log_mono_time);
            let mut model = root.init_model_v2();
            model.set_jetlink_state(spec.state);
            model.set_jetlink_big(spec.big);
            model.set_timestamp_eof(spec.timestamp_eof);
            model.set_frame_drop_perc(spec.frame_drop_perc);
            let mut jl = model.init_jetlink();
            jl.set_source(source);
            jl.set_phase(phase);
            jl.set_validated(validated);
            jl.set_loss_latched(loss_latched);
            jl.set_generation(generation);
            jl.set_execution_ms(execution_ms);
        }
        let model_bytes = capnp::serialize::write_message_to_words(&model_msg);

        let mut cc_msg = capnp::message::Builder::new_default();
        {
            let mut root = cc_msg.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(true);
            root.set_log_mono_time(spec.log_mono_time);
            let mut cc = root.init_car_control();
            cc.set_enabled(spec.cc_enabled);
            cc.set_lat_active(spec.cc_lat_active);
            cc.set_long_active(spec.cc_long_active);
        }
        let cc_bytes = capnp::serialize::write_message_to_words(&cc_msg);

        let mut state = State::new(&["modelV2", "carControl"], Options::default()).unwrap();
        if spec.freq_ok {
            state
                .mirror(&[
                    Mirror {
                        name: "modelV2",
                        event: Some(&model_bytes),
                        valid: spec.valid,
                        alive: spec.alive,
                        receive_time: 0.95,
                        log_mono_time: spec.log_mono_time,
                    },
                    Mirror {
                        name: "carControl",
                        event: Some(&cc_bytes),
                        valid: true,
                        alive: true,
                        receive_time: 0.95,
                        log_mono_time: spec.log_mono_time,
                    },
                ])
                .unwrap();
        } else {
            state.update(0.95, &[model_bytes, cc_bytes]).unwrap();
        }
        state
    }

    #[test]
    fn validated_warm_join_while_in_control_is_seamless_and_rejects_unhealthy_metadata() {
        for fingerprint in ["KIA_EV4", "OTHER"] {
            for (enabled, cc_enabled, lat, long) in [
                (false, false, false, true),
                (false, false, true, false),
                (false, true, false, false),
                (true, false, false, false),
            ] {
                let active_state = build_warm_state(
                    &ModelSpec {
                        state: "running",
                        big: true,
                        cc_enabled,
                        cc_lat_active: lat,
                        cc_long_active: long,
                        ..ModelSpec::default()
                    },
                    jetlink_frame_status::Source::Jetlink,
                    "ACTIVE",
                    true,
                    false,
                    "51da3d5de6f9a23b44b3fac410ec6cf7",
                    36.2,
                );
                let mut swaps = SwapEvents::new();
                for tick in 0..102 {
                    assert_eq!(
                        jetlink_event(
                            &mut swaps,
                            &active_state,
                            enabled,
                            1_000_000_000,
                            fingerprint
                        )
                        .unwrap(),
                        None,
                        "fingerprint={fingerprint} tick={tick}"
                    );
                }

                // Subsequent handback while in control still produces the normal fallback/fault event.
                let fallback_state = build_state(&ModelSpec {
                    state: "retrying",
                    big: false,
                    cc_enabled,
                    cc_lat_active: lat,
                    cc_long_active: long,
                    ..ModelSpec::default()
                });
                let expected = if fingerprint == "KIA_EV4" {
                    Some(EventName::JetlinkFallback)
                } else {
                    Some(EventName::CommIssue)
                };
                assert_eq!(
                    jetlink_event(
                        &mut swaps,
                        &fallback_state,
                        enabled,
                        1_000_000_000,
                        fingerprint
                    )
                    .unwrap(),
                    expected
                );
            }
        }

        // Any missing/invalid warm-join proof or stale model still triggers CommIssue while in control.
        let bad_cases = [
            (
                jetlink_frame_status::Source::Native,
                "ACTIVE",
                true,
                false,
                "gen",
                35.0,
                true,
            ),
            (
                jetlink_frame_status::Source::Jetlink,
                "READY",
                true,
                false,
                "gen",
                35.0,
                true,
            ),
            (
                jetlink_frame_status::Source::Jetlink,
                "ACTIVE",
                false,
                false,
                "gen",
                35.0,
                true,
            ),
            (
                jetlink_frame_status::Source::Jetlink,
                "ACTIVE",
                true,
                true,
                "gen",
                35.0,
                true,
            ),
            (
                jetlink_frame_status::Source::Jetlink,
                "ACTIVE",
                true,
                false,
                "",
                35.0,
                true,
            ),
            (
                jetlink_frame_status::Source::Jetlink,
                "ACTIVE",
                true,
                false,
                "gen",
                0.0,
                true,
            ),
            (
                jetlink_frame_status::Source::Jetlink,
                "ACTIVE",
                true,
                false,
                "gen",
                151.0,
                true,
            ),
            (
                jetlink_frame_status::Source::Jetlink,
                "ACTIVE",
                true,
                false,
                "gen",
                35.0,
                false,
            ),
        ];
        for (idx, (src, phase, validated, loss_latched, gen, ms, freq_ok)) in
            bad_cases.into_iter().enumerate()
        {
            let state = build_warm_state(
                &ModelSpec {
                    state: "running",
                    big: true,
                    cc_lat_active: true,
                    freq_ok,
                    ..ModelSpec::default()
                },
                src,
                phase,
                validated,
                loss_latched,
                gen,
                ms,
            );
            let mut swaps = SwapEvents::new();
            assert_eq!(
                jetlink_event(&mut swaps, &state, false, 1_000_000_000, "KIA_EV4").unwrap(),
                Some(EventName::CommIssue),
                "bad_case={idx}"
            );
        }
    }
}
