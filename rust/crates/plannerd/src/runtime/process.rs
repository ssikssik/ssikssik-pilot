use super::{
    inputs::{usable_trajectories, Decoded},
    views::Views,
    Output, Planner,
};
use crate::{platform::Clock, radar_decode, types::PlannerMode, Error};
use openpilot_cereal::log_capnp::longitudinal_plan::PlanningTrigger;
use openpilot_logging::{Fields, Number, Value};
use openpilot_messaging::state::{State, Topic};
use std::time::Duration;
mod fused_handoff;
mod lateral;
mod longitudinal;
use fused_handoff::{same_fused_lead, DeferredLead};

pub struct Tick {
    pub trigger: PlanningTrigger,
    pub model_frame_id: u32,
    pub model_updated: bool,
    pub longitudinal_run: bool,
    pub timings: Vec<(String, Number)>,
}

impl Tick {
    pub fn context(&self) -> Fields {
        [
            (
                "planning_trigger".into(),
                Value::Text(
                    match self.trigger {
                        PlanningTrigger::ModelV2 => "modelV2",
                        PlanningTrigger::LiveTracks => "liveTracks",
                    }
                    .into(),
                ),
            ),
            (
                "model_frame_id".into(),
                Value::Integer(i128::from(self.model_frame_id)),
            ),
        ]
        .into_iter()
        .collect()
    }
}

// All three producers stamp events with CLOCK_MONOTONIC. A future trigger
// must never become the lower bound for every following planning cycle.
fn valid_stamp(stamp: u64, now: u64) -> bool {
    stamp != 0 && stamp <= now
}

// Match the subscriber's ten-period liveness window at the producer as well.
// Backlogged messages can otherwise look new for ten more periods on receipt.
fn current_stamp(stamp: u64, now: u64, frequency: f64) -> bool {
    valid_stamp(stamp, now)
        && frequency.is_finite()
        && frequency > 0.
        && Duration::from_nanos(now - stamp).as_secs_f64() < 10. / frequency
}

fn current_sample(topic: &Topic, now: u64) -> bool {
    topic.seen
        && topic.valid
        && topic.alive
        && current_stamp(topic.log_mono_time, now, topic.service.frequency)
}

const LIVE_MAX_AGE: Duration = Duration::from_millis(100);

fn live_stamp_recent(stamp: u64, now: u64) -> bool {
    valid_stamp(stamp, now) && Duration::from_nanos(now - stamp) <= LIVE_MAX_AGE
}

fn interval_ready(previous: u64, stamp: u64) -> bool {
    previous == 0 || stamp.saturating_sub(previous) >= 25_000_000
}

// A model-only poll can defer the longitudinal solve to a stable radar
// selection. The next poll may lose it, or publish fusion just after the
// measured scan. Both handoffs use the ordinary model path exactly once.
const HANDOFF_MAX_NS: u64 = 15_000_000;

#[derive(Default)]
pub(super) struct ModelHandoff {
    pending: Option<(u64, u64)>,
    lead: Option<DeferredLead>,
    last_solve_ns: u64,
}

impl ModelHandoff {
    fn offer(&mut self, previous: u64, model: u64, last_source: u64, now: u64) {
        // A normal 20 Hz cadence leaves at least 25 ms after a 15 ms wait.
        if (40_000_000..=60_000_000).contains(&model.saturating_sub(previous))
            && previous != 0
            && last_source != 0
            && self.last_solve_ns != 0
            && interval_ready(last_source, model)
            && interval_ready(self.last_solve_ns, model)
            && valid_stamp(model, now)
            && now - model <= HANDOFF_MAX_NS
        {
            self.pending = Some((model, now));
        }
    }

    fn take(
        &mut self,
        now: u64,
        model: u64,
        radar_model: u64,
        radar: u64,
        live: u64,
        lead_ready: bool,
    ) -> bool {
        let Some((pending_model, offered_at)) = self.pending.take() else {
            return false;
        };
        pending_model == model
            && offered_at <= now
            && radar_model == model
            && model < radar
            && radar <= now
            && live <= now
            && now - model <= HANDOFF_MAX_NS
            && if lead_ready {
                // A normal live solve always wins. Only a newer, independently
                // corroborated fusion can use the deferred model here.
                offered_at < live && live < radar
            } else {
                crate::fast_radar::selection_fresh(radar, live)
            }
    }
}

fn handoff_current(model: u64, poll: u64, solve: u64) -> bool {
    model <= poll && poll <= solve && solve - model <= HANDOFF_MAX_NS
}

fn handoff_inputs(views: &Views<'_>, now: u64) -> Result<bool, Error> {
    use openpilot_cereal::car_capnp::car_state::GearShifter;

    let car = views.car()?;
    if !car.get_can_valid()
        || car.get_can_timeout()
        || car.get_vehicle_sensors_invalid()
        || !matches!(car.get_gear_shifter(), Ok(GearShifter::Drive))
    {
        return Ok(false);
    }
    let services = [
        "carState",
        "carControl",
        "controlsState",
        "selfdriveState",
        "modelV2",
        "liveTracks",
        "radarState",
    ];
    for name in services {
        if !current_sample(views.0.topic(name)?, now) {
            return Ok(false);
        }
    }
    views.0.all_checks(&services).map_err(Into::into)
}

impl Planner {
    pub fn process(
        &mut self,
        state: &State,
        parameters: &mut impl crate::parameters::Parameters,
        clock: &impl Clock,
        output: &mut impl Output,
    ) -> Result<Tick, Error> {
        let views = Views(state);
        let radar_state = views.radar()?;
        let radar = radar_decode::radar(radar_state)?;
        let radar_topic = state.topic("radarState")?;
        let now = clock.monotonic();
        let now_ns = (now * 1e9).round() as u64;
        let radar_valid = current_sample(radar_topic, now_ns)
            && radar_decode::healthy(radar_state.get_radar_errors()?);
        if radar_topic.updated {
            self.fast
                .observe(&radar, radar_topic.log_mono_time, radar_valid);
            // A handoff or fault may occur between longitudinal solves. The
            // solve also checks its selected input against this same stamp.
            let car = views.car()?;
            let usable = radar_valid
                && car.get_can_valid()
                && !car.get_can_timeout()
                && !car.get_vehicle_sensors_invalid()
                && state.all_checks(&["carState", "radarState"])?;
            self.longitudinal
                .observe_tracks(&radar, radar_topic.log_mono_time, usable);
            let profile = &self.config.longitudinal.profile;
            if profile.accel_transitions && profile.propulsion_guard {
                self.longitudinal.mpc.fcw_boundary.receive(
                    now_ns,
                    [
                        state.topic("modelV2")?.log_mono_time,
                        radar_topic.log_mono_time,
                    ],
                    [
                        radar_state.get_md_mono_time(),
                        radar_state.get_car_state_mono_time(),
                    ],
                    &radar,
                    f64::from(car.get_v_ego()),
                    usable,
                );
            }
        }
        let model_topic = state.topic("modelV2")?;
        let model_ns = model_topic.log_mono_time;
        let previous = self.last_model_ns;
        let model_ready = model_ns >= previous && current_sample(model_topic, now_ns);
        let lateral_due = model_ready && model_topic.updated && model_ns > previous;
        let gap = lateral_due
            && previous != 0
            && !current_stamp(previous, model_ns, model_topic.service.frequency);
        if !model_ready || gap {
            self.carrot.interrupt_model();
            self.lateral.interrupt_model();
        }
        let live = state.topic("liveTracks")?;
        // A delayed frame can have a recent receive time and an old source stamp.
        let recent = live.fresh(now, LIVE_MAX_AGE.as_secs_f64())
            && live_stamp_recent(live.log_mono_time, now_ns);
        let experimental = views.selfdrive()?.get_experimental_mode();
        let radar_acc = self.live_tracks
            && model_ready
            && !experimental
            && self.carrot.mode == PlannerMode::Acc
            && recent
            && radar_valid;
        let lead_ready = radar_acc && self.fast.lead_one_ready(&radar);
        let use_live = lead_ready
            && crate::fast_radar::selection_fresh(radar_topic.log_mono_time, live.log_mono_time)
            && radar_decode::healthy(views.tracks()?.get_errors()?);
        let topic = if use_live { live } else { model_topic };
        let trigger = if use_live {
            PlanningTrigger::LiveTracks
        } else {
            PlanningTrigger::ModelV2
        };
        // Consume the pending stamp even on timeout, duplicate or bad input.
        let handoff_enabled = self.live_tracks
            && !self.config.radar_unavailable
            && self.config.longitudinal.profile.poll_live_tracks;
        let deferred = self.handoff.lead.take();
        let handoff = handoff_enabled
            && self.handoff.take(
                now_ns,
                model_ns,
                radar_state.get_md_mono_time(),
                radar_topic.log_mono_time,
                live.log_mono_time,
                lead_ready,
            )
            && radar_acc
            && !use_live
            && !model_topic.updated
            && live.updated
            && radar_topic.updated
            && radar_decode::healthy(views.tracks()?.get_errors()?)
            && handoff_inputs(&views, now_ns)?
            && (!lead_ready
                || (!self.longitudinal.fcw
                    && self.longitudinal.mpc.crash_count == 0
                    && same_fused_lead(
                        deferred,
                        &radar,
                        views.tracks()?,
                        [
                            model_ns,
                            views.model()?.get_timestamp_eof(),
                            live.log_mono_time,
                            radar_topic.log_mono_time,
                        ],
                        [
                            state.topic("carState")?.log_mono_time,
                            radar_state.get_car_state_mono_time(),
                        ],
                        self.config.front_delay,
                        f64::from(views.car()?.get_v_ego()),
                    )?));
        let run = (topic.updated || handoff)
            && model_ready
            && interval_ready(self.last_longitudinal_ns, topic.log_mono_time);
        let mut tick = Tick {
            trigger,
            model_frame_id: views.model()?.get_frame_id(),
            model_updated: model_topic.updated,
            longitudinal_run: run,
            timings: Vec::new(),
        };
        if !run && !lateral_due {
            return Ok(tick);
        }
        // Decode once even on simultaneous model and liveTracks updates.
        let started = clock.monotonic();
        let decoded = Decoded::read(&views)?;
        let (longitudinal, lateral) = usable_trajectories(&decoded.model);
        if !longitudinal {
            self.carrot.interrupt_model();
        }
        if !lateral {
            self.lateral.interrupt_model();
        }
        tick.longitudinal_run = run && longitudinal;
        if handoff_enabled
            && lateral_due
            && !gap
            && longitudinal
            && lateral
            && use_live
            && !live.updated
            && live.log_mono_time < model_ns
            && handoff_inputs(&views, now_ns)?
        {
            self.handoff
                .offer(previous, model_ns, self.last_longitudinal_ns, now_ns);
            if self.handoff.pending.is_some() {
                self.handoff.lead = DeferredLead::read(&radar, radar_topic.log_mono_time);
            }
        }
        // Decoding and scheduling delay count toward the handoff deadline.
        let solve_ns = if handoff_enabled && tick.longitudinal_run {
            (clock.monotonic() * 1e9).round() as u64
        } else {
            now_ns
        };
        if handoff
            && (!handoff_current(model_ns, now_ns, solve_ns) || !handoff_inputs(&views, solve_ns)?)
        {
            tick.longitudinal_run = false;
        }
        if tick.longitudinal_run {
            let elapsed = self.longitudinal_step(
                &views,
                &decoded,
                &radar,
                radar_valid,
                trigger,
                started,
                parameters,
                clock,
                output,
            )?;
            self.handoff.last_solve_ns = solve_ns;
            // A delayed solve must not invite a burst on the next normal poll.
            self.last_longitudinal_ns = if handoff {
                solve_ns
            } else {
                topic.log_mono_time
            };
            if handoff {
                tick.timings.push((
                    "handoff_model_age_ms".into(),
                    Number::Float((solve_ns - model_ns) as f64 * 1e-6),
                ));
            }
            tick.timings
                .push(("longitudinal_ms".into(), Number::Float(elapsed)));
        }
        if lateral_due {
            // A malformed lateral axis must not look like an interruption of
            // otherwise continuous longitudinal camera evidence.
            self.last_model_ns = model_ns;
            if lateral {
                let started = if tick.longitudinal_run {
                    clock.monotonic()
                } else {
                    started
                };
                let [age, elapsed] =
                    self.lateral_step(&views, &decoded, started, parameters, clock, output)?;
                tick.timings
                    .push(("model_age_at_lateral_ms".into(), Number::Float(age)));
                tick.timings
                    .push(("lateral_and_assistance_ms".into(), Number::Float(elapsed)));
            }
        }
        Ok(tick)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recent_invalid_model_is_unavailable_to_both_trigger_paths() {
        use openpilot_cereal::log_capnp::event;

        let mut state = State::new(&["modelV2"], Default::default()).unwrap();
        let mut stamp = 1_000_000_000;
        for (received, valid) in [(1.02, true), (1.07, false), (1.12, true)] {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(valid);
            root.set_log_mono_time(stamp);
            let _ = root.init_model_v2();
            let bytes = capnp::serialize::write_message_to_words(&message);
            state.update(received, &[bytes]).unwrap();
            let model = state.topic("modelV2").unwrap();
            assert!(model.updated && model.alive);
            assert_eq!(current_sample(model, stamp + 20_000_000), valid);
            stamp += 50_000_000;
        }
    }

    #[test]
    fn live_radar_cannot_extend_the_lifetime_of_an_old_model() {
        let stamp = 1_000_000_000;
        assert!(current_stamp(stamp, stamp + 499_999_999, 20.));
        assert!(!current_stamp(stamp, stamp + 500_000_000, 20.));
        assert!(!current_stamp(stamp, stamp - 1, 20.));
        assert!(!current_stamp(0, stamp, 20.));
        assert!(!current_stamp(stamp, stamp, 0.));
    }

    #[test]
    fn queued_live_tracks_do_not_gain_a_new_lifetime_on_delivery() {
        assert!(!live_stamp_recent(0, 10));
        assert!(live_stamp_recent(1_000_000_000, 1_100_000_000));
        assert!(!live_stamp_recent(1_000_000_000, 1_100_000_001));
        assert!(!live_stamp_recent(1_000_000_001, 1_000_000_000));
    }

    #[test]
    fn an_invalid_trigger_cannot_lock_out_following_plans() {
        let mut previous = 0;
        for (stamp, now, due) in [
            (0, 1, false),
            (100_000_000, 100_000_000, true),
            (u64::MAX, 130_000_000, false),
            (99_000_000, 130_000_000, false),
            (124_999_999, 130_000_000, false),
            (125_000_000, 130_000_000, true),
            (125_000_000, 150_000_000, false),
            (150_000_000, 150_000_000, true),
        ] {
            let ready = valid_stamp(stamp, now) && interval_ready(previous, stamp);
            assert_eq!(ready, due);
            if ready {
                previous = stamp;
            }
        }
    }

    #[test]
    fn only_one_next_poll_may_claim_the_matching_model() {
        let mut handoff = ModelHandoff {
            last_solve_ns: 955_000_000,
            ..Default::default()
        };
        let model = 1_000_000_000;
        handoff.offer(
            model - 50_000_000,
            model,
            model - 45_000_000,
            model + 1_000_000,
        );
        for expected in [true, false] {
            assert_eq!(
                handoff.take(
                    model + 15_000_000,
                    model,
                    model,
                    model + 2_000_000,
                    model + 14_000_000,
                    false
                ),
                expected
            );
        }
    }

    #[test]
    fn changed_stale_and_out_of_order_sources_expire_the_offer() {
        let m = 1_000_000_000;
        for (now, model, md, radar, live) in [
            (m + 12, m + 1, m + 1, m + 2, m + 10),
            (m + 12, m, m - 1, m + 2, m + 10),
            (m + 12, m, m, m, m + 10),
            (m + 12, m, m, m + 11, m + 10),
            (m + 12, m, m, m + 2, m + 13),
            (m + 15_000_001, m, m, m + 2, m + 10),
            (m - 1, m, m, m + 2, m + 10),
        ] {
            let mut h = ModelHandoff {
                last_solve_ns: m - 40_000_000,
                ..Default::default()
            };
            h.offer(m - 50_000_000, m, m - 45_000_000, m + 1);
            assert!(!h.take(now, model, md, radar, live, false));
            assert!(!h.take(m + 12, m, m, m + 2, m + 10, false));
        }
    }

    #[test]
    fn invalid_cadence_or_recent_solve_never_arms() {
        let m = 1_000_000_000;
        for (period, source_age, solve_age, now) in [
            (39_999_999, 40_000_000, 40_000_000, m),
            (60_000_001, 40_000_000, 40_000_000, m),
            (50_000_000, 24_999_999, 40_000_000, m),
            (50_000_000, 40_000_000, 24_999_999, m),
            (50_000_000, 40_000_000, 40_000_000, m - 1),
            (50_000_000, 40_000_000, 40_000_000, m + 15_000_001),
        ] {
            let mut h = ModelHandoff {
                last_solve_ns: m - solve_age,
                ..Default::default()
            };
            h.offer(m - period, m, m - source_age, now);
            assert!(!h.take(m + 12, m, m, m + 2, m + 10, false));
        }
    }

    #[test]
    fn model_handoff_requires_current_sources_and_drive() -> Result<(), Error> {
        use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp::event};

        let services = [
            "carState",
            "carControl",
            "controlsState",
            "selfdriveState",
            "modelV2",
            "liveTracks",
            "radarState",
        ];
        let mut state = State::new(&services, super::super::options(true))?;
        for (i, gear, valid, skew, expected) in [
            (0_u64, GearShifter::Drive, true, 0_i64, false), // no frequency history yet
            (1, GearShifter::Drive, true, 0, true),
            (2, GearShifter::Unknown, true, 0, false),
            (3, GearShifter::Reverse, true, 0, false),
            (4, GearShifter::Drive, false, 0, false),
            (5, GearShifter::Drive, true, -100_000_000, false),
            (6, GearShifter::Drive, true, 1, false),
            (7, GearShifter::Drive, true, 0, true),
            (8, GearShifter::Sport, true, 0, false),
            (9, GearShifter::Manumatic, true, 0, false),
            (10, GearShifter::Drive, true, 0, true),
        ] {
            let now = 1_000_000_000 + i * 50_000_000;
            let bytes: Vec<_> = services
                .iter()
                .map(|name| {
                    let mut message = capnp::message::Builder::new_default();
                    let mut root = message.init_root::<event::Builder>();
                    root.set_valid(*name != "liveTracks" || valid);
                    root.set_log_mono_time(if *name == "controlsState" {
                        now.saturating_add_signed(skew)
                    } else {
                        now
                    });
                    match *name {
                        "carState" => {
                            let mut c = root.init_car_state();
                            c.set_gear_shifter(gear);
                            c.set_can_valid(true);
                        }
                        "carControl" => {
                            root.init_car_control();
                        }
                        "controlsState" => {
                            root.init_controls_state();
                        }
                        "selfdriveState" => {
                            root.init_selfdrive_state();
                        }
                        "modelV2" => {
                            root.init_model_v2();
                        }
                        "liveTracks" => {
                            root.init_live_tracks();
                        }
                        "radarState" => {
                            root.init_radar_state();
                        }
                        _ => unreachable!(),
                    }
                    capnp::serialize::write_message_to_words(&message)
                })
                .collect();
            state.update(now as f64 * 1e-9, &bytes)?;
            assert_eq!(handoff_inputs(&Views(&state), now)?, expected, "input {i}");
        }
        Ok(())
    }
    #[test]
    fn only_a_newer_fusion_can_fill_a_stable_lead_poll() {
        let m = 1_000_000_000;
        let live = m + 2_000_000;
        let radar = live + 200_000;
        assert!(!crate::fast_radar::selection_fresh(radar, live));
        for (now, md, r, l, ready, expected) in [
            (m + HANDOFF_MAX_NS, m, radar, live, true, true),
            (m + HANDOFF_MAX_NS + 1, m, radar, live, true, false),
            (radar, m, radar, live, false, false),
            (radar, m, live, live, true, false),
            (radar, m, live, radar, true, false),
            (radar - 1, m, radar, live, true, false),
            (radar, m, radar, m, true, false),
            (radar, m, radar, m - 1, true, false),
            (radar, m, radar, m + 1, true, false),
            (radar, m - 1, radar, live, true, false),
        ] {
            let mut h = ModelHandoff {
                pending: Some((m, m + 1)),
                ..Default::default()
            };
            assert_eq!(h.take(now, m, md, r, l, ready), expected);
            assert!(!h.take(radar, m, m, radar, live, true));
        }
        let mut delayed = ModelHandoff {
            pending: Some((m, radar + 1)),
            ..Default::default()
        };
        assert!(!delayed.take(radar, m, m, radar, live, true));
        assert!(handoff_current(m, radar, m + HANDOFF_MAX_NS));
        assert!(!handoff_current(m, radar, m + HANDOFF_MAX_NS + 1));
        assert!(!handoff_current(m, radar, radar - 1));
    }
}
